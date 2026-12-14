/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2025 SlimeVR Contributors

	Permission is hereby granted, free of charge, to any person obtaining a copy
	of this software and associated documentation files (the "Software"), to deal
	in the Software without restriction, including without limitation the rights
	to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
	copies of the Software, and to permit persons to whom the Software is
	furnished to do so, subject to the following conditions:

	The above copyright notice and this permission notice shall be included in
	all copies or substantial portions of the Software.

	THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
	IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
	FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
	AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
	LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
	OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
	THE SOFTWARE.
*/
#include "globals.h"
#include "util.h"

#include "sensor/sensors_enum.h"
#include "../src/vqf.h" // conflicting with vqf.h in local path

#include "../vqf/vqf.h" // conflicting with vqf.h in vqf-c
#include "sensor/fusion/fusion_none.h"

#include <stddef.h>
#include <zephyr/sys/util.h>

#ifndef DEG_TO_RAD
#define DEG_TO_RAD (M_PI / 180.0f)
#endif

// Save 6D VQF state (up to magnetometer fields) plus the 3 sample intervals so
// double-precision Butterworth filter states fit inside retained->fusion_data[512].
#define VQF_SAVED_STATE_SIZE offsetof(vqf_state_t, magRefNorm)
BUILD_ASSERT(VQF_SAVED_STATE_SIZE + 3 * sizeof(float) <= 512,
	"VQF retained snapshot exceeds retained->fusion_data[512]");

static uint8_t imu_id;

static vqf_params_t params;
static vqf_state_t state;
static vqf_coeffs_t coeffs;

static float last_a[3] = {0};

void vqf_update_sensor_ids(int imu)
{
	imu_id = imu;
}

static void set_params()
{
	init_params(&params);
	params.biasClip = 5.0f;
	params.tauMag = 10.0f; // best result for VQF from paper
	params.magDistRejectionEnabled = IS_ENABLED(CONFIG_SENSOR_USE_MAG);
	// best result from optimizer
	params.biasForgettingTime = 136.579346f;
	params.biasSigmaInit = 3.219453f;
	params.biasSigmaMotion = 0.348501f;
	params.biasSigmaRest = 0.063616f;
	params.biasVerticalForgettingFactor = 0.007056f;
	params.motionBiasEstEnabled = true;
	params.restBiasEstEnabled = true;
	params.restFilterTau = 1.114532f;
	params.restMinT = 2.586910f;
	params.restThAcc = 1.418598f;
	params.restThGyr = 1.399189f;
	params.tauAcc = 4.337983f;

	// Tailored low-noise, magnetometer-free tuning for ICM-45686 and LSM6DSV:
	// - Preserve rest-learned vertical (yaw) gyro bias during upright VR motion
	// - Tighten rest thresholds so slow swaying/breathing does not kick yaw
	if (imu_id == IMU_ICM45686 || imu_id == IMU_ICM45688 || imu_id == IMU_LSM6DSV || imu_id == IMU_ISM330BX)
	{
		params.tauAcc = 3.5f;
		params.biasSigmaInit = 0.8f;
		params.biasSigmaMotion = 0.2f;
		params.biasSigmaRest = 0.03f;
		params.biasVerticalForgettingFactor = IS_ENABLED(CONFIG_SENSOR_USE_MAG) ? 0.001f : 0.0002f;
		params.restFilterTau = 0.6f;
		params.restMinT = 2.0f;
		params.restThGyr = 0.70f;
		params.restThAcc = 0.45f;
	}
}

void vqf_init(float g_time, float a_time, float m_time)
{
	set_params();
	initVqf(&params, &state, &coeffs, g_time, a_time, m_time);
}

void vqf_load(const void *data)
{
	set_params();
	float ts[3];
	memcpy(ts, (const uint8_t *)data + VQF_SAVED_STATE_SIZE, sizeof(ts));
	initVqf(&params, &state, &coeffs, ts[0], ts[1], ts[2]);
	memcpy(&state, data, VQF_SAVED_STATE_SIZE);
}

void vqf_save(void *data)
{
	float ts[3] = {coeffs.gyrTs, coeffs.accTs, coeffs.magTs};
	memcpy(data, &state, VQF_SAVED_STATE_SIZE);
	memcpy((uint8_t *)data + VQF_SAVED_STATE_SIZE, ts, sizeof(ts));
}

void vqf_update_gyro(float *g, float time)
{
	// TODO: time unused?
	float g_rad[3] = {0};
	// g is in deg/s, convert to rad/s
	for (int i = 0; i < 3; i++)
		g_rad[i] = g[i] * DEG_TO_RAD;
	updateGyr(&params, &state, &coeffs, g_rad);
}

void vqf_update_accel(float *a, float time)
{
	// TODO: time unused?
	// TODO: how to handle change in sample rate
	float a_m_s2[3] = {0};
	// a is in g, convert to m/s^2
	for (int i = 0; i < 3; i++)
		a_m_s2[i] = a[i] * CONST_EARTH_GRAVITY;
	if (a_m_s2[0] != 0 || a_m_s2[1] != 0 || a_m_s2[2] != 0)
		memcpy(last_a, a_m_s2, sizeof(a_m_s2));
	updateAcc(&params, &state, &coeffs, a_m_s2);
}

void vqf_update_mag(float *m, float time)
{
	// TODO: time unused?
	updateMag(&params, &state, &coeffs, m);
}

void vqf_update(float *g, float *a, float *m, float time)
{
	// TODO: time unused?
	// TODO: gyro is a different rate to the others, should they be separated
	if (g[0] != 0 || g[1] != 0 || g[2] != 0) // ignore zeroed gyro
		vqf_update_gyro(g, time);
	vqf_update_accel(a, time);
	vqf_update_mag(m, time);
}

void vqf_get_gyro_bias(float *g_off)
{
	getBiasEstimate(&state, &coeffs, g_off);
}

void vqf_set_gyro_bias(float *g_off)
{
	setBiasEstimate(&state, g_off, -1);
}

// TODO: does vqf tell us a "recovery state"

void vqf_get_lin_a(float *lin_a)
{
	float q[4] = {0};
	vqf_get_quat(q);

	float vec_gravity[3] = {0};
	vec_gravity[0] = 2.0f * (q[1] * q[3] - q[0] * q[2]);
	vec_gravity[1] = 2.0f * (q[2] * q[3] + q[0] * q[1]);
	vec_gravity[2] = 2.0f * (q[0] * q[0] - 0.5f + q[3] * q[3]);

//	float *a = state.lastAccLp; // not usable, rotated by inertial frame
	float *a = last_a;
	for (int i = 0; i < 3; i++)
		lin_a[i] = a[i] - vec_gravity[i] * CONST_EARTH_GRAVITY; // gravity vector to m/s^2 before subtracting
}

void vqf_get_quat(float *q)
{
	if (IS_ENABLED(CONFIG_SENSOR_USE_MAG))
		getQuat9D(&state, q);
	else
		getQuat6D(&state, q);
}

bool vqf_get_rest_detected(void)
{
	return getRestDetected(&state);
}

void vqf_get_relative_rest_deviations(float *out)
{
	getRelativeRestDeviations(&params, &state, out);
}

const sensor_fusion_t sensor_fusion_vqf = {
	*vqf_init,
	*vqf_load,
	*vqf_save,

	*vqf_update_gyro,
	*vqf_update_accel,
	*vqf_update_mag,
	*vqf_update,

	*vqf_get_gyro_bias,
	*vqf_set_gyro_bias,

	*fusion_none_update_gyro_sanity,
	*fusion_none_get_gyro_sanity,

	*vqf_get_lin_a,
	*vqf_get_quat
};
