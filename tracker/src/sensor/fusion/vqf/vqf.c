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
#include "system/system.h"
#include "system/status.h"

#include "sensor/sensors_enum.h"
#include "../src/vqf.h" // conflicting with vqf.h in local path

#include "../vqf/vqf.h" // conflicting with vqf.h in vqf-c
#include "sensor/fusion/fusion_none.h"

#include <math.h>
#include <stddef.h>
#include <zephyr/kernel.h>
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

// Passive online gyro thermal-bias model: b_thermal(T) = slope * (T - t_ref) (deg/s).
// Learns d(bias)/dT automatically during settled, unplugged VQF rest intervals using
// temperature-novelty gating + ridge-regularized weighted regression, and applies exact
// bumpless feed-forward compensation while moving to cut no-mag yaw drift during warmup.
#define GYRO_TCAL_MAGIC 0x5443414DUL
#define GYRO_TCAL_MAX_SLOPE 0.10f
#define GYRO_TCAL_MAX_OFFSET 1.5f
#define GYRO_TCAL_MIN_SPAN_C 4.0f
#define GYRO_TCAL_MIN_VAR_T 1.5f
// Bayesian ridge prior scaled by 1/sum_w: equals 0.5 at activation (w=6), decays to 0.0625 at w=48
// so mature thermal slopes are no longer permanently under-compensated by 20-25%.
#define GYRO_TCAL_RIDGE_PRIOR 3.0f

struct gyro_tcal_data {
	uint32_t magic;
	uint8_t slope_valid;
	uint8_t reserved[3];
	float t_ref;
	float slope[3];
	float sum_w;
	float sum_t;
	float sum_tt;
	float sum_b[3];
	float sum_tb[3];
	float t_min;
	float t_max;
};

static struct gyro_tcal_data tcal;
static K_MUTEX_DEFINE(tcal_mutex);
static bool tcal_loaded = false;
static bool tcal_dirty = false;
static float tcal_temp_ema = 25.0f;
static bool tcal_temp_valid = false;
static int64_t tcal_last_temp_ms = 0;
static int64_t tcal_last_learn_ms = 0;
static float tcal_last_learn_temp = 0.0f;
static float tcal_offset[3] = {0};

static void tcal_set_offset_atomic(const float off[3])
{
	unsigned int key = irq_lock();
	tcal_offset[0] = off[0];
	tcal_offset[1] = off[1];
	tcal_offset[2] = off[2];
	irq_unlock(key);
}

static void tcal_get_offset_atomic(float off[3])
{
	unsigned int key = irq_lock();
	off[0] = tcal_offset[0];
	off[1] = tcal_offset[1];
	off[2] = tcal_offset[2];
	irq_unlock(key);
}

// Caller must hold tcal_mutex
static void tcal_update_offset_from_temp_locked(void)
{
	float new_off[3] = {0.0f, 0.0f, 0.0f};
	if (tcal_temp_valid && tcal.slope_valid) {
		float dt = tcal_temp_ema - tcal.t_ref;
		for (int i = 0; i < 3; i++) {
			float off = tcal.slope[i] * dt;
			new_off[i] = CLAMP(off, -GYRO_TCAL_MAX_OFFSET, GYRO_TCAL_MAX_OFFSET);
		}
	}
	tcal_set_offset_atomic(new_off);
}

// Caller must hold tcal_mutex
static void tcal_load_once_locked(void)
{
	if (tcal_loaded)
		return;
	tcal_loaded = true;
	memset(&tcal, 0, sizeof(tcal));
	sys_read(MAIN_GYRO_TCAL_ID, &tcal, sizeof(tcal));
	bool ok = (tcal.magic == GYRO_TCAL_MAGIC) &&
		isfinite(tcal.t_ref) && tcal.t_ref >= 5.0f && tcal.t_ref <= 70.0f &&
		isfinite(tcal.sum_w) && tcal.sum_w >= 0.0f && tcal.sum_w <= 100.0f &&
		isfinite(tcal.sum_t) && isfinite(tcal.sum_tt) &&
		isfinite(tcal.t_min) && isfinite(tcal.t_max);
	for (int i = 0; ok && i < 3; i++) {
		if (!isfinite(tcal.slope[i]) || fabsf(tcal.slope[i]) > GYRO_TCAL_MAX_SLOPE ||
		    !isfinite(tcal.sum_b[i]) || !isfinite(tcal.sum_tb[i])) {
			ok = false;
		}
	}
	if (!ok) {
		memset(&tcal, 0, sizeof(tcal));
		tcal.magic = GYRO_TCAL_MAGIC;
	}
	tcal_update_offset_from_temp_locked();
}

static void tcal_load_once(void)
{
	k_mutex_lock(&tcal_mutex, K_FOREVER);
	tcal_load_once_locked();
	k_mutex_unlock(&tcal_mutex);
}

void vqf_flush_tcal(void)
{
	struct gyro_tcal_data snap;
	k_mutex_lock(&tcal_mutex, K_FOREVER);
	if (!tcal_dirty) {
		k_mutex_unlock(&tcal_mutex);
		return;
	}
	tcal.magic = GYRO_TCAL_MAGIC;
	snap = tcal;
	tcal_dirty = false;
	k_mutex_unlock(&tcal_mutex);
	sys_write(MAIN_GYRO_TCAL_ID, NULL, &snap, sizeof(snap));
}

void vqf_reanchor_tcal_delta(const float delta_b[3])
{
	k_mutex_lock(&tcal_mutex, K_FOREVER);
	tcal_load_once_locked();
	// If no valid temperature reading exists yet, reset cleanly rather than writing a bogus t_ref.
	if (!tcal_temp_valid) {
		k_mutex_unlock(&tcal_mutex);
		vqf_reset_tcal();
		return;
	}
	// Keep learned physical thermal slope d(bias)/dT and re-anchor t_ref to current temp.
	// When delta_b = new_gyroBias - old_gyroBias is provided, algebraically shift the OLS
	// sufficient statistics to the new (t_ref, gyroBias) origin so prior thermal learning is
	// preserved across rack ZRO calibrations instead of being wiped back to w=0.
	float old_t_ref = tcal.t_ref;
	float new_t_ref = tcal_temp_ema;
	bool shifted_ok = false;
	if (delta_b != NULL && tcal.sum_w > 0.0f && isfinite(old_t_ref) && old_t_ref >= 5.0f && old_t_ref <= 70.0f) {
		float dt = new_t_ref - old_t_ref;
		float w = tcal.sum_w;
		float old_st = tcal.sum_t;
		float new_st = old_st - w * dt;
		float new_stt = tcal.sum_tt - 2.0f * dt * old_st + w * dt * dt;
		float new_sb[3], new_stb[3];
		shifted_ok = isfinite(new_st) && isfinite(new_stt) && new_stt >= -1e-3f;
		if (shifted_ok && new_stt < 0.0f) {
			new_stt = 0.0f;
		}
		for (int i = 0; shifted_ok && i < 3; i++) {
			float db = delta_b[i];
			float old_sb = tcal.sum_b[i];
			new_sb[i] = old_sb - w * db;
			new_stb[i] = tcal.sum_tb[i] - dt * old_sb - db * old_st + w * dt * db;
			if (!isfinite(db) || !isfinite(new_sb[i]) || !isfinite(new_stb[i])) {
				shifted_ok = false;
			}
		}
		if (shifted_ok) {
			tcal.t_ref = new_t_ref;
			tcal.sum_t = new_st;
			tcal.sum_tt = new_stt;
			for (int i = 0; i < 3; i++) {
				tcal.sum_b[i] = new_sb[i];
				tcal.sum_tb[i] = new_stb[i];
			}
		}
	}
	if (!shifted_ok) {
		tcal.t_ref = new_t_ref;
		tcal.sum_w = 0.0f;
		tcal.sum_t = 0.0f;
		tcal.sum_tt = 0.0f;
		memset(tcal.sum_b, 0, sizeof(tcal.sum_b));
		memset(tcal.sum_tb, 0, sizeof(tcal.sum_tb));
		tcal.t_min = new_t_ref;
		tcal.t_max = new_t_ref;
	}
	tcal_last_learn_ms = 0;
	tcal_update_offset_from_temp_locked();
	tcal_dirty = true;
	k_mutex_unlock(&tcal_mutex);
	vqf_flush_tcal();
}

void vqf_reanchor_tcal(void)
{
	vqf_reanchor_tcal_delta(NULL);
}

void vqf_reset_tcal(void)
{
	k_mutex_lock(&tcal_mutex, K_FOREVER);
	memset(&tcal, 0, sizeof(tcal));
	tcal.magic = GYRO_TCAL_MAGIC;
	tcal_loaded = true;
	tcal_last_learn_ms = 0;
	float zero[3] = {0.0f, 0.0f, 0.0f};
	tcal_set_offset_atomic(zero);
	tcal_dirty = true;
	k_mutex_unlock(&tcal_mutex);
	vqf_flush_tcal();
}

void vqf_get_tcal_info(struct vqf_tcal_info *out)
{
	if (!out)
		return;
	k_mutex_lock(&tcal_mutex, K_FOREVER);
	tcal_load_once_locked();
	out->slope_valid = tcal.slope_valid != 0;
	out->temp_valid = tcal_temp_valid;
	out->t_ref = tcal.t_ref;
	out->t_min = tcal.t_min;
	out->t_max = tcal.t_max;
	out->sum_w = tcal.sum_w;
	out->temp_ema = tcal_temp_ema;
	memcpy(out->slope, tcal.slope, sizeof(out->slope));
	tcal_get_offset_atomic(out->offset);
	k_mutex_unlock(&tcal_mutex);
}

void vqf_reset_prev_gyr(void)
{
	resetPrevGyr(&state);
}

void vqf_update_temp(float temp_c)
{
	if (!isfinite(temp_c) || temp_c < 5.0f || temp_c > 70.0f)
		return;

	bool should_flush = false;
	bool should_shift = false;
	vqf_real_t delta_rad[3] = {0};

	k_mutex_lock(&tcal_mutex, K_FOREVER);
	tcal_load_once_locked();

	int64_t now = k_uptime_get();
	if (!tcal_temp_valid) {
		tcal_temp_ema = temp_c;
		tcal_temp_valid = true;
		tcal_last_temp_ms = now;
		tcal_update_offset_from_temp_locked();
		k_mutex_unlock(&tcal_mutex);
		return;
	}

	float dt_s = (float)(now - tcal_last_temp_ms) * 0.001f;
	tcal_last_temp_ms = now;
	float alpha = CLAMP(dt_s / 5.0f, 0.005f, 0.25f);
	tcal_temp_ema += alpha * (temp_c - tcal_temp_ema);
	tcal_update_offset_from_temp_locked();

	// Never learn thermal slopes while USB-connected/charging (charger PCB heat gradient differs
	// from body heat) or while manual calibration is running.
	if (get_status(SYS_STATUS_USB_CONNECTED | SYS_STATUS_PLUGGED | SYS_STATUS_CALIBRATION_RUNNING))
	{
		// Safe opportunity to persist dirty TCal to flash while resting on charger/USB (never mid-VRChat)
		static int64_t last_idle_flush_ms = 0;
		if (tcal_dirty && getRestDetected(&state) && !get_status(SYS_STATUS_CALIBRATION_RUNNING) &&
		    (last_idle_flush_ms == 0 || (now - last_idle_flush_ms) >= 1800000))
		{
			last_idle_flush_ms = now;
			should_flush = true;
		}
		k_mutex_unlock(&tcal_mutex);
		if (should_flush)
			vqf_flush_tcal();
		return;
	}

	// Require well-settled rest (>= 5 s, ~8.3 restFilterTau time constants -> 99.98% settled)
	// and quiet relative deviations so subtle breathing/swaying cannot contaminate the fit.
	if (!getRestDetected(&state) || state.restT < 5.0f) {
		k_mutex_unlock(&tcal_mutex);
		return;
	}

	vqf_real_t rel_dev[2] = {1.0f, 1.0f};
	getRelativeRestDeviations(&params, &state, rel_dev);
	if (rel_dev[0] > 0.5f || rel_dev[1] > 0.5f) {
		k_mutex_unlock(&tcal_mutex);
		return;
	}

	// Temperature-novelty gating: never flood OLS with repeated points at one constant temp.
	bool due = (tcal_last_learn_ms == 0) ||
		(fabsf(tcal_temp_ema - tcal_last_learn_temp) >= 0.6f) ||
		(((now - tcal_last_learn_ms) >= 300000) && (fabsf(tcal_temp_ema - tcal_last_learn_temp) >= 0.3f));
	if (!due) {
		k_mutex_unlock(&tcal_mutex);
		return;
	}

	// Use settled restLastGyrLp directly (lag-free instantaneous ZRO vs slow bias KF).
	float cur_off[3];
	tcal_get_offset_atomic(cur_off);
	float total_b[3];
	const float rad_to_deg = 180.0f / (float)M_PI;
	for (int i = 0; i < 3; i++) {
		total_b[i] = cur_off[i] + state.restLastGyrLp[i] * rad_to_deg;
		if (!isfinite(total_b[i]) || fabsf(total_b[i]) > 3.0f) {
			k_mutex_unlock(&tcal_mutex);
			return;
		}
	}

	tcal_last_learn_ms = now;
	tcal_last_learn_temp = tcal_temp_ema;

	if (tcal.sum_w <= 0.0f) {
		if (!tcal.slope_valid)
			tcal.t_ref = tcal_temp_ema;
		tcal.t_min = tcal_temp_ema;
		tcal.t_max = tcal_temp_ema;
	} else {
		if (tcal_temp_ema < tcal.t_min)
			tcal.t_min = tcal_temp_ema;
		if (tcal_temp_ema > tcal.t_max)
			tcal.t_max = tcal_temp_ema;
	}

	// Gentle forgetting only once well populated across temperatures
	if (tcal.sum_w >= 48.0f) {
		const float decay = 0.95f;
		tcal.sum_w *= decay;
		tcal.sum_t *= decay;
		tcal.sum_tt *= decay;
		for (int i = 0; i < 3; i++) {
			tcal.sum_b[i] *= decay;
			tcal.sum_tb[i] *= decay;
		}
	}

	float dt = tcal_temp_ema - tcal.t_ref;
	tcal.sum_w += 1.0f;
	tcal.sum_t += dt;
	tcal.sum_tt += dt * dt;
	for (int i = 0; i < 3; i++) {
		tcal.sum_b[i] += total_b[i];
		tcal.sum_tb[i] += dt * total_b[i];
	}
	tcal_dirty = true;

	// True weighted temperature variance check + 1/w-scaled ridge regularization
	if (tcal.sum_w >= 6.0f && (tcal.t_max - tcal.t_min) >= GYRO_TCAL_MIN_SPAN_C) {
		float inv_w = 1.0f / tcal.sum_w;
		float mean_t = tcal.sum_t * inv_w;
		float var_t = tcal.sum_tt * inv_w - mean_t * mean_t;
		if (var_t >= GYRO_TCAL_MIN_VAR_T) {
			tcal.slope_valid = 1;
			float ridge = GYRO_TCAL_RIDGE_PRIOR * inv_w;
			float new_off_arr[3];
			for (int i = 0; i < 3; i++) {
				float cov_tb = tcal.sum_tb[i] * inv_w - mean_t * (tcal.sum_b[i] * inv_w);
				float new_slope = cov_tb / (var_t + ridge);
				new_slope = CLAMP(new_slope, -GYRO_TCAL_MAX_SLOPE, GYRO_TCAL_MAX_SLOPE);
				float old_off = cur_off[i];
				float new_off = CLAMP(new_slope * dt, -GYRO_TCAL_MAX_OFFSET, GYRO_TCAL_MAX_OFFSET);
				delta_rad[i] = (new_off - old_off) * (float)DEG_TO_RAD;
				tcal.slope[i] = new_slope;
				new_off_arr[i] = new_off;
			}
			tcal_set_offset_atomic(new_off_arr);
			should_shift = true;
		}
	}
	k_mutex_unlock(&tcal_mutex);

	if (should_shift) {
		// Exact bumpless transfer across bias, restLastGyrLp, restGyrLpState, and motionBiasEstBiasLpState
		shiftGyrOffset(&params, &state, &coeffs, delta_rad);
	}
	// Do NOT call sys_write() here: flash writes stall CPU/ESB radio. Persisted on sleep/shutdown/cal.
}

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
		params.biasClip = 2.0f;
		params.biasForgettingTime = 300.0f;
		params.biasSigmaInit = 0.8f;
		params.biasSigmaMotion = 0.1f;
		params.biasSigmaRest = 0.03f;
		params.biasVerticalForgettingFactor = IS_ENABLED(CONFIG_SENSOR_USE_MAG) ? 0.001f : 0.0001f;
		params.restFilterTau = 0.6f;
		params.restMinT = 2.0f;
		params.restThGyr = 0.70f;
		params.restThAcc = 0.45f;
	}
}

void vqf_init(float g_time, float a_time, float m_time)
{
	set_params();
	tcal_load_once();
	initVqf(&params, &state, &coeffs, g_time, a_time, m_time);
}

void vqf_load(const void *data)
{
	set_params();
	tcal_load_once();
	float ts[3];
	memcpy(ts, (const uint8_t *)data + VQF_SAVED_STATE_SIZE, sizeof(ts));
	if (!isfinite(ts[0]) || ts[0] <= 0.0001f || ts[0] > 0.1f ||
	    !isfinite(ts[1]) || ts[1] <= 0.0001f || ts[1] > 0.1f) {
		initVqf(&params, &state, &coeffs, 1.0f / 400.0f, 1.0f / 200.0f, 0.0f);
		return;
	}
	initVqf(&params, &state, &coeffs, ts[0], ts[1], ts[2]);
	memcpy(&state, data, VQF_SAVED_STATE_SIZE);
	resetPrevGyr(&state);
}

void vqf_save(void *data)
{
	vqf_flush_tcal();
	float ts[3] = {coeffs.gyrTs, coeffs.accTs, coeffs.magTs};
	memcpy(data, &state, VQF_SAVED_STATE_SIZE);
	memcpy((uint8_t *)data + VQF_SAVED_STATE_SIZE, ts, sizeof(ts));
}

void vqf_update_gyro(float *g, float time)
{
	// TODO: time unused?
	float off[3];
	tcal_get_offset_atomic(off);
	float g_rad[3] = {0};
	// g is in deg/s; apply online thermal bias compensation then convert to rad/s
	for (int i = 0; i < 3; i++)
		g_rad[i] = (g[i] - off[i]) * DEG_TO_RAD;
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
	float off[3];
	tcal_get_offset_atomic(off);
	getBiasEstimate(&state, &coeffs, g_off);
	for (int i = 0; i < 3; i++)
		g_off[i] += off[i] * (float)DEG_TO_RAD;
}

void vqf_set_gyro_bias(float *g_off)
{
	float off[3];
	tcal_get_offset_atomic(off);
	float adj[3];
	for (int i = 0; i < 3; i++)
		adj[i] = g_off[i] - off[i] * (float)DEG_TO_RAD;
	setBiasEstimate(&state, adj, -1);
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

float vqf_get_rest_t(void)
{
	return state.restT;
}

void vqf_get_relative_rest_deviations(float *out)
{
	getRelativeRestDeviations(&params, &state, out);
}

void vqf_get_diag(struct vqf_diag_info *out)
{
	if (!out)
		return;
	const float rad_to_deg = 180.0f / (float)M_PI;
	vqf_real_t rel[2] = {0.0f, 0.0f};
	unsigned int key = irq_lock();
	for (int i = 0; i < 3; i++) {
		out->bias_dps[i] = state.bias[i] * rad_to_deg;
		out->gyr_lp_dps[i] = state.restLastGyrLp[i] * rad_to_deg;
	}
	out->rest_detected = state.restDetected;
	out->rest_t = state.restT;
	out->gyr_ts = coeffs.gyrTs;
	out->acc_ts = coeffs.accTs;
	getRelativeRestDeviations(&params, &state, rel);
	irq_unlock(key);
	out->rel_dev[0] = rel[0];
	out->rel_dev[1] = rel[1];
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
