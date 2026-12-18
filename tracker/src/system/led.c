#include "globals.h"

#include <math.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/device.h>

#include "led.h"

LOG_MODULE_REGISTER(led, LOG_LEVEL_INF);

static void led_thread(void);
K_THREAD_DEFINE(led_thread_id, 1024, led_thread, NULL, NULL, NULL, LED_THREAD_PRIORITY, 0, 0);
static K_SEM_DEFINE(led_wake_sem, 0, 1);

#define ZEPHYR_USER_NODE DT_PATH(zephyr_user)

#if DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, led_en_gpios)
#define LED_EN_EXISTS true
static const struct gpio_dt_spec led_en = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, led_en_gpios);
#endif

#if CONFIG_LED_STRIP
#define LED_STRIP_EXISTS true
#include <zephyr/drivers/led_strip.h>
#define STRIP_NODE DT_ALIAS(led_strip)
static const struct device *const strip = DEVICE_DT_GET(STRIP_NODE);
#endif

#if DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, led_gpios)
#define LED_EXISTS true
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, led_gpios);
#endif
#if DT_NODE_EXISTS(DT_ALIAS(led0))
#ifndef LED_EXISTS
#define LED_EXISTS true
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
#else
#define LED0_EXISTS true
static const struct gpio_dt_spec led0 = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
#endif
#endif
#ifndef LED_EXISTS
#ifndef LED_STRIP_EXISTS
#warning "LED GPIO does not exist"
#endif
#endif
#if DT_NODE_EXISTS(DT_ALIAS(led1))
#define LED1_EXISTS true
static const struct gpio_dt_spec led1 = GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios);
#endif
#if DT_NODE_EXISTS(DT_ALIAS(led2))
#define LED2_EXISTS true
static const struct gpio_dt_spec led2 = GPIO_DT_SPEC_GET(DT_ALIAS(led2), gpios);
#endif
#if DT_NODE_EXISTS(DT_ALIAS(led3))
#define LED3_EXISTS true
static const struct gpio_dt_spec led3 = GPIO_DT_SPEC_GET(DT_ALIAS(led3), gpios);
#endif

#if DT_NODE_EXISTS(DT_ALIAS(pwm_led0))
#define PWM_LED_EXISTS true
static const struct pwm_dt_spec pwm_led = PWM_DT_SPEC_GET(DT_ALIAS(pwm_led0));
#else
#ifndef LED_STRIP_EXISTS
#warning "PWM LED node does not exist"
#endif
#endif
#if DT_NODE_EXISTS(DT_ALIAS(pwm_led1))
#define PWM_LED1_EXISTS true
static const struct pwm_dt_spec pwm_led1 = PWM_DT_SPEC_GET(DT_ALIAS(pwm_led1));
#endif
#if DT_NODE_EXISTS(DT_ALIAS(pwm_led2))
#define PWM_LED2_EXISTS true
static const struct pwm_dt_spec pwm_led2 = PWM_DT_SPEC_GET(DT_ALIAS(pwm_led2));
#endif

static enum sys_led_pattern current_led_pattern;
static int current_priority;

#if LED_EXISTS || LED_STRIP_EXISTS
static enum sys_led_pattern led_patterns[SYS_LED_PATTERN_DEPTH] = {[0 ... (SYS_LED_PATTERN_DEPTH - 1)] = SYS_LED_PATTERN_OFF};
static int led_pattern_state;
static uint32_t led_pattern_gen;

static uint8_t override_r;
static uint8_t override_g;
static uint8_t override_b;
static uint8_t override_brightness;
static uint16_t override_timeout;
static bool override_pending;

static int led_pin_init(void)
{
	LOG_DBG("led_pin_init");
#if LED_EXISTS
	gpio_pin_configure_dt(&led, GPIO_OUTPUT);
	gpio_pin_set_dt(&led, 0);
#endif
#if LED0_EXISTS
	gpio_pin_configure_dt(&led0, GPIO_OUTPUT);
	gpio_pin_set_dt(&led0, 0);
#endif
#if LED1_EXISTS
	gpio_pin_configure_dt(&led1, GPIO_OUTPUT);
	gpio_pin_set_dt(&led1, 0);
#endif
#if LED2_EXISTS
	gpio_pin_configure_dt(&led2, GPIO_OUTPUT);
	gpio_pin_set_dt(&led2, 0);
#endif
#if LED3_EXISTS
	gpio_pin_configure_dt(&led3, GPIO_OUTPUT);
	gpio_pin_set_dt(&led3, 0);
#endif
	return 0;
}

SYS_INIT(led_pin_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

static void led_pin_reset(void)
{
	LOG_DBG("led_pin_reset");
#if LED_EXISTS
	gpio_pin_configure_dt(&led, GPIO_DISCONNECTED);
#endif
#if LED0_EXISTS
	gpio_pin_configure_dt(&led0, GPIO_DISCONNECTED);
#endif
#if LED1_EXISTS
	gpio_pin_configure_dt(&led1, GPIO_DISCONNECTED);
#endif
#if LED2_EXISTS
	gpio_pin_configure_dt(&led2, GPIO_DISCONNECTED);
#endif
#if LED3_EXISTS
	gpio_pin_configure_dt(&led3, GPIO_DISCONNECTED);
#endif
}

static void led_suspend(void)
{
	LOG_DBG("led_suspend");
#ifdef LED_STRIP_EXISTS
	pm_device_action_run(strip, PM_DEVICE_ACTION_SUSPEND);
#endif
#ifdef PWM_LED_EXISTS
	pm_device_action_run(pwm_led.dev, PM_DEVICE_ACTION_SUSPEND);
#endif
#ifdef PWM_LED1_EXISTS
	pm_device_action_run(pwm_led1.dev, PM_DEVICE_ACTION_SUSPEND);
#endif
#ifdef PWM_LED2_EXISTS
	pm_device_action_run(pwm_led2.dev, PM_DEVICE_ACTION_SUSPEND);
#endif
	led_pin_reset();
	// disable power
#if LED_EN_EXISTS
	gpio_pin_configure_dt(&led_en, GPIO_OUTPUT);
	gpio_pin_set_dt(&led_en, 0);
#endif
}

static void led_resume(void)
{
	LOG_DBG("led_resume");
	// enable power
#if LED_EN_EXISTS
	gpio_pin_configure_dt(&led_en, GPIO_OUTPUT);
	gpio_pin_set_dt(&led_en, 1);
#endif
#ifdef LED_STRIP_EXISTS
	pm_device_action_run(strip, PM_DEVICE_ACTION_RESUME);
#endif
#ifdef PWM_LED_EXISTS
	pm_device_action_run(pwm_led.dev, PM_DEVICE_ACTION_RESUME);
#endif
#ifdef PWM_LED1_EXISTS
	pm_device_action_run(pwm_led1.dev, PM_DEVICE_ACTION_RESUME);
#endif
#ifdef PWM_LED2_EXISTS
	pm_device_action_run(pwm_led2.dev, PM_DEVICE_ACTION_RESUME);
#endif
	led_pin_init();
}

#ifdef LED_STRIP_EXISTS
#define LED_RGB_COLOR
#else
#ifdef CONFIG_LED_RGB_COLOR
#define LED_RGB_COLOR
#define LED_RG_COLOR
#endif
#if PWM_LED_EXISTS && PWM_LED1_EXISTS && PWM_LED2_EXISTS
#define LED_TRI_COLOR
#else
#undef LED_RGB_COLOR
#undef LED_TRI_COLOR
#if PWM_LED_EXISTS && PWM_LED1_EXISTS
#define LED_DUAL_COLOR
#else
#undef LED_RG_COLOR
#undef LED_DUAL_COLOR
#endif
#endif
#endif

#ifdef LED_RGB_COLOR
static const int led_pwm_period[5][3] = {
	{-1, -1, -1}, // Default
	{0, 10000, 0}, // Success
	{10000, 0, 0}, // Error
	{8000, 2000, 0}, // Charging
	{0, 0, 10000}, // Pairing
};
#elif defined(LED_TRI_COLOR)
#if defined(CONFIG_BOARD_FUIMINIV2_UF2)
static const int led_pwm_period[5][3] = {
	{0, 7000, 10000}, // Default (Fuimini V2 cyan)
	{0, 10000, 0}, // Success
	{10000, 0, 0}, // Error
	{6000, 4000, 0}, // Charging
	{10000, 2000, 10000}, // Pairing (Fuimini V2 magenta)
};
#else
static const int led_pwm_period[5][3] = {
	{0, 0, 10000}, // Default
	{0, 10000, 0}, // Success
	{10000, 0, 0}, // Error
	{6000, 4000, 0}, // Charging
	{0, 0, 10000}, // Pairing
};
#endif
#elif defined(LED_RG_COLOR)
static const int led_pwm_period[5][2] = {
	{-1, -1}, // Default
	{0, 10000}, // Success
	{10000, 0}, // Error
	{8000, 2000}, // Charging
	{4000, 6000}, // Pairing
};
#elif defined(LED_DUAL_COLOR)
static const int led_pwm_period[5][2] = {
	{0, 10000}, // Default
	{0, 10000}, // Success
	{10000, 0}, // Error
	{6000, 4000}, // Charging
	{0, 10000}, // Pairing
};
#else
static const int led_pwm_period[5][1] = {
	{10000}, // Default
	{10000}, // Success
	{10000}, // Error
	{10000}, // Charging
	{10000}, // Pairing
};
#endif

// Using brightness and value if PWM is supported, otherwise value is coerced to on/off
// TODO: use computed constants for high/low brightness and color values
static void led_pin_set(enum sys_led_color color, int brightness_pptt, int value_pptt)
{
	LOG_DBG("led_pin_set: color %d, brightness %d, value %d", color, brightness_pptt, value_pptt);
	if (brightness_pptt < 0)
		brightness_pptt = 0;
	else if (brightness_pptt > 10000)
		brightness_pptt = 10000;
	if (value_pptt < 0)
		value_pptt = 0;
	else if (value_pptt > 10000)
		value_pptt = 10000;
#if LED_STRIP_EXISTS
	static struct led_rgb pixel[1];
	value_pptt = value_pptt * brightness_pptt / 10000;
	if (led_pwm_period[color][0] < 0) // read user color
	{
		pixel[0].r = 255 * (CONFIG_2_SETTINGS_READ(CONFIG_2_LED_DEFAULT_COLOR_R) * value_pptt / 10000) / 10000;
		pixel[0].g = 255 * (CONFIG_2_SETTINGS_READ(CONFIG_2_LED_DEFAULT_COLOR_G) * value_pptt / 10000) / 10000;
		pixel[0].b = 255 * (CONFIG_2_SETTINGS_READ(CONFIG_2_LED_DEFAULT_COLOR_B) * value_pptt / 10000) / 10000;
	}
	else
	{
		pixel[0].r = 255 * (led_pwm_period[color][0] * value_pptt / 10000) / 10000;
		pixel[0].g = 255 * (led_pwm_period[color][1] * value_pptt / 10000) / 10000;
		pixel[0].b = 255 * (led_pwm_period[color][2] * value_pptt / 10000) / 10000;
	}
	led_strip_update_rgb(strip, pixel, 1);
#elif PWM_LED_EXISTS
	value_pptt = value_pptt * brightness_pptt / 10000;
	// only supporting color if PWM is supported
	if (led_pwm_period[color][0] < 0) // read user color
	{
		pwm_set_pulse_dt(&pwm_led, pwm_led.period / 10000 * (CONFIG_2_SETTINGS_READ(CONFIG_2_LED_DEFAULT_COLOR_R) * value_pptt / 10000));
#if PWM_LED1_EXISTS
		pwm_set_pulse_dt(&pwm_led1, pwm_led1.period / 10000 * (CONFIG_2_SETTINGS_READ(CONFIG_2_LED_DEFAULT_COLOR_G) * value_pptt / 10000));
#if PWM_LED2_EXISTS
		pwm_set_pulse_dt(&pwm_led2, pwm_led2.period / 10000 * (CONFIG_2_SETTINGS_READ(CONFIG_2_LED_DEFAULT_COLOR_B) * value_pptt / 10000));
#endif
#endif
	}
	else
	{
		pwm_set_pulse_dt(&pwm_led, pwm_led.period / 10000 * (led_pwm_period[color][0] * value_pptt / 10000));
#if PWM_LED1_EXISTS
		pwm_set_pulse_dt(&pwm_led1, pwm_led1.period / 10000 * (led_pwm_period[color][1] * value_pptt / 10000));
#if PWM_LED2_EXISTS
		pwm_set_pulse_dt(&pwm_led2, pwm_led2.period / 10000 * (led_pwm_period[color][2] * value_pptt / 10000));
#endif
#endif
	}
#else
	gpio_pin_set_dt(&led, value_pptt > 5000);
#endif
}

static void set_colors_from_override() {
	// TODO: Brightness and RGB need to be gamma corrected
	int value_pptt = 10000 * override_brightness / 255;
#if PWM_LED_EXISTS
	// only supporting color if PWM is supported

	pwm_set_pulse_dt(&pwm_led, pwm_led.period / 10000 * (10000 * override_r / 255 * value_pptt / 10000));
#if PWM_LED1_EXISTS
	pwm_set_pulse_dt(&pwm_led1, pwm_led1.period / 10000 * (10000 *  override_g / 255 * value_pptt / 10000));
#if PWM_LED2_EXISTS
	pwm_set_pulse_dt(&pwm_led2, pwm_led2.period / 10000 * (10000 * override_b / 255 * value_pptt / 10000));
#endif
#endif

#else
	gpio_pin_set_dt(&led, value_pptt > 5000);
#endif

}
#endif

void set_led(enum sys_led_pattern led_pattern, int priority)
{
	LOG_DBG("set_led: pattern %d, priority %d", led_pattern, priority);
#if LED_EXISTS || LED_STRIP_EXISTS
	if (priority < 0 || priority >= SYS_LED_PATTERN_DEPTH)
		return;
	bool is_led_thread = !k_is_in_isr() && (k_current_get() == led_thread_id);
	bool wake = false;
	unsigned int key = irq_lock();
	if (led_pattern <= SYS_LED_PATTERN_OFF && is_led_thread)
		led_patterns[current_priority] = led_pattern;
	else
		led_patterns[priority] = led_pattern;
	int next_priority = SYS_LED_PATTERN_DEPTH;
	enum sys_led_pattern next_pattern = SYS_LED_PATTERN_OFF;
	for (int i = 0; i < SYS_LED_PATTERN_DEPTH; i++)
	{
		if (led_patterns[i] == SYS_LED_PATTERN_OFF)
			continue;
		next_pattern = led_patterns[i];
		next_priority = i;
		break;
	}
	if (next_pattern != current_led_pattern)
	{
		current_led_pattern = next_pattern;
		current_priority = next_priority;
		led_pattern_gen++;
		wake = true;
	}
	else if (next_pattern > SYS_LED_PATTERN_OFF)
	{
		current_priority = next_priority;
	}
	irq_unlock(key);
	if (wake && !is_led_thread)
		k_sem_give(&led_wake_sem);
#endif
}

void led_override(enum user_led_pattern pattern, uint8_t r, uint8_t g, uint8_t b, uint8_t brightness, uint32_t timeout) {
#if LED_EXISTS || LED_STRIP_EXISTS
	bool wake = false;
	unsigned int key = irq_lock();
	if (pattern == U_PATTERN_OFF) {
		if (override_timeout != 0 || override_pending) {
			override_timeout = 0;
			override_pending = false;
			wake = true;
		}
	} else if (pattern == U_PATTERN_ON) {
		override_r = r;
		override_g = g;
		override_b = b;
		override_brightness = brightness;
		override_timeout = timeout > UINT16_MAX ? UINT16_MAX : timeout;
		override_pending = true;
		wake = true;
	}
	irq_unlock(key);
	if (wake)
		k_sem_give(&led_wake_sem);
#endif
}

static void led_thread(void)
{
#if !LED_EXISTS && !LED_STRIP_EXISTS
	LOG_WRN("LED GPIO does not exist");
	return;
#else
	bool hw_active = false;
	uint32_t last_gen = 0;

	while (1)
	{
		unsigned int key = irq_lock();
		bool run_override = override_pending && (override_timeout > 0);
		uint16_t ov_ms = override_timeout;
		if (run_override)
		{
			override_pending = false;
			override_timeout = 0;
		}
		enum sys_led_pattern pattern = current_led_pattern;
		uint32_t gen = led_pattern_gen;
		irq_unlock(key);

		if (run_override) {
			if (!hw_active) {
				led_resume();
				hw_active = true;
			}
			set_colors_from_override();
			k_sem_take(&led_wake_sem, K_MSEC(ov_ms));
			continue;
		}

		if (gen != last_gen) {
			last_gen = gen;
			led_pattern_state = 0;
		}

		LOG_DBG("led_thread: pattern %d", pattern);
		if (pattern <= SYS_LED_PATTERN_OFF)
		{
			if (hw_active) {
				led_suspend();
				hw_active = false;
			}
			k_sem_take(&led_wake_sem, K_FOREVER);
			continue;
		}

		if (pattern != SYS_LED_PATTERN_ACTIVE_PERSIST && !hw_active)
		{
			led_resume();
			hw_active = true;
		}

		switch (pattern)
		{
		case SYS_LED_PATTERN_ON:
			led_pin_set(SYS_LED_COLOR_DEFAULT, 10000, 10000);
			k_sem_take(&led_wake_sem, K_FOREVER);
			break;
		case SYS_LED_PATTERN_SHORT:
			led_pattern_state = (led_pattern_state + 1) % 2;
			led_pin_set(SYS_LED_COLOR_PAIRING, 10000, led_pattern_state * 10000);
			k_sem_take(&led_wake_sem, K_MSEC(led_pattern_state == 1 ? 100 : 900));
			break;
		case SYS_LED_PATTERN_LONG:
			led_pattern_state = (led_pattern_state + 1) % 2;
			led_pin_set(SYS_LED_COLOR_DEFAULT, 10000, led_pattern_state * 10000);
			k_sem_take(&led_wake_sem, K_MSEC(500));
			break;
		case SYS_LED_PATTERN_FLASH:
			led_pattern_state = (led_pattern_state + 1) % 2;
			led_pin_set(SYS_LED_COLOR_DEFAULT, 10000, led_pattern_state * 10000);
			k_sem_take(&led_wake_sem, K_MSEC(200));
			break;

		case SYS_LED_PATTERN_ONESHOT_WAKE:
			led_pattern_state++;
			led_pin_set(SYS_LED_COLOR_SUCCESS, 10000, !(led_pattern_state % 2) * 10000);
			if (led_pattern_state == 4)
				set_led(SYS_LED_PATTERN_OFF, SYS_LED_PRIORITY_HIGHEST);
			else
				k_sem_take(&led_wake_sem, K_MSEC(100));
			break;
		case SYS_LED_PATTERN_ONESHOT_POWERON:
			led_pattern_state++;
			led_pin_set(SYS_LED_COLOR_SUCCESS, 10000, !(led_pattern_state % 2) * 10000);
			if (led_pattern_state == 6)
				set_led(SYS_LED_PATTERN_OFF, SYS_LED_PRIORITY_HIGHEST);
			else
				k_sem_take(&led_wake_sem, K_MSEC(100));
			break;
		case SYS_LED_PATTERN_ONESHOT_POWEROFF:
			led_pattern_state++;
			led_pin_set(SYS_LED_COLOR_CHARGING, 10000, !(led_pattern_state % 2) * 10000);
			if (led_pattern_state == 7)
				set_led(SYS_LED_PATTERN_OFF_FORCE, SYS_LED_PRIORITY_HIGHEST);
			else
				k_sem_take(&led_wake_sem, K_MSEC(100));
			break;

		case SYS_LED_PATTERN_ONESHOT_PROGRESS:
			led_pattern_state++;
			led_pin_set(SYS_LED_COLOR_SUCCESS, 10000, !(led_pattern_state % 2) * 10000);
			if (led_pattern_state == 6)
				set_led(SYS_LED_PATTERN_OFF, SYS_LED_PRIORITY_HIGHEST);
			else
				k_sem_take(&led_wake_sem, K_MSEC(200));
			break;
		case SYS_LED_PATTERN_ONESHOT_COMPLETE:
			led_pattern_state++;
			led_pin_set(SYS_LED_COLOR_SUCCESS, 10000, !(led_pattern_state % 2) * 10000);
			if (led_pattern_state == 10)
				set_led(SYS_LED_PATTERN_OFF, SYS_LED_PRIORITY_HIGHEST);
			else
				k_sem_take(&led_wake_sem, K_MSEC(200));
			break;

		case SYS_LED_PATTERN_ON_PERSIST:
			led_pin_set(SYS_LED_COLOR_SUCCESS, 2000, 10000);
			k_sem_take(&led_wake_sem, K_FOREVER);
			break;
		case SYS_LED_PATTERN_LONG_PERSIST:
			led_pattern_state = (led_pattern_state + 1) % 2;
			led_pin_set(SYS_LED_COLOR_CHARGING, 2000, led_pattern_state * 10000);
			k_sem_take(&led_wake_sem, K_MSEC(500));
			break;
		case SYS_LED_PATTERN_PULSE_PERSIST:
			led_pattern_state = (led_pattern_state + 1) % 1000;
			int led_value = led_pattern_state > 500 ? 1000 - led_pattern_state : led_pattern_state;
			if (led_value < 200)
				led_value = (led_value) * 30;
			else if (led_value < 300)
				led_value = (led_value - 200) * 20 + 6000;
			else if (led_value < 400)
				led_value = (led_value - 300) * 15 + 8000;
			else
				led_value = (led_value - 400) * 5 + 9500;
			led_pin_set(SYS_LED_COLOR_CHARGING, 10000, led_value);
			k_sem_take(&led_wake_sem, K_MSEC(5));
			break;
		case SYS_LED_PATTERN_ACTIVE_PERSIST: // off duration first because the device may turn on multiple times rapidly and waste battery power
			led_pattern_state = (led_pattern_state + 1) % 2;
			if (led_pattern_state)
			{
				if (hw_active) {
					led_pin_set(SYS_LED_COLOR_DEFAULT, 10000, 0);
					led_suspend(); // power down PWM & V2 3.3V LED LDO during 9.7 s OFF phase
					hw_active = false;
				}
				k_sem_take(&led_wake_sem, K_MSEC(9700));
			}
			else
			{
				if (!hw_active) {
					led_resume();
					hw_active = true;
				}
				led_pin_set(SYS_LED_COLOR_DEFAULT, 10000, 10000);
				k_sem_take(&led_wake_sem, K_MSEC(300));
			}
			break;

		case SYS_LED_PATTERN_ERROR_A: // TODO: should this use 20% duty cycle?
			led_pattern_state = (led_pattern_state + 1) % 10;
			led_pin_set(SYS_LED_COLOR_ERROR, 10000, (led_pattern_state < 4 && led_pattern_state % 2) * 10000);
			k_sem_take(&led_wake_sem, K_MSEC(500));
			break;
		case SYS_LED_PATTERN_ERROR_B:
			led_pattern_state = (led_pattern_state + 1) % 10;
			led_pin_set(SYS_LED_COLOR_ERROR, 10000, (led_pattern_state < 6 && led_pattern_state % 2) * 10000);
			k_sem_take(&led_wake_sem, K_MSEC(500));
			break;
		case SYS_LED_PATTERN_ERROR_C:
			led_pattern_state = (led_pattern_state + 1) % 10;
			led_pin_set(SYS_LED_COLOR_ERROR, 10000, (led_pattern_state < 8 && led_pattern_state % 2) * 10000);
			k_sem_take(&led_wake_sem, K_MSEC(500));
			break;
		case SYS_LED_PATTERN_ERROR_D:
			led_pattern_state = (led_pattern_state + 1) % 2;
			led_pin_set(SYS_LED_COLOR_ERROR, 10000, led_pattern_state * 10000);
			k_sem_take(&led_wake_sem, K_MSEC(500));
			break;

		case SYS_LED_PATTERN_WARNING:
			led_pattern_state = (led_pattern_state + 1) % 2;
			led_pin_set(SYS_LED_COLOR_CHARGING, 10000, led_pattern_state * 10000);
			k_sem_take(&led_wake_sem, K_MSEC(500));
			break;
		case SYS_LED_PATTERN_CRITICAL:
			led_pattern_state = (led_pattern_state + 1) % 2;
			led_pin_set(SYS_LED_COLOR_ERROR, 10000, led_pattern_state * 10000);
			k_sem_take(&led_wake_sem, K_MSEC(100));
			break;

		default:
			if (hw_active) {
				led_suspend();
				hw_active = false;
			}
			k_sem_take(&led_wake_sem, K_FOREVER);
			break;
		}
	}
#endif
}
