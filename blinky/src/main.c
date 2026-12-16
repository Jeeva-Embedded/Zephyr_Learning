/*
 * Gen4 inverter REV3 bring-up application.
 *
 * led0 (heartbeat, PB9) and led1 (D1, PC13) blink in anti-phase.
 * Everything else is done from the UART shell on USART3 (115200 8N1):
 * type "help" for the command list (see shell_cmds.c).
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * ===================== HOW TO READ THE COMMENTS =====================
 * Text between  slash-star  and  star-slash  is a "block comment".
 * Text after    //  to the end of the line is a "line comment".
 * The compiler ignores all comments; they are only for people.
 * ===================================================================
 */

/* ---------------------------------------------------------------
 * 1. #include = copy another file's declarations into this file.
 *    Syntax:  #include <path>   -> search the library/Zephyr folders
 *             #include "path"   -> search this folder first
 *    Lines starting with # are handled by the PREPROCESSOR, which
 *    runs before the real C compiler. They do not end with ';'.
 * --------------------------------------------------------------- */
#include <zephyr/kernel.h>         /* kernel API: k_msleep(), threads, timing   */
#include <zephyr/sys/printk.h>     /* printk(): print text to the console UART  */
#include <zephyr/sys/atomic.h>     /* atomic_t: variables shared between threads */
#include <zephyr/drivers/gpio.h>   /* GPIO API: configure/toggle pins (LEDs)    */

#include "app.h"                   /* blink_set_ms() etc. (used by the shell)   */
#include "app_config.h"            /* settings saved in the EEPROM              */
#include "encoder.h"               /* AS5047D encoder (encoder.c)               */
#include "encoder_tim2.h"          /* TIM2 counting the encoder A/B pulses      */
#include "motor_pwm.h"             /* TIM1 gate-driver PWM (LL drivers)         */
#include "monitor.h"               /* voltage / current / temperature readout   */
#include "analog.h"                /* ADCs + protection (LL drivers)            */
#include "sixstep.h"
#include "can_motor.h"               /* six-step commutation + duty ramp          */

/* ---------------------------------------------------------------
 * 2. #define = give a name to a piece of text (a "macro").
 *    Syntax:  #define NAME replacement
 *    DT_ALIAS(led0) -> the devicetree node whose alias is "led0"
 *                      (aliases { led0 = &heartbeat_led; } in the .dts)
 *    Resolved at COMPILE time: no searching happens at run time.
 * --------------------------------------------------------------- */
#define LED0_NODE DT_ALIAS(led0)            /* heartbeat LED, PB9 */
#define LED1_NODE DT_ALIAS(led1)            /* LED D1, PC13       */

/* Default blink delay at power-up, in milliseconds */
#define BLINK_MS_DEFAULT 500U

/* ---------------------------------------------------------------
 * 3. Global variables describing the LED pins.
 *    static  -> visible only inside this .c file
 *    const   -> read-only (can live in flash instead of RAM)
 *    struct gpio_dt_spec -> port driver, pin number and active level,
 *    filled by GPIO_DT_SPEC_GET from "gpios = <...>" in the .dts.
 * --------------------------------------------------------------- */
static const struct gpio_dt_spec led0 = GPIO_DT_SPEC_GET(LED0_NODE, gpios);
static const struct gpio_dt_spec led1 = GPIO_DT_SPEC_GET(LED1_NODE, gpios);

/* ---------------------------------------------------------------
 * 4. Values shared with the shell thread.
 *    atomic_t is an integer that two threads can read and write
 *    safely: atomic_set() / atomic_get() / atomic_inc() can never be
 *    cut in half by a thread switch.
 *    ATOMIC_INIT(x) gives the starting value.
 * --------------------------------------------------------------- */
static atomic_t blink_ms = ATOMIC_INIT(BLINK_MS_DEFAULT);
static atomic_t toggles = ATOMIC_INIT(0);

/* Functions declared in app.h (no "static": other files call them). */
void blink_set_ms(uint32_t ms)
{
	atomic_set(&blink_ms, (atomic_val_t)ms);
}

uint32_t blink_get_ms(void)
{
	return (uint32_t)atomic_get(&blink_ms);
}

uint32_t blink_get_toggles(void)
{
	return (uint32_t)atomic_get(&toggles);
}

/* ---------------------------------------------------------------
 * 5. main() = where YOUR program starts.
 *    Zephyr runs its start-up first (clocks 150 MHz, GPIO, UART,
 *    SPI, ADC drivers, and the shell thread) and then calls main()
 *    in the "main thread". The shell runs in parallel in its own
 *    thread, waiting for you to type.
 * --------------------------------------------------------------- */
/* ---------------------------------------------------------------
 * Encoder start-up, in the same order as MotorCode_rev8 main():
 *   1. zero offset from rev8's EEPROM settings (only read, never written)
 *   2. AS5047D: ABI mode, zero position, magnet errors
 *   3. averaged SPI angle -> TIM2 start count (x 2048/16384, rounded)
 * --------------------------------------------------------------- */
/* rev8 main(): check the EEPROM settings; if invalid, write rev8's
 * defaults and flag "bad EEPROM values" (motor locked until 'fault clear'
 * or a reset, which then uses the defaults). */
static void rev8_boot_check(void)
{
	struct rev8_settings r;

	if (config_rev8_read(&r) != 0) {
		printk("REV8: EEPROM read failed\n");
		analog_raise_fault(FAULT_EE_BAD);
		return;
	}
	if (!r.motor_ok) {
		/* rev8: motor ID 2 (RD_CALENDER_ADDRESS), offset 9199. rev8 writes
		 * CCW but runs CW; CW is written here so both agree. */
		printk("REV8: motor settings invalid (ID %u, offset %u, dir %u): writing defaults ID 2, offset 9199, CW\n",
		       r.motor_id, r.zero_offset, r.direction);
		analog_raise_fault(config_rev8_write_motor(2, 9199, 0) == 0 ? FAULT_EE_BAD :
								     FAULT_EE_WRITE);
	}
	if (!r.pid_ok) {
		printk("REV8: PID settings invalid: writing defaults Kp 0.023, Ki 0.001, FF 60 %%, offset 0\n");
		analog_raise_fault(config_rev8_write_pid(0.023f, 0.001f, 60U, 0U) == 0 ? FAULT_EE_BAD :
											FAULT_EE_WRITE);
	}
}

static void encoder_abi_start(void)
{
	struct rev8_settings r;
	struct encoder_setup_result res;
	uint16_t zpos = 0xFFFFU;   /* > 16383 = "do not change ZPOS" */

	if (!encoder_is_ok()) {
		printk("ENC: AS5047D not available, TIM2 not started\n");
		analog_raise_fault(FAULT_ENC_SETUP);   /* rev8 ERR_MES */
		return;
	}

	if (config_rev8_read(&r) == 0 && r.motor_ok) {
		zpos = r.zero_offset;
	} else {
		printk("ENC: no valid rev8 zero offset in EEPROM, ZPOS left as is\n");
	}

	(void)encoder_abi_setup(zpos, &res);
	printk("ENC: ABI settings %s (S1 0x%04x S2 0x%04x), zero %s, magnet errors %s\n",
	       res.settings_ok ? "ok" : "FAILED", res.settings1, res.settings2,
	       zpos > 16383U ? "not set" : res.zero_ok ? "ok" : "FAILED",
	       res.mag_err_ok ? "on" : "FAILED");
	if (!res.settings_ok || (zpos <= 16383U && !res.zero_ok) || !res.mag_err_ok) {
		analog_raise_fault(FAULT_ENC_SETUP);   /* rev8 ERR_MES */
	}

	int angle = encoder_angle_avg(10);
	uint32_t start = (angle < 0) ? 0U : ((uint32_t)angle * ENC_COUNTS + 8192U) / 16384U;

	if (enc_tim2_init(start) != 0) {
		printk("ENC: index pin setup failed\n");
	}
	printk("ENC: TIM2 started at count %u (SPI angle %d)\n", start, angle);
}

int main(void)
{
	/* FIRST: put the gate-driver pins into their safe state (motor_pwm.c).
	 * Until this line they float and only the IRS2003 input pulls keep
	 * the MOSFETs off. Outputs stay disabled until "pwm on". */
	motor_pwm_init();

	/* Check that both GPIO port drivers are ready.
	 *   ||  = logical OR: true if EITHER side is true */
	if (!gpio_is_ready_dt(&led0) || !gpio_is_ready_dt(&led1)) {
		printk("LED GPIO not ready\n");
		return 0;
	}

	/* Outputs: led0 logically ON, led1 logically OFF -> anti-phase.
	 * Zephyr applies ACTIVE_HIGH / ACTIVE_LOW from the devicetree. */
	if (gpio_pin_configure_dt(&led0, GPIO_OUTPUT_ACTIVE) < 0 ||
	    gpio_pin_configure_dt(&led1, GPIO_OUTPUT_INACTIVE) < 0) {
		printk("LED GPIO configure failed\n");
		return 0;
	}

	printk("Gen4 inverter REV3 ready. Type 'help' for commands.\n");
	encoder_init();   /* SPI check + magnet diagnostics (encoder.c) */
	analog_init();    /* ADCs + over/under-voltage, over-current,   */
	                  /* temperature protection (analog.c)          */
	monitor_init();
	config_load();    /* saved settings from EEPROM (app_config.c)  */
	rev8_boot_check();     /* rev8 EEPROM settings valid? else defaults  */
	encoder_abi_start();   /* AS5047D ABI mode + TIM2 (as MotorCode_rev8) */
	sixstep_init();        /* commutation from the encoder (sixstep.c)   */
	(void)can_motor_init(); /* CAN FD, rev8 protocol (can_motor.c)      */
	if (analog_faults() != 0U) {
		printk("PROT: fault at boot: ");
		analog_print_faults(analog_faults());
		printk(" (motor locked until 'fault clear')\n");
	}

	/* while (1) = loop forever. Only the LEDs are handled here;
	 * the shell thread handles everything you type. */
	while (1) {
		/* Sleep for the current blink delay (changed with the shell
		 * command "blink <ms>"). The CPU idles while sleeping. */
		if (analog_faults() != 0U) {
			/* rev8 error state: FAULT_LED (PB9) toggles once a second,
			 * D1 off */
			k_msleep(1000);
			gpio_pin_toggle_dt(&led0);
			gpio_pin_set_dt(&led1, 0);
			continue;
		}
		k_msleep((int32_t)blink_get_ms());

		gpio_pin_toggle_dt(&led0);   /* flip PB9  */
		gpio_pin_toggle_dt(&led1);   /* flip PC13 */
		atomic_inc(&toggles);        /* count +1, thread-safe */
	}

	return 0;   /* never reached, but main() must return an int */
}
