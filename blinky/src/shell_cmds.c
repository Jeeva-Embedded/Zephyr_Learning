/*
 * UART shell commands for the Gen4 inverter REV3.
 *
 *   mon                    read all measurements once
 *   mon stream <ms|off>    print measurements every <ms> (100..60000), or stop
 *   enc                    read the encoder angle once
 *   enc diag               read the encoder magnet diagnostics
 *   blink [ms]             show, or set, the LED blink delay (50..60000)
 *   status                 uptime, blink delay, streaming state
 *   cfg show|save|erase    settings stored in the M24C02 EEPROM
 *   pwm ...                TIM1 gate-driver outputs (motor_pwm.c)
 *   eeprom ...             raw EEPROM access (built-in Zephyr command)
 *
 * Built-in Zephyr commands are also available: help, history, clear,
 * kernel (uptime, threads, stacks), ...  Press Tab to complete a command.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>                         /* strcmp()                  */
#include <stdlib.h>                         /* strtol(), strtof()        */
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>             /* shell API                 */
#include <zephyr/sys/reboot.h>             /* sys_reboot()              */
#include <zephyr/shell/shell_string_conv.h> /* shell_strtoul()           */

#include "app.h"
#include "app_config.h"
#include "encoder.h"
#include "encoder_tim2.h"
#include "monitor.h"
#include "motor_pwm.h"
#include "analog.h"
#include "sixstep.h"
#include "encoder_calib.h"
#include "can_motor.h"

/* ---------------------------------------------------------------
 * How a shell command works:
 *   - Every command is a function with this exact form:
 *         int name(const struct shell *sh, size_t argc, char **argv)
 *       sh   -> the shell (UART) that called us; used by shell_print()
 *       argc -> how many words were typed (the command itself counts)
 *       argv -> the words as text: argv[0] = command, argv[1] = 1st arg
 *     Example: typing  "blink 200"  gives argc = 2,
 *              argv[0] = "blink", argv[1] = "200".
 *   - Return 0 for success, or a negative error code.
 *   - shell_print() / shell_error() print text (error text is red).
 *   - SHELL_CMD_ARG_REGISTER(...) adds the command to the shell
 *     (see the bottom of this file).
 * --------------------------------------------------------------- */

/* Parse argv text as a number between min and max.
 * Returns 0 and the value in *out, or -EINVAL with an error printed. */
static int parse_ms(const struct shell *sh, const char *text,
		    uint32_t min, uint32_t max, uint32_t *out)
{
	int err = 0;
	unsigned long v = shell_strtoul(text, 10, &err);   /* base 10 */

	if (err != 0 || v < min || v > max) {
		shell_error(sh, "Invalid value '%s': use %u..%u", text, min, max);
		return -EINVAL;
	}
	*out = (uint32_t)v;
	return 0;
}

/* "mon": one measurement line */
static int cmd_mon(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(sh);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	monitor_print();
	return 0;
}

/* "mon stream <ms|off>": background printing */
static int cmd_mon_stream(const struct shell *sh, size_t argc, char **argv)
{
	uint32_t ms;

	ARG_UNUSED(argc);

	/* strcmp(a, b) returns 0 when the two texts are equal */
	if (strcmp(argv[1], "off") == 0 || strcmp(argv[1], "0") == 0) {
		monitor_stream_set(0);
		shell_print(sh, "Streaming off");
		return 0;
	}

	if (parse_ms(sh, argv[1], MONITOR_STREAM_MS_MIN, MONITOR_STREAM_MS_MAX,
		     &ms) < 0) {
		return -EINVAL;
	}

	monitor_stream_set(ms);
	shell_print(sh, "Streaming every %u ms (stop with: mon stream off)", ms);
	return 0;
}

/* "enc": angle */
static int cmd_enc(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(sh);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	encoder_print();
	return 0;
}

/* "enc diag": magnet diagnostics */
static int cmd_enc_diag(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(sh);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	encoder_print_diag();
	return 0;
}

/* One line comparing the SPI angle with the TIM2 (A/B) count */
static void print_enc_compare(const struct shell *sh)
{
	uint16_t raw = 0;
	uint32_t cnt = enc_tim2_count();

	if (encoder_read_angle(&raw) != 0) {
		shell_error(sh, "SPI angle read failed");
		return;
	}
	/* SPI angle expressed in TIM2 counts: 16384 SPI steps = 2048 counts */
	uint32_t spi_cnt = ((uint32_t)raw * ENC_COUNTS + 8192U) / 16384U;
	int32_t diff = (int32_t)cnt - (int32_t)spi_cnt;

	/* shortest way around the circle */
	if (diff > (int32_t)ENC_COUNTS / 2) {
		diff -= ENC_COUNTS;
	} else if (diff < -(int32_t)ENC_COUNTS / 2) {
		diff += ENC_COUNTS;
	}
	uint32_t cdeg_spi = ((uint32_t)raw * 36000U) / 16384U;
	uint32_t cdeg_abi = (cnt * 36000U) / ENC_COUNTS;

	shell_print(sh, "SPI %3u.%02u deg (%4u cnt) | TIM2 %3u.%02u deg (%4u cnt) | "
		    "diff %+d cnt | %s | index %u",
		    cdeg_spi / 100U, cdeg_spi % 100U, spi_cnt,
		    cdeg_abi / 100U, cdeg_abi % 100U, cnt, diff,
		    enc_tim2_dir_down() ? "down" : "up  ", enc_tim2_index_count());
}

/* "enc abi": SPI angle vs TIM2 count, once */
static int cmd_enc_abi(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	print_enc_compare(sh);
	return 0;
}

/* "enc watch [s]": the same line 4 times per second, for turning by hand */
static int cmd_enc_watch(const struct shell *sh, size_t argc, char **argv)
{
	uint32_t s = 10U;

	if (argc > 1 && parse_ms(sh, argv[1], 1, 120, &s) < 0) {
		return -EINVAL;
	}
	for (uint32_t i = 0; i < s * 4U; i++) {
		print_enc_compare(sh);
		k_msleep(250);
	}
	return 0;
}

/* "enc sync": load TIM2 from the averaged SPI angle (rev8 start-up step) */
static int cmd_enc_sync(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	int angle = encoder_angle_avg(10);

	if (angle < 0) {
		shell_error(sh, "SPI angle read failed (%d)", angle);
		return angle;
	}
	enc_tim2_set(((uint32_t)angle * ENC_COUNTS + 8192U) / 16384U);
	print_enc_compare(sh);
	return 0;
}

static void print_calib(const struct shell *sh, const struct enc_calib_result *r)
{
	shell_print(sh, "Step error min %d, max %d, worst %d (fail if over 400: rotor stuck or backwards)",
		    r->min_err, r->max_err, r->worst_err);
	shell_print(sh, "enc index %d -> zero offset %u (rev8 adds 1748)", r->enc_index,
		    r->zero_offset);
	if (!r->ok) {
		shell_error(sh, "FAILED: a step did not move or went backwards. Not usable.");
		shell_error(sh, "Check the shaft turns freely, the supply is on and the magnet is fitted.");
	}
}

/* "enc calibrate", "enc calibrate save [value]" */
static int cmd_enc_calibrate(const struct shell *sh, size_t argc, char **argv)
{
	if (argc == 1) {
		struct enc_calib_result r;
		struct rev8_settings s;

		shell_print(sh, "Calibrating: the rotor steps through one turn, about 32 s.");
		shell_print(sh, "Nothing on the shaft. Emergency stop: power off (the shell is busy).");
		int ret = enc_calib_run(&r);

		if (ret == -EBUSY) {
			shell_error(sh, "Motor is running: 'motor off' first");
			return ret;
		} else if (ret == -EIO) {
			shell_error(sh, "Fault or encoder write failed: see 'fault'");
			return ret;
		} else if (ret < 0) {
			shell_error(sh, "Stopped: encoder read error %d", ret);
			return ret;
		}
		print_calib(sh, &r);
		if (config_rev8_read(&s) == 0) {
			/* Offsets one pole pair apart (16384 / 5 = 3277) give the same
			 * sectors, so compare modulo one pole pair. */
			int d = ((int)r.zero_offset - (int)s.zero_offset) % 3277;

			if (d > 1638) {
				d -= 3277;
			} else if (d < -1638) {
				d += 3277;
			}
			shell_print(sh, "Stored zero offset now: %u%s", s.zero_offset,
				    s.motor_ok ? "" : " (rev8 motor block invalid)");
			shell_print(sh, "New vs stored, same pole pair position: %+d counts = %+d.%d deg electrical",
				    d, d * 3600 / 3277 / 10, (d < 0 ? -d : d) * 3600 / 3277 % 10);
		}
		if (r.ok) {
			shell_print(sh, "To use it: enc calibrate save");
		}
		return 0;
	}
	if (strcmp(argv[1], "save") != 0) {
		shell_error(sh, "Usage: enc calibrate [save [value]]");
		return -EINVAL;
	}
	const struct enc_calib_result *last = enc_calib_last();
	long v;

	if (argc > 2) {
		v = strtol(argv[2], NULL, 10);
	} else if (last->done && last->ok) {
		v = last->zero_offset;
	} else {
		shell_error(sh, "No good calibration since boot: run 'enc calibrate' or give a value");
		return -EINVAL;
	}
	if (v < 0 || v > 16383) {
		shell_error(sh, "Zero offset must be 0..16383");
		return -EINVAL;
	}
	int ret = enc_calib_save((uint16_t)v);

	if (ret == -EBUSY) {
		shell_error(sh, "Motor is running: 'motor off' first");
	} else if (ret < 0) {
		shell_error(sh, "EEPROM write failed (%d)", ret);
	} else {
		struct rev8_settings s;

		shell_print(sh, "Saved zero offset %ld to EEPROM 0x12 and the encoder; TIM2 re-aligned", v);
		if (config_rev8_read(&s) == 0 && !s.motor_ok) {
			shell_warn(sh, "rev8's motor block (ID / direction) is invalid, so boot will not load it");
		}
	}
	return ret;
}

/* ---- CAN ---- */
static int cmd_can(const struct shell *sh, size_t argc, char **argv)
{
	struct canm_status s;

	if (argc > 1) {
		/* a word that is not a subcommand ends up here */
		shell_error(sh, "Unknown subcommand '%s'. Use: can, can selftest, can check,", argv[1]);
		shell_error(sh, "can monitor <on|off>, can log <on|off>, can id <n>");
		return -EINVAL;
	}
	can_motor_get_status(&s);
	shell_print(sh, "FDCAN1   : %s, 500 kbit/s, data 1 Mbit/s (CAN FD)",
		    s.ready ? "started" : "NOT started");
	if (s.addr) {
		shell_print(sh, "Address  : %u (accepts frames to 0x....%02xxx)", s.addr, s.addr);
	} else {
		shell_print(sh, "Address  : none (no valid rev8 motor ID): 'can id <n>'");
	}
	shell_print(sh, "Bus state: %s, error counters TX %u RX %u", s.state, s.tx_err, s.rx_err);
	shell_print(sh, "Frames   : %u received (%u handled), %u sent, %u send failures",
		    s.rx_frames, s.rx_for_us, s.tx_frames, s.tx_fail);
	if (s.rx_frames) {
		shell_print(sh, "Last ID  : 0x%08x", s.last_rx_id);
	}
	shell_print(sh, "Runtime frames when started from the shell: %s", s.logging ? "on" : "off");
	can_motor_print_timing(sh);
	return 0;
}

static int cmd_can_id(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	long v = strtol(argv[1], NULL, 0);

	if (v < 1 || v > 255 || can_motor_set_addr((uint8_t)v) != 0) {
		shell_error(sh, "Address must be 1..255");
		return -EINVAL;
	}
	shell_print(sh, "CAN address %ld (RAM only; boot uses rev8's motor ID)", v);
	return 0;
}

static int cmd_can_selftest(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	int ret = can_motor_selftest();

	if (ret == 0) {
		shell_print(sh, "Loopback PASSED: a 12-byte CAN FD frame went out and came back");
	} else if (ret == -EBUSY) {
		shell_error(sh, "Motor is running");
	} else {
		shell_error(sh, "Loopback FAILED (%d)", ret);
	}
	return ret;
}

static int cmd_can_check(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	struct canm_status s;
	int ret = can_motor_send_check();

	if (ret != 0) {
		shell_error(sh, "Send failed (%d): no address, or the transmit buffers are full", ret);
		return ret;
	}
	k_msleep(200);
	int ack = can_motor_check_acked();

	if (ack == 1) {
		(void)can_motor_restart();
		shell_error(sh, "Nobody acknowledged the frame: no other CAN node on the bus,");
		shell_error(sh, "or the isolated side of the transceiver is not powered. Frame dropped.");
		return -ETIMEDOUT;
	} else if (ack < 0) {
		shell_error(sh, "Send error %d", ack);
		return ack;
	}
	can_motor_get_status(&s);
	shell_print(sh, "CANCHK acknowledged on the bus; motherboard response %s",
		    s.chk_received ? "received" : "not received (within 200 ms)");
	return 0;
}

static int cmd_can_onoff(const struct shell *sh, char **argv, void (*fn)(bool), const char *what)
{
	if (strcmp(argv[1], "on") == 0) {
		fn(true);
	} else if (strcmp(argv[1], "off") == 0) {
		fn(false);
	} else {
		shell_error(sh, "on or off");
		return -EINVAL;
	}
	shell_print(sh, "%s %s", what, argv[1]);
	return 0;
}

static int cmd_can_log(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	return cmd_can_onoff(sh, argv, can_motor_set_logging, "Runtime frames for shell runs");
}

static int cmd_can_monitor(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	return cmd_can_onoff(sh, argv, can_motor_set_monitor, "Print received frames");
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_can,
	SHELL_CMD_ARG(id, NULL, "<1..255>: set our address (RAM only)", cmd_can_id, 2, 0),
	SHELL_CMD_ARG(selftest, NULL, "Internal loopback test, no bus needed", cmd_can_selftest, 1, 0),
	SHELL_CMD_ARG(check, NULL, "Send rev8's CANCHK frame to the motherboard", cmd_can_check, 1, 0),
	SHELL_CMD_ARG(log, NULL, "<on|off>: runtime frames also for shell-started runs",
		      cmd_can_log, 2, 0),
	SHELL_CMD_ARG(monitor, NULL, "<on|off>: print received frames", cmd_can_monitor, 2, 0),
	SHELL_SUBCMD_SET_END);
SHELL_CMD_ARG_REGISTER(can, &sub_can, "CAN status (rev8 protocol)", cmd_can, 1, 1);

/* "cfg rev8": rev8's own settings in the EEPROM */
/* rev8 menu 2/3/4: cfg set id|offset|dir <n> -> EEPROM motor block */
static int cmd_cfg_set(const struct shell *sh, size_t argc, char **argv)
{
	long v = strtol(argv[2], NULL, 10);
	int32_t id = -1, off = -1, dir = -1;

	if (sixstep_running()) {
		shell_error(sh, "Stop the motor first");
		return -EBUSY;
	}
	if (strcmp(argv[1], "id") == 0 && v >= 2 && v <= 9) {
		id = (int32_t)v;                 /* rev8 range 2..9 */
	} else if (strcmp(argv[1], "offset") == 0 && v >= 0 && v <= 16383) {
		off = (int32_t)v;
	} else if (strcmp(argv[1], "dir") == 0 && (v == 0 || v == 1)) {
		dir = (int32_t)v;                /* 0 CW, 1 CCW */
	} else {
		shell_error(sh, "Usage: cfg set id <2..9> | offset <0..16383> | dir <0 CW | 1 CCW>");
		return -EINVAL;
	}
	int ret = config_rev8_write_motor(id, off, dir);

	if (ret != 0) {
		shell_error(sh, "EEPROM write failed (%d)", ret);
		return ret;
	}
	shell_print(sh, "Saved to the EEPROM and read back OK. Takes effect after 'reboot'.");
	return 0;
}

static int cmd_reboot(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	shell_print(sh, "Restarting (rev8 menu 9)...");
	k_msleep(50);
	motor_pwm_outputs(false);
	sys_reboot(SYS_REBOOT_COLD);
	return 0;
}

static int cmd_cfg_rev8(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(sh);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	config_rev8_show();
	return 0;
}

/* "blink" or "blink <ms>" */
static int cmd_blink(const struct shell *sh, size_t argc, char **argv)
{
	uint32_t ms;

	if (argc < 2) {   /* no number typed: just show the current value */
		shell_print(sh, "Blink delay: %u ms", blink_get_ms());
		return 0;
	}

	if (parse_ms(sh, argv[1], BLINK_MS_MIN, BLINK_MS_MAX, &ms) < 0) {
		return -EINVAL;
	}

	blink_set_ms(ms);
	shell_print(sh, "Blink delay set to %u ms (applies after the current blink)",
		    ms);
	return 0;
}

/* "cfg show" */
static int cmd_cfg_show(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(sh);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	config_show();
	return 0;
}

/* "cfg save" */
static int cmd_cfg_save(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	int ret = config_save();

	if (ret < 0) {
		shell_error(sh, "Save failed (%d)", ret);
		return ret;
	}
	shell_print(sh, "Saved to EEPROM and verified (blink %u ms, stream %u ms)",
		    blink_get_ms(), monitor_stream_get());
	return 0;
}

/* "cfg erase" */
static int cmd_cfg_erase(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	int ret = config_erase();

	if (ret < 0) {
		shell_error(sh, "Erase failed (%d)", ret);
		return ret;
	}
	shell_print(sh, "Settings erased: defaults are used from the next boot");
	return 0;
}

/* ===============================================================
 * "pwm ..." : TIM1 gate-driver outputs (motor_pwm.c)
 * =============================================================== */
static const char *const state_name[] = { "off", "low", "pwm" };

/* Print the six pin levels and flag a phase whose high and low
 * MOSFET are both commanded on (HIN high AND LIN-bar low). */
static void print_pins(const struct shell *sh, uint32_t bits)
{
	for (int p = 0; p < MOTOR_PHASES; p++) {
		bool hin = (bits & BIT(p)) != 0U;
		bool lin_n = (bits & BIT(3 + p)) != 0U;

		shell_print(sh, "  Phase %c: HIN %d  LIN-bar %d  -> %s", 'A' + p, hin,
			    lin_n,
			    (hin && !lin_n) ? "SHOOT-THROUGH" :
			    hin ? "high on" : !lin_n ? "low on" : "both off");
	}
}

static int cmd_pwm_status(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	/* Interrupt rate: count over 100 ms, times 10 */
	uint32_t c0 = motor_pwm_isr_count();

	k_msleep(100);
	uint32_t rate = (motor_pwm_isr_count() - c0) * 10U;

	shell_print(sh, "Outputs   : %s", motor_pwm_outputs_enabled() ?
		    "ON (MOE=1)" : "off (MOE=0, all pins idle)");
	shell_print(sh, "Frequency : %s, update IRQ about %u per s",
		    motor_pwm_is_slow() ? "1 Hz (test)" : "20 kHz", rate);
	shell_print(sh, "Duty      : %u %%", motor_pwm_get_duty());
	shell_print(sh, "Phases    : A %s, B %s, C %s",
		    state_name[motor_pwm_get_phase(0)],
		    state_name[motor_pwm_get_phase(1)],
		    state_name[motor_pwm_get_phase(2)]);
	shell_print(sh, "Pins now  :");
	print_pins(sh, motor_pwm_read_pins());
	return 0;
}

static int cmd_pwm_regs(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(sh);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	motor_pwm_print_regs();
	return 0;
}

static int cmd_pwm_on(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	if (sixstep_running()) {
		shell_error(sh, "Motor is running: use 'motor stop' or 'motor off' first");
		return -EBUSY;
	}
	if (analog_faults() != 0U) {
		shell_error(sh, "Fault active: see 'fault', clear with 'fault clear'");
		return -EIO;
	}
	motor_pwm_outputs(true);
	shell_print(sh, "Outputs ON. Stop with: pwm off");
	return 0;
}

static int cmd_pwm_off(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	sixstep_kill();     /* also stops a running motor */
	motor_pwm_stop();
	shell_print(sh, "Outputs off, all phases off");
	return 0;
}

static int cmd_pwm_duty(const struct shell *sh, size_t argc, char **argv)
{
	uint32_t pct;

	ARG_UNUSED(argc);

	if (sixstep_running()) {
		shell_error(sh, "Motor is running: use 'motor stop' or 'motor off' first");
		return -EBUSY;
	}
	if (parse_ms(sh, argv[1], 0, 95, &pct) < 0) {   /* same range check helper */
		return -EINVAL;
	}
	motor_pwm_set_duty(pct);
	shell_print(sh, "Duty %u %%", pct);
	return 0;
}

static int cmd_pwm_phase(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);

	if (sixstep_running()) {
		shell_error(sh, "Motor is running: use 'motor stop' or 'motor off' first");
		return -EBUSY;
	}
	/* argv[1] = a|b|c, argv[2] = off|low|pwm */
	int phase = argv[1][0] - 'a';   /* 'a' -> 0, 'b' -> 1, 'c' -> 2 */

	if (argv[1][1] != '\0' || phase < 0 || phase >= MOTOR_PHASES) {
		shell_error(sh, "Phase must be a, b or c");
		return -EINVAL;
	}

	for (int s = 0; s < 3; s++) {
		if (strcmp(argv[2], state_name[s]) == 0) {
			motor_pwm_set_phase(phase, (enum phase_state)s);
			shell_print(sh, "Phase %c -> %s", 'A' + phase, state_name[s]);
			return 0;
		}
	}
	shell_error(sh, "State must be off, low or pwm");
	return -EINVAL;
}

static int cmd_pwm_freq(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);

	if (sixstep_running()) {
		shell_error(sh, "Motor is running: use 'motor stop' or 'motor off' first");
		return -EBUSY;
	}
	if (strcmp(argv[1], "20k") == 0) {
		motor_pwm_set_slow(false);
	} else if (strcmp(argv[1], "1hz") == 0) {
		motor_pwm_set_slow(true);
	} else {
		shell_error(sh, "Use: pwm freq 20k  or  pwm freq 1hz");
		return -EINVAL;
	}
	shell_print(sh, "PWM frequency %s", motor_pwm_is_slow() ? "1 Hz" : "20 kHz");
	return 0;
}

/* "pwm check [ms]": read the six pins as fast as possible for a while.
 * If any phase ever shows HIN high with LIN-bar low, stop everything.
 * Note: from a thread this catches overlaps that last microseconds,
 * not the nanosecond edges a scope would show. */
static int cmd_pwm_check(const struct shell *sh, size_t argc, char **argv)
{
	uint32_t ms = 2000U;
	uint32_t samples = 0U;
	uint32_t hin_high[MOTOR_PHASES] = { 0 };   /* samples with HIN = 1      */
	uint32_t lin_low[MOTOR_PHASES] = { 0 };    /* samples with LIN-bar = 0  */
	uint32_t bad[MOTOR_PHASES] = { 0 };        /* both at once = overlap    */

	if (argc > 1 && parse_ms(sh, argv[1], 10, 60000, &ms) < 0) {
		return -EINVAL;
	}

	int64_t end = k_uptime_get() + ms;

	while (k_uptime_get() < end) {
		uint32_t bits = motor_pwm_read_pins();
		bool stop = false;

		for (int p = 0; p < MOTOR_PHASES; p++) {
			bool hin = (bits & BIT(p)) != 0U;
			bool lin_on = (bits & BIT(3 + p)) == 0U;   /* active low */

			hin_high[p] += hin;
			lin_low[p] += lin_on;
			if (hin && lin_on) {
				bad[p]++;
				stop = true;
			}
		}
		samples++;
		if (stop) {
			motor_pwm_stop();
			break;
		}
	}

	shell_print(sh, "%u samples in %u ms", samples, ms);
	shell_print(sh, "           HIN high   LIN-bar low   overlaps");
	for (int p = 0; p < MOTOR_PHASES; p++) {
		/* percent with one decimal, in integer maths: x * 1000 / n = tenths */
		uint32_t h = (uint32_t)((uint64_t)hin_high[p] * 1000U / samples);
		uint32_t l = (uint32_t)((uint64_t)lin_low[p] * 1000U / samples);

		shell_print(sh, "  Phase %c   %3u.%u %%      %3u.%u %%       %u", 'A' + p,
			    h / 10U, h % 10U, l / 10U, l % 10U, bad[p]);
	}
	if (bad[0] || bad[1] || bad[2]) {
		shell_error(sh, "Overlap detected: outputs switched off");
		return -EIO;
	}
	shell_print(sh, "No overlap seen");
	return 0;
}

/* "pwm pintest": what is on each LIN-bar pin */
static int cmd_pwm_pintest(const struct shell *sh, size_t argc, char **argv)
{
	uint8_t r[MOTOR_PHASES];

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	if (motor_pwm_lin_pintest(r) < 0) {
		shell_error(sh, "Run 'pwm off' first");
		return -EBUSY;
	}
	shell_print(sh, "LIN-bar pin    floating  pull-up  driven-high");
	for (int p = 0; p < MOTOR_PHASES; p++) {
		shell_print(sh, "  %c (PB1%d)        %d        %d        %d", 'A' + p,
			    3 + p, (r[p] >> 0) & 1, (r[p] >> 1) & 1, (r[p] >> 2) & 1);
	}
	return 0;
}

/* ===============================================================
 * Protection: "prot", "fault"
 * =============================================================== */

/* Parse "12" or "12.5" (one or more decimals) into thousandths */
static int parse_milli(const struct shell *sh, const char *text, uint32_t max_milli,
		       uint32_t *out)
{
	uint32_t whole = 0U, frac = 0U, scale = 1000U;
	const char *p = text;
	bool digits = false;

	while (*p >= '0' && *p <= '9') {
		whole = whole * 10U + (uint32_t)(*p++ - '0');
		digits = true;
		if (whole > 100000U) {
			break;
		}
	}
	if (*p == '.') {
		p++;
		while (*p >= '0' && *p <= '9') {
			if (scale > 1U) {
				scale /= 10U;
				frac += (uint32_t)(*p - '0') * scale;
			}
			p++;
			digits = true;
		}
	}
	uint32_t v = whole * 1000U + frac;

	if (!digits || *p != '\0' || v > max_milli) {
		shell_error(sh, "Invalid value '%s'", text);
		return -EINVAL;
	}
	*out = v;
	return 0;
}

static void print_limits(const struct shell *sh)
{
	struct prot_limits l;
	struct analog_values v;

	analog_get_limits(&l);
	analog_get(&v);
	shell_print(sh, "Limits (RAM, rev8 defaults 40 V / 50 V / 12 A / 110 C / 125 C):");
	shell_print(sh, "  under-voltage  %2u.%02u V    (now %d.%02d V)", l.uv_mv / 1000U,
		    (l.uv_mv % 1000U) / 10U, v.vbus_mv / 1000, (v.vbus_mv % 1000) / 10);
	shell_print(sh, "  over-voltage   %2u.%02u V", l.ov_mv / 1000U, (l.ov_mv % 1000U) / 10U);
	shell_print(sh, "  over-current   %2u.%02u A    (now %d.%02d A)", l.oc_ma / 1000U,
		    (l.oc_ma % 1000U) / 10U, v.ibus_ma / 1000, (v.ibus_ma % 1000) / 10);
	shell_print(sh, "  MOSFET temp    %3d C", l.fet_ot_c);
	shell_print(sh, "  motor temp     %3d C", l.mot_ot_c);
	char buf[128];

	shell_print(sh, "Watchdog trips since boot: %u", analog_trip_count());
	shell_print(sh, "Faults: %s", analog_fault_text(analog_faults(), buf, sizeof(buf)));
}

static int cmd_prot(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	print_limits(sh);
	return 0;
}

/* "prot uv|ov|oc|fet|mot <value>" */
static int set_limit(const struct shell *sh, const char *which, const char *text)
{
	struct prot_limits l;
	uint32_t milli;

	analog_get_limits(&l);
	if (parse_milli(sh, text, 150000U, &milli) < 0) {
		return -EINVAL;
	}
	if (strcmp(which, "uv") == 0) {
		l.uv_mv = milli;
	} else if (strcmp(which, "ov") == 0) {
		l.ov_mv = milli;
	} else if (strcmp(which, "oc") == 0) {
		l.oc_ma = milli;
	} else if (strcmp(which, "fet") == 0) {
		l.fet_ot_c = (int32_t)(milli / 1000U);
	} else {
		l.mot_ot_c = (int32_t)(milli / 1000U);
	}
	if (analog_set_limits(&l) < 0) {
		shell_error(sh, "Rejected: need UV < OV <= 65 V, OC <= 25 A, temps 20..150 C");
		return -EINVAL;
	}
	print_limits(sh);
	return 0;
}

static int cmd_prot_uv(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	return set_limit(sh, "uv", argv[1]);
}

static int cmd_prot_ov(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	return set_limit(sh, "ov", argv[1]);
}

static int cmd_prot_oc(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	return set_limit(sh, "oc", argv[1]);
}

static int cmd_prot_fet(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	return set_limit(sh, "fet", argv[1]);
}

static int cmd_prot_mot(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	return set_limit(sh, "mot", argv[1]);
}

static int cmd_prot_motntc(const struct shell *sh, size_t argc, char **argv)
{
	if (argc == 2 && strcmp(argv[1], "off") == 0) {
		analog_set_motor_temp_check(false);
		shell_warn(sh, "Motor thermistor checks OFF until reset: no motor over-temperature protection.");
		shell_print(sh, "Now run 'fault clear'.");
	} else if (argc == 2 && strcmp(argv[1], "on") == 0) {
		analog_set_motor_temp_check(true);
		shell_print(sh, "Motor thermistor checks on");
	} else if (argc == 1) {
		shell_print(sh, "Motor thermistor checks %s",
			    analog_motor_temp_check() ? "on" : "OFF (until reset)");
	} else {
		shell_error(sh, "Usage: prot motntc [on|off]");
		return -EINVAL;
	}
	return 0;
}

static int cmd_prot_regs(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(sh);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	analog_print_regs();
	return 0;
}

static int cmd_fault(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	char buf[128];

	shell_print(sh, "Faults: %s  (gate outputs %s)",
		    analog_fault_text(analog_faults(), buf, sizeof(buf)),
		    motor_pwm_outputs_enabled() ? "ON" : "off");
	return 0;
}

static int cmd_fault_clear(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	uint32_t left = analog_fault_clear();

	if (left == 0U) {
		shell_print(sh, "Faults cleared");
	} else {
		char buf[128];

		shell_print(sh, "Still active (cause present): %s",
			    analog_fault_text(left, buf, sizeof(buf)));
	}
	return 0;
}

/* ===============================================================
 * Motor: "motor run|stop|off|status|watch"
 * =============================================================== */
static const char *const ramp_name[] = { "idle", "ramp up", "steady", "ramp down" };

static void print_motor(const struct shell *sh)
{
	struct sixstep_status s;

	sixstep_get_status(&s);
	shell_print(sh, "%s %s | %-9s | duty %4u/1500 (%2u.%u %%) | sector %u | enc %4u | "
		    "%5d rpm | commut %u",
		    s.running ? "RUN" : "off", s.dir == DIR_CW ? "CW " : "CCW",
		    ramp_name[s.phase], s.duty_counts, s.duty_counts / 15U,
		    (s.duty_counts * 10U / 15U) % 10U, s.sector, s.enc_count, s.rpm,
		    s.commutations);
}

/* motor run <cw|ccw> <duty %> [seconds, 0 = until stop] [ramp ms] */
static int cmd_motor_run(const struct shell *sh, size_t argc, char **argv)
{
	int dir;
	uint32_t duty, secs = 5U, ramp = 1000U;

	if (strcmp(argv[1], "cw") == 0) {
		dir = DIR_CW;
	} else if (strcmp(argv[1], "ccw") == 0) {
		dir = DIR_CCW;
	} else {
		shell_error(sh, "Direction must be cw or ccw");
		return -EINVAL;
	}
	if (parse_ms(sh, argv[2], 2, 95, &duty) < 0) {
		return -EINVAL;
	}
	if (argc > 3 && parse_ms(sh, argv[3], 0, 600, &secs) < 0) {
		return -EINVAL;
	}
	if (argc > 4 && parse_ms(sh, argv[4], 20, 30000, &ramp) < 0) {
		return -EINVAL;
	}
	int ret = sixstep_start(dir, duty, ramp, secs * 1000U);

	if (ret == -EIO) {
		char buf[128];

		shell_error(sh, "Fault active: %s -> fix the cause, then 'fault clear'",
			    analog_fault_text(analog_faults(), buf, sizeof(buf)));
		return ret;
	}
	if (ret == -EBUSY) {
		shell_error(sh, "Already running");
		return ret;
	}
	if (secs == 0U) {
		shell_print(sh, "Running %s at %u %% (ramp %u ms) until 'motor stop'. "
			    "Emergency: 'motor off'", argv[1], duty, ramp);
	} else {
		shell_print(sh, "Running %s at %u %% for %u s (ramp %u ms). "
			    "Emergency: 'motor off'", argv[1], duty, secs, ramp);
	}
	return 0;
}

static int cmd_motor_speed(const struct shell *sh, size_t argc, char **argv)
{
	int dir;

	if (strcmp(argv[1], "cw") == 0) {
		dir = DIR_CW;
	} else if (strcmp(argv[1], "ccw") == 0) {
		dir = DIR_CCW;
	} else {
		shell_error(sh, "Direction must be cw or ccw");
		return -EINVAL;
	}
	long rpm = strtol(argv[2], NULL, 10);
	long secs = (argc > 3) ? strtol(argv[3], NULL, 10) : 10;
	long ramp = (argc > 4) ? strtol(argv[4], NULL, 10) : 2000;

	if (rpm < 20 || rpm > SPEED_MAX_RPM || secs < 0 || secs > 3600 || ramp < 20 ||
	    ramp > 20000) {
		shell_error(sh, "Need rpm 20..%d, seconds 0..3600 (0 = until stopped), ramp 20..20000 ms",
			    SPEED_MAX_RPM);
		return -EINVAL;
	}
	int ret = sixstep_start_speed(dir, (uint32_t)rpm, (uint32_t)ramp, (uint32_t)ramp,
				      (uint32_t)secs * 1000U);

	if (ret == -EBUSY) {
		shell_error(sh, "Already running: 'motor stop' or 'motor off' first");
	} else if (ret == -EIO) {
		shell_error(sh, "Fault active: see 'fault', clear with 'fault clear'");
	} else if (ret == 0) {
		shell_print(sh, "Closed loop %s to %ld rpm (ramp %ld ms, hold %ld s). Emergency: 'motor off'",
			    argv[1], rpm, ramp, secs);
	}
	return ret;
}

static int cmd_motor_target(const struct shell *sh, size_t argc, char **argv)
{
	long rpm = strtol(argv[1], NULL, 10);
	long ramp = (argc > 2) ? strtol(argv[2], NULL, 10) : 1000;

	if (rpm < 20 || rpm > SPEED_MAX_RPM || ramp < 20 || ramp > 20000) {
		shell_error(sh, "Need rpm 20..%d, ramp 20..20000 ms", SPEED_MAX_RPM);
		return -EINVAL;
	}
	int ret = sixstep_change_speed((uint32_t)rpm, (uint32_t)ramp, false);

	switch (ret) {
	case 0:
		break;
	case -ENOTCONN:
		shell_error(sh, "Motor is not running: start it with 'motor speed'");
		return ret;
	case -EPERM:
		shell_error(sh, "This is an open-loop run ('motor run'): target needs 'motor speed'");
		return ret;
	case -EAGAIN:
		shell_error(sh, "Still ramping up: try again once it holds speed");
		return ret;
	case -ETIMEDOUT:
		shell_error(sh, "Hold time is over, motor is ramping down. Use seconds 0 to run until 'motor stop'");
		return ret;
	default:
		shell_error(sh, "Not accepted (%d)", ret);
		return ret;
	}
	shell_print(sh, "Target -> %ld rpm over %ld ms", rpm, ramp);
	return 0;
}

static int cmd_motor_pid(const struct shell *sh, size_t argc, char **argv)
{
	struct speed_gains g;

	sixstep_get_gains(&g);
	if (argc == 5) {
		struct speed_gains n = g;

		n.kp = strtof(argv[1], NULL);
		n.ki = strtof(argv[2], NULL);
		n.ff_percent = (uint16_t)strtoul(argv[3], NULL, 10);
		n.start_offset = (uint16_t)strtoul(argv[4], NULL, 10);
		/* rev8 limits */
		if (n.kp < 0.0f || n.kp > 1.0f || n.ki < 0.0f || n.ki > 1.0f ||
		    n.ff_percent > 100U || n.start_offset > 500U) {
			shell_error(sh, "rev8 limits: Kp 0..1, Ki 0..1, FF 0..100 %%, offset 0..500");
			return -EINVAL;
		}
		if (sixstep_running()) {
			shell_error(sh, "Stop the motor first");
			return -EBUSY;
		}
		sixstep_set_gains(&n);
		g = n;
		shell_print(sh, "Gains set (RAM only; rev8's EEPROM values load again at reset)");
	} else if (argc == 2 && strcmp(argv[1], "save") == 0) {
		/* rev8 menu 5: write the gains to the EEPROM (0x02..0x0D) */
		if (sixstep_running()) {
			shell_error(sh, "Stop the motor first");
			return -EBUSY;
		}
		int ret = config_rev8_write_pid(g.kp, g.ki, g.ff_percent, g.start_offset);

		if (ret != 0) {
			shell_error(sh, "EEPROM write failed (%d)", ret);
			return ret;
		}
		shell_print(sh, "Gains saved to the EEPROM and read back OK");
	} else if (argc != 1) {
		shell_error(sh, "Usage: motor pid [<Kp> <Ki> <FF %%> <start offset>] | motor pid save");
		return -EINVAL;
	}
	shell_print(sh, "Kp %d.%04d  Ki %d.%04d  feed-forward %u %%  start offset %u",
		    (int)g.kp, (int)(g.kp * 10000.0f) % 10000, (int)g.ki,
		    (int)(g.ki * 10000.0f) % 10000, g.ff_percent, g.start_offset);
	return 0;
}

static void print_speed_line(const struct shell *sh)
{
	struct sixstep_status st;
	struct speed_status ss;

	sixstep_get_status(&st);
	sixstep_get_speed_status(&ss);
	shell_print(sh, "%s | target %4d rpm | speed %4d rpm | err %+4d | P %+5d I %+5d FF %4u | duty %4d (%2d.%d %%)%s",
		    st.running ? (st.closed ? "LOOP" : "OPEN") : "off ",
		    (int)ss.target_rpm, (int)ss.speed_rpm, (int)ss.err_rpm, (int)ss.kp_term,
		    (int)ss.ki_term, ss.ff_term, (int)st.duty_counts,
		    (int)(st.duty_counts * 100U / 1500U), (int)(st.duty_counts * 1000U / 1500U) % 10,
		    ss.anti_windup ? " windup" : "");
}

static int cmd_motor_loop(const struct shell *sh, size_t argc, char **argv)
{
	long secs = (argc > 1) ? strtol(argv[1], NULL, 10) : 0;

	if (secs <= 0) {
		print_speed_line(sh);
		return 0;
	}
	for (long i = 0; i < secs * 4; i++) {
		print_speed_line(sh);
		k_msleep(250);
	}
	return 0;
}

static int cmd_motor_stop(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	sixstep_stop();
	shell_print(sh, "Ramping down");
	return 0;
}

static int cmd_motor_off(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	sixstep_kill();
	shell_print(sh, "Motor OFF (outputs disabled now)");
	return 0;
}

static int cmd_motor_status(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	print_motor(sh);
	return 0;
}

/* motor watch [s]: status 4x per second (works while turning by hand too) */
static int cmd_motor_watch(const struct shell *sh, size_t argc, char **argv)
{
	uint32_t s = 10U;

	if (argc > 1 && parse_ms(sh, argv[1], 1, 600, &s) < 0) {
		return -EINVAL;
	}
	for (uint32_t i = 0; i < s * 4U; i++) {
		print_motor(sh);
		k_msleep(250);
	}
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_prot,
	SHELL_CMD_ARG(uv, NULL, "<V> under-voltage limit", cmd_prot_uv, 2, 0),
	SHELL_CMD_ARG(ov, NULL, "<V> over-voltage limit", cmd_prot_ov, 2, 0),
	SHELL_CMD_ARG(oc, NULL, "<A> over-current limit", cmd_prot_oc, 2, 0),
	SHELL_CMD_ARG(fet, NULL, "<C> MOSFET over-temperature limit", cmd_prot_fet, 2, 0),
	SHELL_CMD_ARG(mot, NULL, "<C> motor over-temperature limit", cmd_prot_mot, 2, 0),
	SHELL_CMD_ARG(regs, NULL, "ADC register dump", cmd_prot_regs, 1, 0),
	SHELL_CMD_ARG(motntc, NULL, "[on|off]: motor thermistor checks (off = until reset, bench only)",
		      cmd_prot_motntc, 1, 1),
	SHELL_SUBCMD_SET_END);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_fault,
	SHELL_CMD_ARG(clear, NULL, "Clear latched faults (if the cause is gone)",
		      cmd_fault_clear, 1, 0),
	SHELL_SUBCMD_SET_END);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_motor,
	SHELL_CMD_ARG(run, NULL, "<cw|ccw> <duty %> [s, 0=until stop] [ramp ms]",
		      cmd_motor_run, 3, 2),
	SHELL_CMD_ARG(speed, NULL, "<cw|ccw> <rpm> [seconds, 0 = until stopped] [ramp ms]: closed loop",
		      cmd_motor_speed, 3, 2),
	SHELL_CMD_ARG(target, NULL, "<rpm> [ramp ms]: change speed while running", cmd_motor_target, 2, 1),
	SHELL_CMD_ARG(pid, NULL, "[<Kp> <Ki> <FF %> <start offset>] | save: show, set or save gains", cmd_motor_pid, 1, 4),
	SHELL_CMD_ARG(loop, NULL, "[seconds]: speed loop values (every 250 ms)", cmd_motor_loop, 1, 1),
	SHELL_CMD_ARG(stop, NULL, "Ramp down and stop", cmd_motor_stop, 1, 0),
	SHELL_CMD_ARG(off, NULL, "Emergency stop: outputs off now", cmd_motor_off, 1, 0),
	SHELL_CMD_ARG(status, NULL, "State, duty, sector, speed", cmd_motor_status, 1, 0),
	SHELL_CMD_ARG(watch, NULL, "[s] status 4x per second", cmd_motor_watch, 1, 1),
	SHELL_SUBCMD_SET_END);

SHELL_CMD_ARG_REGISTER(prot, &sub_prot, "Protection limits and state", cmd_prot, 1, 0);
SHELL_CMD_ARG_REGISTER(fault, &sub_fault, "Show active faults", cmd_fault, 1, 0);
SHELL_CMD_REGISTER(motor, &sub_motor, "Six-step motor control (rev8 port)", NULL);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_pwm,
	SHELL_CMD_ARG(status, NULL, "State, frequency, duty, pin levels",
		      cmd_pwm_status, 1, 0),
	SHELL_CMD_ARG(regs, NULL, "TIM1 and GPIO register dump", cmd_pwm_regs, 1, 0),
	SHELL_CMD_ARG(on, NULL, "Enable gate outputs (MOE=1)", cmd_pwm_on, 1, 0),
	SHELL_CMD_ARG(off, NULL, "Disable outputs, all phases off", cmd_pwm_off,
		      1, 0),
	SHELL_CMD_ARG(duty, NULL, "Duty 0..95 %", cmd_pwm_duty, 2, 0),
	SHELL_CMD_ARG(phase, NULL, "<a|b|c> <off|low|pwm>", cmd_pwm_phase, 3, 0),
	SHELL_CMD_ARG(freq, NULL, "<20k|1hz>", cmd_pwm_freq, 2, 0),
	SHELL_CMD_ARG(pintest, NULL, "Diagnose the LIN-bar pins (outputs off)",
		      cmd_pwm_pintest, 1, 0),
	SHELL_CMD_ARG(check, NULL, "[ms] Watch pins for shoot-through",
		      cmd_pwm_check, 1, 1),
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(pwm, &sub_pwm, "TIM1 gate-driver PWM (motor disconnected!)",
		   NULL);

/* "status" */
static int cmd_status(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	/* k_uptime_get() = milliseconds since boot (64-bit) */
	int64_t up_ms = k_uptime_get();
	uint32_t stream = monitor_stream_get();

	shell_print(sh, "Board      : gen4_inverter_rev3 (STM32G431CB @ %u MHz)",
		    sys_clock_hw_cycles_per_sec() / 1000000U);
	shell_print(sh, "Uptime     : %u s", (uint32_t)(up_ms / 1000));
	shell_print(sh, "Blink      : %u ms, %u LED toggles", blink_get_ms(),
		    blink_get_toggles());
	if (stream == 0U) {
		shell_print(sh, "Streaming  : off");
	} else {
		shell_print(sh, "Streaming  : every %u ms", stream);
	}
	return 0;
}

/* ---------------------------------------------------------------
 * Command registration.
 *
 * SHELL_STATIC_SUBCMD_SET_CREATE(name, entries..., SHELL_SUBCMD_SET_END)
 *   makes a list of sub-commands (the words after "mon" or "enc").
 * SHELL_CMD_ARG(word, subcmds, help, handler, mandatory, optional)
 *   one entry. mandatory/optional = number of words, INCLUDING the
 *   command word itself. "stream" needs 2: "stream" + the value.
 * SHELL_CMD_ARG_REGISTER(word, subcmds, help, handler, mandatory, optional)
 *   registers a top-level command.
 * --------------------------------------------------------------- */
SHELL_STATIC_SUBCMD_SET_CREATE(sub_mon,
	SHELL_CMD_ARG(stream, NULL,
		      "Print measurements every <ms> (100..60000) or 'off'",
		      cmd_mon_stream, 2, 0),
	SHELL_SUBCMD_SET_END);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_enc,
	SHELL_CMD_ARG(diag, NULL, "Magnet diagnostics (DIAAGC register)",
		      cmd_enc_diag, 1, 0),
	SHELL_CMD_ARG(abi, NULL, "SPI angle vs TIM2 A/B count, once", cmd_enc_abi,
		      1, 0),
	SHELL_CMD_ARG(watch, NULL, "[s] SPI vs TIM2, 4x per second (turn by hand)",
		      cmd_enc_watch, 1, 1),
	SHELL_CMD_ARG(sync, NULL, "Load TIM2 from the averaged SPI angle",
		      cmd_enc_sync, 1, 0),
	SHELL_CMD_ARG(calibrate, NULL,
		      "[save [value]]: find the zero offset (rev8 routine, ~32 s), or save it",
		      cmd_enc_calibrate, 1, 2),
	SHELL_SUBCMD_SET_END);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_cfg,
	SHELL_CMD_ARG(show, NULL, "Current and saved settings", cmd_cfg_show, 1, 0),
	SHELL_CMD_ARG(rev8, NULL, "MotorCode_rev8 settings in the EEPROM",
		      cmd_cfg_rev8, 1, 0),
	SHELL_CMD_ARG(set, NULL, "id <2..9> | offset <0..16383> | dir <0|1>: write rev8 motor settings",
		      cmd_cfg_set, 3, 0),
	SHELL_CMD_ARG(save, NULL, "Save blink and stream settings to EEPROM",
		      cmd_cfg_save, 1, 0),
	SHELL_CMD_ARG(erase, NULL, "Erase saved settings (defaults at next boot)",
		      cmd_cfg_erase, 1, 0),
	SHELL_SUBCMD_SET_END);

/* "cfg" alone has no handler (NULL): the shell then lists its sub-commands */
SHELL_CMD_REGISTER(cfg, &sub_cfg, "Settings stored in the EEPROM", NULL);
SHELL_CMD_REGISTER(reboot, NULL, "Restart the board", cmd_reboot);

SHELL_CMD_ARG_REGISTER(mon, &sub_mon,
		       "Read Vbus, Ibus, temperatures, VDDA once", cmd_mon, 1, 0);
SHELL_CMD_ARG_REGISTER(enc, &sub_enc, "Read the AS5047D angle once", cmd_enc,
		       1, 0);
SHELL_CMD_ARG_REGISTER(blink, NULL, "Show or set LED blink delay: blink [ms]",
		       cmd_blink, 1, 1);
SHELL_CMD_ARG_REGISTER(status, NULL, "Uptime, blink and streaming state",
		       cmd_status, 1, 0);
