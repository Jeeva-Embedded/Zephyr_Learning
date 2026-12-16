/*
 * can_motor.c - CAN interface, ported from MotorCode_rev8
 *
 * Bus (rev8 MX_FDCAN1_Init): FDCAN1 on PA11/PA12, kernel clock PCLK1
 * 150 MHz / 10 = 15 MHz; nominal 500 kbit/s (30 time quanta, sample point
 * 80 %), data phase 1 Mbit/s (15 tq, 80 %), CAN FD with bit-rate switch,
 * 29-bit IDs. The clock and bit rates are set in the board devicetree.
 *
 * Identifier (rev8 FDCAN_generateIdentifier):
 *     priority << 24 | function << 16 | destination << 8 | source
 * We accept every frame whose destination is our address (rev8 filter
 * ID = CAN_ID << 8, mask 0xFF00). Our address is rev8's motor ID (EEPROM).
 *
 * Received (rev8 FDCAN_parseForMotor), all answered with an ACK frame
 * (function 0x0F) except CANCHK response, data request and PID update:
 *   0x01 motor state  data[0]: 1 emergency stop, 2 start, 3 ramp-down stop,
 *                     6 resume after pause
 *   0x07 full-run setup  [0] ramp-up s, [1] ramp-down s, [2..3] target rpm;
 *                     closed loop, runs until stopped, default direction
 *   0x0A diagnostics  [0] 1 open / 2 closed loop, [1..2] target (duty counts
 *                     or rpm), [3] up s, [4] down s, [5..6] run s (0xFFFF =
 *                     until stopped), [7] 0 = default direction, else reverse
 *   0x0D change target [0..1] new target, [2..3] transition ms
 *   0x06 data request [0] = 1: reply with Kp, Ki x 1000, FF %, start offset
 *   0x1A PID update   [1..2] Kp x 1000, [3..4] Ki x 1000, [5..6] FF %,
 *                     [7..8] start offset; saved to EEPROM when stopped
 *   0x19 CANCHK response
 * Sent:
 *   0x09 runtime data every 60 ms while a CAN-started run is going: target
 *        rpm, speed rpm, duty, FET C, motor C, Ibus raw, Vbus raw (12 bytes)
 *   0x02 error, once per new fault: rev8 error bits
 *   0x14 diagnosis run done, 0x05 data response, 0x1B PID update result,
 *   0x18 CANCHK
 *
 * Differences from rev8:
 *   - Received frames are handled in a thread, not in the interrupt.
 *   - Sending never waits for the frame to be acknowledged (a send with no
 *     callback would block until it is, i.e. forever with no other node on
 *     the bus). Like rev8, the controller keeps retrying in the background.
 */
#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/drivers/can.h>
#include <soc.h>
#include <zephyr/shell/shell.h>

#include "can_motor.h"
#include "sixstep.h"
#include "analog.h"
#include "app_config.h"

#define PRIO1 0x06   /* rev8 PRIORITY1 (highest) */
#define PRIO2 0x0A
#define PRIO3 0x0E

/* rev8 motor-state commands */
#define CMD_EMERGENCY_STOP  1
#define CMD_START           2
#define CMD_RAMPDOWN_STOP   3
#define CMD_RESUME          6

#define OPEN_LOOP   1
#define CLOSED_LOOP 2
#define RUN_FOREVER 0xFFFFU

/* rev8 ErrorShiftVals.h */
#define ERR_OC_SHIFT  1
#define ERR_OV_SHIFT  2
#define ERR_UV_SHIFT  3
#define ERR_MTF_SHIFT 4
#define ERR_FTF_SHIFT 5
#define ERR_MOT_SHIFT 6
#define ERR_FOT_SHIFT 7
#define ERR_EWE_SHIFT 8
#define ERR_EBV_SHIFT 9
#define ERR_TE_SHIFT  10
#define ERR_MES_SHIFT 11

#define SELFTEST_ID 0x0E19FEFEU

static const struct device *const can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));

CAN_MSGQ_DEFINE(rx_q, 8);

static struct canm_status st;
static int filter_id = -1;
static volatile bool selftest_seen;
static volatile bool monitor;

/* run settings from the last setup frame (rev8 RunMgmtTypeDef) */
static struct {
	bool valid;
	bool diag;              /* diagnosis run: send "done" at the end */
	uint8_t control;        /* OPEN_LOOP / CLOSED_LOOP               */
	uint16_t target;
	uint8_t up_s, down_s;
	uint16_t run_s;         /* RUN_FOREVER = until stopped           */
	bool reverse;
} rm;

static bool can_run;           /* the current run was started over CAN */
static bool emergency;
static uint32_t sent_errors;   /* fault bits already reported          */
static struct {
	bool pending;
	struct speed_gains g;
} pid_update;

/* ---------------------------------------------------------------- */

static uint32_t make_id(uint8_t prio, uint8_t fn, uint8_t dest, uint8_t src)
{
	return ((uint32_t)prio << 24) | ((uint32_t)fn << 16) | ((uint32_t)dest << 8) | src;
}

static volatile int last_tx_result = 1;   /* 1 = pending, 0 = acknowledged */
static volatile uint32_t tx_ok;

/* Interrupt: the controller finished with a frame */
static void tx_cb(const struct device *dev, int error, void *user)
{
	ARG_UNUSED(dev);
	if (user != NULL) {
		*(volatile int *)user = error;
	}
	if (error == 0) {
		tx_ok++;
	} else {
		st.tx_fail++;
	}
}

static int send_ex(uint8_t prio, uint8_t fn, const uint8_t *data, uint8_t len,
		   volatile int *result)
{
	struct can_frame f = {
		.flags = CAN_FRAME_IDE | CAN_FRAME_FDF | CAN_FRAME_BRS,
		.id = make_id(prio, fn, CANM_MOTHERBOARD, st.addr),
		.dlc = can_bytes_to_dlc(len),
	};

	memcpy(f.data, data, len);
	if (result != NULL) {
		*result = 1;
	}
	/* waits at most 20 ms for a free transmit buffer, never for the ACK */
	int ret = can_send(can_dev, &f, K_MSEC(20), tx_cb, (void *)result);

	if (ret == 0) {
		st.tx_frames++;
	} else {
		st.tx_fail++;
	}
	return ret;
}

static int send(uint8_t prio, uint8_t fn, const uint8_t *data, uint8_t len)
{
	return send_ex(prio, fn, data, len, NULL);
}

static void send_ack(void)
{
	uint8_t d = 1;

	(void)send(PRIO1, CANM_FN_ACK, &d, 1);
}

static uint16_t be16(const uint8_t *p)
{
	return ((uint16_t)p[0] << 8) | p[1];
}

static void put16(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v >> 8);
	p[1] = (uint8_t)v;
}

static uint8_t temp_c(uint16_t raw)
{
	int32_t mc = analog_ntc_milli_c(analog_ntc_ohms(raw));

	return (uint8_t)CLAMP(mc / 1000, 0, 255);
}

static uint16_t rev8_errors(uint32_t f)
{
	uint16_t e = 0;

	e |= (f & FAULT_OC) ? BIT(ERR_OC_SHIFT) : 0;
	e |= (f & FAULT_OV) ? BIT(ERR_OV_SHIFT) : 0;
	e |= (f & FAULT_UV) ? BIT(ERR_UV_SHIFT) : 0;
	e |= (f & FAULT_MOT_NTC) ? BIT(ERR_MTF_SHIFT) : 0;
	e |= (f & FAULT_FET_NTC) ? BIT(ERR_FTF_SHIFT) : 0;
	e |= (f & FAULT_MOT_OT) ? BIT(ERR_MOT_SHIFT) : 0;
	e |= (f & FAULT_FET_OT) ? BIT(ERR_FOT_SHIFT) : 0;
	e |= (f & FAULT_TRACK) ? BIT(ERR_TE_SHIFT) : 0;
	e |= (f & FAULT_EE_WRITE) ? BIT(ERR_EWE_SHIFT) : 0;
	e |= (f & FAULT_EE_BAD) ? BIT(ERR_EBV_SHIFT) : 0;
	e |= (f & FAULT_ENC_SETUP) ? BIT(ERR_MES_SHIFT) : 0;
	return e;
}

/* rev8 FDCAN_runtimedataFromMotor() */
static void send_runtime(void)
{
	struct sixstep_status ss;
	struct speed_status sp;
	struct analog_values a;
	uint8_t d[12];

	sixstep_get_status(&ss);
	sixstep_get_speed_status(&sp);
	analog_get(&a);
	put16(&d[0], ss.closed ? (uint32_t)sp.target_rpm : 0U);
	put16(&d[2], (uint32_t)(ss.rpm < 0 ? -ss.rpm : ss.rpm));
	put16(&d[4], ss.duty_counts);
	d[6] = temp_c(a.raw_tfet);
	d[7] = temp_c(a.raw_tmot);
	put16(&d[8], a.raw_ibus);
	put16(&d[10], a.raw_vbus);
	(void)send(PRIO3, CANM_FN_RUNTIMEDATA, d, sizeof(d));
}

static void send_pid_response(void)
{
	struct speed_gains g;
	uint8_t d[12] = { 0 };

	sixstep_get_gains(&g);
	d[0] = 1;   /* PID_SETTINGS_REQUEST */
	put16(&d[1], (uint32_t)(g.kp * 1000.0f));
	put16(&d[3], (uint32_t)(g.ki * 1000.0f));
	put16(&d[5], g.ff_percent);
	put16(&d[7], g.start_offset);
	(void)send(PRIO2, CANM_FN_DATA_RESPONSE, d, sizeof(d));
}

static void start_run(void)
{
	struct rev8_settings r;
	int dir = DIR_CW;
	int ret;

	if (!rm.valid || rm.target == 0U || rm.up_s == 0U || rm.down_s == 0U) {
		return;   /* rev8: start only with a complete setup */
	}
	if (config_rev8_read(&r) == 0 && r.motor_ok && r.direction == 1U) {
		dir = DIR_CCW;   /* rev8 default_direction */
	}
	if (rm.reverse) {
		dir = (dir == DIR_CW) ? DIR_CCW : DIR_CW;
	}
	/* run 0 s means "ramp down straight away" in rev8; 0 means
	 * "until stopped" here, so use 1 ms */
	uint32_t run_ms = (rm.run_s == RUN_FOREVER) ? 0U : MAX((uint32_t)rm.run_s * 1000U, 1U);

	if (rm.control == CLOSED_LOOP) {
		ret = sixstep_start_speed(dir, rm.target, rm.up_s * 1000U, rm.down_s * 1000U, run_ms);
	} else {
		uint32_t pct = MIN(((uint32_t)rm.target * 100U + 750U) / 1500U, 95U);

		ret = sixstep_start(dir, pct, rm.up_s * 1000U, run_ms);
	}
	if (ret == 0) {
		can_run = true;
		emergency = false;
	}
}

static void handle(const struct can_frame *f)
{
	uint8_t fn = (uint8_t)(f->id >> 16);
	const uint8_t *d = f->data;
	uint8_t len = can_dlc_to_bytes(f->dlc);

	st.rx_for_us++;
	switch (fn) {
	case CANM_FN_MOTORSTATE:
		send_ack();
		if (len < 1) {
			break;
		}
		if (d[0] == CMD_START || d[0] == CMD_RESUME) {
			if (!sixstep_running()) {
				start_run();
			}
		} else if (d[0] == CMD_EMERGENCY_STOP) {
			if (sixstep_running()) {
				emergency = true;
				sixstep_kill();
			}
		} else if (d[0] == CMD_RAMPDOWN_STOP) {
			sixstep_stop();
		}
		break;
	case CANM_FN_DIAGNOSTICS:
		send_ack();
		if (len >= 8) {
			rm.control = d[0];
			rm.target = be16(&d[1]);
			rm.up_s = d[3];
			rm.down_s = d[4];
			rm.run_s = be16(&d[5]);
			rm.reverse = d[7] != 0U;
			rm.diag = true;
			rm.valid = (rm.control == OPEN_LOOP || rm.control == CLOSED_LOOP);
		}
		break;
	case CANM_FN_FULLRUN_SETUP:
		send_ack();
		if (len >= 4) {
			rm.up_s = d[0];
			rm.down_s = d[1];
			rm.target = be16(&d[2]);
			rm.control = CLOSED_LOOP;
			rm.run_s = RUN_FOREVER;
			rm.reverse = false;
			rm.diag = false;
			rm.valid = true;
		}
		break;
	case CANM_FN_CHANGETARGET:
		send_ack();
		if (len >= 4 && sixstep_running()) {
			struct sixstep_status ss;

			sixstep_get_status(&ss);
			if (ss.closed) {   /* rev8 CHANGE_RPM: any phase of the run */
				(void)sixstep_change_speed(be16(&d[0]), MAX(be16(&d[2]), 20U), true);
			} else {           /* rev8 ChangeDuty: target in duty counts */
				(void)sixstep_change_duty(be16(&d[0]), MAX(be16(&d[2]), 20U));
			}
		}
		break;
	case CANM_FN_CANCHK_RESPONSE:
		st.chk_received = true;
		break;
	case CANM_FN_DATA_REQ:
		if (len >= 1 && d[0] == 1U) {
			send_pid_response();
		}
		break;
	case CANM_FN_PID_UPDATE:
		if (len >= 9) {
			struct speed_gains g = {
				.kp = be16(&d[1]) / 1000.0f,
				.ki = be16(&d[3]) / 1000.0f,
				.ff_percent = be16(&d[5]),
				.start_offset = be16(&d[7]),
			};
			/* rev8 checkEEPROM_PIDSettings() */
			bool ok = g.kp <= 5.0f && g.ki <= 5.0f && g.start_offset <= 200U &&
				  g.ff_percent <= 80U;

			if (ok) {
				pid_update.g = g;
				pid_update.pending = true;   /* applied when stopped */
			} else {
				uint8_t r = 0;

				(void)send(PRIO3, CANM_FN_PID_UPDATE_RESP, &r, 1);
			}
		}
		break;
	default:
		break;
	}
}

/* Runs in the CAN interrupt: just queue the frame */
static void rx_cb(const struct device *dev, struct can_frame *f, void *user)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user);
	if (f->id == SELFTEST_ID) {
		selftest_seen = true;
		return;
	}
	st.rx_frames++;
	st.last_rx_id = f->id;
	(void)k_msgq_put(&rx_q, f, K_NO_WAIT);
}

static void can_thread(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);
	struct can_frame f;
	bool was_running = false;
	int64_t next_log = 0;
	int64_t next_err = 0;

	while (1) {
		if (k_msgq_get(&rx_q, &f, K_MSEC(20)) == 0) {
			if (monitor) {
				printk("CAN rx id 0x%08x len %u:", f.id, can_dlc_to_bytes(f.dlc));
				for (int i = 0; i < can_dlc_to_bytes(f.dlc); i++) {
					printk(" %02x", f.data[i]);
				}
				printk("\n");
			}
			if (st.ready && st.addr != 0U) {
				handle(&f);
			}
			continue;
		}
		if (!st.ready || st.addr == 0U) {
			continue;
		}

		bool running = sixstep_running();
		uint32_t faults = analog_faults();

		/* runtime data every 60 ms (rev8: every third 20 ms tick) */
		if (running && (can_run || st.logging) && k_uptime_get() >= next_log) {
			next_log = k_uptime_get() + 60;
			send_runtime();
		}

		/* end of a run */
		if (was_running && !running) {
			if (can_run && rm.diag && !emergency && faults == 0U) {
				uint8_t d = 1;

				(void)send(PRIO2, CANM_FN_DIAG_DONE, &d, 1);   /* rev8 sendDiagDoneFrame */
			}
			can_run = false;
		}
		was_running = running;

		/* rev8 FDCAN_errorFromMotor(): at once for a new fault, then
		 * again every second while in the error state */
		if (faults != 0U &&
		    ((faults & ~sent_errors) != 0U || k_uptime_get() >= next_err)) {
			uint8_t d[2];

			put16(d, rev8_errors(faults));
			(void)send(PRIO1, CANM_FN_ERROR, d, 2);
			next_err = k_uptime_get() + 1000;
		}
		sent_errors = faults;

		/* PID update from CAN: write when stopped (rev8 updatePIDinEeprom) */
		if (pid_update.pending && !running) {
			uint8_t r = config_rev8_write_pid(pid_update.g.kp, pid_update.g.ki,
							  pid_update.g.ff_percent,
							  pid_update.g.start_offset) == 0;

			if (r) {
				sixstep_set_gains(&pid_update.g);   /* rev8 resets the MCU instead */
			} else {
				analog_raise_fault(FAULT_EE_WRITE);  /* rev8 ERR_EWE */
			}
			pid_update.pending = false;
			(void)send(PRIO3, CANM_FN_PID_UPDATE_RESP, &r, 1);
		}
	}
}

K_THREAD_DEFINE(can_motor_tid, 1536, can_thread, NULL, NULL, NULL, 5, K_FP_REGS, 0);

/* ---------------------------------------------------------------- */

static int add_filter(void)
{
	struct can_filter flt = {
		.id = (uint32_t)st.addr << 8,
		.mask = 0x0000FF00U,
		.flags = CAN_FILTER_IDE,
	};

	if (filter_id >= 0) {
		can_remove_rx_filter(can_dev, filter_id);
		filter_id = -1;
	}
	if (st.addr == 0U) {
		return 0;
	}
	filter_id = can_add_rx_filter(can_dev, rx_cb, NULL, &flt);
	return filter_id < 0 ? filter_id : 0;
}

/* rev8 used SJW = 6 (nominal) and 3 (data): the full phase segment 2 */
static void widen_sjw(void)
{
	struct can_timing t;

	if (can_calc_timing(can_dev, &t, DT_PROP(DT_CHOSEN(zephyr_canbus), bitrate), 800) >= 0) {
		t.sjw = t.phase_seg2;
		(void)can_set_timing(can_dev, &t);
	}
	if (can_calc_timing_data(can_dev, &t, DT_PROP(DT_CHOSEN(zephyr_canbus), bitrate_data),
				 800) >= 0) {
		t.sjw = t.phase_seg2;
		(void)can_set_timing_data(can_dev, &t);
	}
}

static int start(can_mode_t mode)
{
	int ret;

	(void)can_stop(can_dev);
	ret = can_set_mode(can_dev, mode);
	if (ret == 0) {
		widen_sjw();
		ret = can_start(can_dev);
	}
	st.ready = (ret == 0);
	return ret;
}

int can_motor_init(void)
{
	struct rev8_settings r;
	struct can_filter self = {
		.id = SELFTEST_ID, .mask = CAN_EXT_ID_MASK, .flags = CAN_FILTER_IDE,
	};

	if (!device_is_ready(can_dev)) {
		printk("CAN: FDCAN1 not ready\n");
		return -ENODEV;
	}
	if (config_rev8_read(&r) == 0 && r.motor_ok && r.motor_id != 0U) {
		st.addr = (uint8_t)r.motor_id;   /* rev8: S.CAN_ID = sV.MOTID */
	}
	(void)can_add_rx_filter(can_dev, rx_cb, NULL, &self);
	int ret = start(CAN_MODE_FD);

	if (ret == 0) {
		ret = add_filter();
	}
	if (ret != 0) {
		printk("CAN: start failed (%d)\n", ret);
	} else if (st.addr == 0U) {
		printk("CAN: started, but no valid rev8 motor ID: set one with 'can id <n>'\n");
	} else {
		printk("CAN: 500 kbit/s, data 1 Mbit/s (CAN FD), address %u\n", st.addr);
	}
	return ret;
}

void can_motor_get_status(struct canm_status *s)
{
	enum can_state cs;
	struct can_bus_err_cnt ec = { 0 };

	*s = st;
	s->state = "unknown";
	if (can_get_state(can_dev, &cs, &ec) == 0) {
		s->state = cs == CAN_STATE_ERROR_ACTIVE ? "error-active (normal)" :
			   cs == CAN_STATE_ERROR_WARNING ? "error-warning" :
			   cs == CAN_STATE_ERROR_PASSIVE ? "error-passive" :
			   cs == CAN_STATE_BUS_OFF ? "bus-off" : "stopped";
		s->tx_err = ec.tx_err_cnt;
		s->rx_err = ec.rx_err_cnt;
	}
}

int can_motor_set_addr(uint8_t addr)
{
	if (addr == 0U) {
		return -EINVAL;
	}
	st.addr = addr;
	return add_filter();
}

void can_motor_set_logging(bool on)
{
	st.logging = on;
}

void can_motor_set_monitor(bool on)
{
	monitor = on;
}

int can_motor_send_check(void)
{
	uint8_t d = 1;

	if (!st.ready || st.addr == 0U) {
		return -ENODEV;
	}
	st.chk_received = false;
	/* rev8 FDCAN_send_CANchk_Frame */
	return send_ex(PRIO3, CANM_FN_CANCHK, &d, 1, &last_tx_result);
}

int can_motor_check_acked(void)
{
	return last_tx_result;
}

int can_motor_restart(void)
{
	return start(CAN_MODE_FD);   /* drops frames nobody acknowledged */
}

int can_motor_selftest(void)
{
	struct can_frame f = {
		.flags = CAN_FRAME_IDE | CAN_FRAME_FDF | CAN_FRAME_BRS,
		.id = SELFTEST_ID,
		.dlc = can_bytes_to_dlc(12),
		.data = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12 },
	};
	int ret;

	if (sixstep_running()) {
		return -EBUSY;
	}
	ret = start(CAN_MODE_FD | CAN_MODE_LOOPBACK);
	if (ret == 0) {
		selftest_seen = false;
		ret = can_send(can_dev, &f, K_MSEC(100), tx_cb, NULL);
		for (int i = 0; ret == 0 && i < 20 && !selftest_seen; i++) {
			k_msleep(5);
		}
		if (ret == 0 && !selftest_seen) {
			ret = -ETIMEDOUT;
		}
	}
	int ret2 = start(CAN_MODE_FD);

	return ret != 0 ? ret : ret2;
}

/* Bit timing as the hardware has it (RM0440 FDCAN NBTP / DBTP / CKDIV,
 * RCC CCIPR FDCANSEL), to check against rev8 */
void can_motor_print_timing(const struct shell *sh)
{
	uint32_t sel = (RCC->CCIPR & RCC_CCIPR_FDCANSEL) >> RCC_CCIPR_FDCANSEL_Pos;
	uint32_t ckdiv = FDCAN_CONFIG->CKDIV & 0xFU;
	uint32_t div = ckdiv ? ckdiv * 2U : 1U;
	uint32_t src = (sel == 2U) ? SystemCoreClock : 0U;   /* PCLK1 = HCLK here (APB1 /1) */
	uint32_t clk = src / div;
	uint32_t n = FDCAN1->NBTP, d = FDCAN1->DBTP;
	uint32_t nbrp = ((n >> 16) & 0x1FFU) + 1U, nseg1 = ((n >> 8) & 0xFFU) + 1U;
	uint32_t nseg2 = (n & 0x7FU) + 1U, nsjw = (n >> 25) + 1U;
	uint32_t dbrp = ((d >> 16) & 0x1FU) + 1U, dseg1 = ((d >> 8) & 0x1FU) + 1U;
	uint32_t dseg2 = ((d >> 4) & 0xFU) + 1U, dsjw = (d & 0xFU) + 1U;
	uint32_t ntq = 1U + nseg1 + nseg2, dtq = 1U + dseg1 + dseg2;

	shell_print(sh, "Clock    : FDCANSEL %u (%s), /%u -> %u Hz", sel,
	       sel == 0U ? "HSE" : sel == 1U ? "PLL Q" : "PCLK1", div, clk);
	shell_print(sh, "Nominal  : prescaler %u, %u tq (seg1 %u, seg2 %u, SJW %u) -> %u bit/s, sample %u.%u %%",
	       nbrp, ntq, nseg1, nseg2, nsjw, clk ? clk / (nbrp * ntq) : 0U,
	       (1U + nseg1) * 100U / ntq, (1U + nseg1) * 1000U / ntq % 10U);
	shell_print(sh, "Data     : prescaler %u, %u tq (seg1 %u, seg2 %u, SJW %u) -> %u bit/s, sample %u.%u %%",
	       dbrp, dtq, dseg1, dseg2, dsjw, clk ? clk / (dbrp * dtq) : 0U,
	       (1U + dseg1) * 100U / dtq, (1U + dseg1) * 1000U / dtq % 10U);
	shell_print(sh, "rev8     : 15 MHz; nominal 1 x 30 tq (23, 6, SJW 6) 500 kbit/s; data 1 x 15 tq (11, 3, SJW 3) 1 Mbit/s");
}
