/*
 * can_motor.h - CAN interface, ported from MotorCode_rev8
 * Drivers/FDCAN/FDCAN.c and Drivers/FDCAN/Motor/CAN_Motor.c
 */
#ifndef CAN_MOTOR_H_
#define CAN_MOTOR_H_

#include <stdbool.h>
#include <stdint.h>

/* rev8 FDCAN.h addresses and function IDs */
#define CANM_MOTHERBOARD          0x01
#define CANM_FN_MOTORSTATE        0x01
#define CANM_FN_ERROR             0x02
#define CANM_FN_DATA_RESPONSE     0x05
#define CANM_FN_DATA_REQ          0x06
#define CANM_FN_FULLRUN_SETUP     0x07
#define CANM_FN_ANALYSISDATA      0x08
#define CANM_FN_RUNTIMEDATA       0x09
#define CANM_FN_DIAGNOSTICS       0x0A
#define CANM_FN_CHANGETARGET      0x0D
#define CANM_FN_ACK               0x0F
#define CANM_FN_DIAG_DONE         0x14
#define CANM_FN_CANCHK            0x18
#define CANM_FN_CANCHK_RESPONSE   0x19
#define CANM_FN_PID_UPDATE        0x1A
#define CANM_FN_PID_UPDATE_RESP   0x1B

struct canm_status {
	bool ready;               /* controller started                     */
	uint8_t addr;             /* our address (rev8 motor ID), 0 = none  */
	const char *state;        /* error-active / warning / passive / off */
	uint8_t tx_err, rx_err;   /* error counters                        */
	uint32_t rx_frames, rx_for_us, tx_frames, tx_fail;
	uint32_t last_rx_id;
	bool logging;             /* runtime frames every 60 ms when running */
	bool chk_received;        /* a CANCHK response arrived              */
};

/* Start FDCAN1 with rev8's timing (500 kbit/s, data 1 Mbit/s, CAN FD +
 * bit-rate switch) and listen for frames addressed to the rev8 motor ID */
int can_motor_init(void);

void can_motor_get_status(struct canm_status *s);

/* Change our address (1..255, RAM only) */
int can_motor_set_addr(uint8_t addr);

/* Runtime frames while running even if not started over CAN */
void can_motor_set_logging(bool on);

/* Send rev8's CANCHK frame to the motherboard (does not wait) */
int can_motor_send_check(void);

/* Result of that frame: 1 still pending (nobody acknowledged yet),
 * 0 acknowledged, negative = error */
int can_motor_check_acked(void);

/* Restart the controller: drops frames nobody acknowledged */
int can_motor_restart(void);

/* Internal loopback test: no bus or other node needed. 0 = passed. */
int can_motor_selftest(void);

/* Print the bit timing read back from the FDCAN registers */
struct shell;
void can_motor_print_timing(const struct shell *sh);

/* Print received frames on the console */
void can_motor_set_monitor(bool on);

#endif /* CAN_MOTOR_H_ */
