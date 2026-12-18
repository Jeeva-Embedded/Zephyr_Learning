/*
 * Analog inputs and protection (ADC1 + ADC2 with STM32 LL).
 *
 * Ported from MotorCode_rev8: the analog watchdogs switch the gate drivers
 * off on over-voltage, under-voltage and over-current; the thermistor
 * checks stop the motor on over-temperature or a broken sensor.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ANALOG_H_
#define ANALOG_H_

#include <stdbool.h>
#include <stdint.h>

/* Fault bits (rev8 names in brackets) */
#define FAULT_OV       BIT(0)   /* bus over-voltage        (overvoltage)        */
#define FAULT_UV       BIT(1)   /* bus under-voltage       (undervoltage)       */
#define FAULT_OC       BIT(2)   /* bus over-current        (overcurrent)        */
#define FAULT_FET_OT   BIT(3)   /* MOSFET over-temperature (fetOvertemperature) */
#define FAULT_MOT_OT   BIT(4)   /* motor over-temperature  (motorOvertemperature) */
#define FAULT_FET_NTC  BIT(5)   /* MOSFET thermistor open/short (fetThermistorFault) */
#define FAULT_MOT_NTC  BIT(6)   /* motor thermistor open/short  (motorThermistorFault) */
#define FAULT_TRACK    BIT(7)   /* speed error > 100 rpm in closed loop (trackingError) */
#define FAULT_EE_BAD   BIT(8)   /* rev8 EEPROM settings invalid at boot (eepromBadValueError) */
#define FAULT_EE_WRITE BIT(9)   /* rev8 EEPROM write failed (eepromWriteError) */
#define FAULT_ENC_SETUP BIT(10) /* AS5047D setup failed at boot (motorEncoderSetupError) */

/* One snapshot of every analog value */
struct analog_values {
	uint32_t vdda_mv;     /* real analog supply, from VREFINT         */
	int32_t vbus_mv;      /* DC bus voltage                            */
	int32_t ibus_ma;      /* DC bus current                            */
	uint16_t raw_vbus, raw_ibus, raw_tfet, raw_tmot;   /* 0..4095       */
	int32_t mcu_mc;       /* MCU die temperature, milli-degrees C      */
};

/* Protection limits (RAM only; defaults = rev8 Constants.h) */
struct prot_limits {
	uint32_t uv_mv;       /* under-voltage below this    (rev8: 40 V) */
	uint32_t ov_mv;       /* over-voltage above this     (rev8: 50 V) */
	uint32_t oc_ma;       /* over-current above this     (rev8: 12 A) */
	int32_t fet_ot_c;     /* MOSFET over-temperature     (rev8: 110 C) */
	int32_t mot_ot_c;     /* motor over-temperature      (rev8: 125 C) */
};

/* Start both ADCs, arm the watchdogs and the temperature checks */
int analog_init(void);

/* Latest values (never blocks: the ADCs convert continuously) */
void analog_get(struct analog_values *v);

/* Thermistor: resistance in ohm (0 = short, UINT32_MAX = open) */
uint32_t analog_ntc_ohms(uint16_t raw);

/* NTC resistance -> milli-degrees C (Murata NCP18XH103, beta 3434 K) */
int32_t analog_ntc_milli_c(uint32_t ohms);

/* Active faults (FAULT_* bits); latched until analog_fault_clear() */
uint32_t analog_faults(void);

/* Clear latched faults and re-arm. A fault whose cause is still present
 * comes back immediately. Returns the faults still active afterwards. */
uint32_t analog_fault_clear(void);

/* Raise a fault from elsewhere (e.g. the speed loop): outputs off, latched */
void analog_raise_fault(uint32_t bits);

/* Bench option: false = ignore the motor thermistor (open/short and
 * over-temperature) until the next reset. Default true. */
void analog_set_motor_temp_check(bool on);
bool analog_motor_temp_check(void);

/* Number of watchdog trips since boot (for diagnostics) */
uint32_t analog_trip_count(void);

void analog_get_limits(struct prot_limits *l);

/* Change one limit; returns 0 or -EINVAL. Watchdog thresholds are
 * reprogrammed immediately. */
int analog_set_limits(const struct prot_limits *l);

/* Print all fault names in "bits" */
void analog_print_faults(uint32_t bits);

#include <stddef.h>
/* Fault names as text ("none" if bits == 0); buf >= 128 bytes */
const char *analog_fault_text(uint32_t bits, char *buf, size_t len);

/* Register dump for diagnosis */
void analog_print_regs(void);

#endif /* ANALOG_H_ */
