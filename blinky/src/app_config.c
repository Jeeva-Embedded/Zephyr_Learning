/*
 * Saved settings in the M24C02 EEPROM (256 bytes, I2C1 address 0x50).
 *
 * MotorCode_rev8 keeps its motor settings at 0x02..0x15 of the same
 * EEPROM (Kp, Ki, start offset, feed-forward, motor ID, encoder zero
 * offset, direction). This block is therefore at 0x80, well clear of it.
 * (Versions before this used offset 0 and overwrote rev8's settings.)
 *
 * Layout at EEPROM offset 0x80 (20 bytes):
 *   magic    4 bytes  'G4CF' = "this block is ours"
 *   version  2 bytes  layout version; bump it when fields change
 *   length   2 bytes  size of the block, as a second sanity check
 *   blink_ms 4 bytes  LED blink delay
 *   stream_ms 4 bytes monitor stream period (0 = off)
 *   crc      4 bytes  CRC-32 of all bytes above: detects damaged data
 *
 * A fresh EEPROM reads 0xFF everywhere, so the magic and CRC checks
 * fail and the firmware simply keeps its defaults.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stddef.h>                  /* offsetof()                     */
#include <errno.h>
#include <string.h>                  /* memset()                       */
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/crc.h>          /* crc32_ieee()                   */
#include <zephyr/drivers/eeprom.h>   /* eeprom_read() / eeprom_write() */

#include "app.h"
#include "app_config.h"
#include "monitor.h"

#define CFG_OFFSET   0x80U         /* where the block starts in the EEPROM */
#define CFG_MAGIC    0x46433447U   /* the bytes 'G','4','C','F' in memory  */
#define CFG_VERSION  1U

/* The block exactly as it is stored. Every field is 4-byte aligned
 * or packed in pairs, so the compiler adds no hidden padding. */
struct cfg_block {
	uint32_t magic;
	uint16_t version;
	uint16_t length;
	uint32_t blink_ms;
	uint32_t stream_ms;
	uint32_t crc;
};

/* Compile-time check: stop the build if the size is not 20 bytes */
BUILD_ASSERT(sizeof(struct cfg_block) == 20, "cfg_block size changed");

/* The EEPROM device, from the "eeprom-0" alias in the devicetree */
static const struct device *const eeprom = DEVICE_DT_GET(DT_ALIAS(eeprom_0));

/* CRC over everything except the crc field itself (the last 4 bytes) */
static uint32_t block_crc(const struct cfg_block *b)
{
	return crc32_ieee((const uint8_t *)b, offsetof(struct cfg_block, crc));
}

/* Read the block and check it. Returns 0 if valid, or a reason (< 0). */
static int read_block(struct cfg_block *b)
{
	if (!device_is_ready(eeprom)) {
		return -ENODEV;
	}

	int ret = eeprom_read(eeprom, CFG_OFFSET, b, sizeof(*b));

	if (ret < 0) {
		return ret;                       /* I2C error */
	}
	if (b->magic != CFG_MAGIC || b->version != CFG_VERSION ||
	    b->length != sizeof(*b)) {
		return -ENOENT;                   /* nothing (valid) stored */
	}
	if (b->crc != block_crc(b)) {
		return -EBADMSG;                  /* stored but damaged */
	}
	return 0;
}

/* Text for the reasons above, for printing */
static const char *reason(int err)
{
	switch (err) {
	case 0:        return "valid";
	case -ENODEV:  return "EEPROM not ready";
	case -ENOENT:  return "empty (nothing saved yet)";
	case -EBADMSG: return "damaged (CRC mismatch)";
	default:       return "I2C error";
	}
}

void config_load(void)
{
	struct cfg_block b;
	int ret = read_block(&b);

	if (ret < 0) {
		printk("CFG: %s, using defaults\n", reason(ret));
		return;
	}

	/* Use stored values only if they are inside the allowed ranges */
	if (b.blink_ms >= BLINK_MS_MIN && b.blink_ms <= BLINK_MS_MAX) {
		blink_set_ms(b.blink_ms);
	}
	if (b.stream_ms == 0U ||
	    (b.stream_ms >= MONITOR_STREAM_MS_MIN &&
	     b.stream_ms <= MONITOR_STREAM_MS_MAX)) {
		monitor_stream_set(b.stream_ms);
	}

	printk("CFG: loaded from EEPROM (blink %u ms, stream %u ms)\n",
	       b.blink_ms, b.stream_ms);
}

int config_save(void)
{
	struct cfg_block b = {
		.magic = CFG_MAGIC,
		.version = CFG_VERSION,
		.length = sizeof(struct cfg_block),
		.blink_ms = blink_get_ms(),
		.stream_ms = monitor_stream_get(),
	};
	struct cfg_block check;
	int ret;

	if (!device_is_ready(eeprom)) {
		return -ENODEV;
	}

	b.crc = block_crc(&b);

	ret = eeprom_write(eeprom, CFG_OFFSET, &b, sizeof(b));
	if (ret < 0) {
		return ret;
	}

	/* Read it back: proves the bytes really landed in the chip
	 * (for example, writes are ignored if the WC pin is high). */
	ret = read_block(&check);
	if (ret < 0) {
		return ret;
	}
	if (check.blink_ms != b.blink_ms || check.stream_ms != b.stream_ms) {
		return -EIO;
	}
	return 0;
}

int config_erase(void)
{
	/* Fill the block with 0xFF, the same as a brand-new EEPROM */
	uint8_t blank[sizeof(struct cfg_block)];

	if (!device_is_ready(eeprom)) {
		return -ENODEV;
	}

	memset(blank, 0xFF, sizeof(blank));
	return eeprom_write(eeprom, CFG_OFFSET, blank, sizeof(blank));
}

void config_show(void)
{
	struct cfg_block b;
	int ret = read_block(&b);

	printk("Current : blink %u ms, stream %u ms\n", blink_get_ms(),
	       monitor_stream_get());

	if (ret < 0) {
		printk("EEPROM  : %s\n", reason(ret));
	} else {
		printk("EEPROM  : blink %u ms, stream %u ms (CRC ok)\n",
		       b.blink_ms, b.stream_ms);
	}
}

/* ===============================================================
 * MotorCode_rev8 settings (read only).
 * rev8 EepromSettings.h addresses; integers are stored high byte
 * first (EE_WriteInteger), floats in the MCU's own byte order.
 * =============================================================== */
#define REV8_BASE        0x02U   /* Kp_ADDRESS: first rev8 byte       */
#define REV8_LEN         20U     /* 0x02 .. 0x15                       */

static uint16_t be16(const uint8_t *p)
{
	return ((uint16_t)p[0] << 8) | p[1];
}

static float le_float(const uint8_t *p)
{
	float f;

	memcpy(&f, p, sizeof(f));   /* same as rev8 bytes2Float() */
	return f;
}

int config_rev8_read(struct rev8_settings *r)
{
	uint8_t b[REV8_LEN];

	if (!device_is_ready(eeprom)) {
		return -ENODEV;
	}
	int ret = eeprom_read(eeprom, REV8_BASE, b, sizeof(b));

	if (ret < 0) {
		return ret;
	}
	/* offsets inside b[] = address - 0x02 */
	r->kp = le_float(&b[0x02 - REV8_BASE]);
	r->ki = le_float(&b[0x06 - REV8_BASE]);
	r->start_offset = be16(&b[0x0A - REV8_BASE]);
	r->ff_percent = be16(&b[0x0C - REV8_BASE]);
	r->motor_id = be16(&b[0x10 - REV8_BASE]);
	r->zero_offset = be16(&b[0x12 - REV8_BASE]);
	r->direction = be16(&b[0x14 - REV8_BASE]);

	/* Same limits as rev8 checkEEPROM_MotorSettings / _PIDSettings */
	r->motor_ok = r->motor_id <= 10U && r->zero_offset <= 16384U &&
		      r->direction <= 2U;
	r->pid_ok = r->kp >= 0.0f && r->kp <= 5.0f && r->ki >= 0.0f &&
		    r->ki <= 5.0f && r->start_offset <= 200U && r->ff_percent <= 80U;
	return 0;
}

/* Print a float with 4 decimals using integers (printk has no %f here) */
static void print_f4(const char *name, float v)
{
	int32_t x = (int32_t)(v * 10000.0f + (v < 0 ? -0.5f : 0.5f));
	uint32_t a = (uint32_t)(x < 0 ? -x : x);

	printk("  %-14s %s%u.%04u\n", name, x < 0 ? "-" : "", a / 10000U, a % 10000U);
}

void config_rev8_show(void)
{
	struct rev8_settings r;
	int ret = config_rev8_read(&r);

	if (ret < 0) {
		printk("rev8 settings: EEPROM read failed (%d)\n", ret);
		return;
	}
	printk("MotorCode_rev8 settings (EEPROM 0x02..0x15, read only):\n");
	print_f4("Kp", r.kp);
	print_f4("Ki", r.ki);
	printk("  %-14s %u\n", "start offset", r.start_offset);
	printk("  %-14s %u %%\n", "feed-forward", r.ff_percent);
	printk("  %-14s %u\n", "motor ID", r.motor_id);
	printk("  %-14s %u\n", "zero offset", r.zero_offset);
	printk("  %-14s %u (%s)\n", "direction", r.direction,
	       r.direction == 0U ? "CW" : r.direction == 1U ? "CCW" : "?");
	printk("  Motor values %s, PID values %s (rev8 limits)\n",
	       r.motor_ok ? "valid" : "INVALID", r.pid_ok ? "valid" : "INVALID");
}

/* rev8 writePIDSettingsToEEPROM_Manual(): Kp, Ki as floats (MCU byte
 * order) at 0x02 / 0x06, start offset and feed-forward high byte first at
 * 0x0A / 0x0C. Read back to check. */
int config_rev8_write_pid(float kp, float ki, uint16_t ff_percent, uint16_t start_offset)
{
	uint8_t b[12];
	uint8_t back[12];

	memcpy(&b[0], &kp, 4);
	memcpy(&b[4], &ki, 4);
	b[8] = (uint8_t)(start_offset >> 8);
	b[9] = (uint8_t)start_offset;
	b[10] = (uint8_t)(ff_percent >> 8);
	b[11] = (uint8_t)ff_percent;

	int ret = eeprom_write(eeprom, REV8_BASE, b, sizeof(b));

	if (ret == 0) {
		ret = eeprom_read(eeprom, REV8_BASE, back, sizeof(back));
	}
	if (ret == 0 && memcmp(b, back, sizeof(b)) != 0) {
		ret = -EIO;
	}
	return ret;
}

/* rev8 writeMotorSettingsToEEPROM_Manual(): motor ID (0x10), encoder
 * offset (0x12), default direction (0x14), high byte first. A negative
 * value leaves that field alone. */
int config_rev8_write_motor(int32_t motor_id, int32_t offset, int32_t direction)
{
	const int32_t v[3] = { motor_id, offset, direction };
	const uint8_t addr[3] = { 0x10, 0x12, 0x14 };

	for (int i = 0; i < 3; i++) {
		if (v[i] < 0) {
			continue;
		}
		uint8_t b[2] = { (uint8_t)(v[i] >> 8), (uint8_t)v[i] };
		uint8_t back[2];
		int ret = eeprom_write(eeprom, addr[i], b, 2);

		if (ret == 0) {
			ret = eeprom_read(eeprom, addr[i], back, 2);
		}
		if (ret == 0 && memcmp(b, back, 2) != 0) {
			ret = -EIO;
		}
		if (ret != 0) {
			return ret;
		}
	}
	return 0;
}
