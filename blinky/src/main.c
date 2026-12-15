/*
 * Gen4 inverter REV3 bring-up blinky.
 *
 * led0 (heartbeat, PB9) and led1 (D1, PC13) toggle every 5000 ms in
 * anti-phase; a status line is printed on the console (USART3) every 10 s,
 * followed by the AS5047D encoder angle read over SPI1.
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
#include <zephyr/drivers/gpio.h>   /* GPIO API: configure/toggle pins (LEDs)    */
#include <zephyr/drivers/spi.h>    /* SPI API: talk to the AS5047D encoder      */

#include "as5047d.h"               /* our own encoder helper (in this folder)   */

/* ---------------------------------------------------------------
 * 2. #define = give a name to a piece of text (a "macro").
 *    Syntax:  #define NAME replacement
 *    Everywhere NAME appears later, the preprocessor pastes in the
 *    replacement text.
 *
 *    DT_ALIAS(led0)        -> the devicetree node whose alias is "led0"
 *                             (aliases { led0 = &heartbeat_led; } in the .dts)
 *    DT_NODELABEL(encoder) -> the devicetree node labelled "encoder:"
 *                             (encoder: as5047d@0 { ... } in the .dts)
 *    These are resolved at COMPILE time: no searching happens at run time.
 * --------------------------------------------------------------- */
#define LED0_NODE DT_ALIAS(led0)            /* heartbeat LED, PB9 */
#define LED1_NODE DT_ALIAS(led1)            /* LED D1, PC13       */
#define ENCODER_NODE DT_NODELABEL(encoder)  /* AS5047D on SPI1    */

/* ---------------------------------------------------------------
 * 3. Global variables describing the LED pins.
 *    Syntax of a variable declaration:
 *        [qualifiers] type name = initial_value;
 *
 *    static  -> visible only inside this .c file
 *    const   -> read-only: the value can never change after start-up
 *               (so it can live in flash instead of RAM)
 *    struct gpio_dt_spec -> a Zephyr structure (a group of fields):
 *                 .port    = which GPIO port driver (GPIOB / GPIOC)
 *                 .pin     = pin number (9 / 13)
 *                 .dt_flags= GPIO_ACTIVE_HIGH or GPIO_ACTIVE_LOW
 *    GPIO_DT_SPEC_GET(node, gpios) fills these fields from the
 *    "gpios = <&gpiob 9 GPIO_ACTIVE_HIGH>;" property in the .dts.
 * --------------------------------------------------------------- */
static const struct gpio_dt_spec led0 = GPIO_DT_SPEC_GET(LED0_NODE, gpios);
static const struct gpio_dt_spec led1 = GPIO_DT_SPEC_GET(LED1_NODE, gpios);

/* ---------------------------------------------------------------
 * 4. Global variable describing the encoder on the SPI bus.
 *    struct spi_dt_spec holds: which SPI bus (SPI1), the chip-select
 *    pin (PB6), the max clock (10 MHz) and the "operation" flags.
 *
 *    SPI_DT_SPEC_GET(node, flags) reads the node from the devicetree
 *    and combines it with the flags given here.
 *    The | symbol is "bitwise OR": it merges several flag bits into one
 *    number, e.g. 0b0001 | 0b0100 = 0b0101.
 *      SPI_OP_MODE_CONTROLLER -> the STM32 drives the clock (master)
 *      SPI_WORD_SET(16)       -> each transfer word is 16 bits
 *      SPI_TRANSFER_MSB       -> send the most significant bit first
 *    SPI mode 1 (CPHA) is NOT written here: it comes from the
 *    "spi-cpha;" line in the devicetree.
 *    The statement continues over 3 lines; it ends at the ';'.
 * --------------------------------------------------------------- */
static const struct spi_dt_spec encoder =
	SPI_DT_SPEC_GET(ENCODER_NODE, SPI_OP_MODE_CONTROLLER |SPI_WORD_SET(16) |
				      SPI_TRANSFER_MSB);

/* bool = true/false type. A global without "= value" starts as 0 (false).
 * It remembers whether the encoder answered correctly at start-up. */
static bool encoder_ok;

/* ---------------------------------------------------------------
 * 5. A function definition.
 *    Syntax:  return_type name(parameters) { body }
 *      static -> only used inside this file
 *      void   -> returns nothing
 *      (void) -> takes no parameters
 *    Job: check the SPI bus, read the encoder's diagnostic register
 *    once and print the magnet status.
 * --------------------------------------------------------------- */
static void encoder_init(void)
{
	uint16_t diag;   /* local variable: unsigned 16-bit number (0..65535) */
	int ret;         /* local variable: signed integer, holds error codes */

	/* spi_is_ready_dt() returns true if the SPI1 driver started OK.
	 * &encoder = "address of encoder" (a pointer), so the function can
	 * read our struct without copying it.
	 * !  = logical NOT, so "if NOT ready". */
	if (!spi_is_ready_dt(&encoder)) {
		printk("AS5047D: SPI1 not ready\n");   /* \n = new line          */
		return;                                /* leave the function now */
	}

	/* Read register DIAAGC (0x3FFC). The result is written into "diag"
	 * through the pointer &diag. "ret" gets 0 on success, or a negative
	 * error code (Zephyr convention: negative = error). */
	ret = as5047d_read(&encoder, AS5047D_REG_DIAAGC, &diag);
	if (ret < 0) {
		/* printk format codes:
		 *   %d   -> signed decimal number      (ret, e.g. -5)
		 *   %04x -> hex, at least 4 digits, pad with 0 (diag, e.g. 0x01a3) */
		printk("AS5047D: DIAAGC read failed (%d, 0x%04x)\n", ret, diag);
		return;
	}

	/* Print each status bit.
	 *   diag & AS5047D_DIAAGC_LF -> bitwise AND: keeps only that one bit
	 *   !!(x)                    -> turns any non-zero value into 1, zero
	 *                               stays 0, so it prints as 0 or 1
	 *   %u                       -> unsigned decimal number
	 * The arguments after the text fill the % codes in order. */
	printk("AS5047D: DIAAGC 0x%04x LF=%d COF=%d MAGH=%d MAGL=%d AGC=%u\n",
	       diag, !!(diag & AS5047D_DIAAGC_LF), !!(diag & AS5047D_DIAAGC_COF),
	       !!(diag & AS5047D_DIAAGC_MAGH), !!(diag & AS5047D_DIAAGC_MAGL),
	       diag & AS5047D_DIAAGC_AGC);
	encoder_ok = true;   /* remember: the encoder works */
}

/* ---------------------------------------------------------------
 * 6. Read the angle once and print it.
 * --------------------------------------------------------------- */
static void encoder_print(void)
{
	uint16_t raw;   /* raw angle from the sensor: 0..16383 (14 bits) */
	int ret;

	/* If start-up failed, do nothing (avoids printing errors forever). */
	if (!encoder_ok) {
		return;
	}

	/* Read ANGLECOM (0x3FFF) = the compensated angle register. */
	ret = as5047d_read(&encoder, AS5047D_REG_ANGLECOM, &raw);
	if (ret < 0) {
		printk("AS5047D: angle read failed (%d, 0x%04x)\n", ret, raw);
		return;
	}

	/* Convert 0..16383 to hundredths of a degree:
	 *   one full turn = 16384 steps = 360.00 deg = 36000 hundredths
	 *   (uint32_t)raw -> "cast": treat raw as a 32-bit number so that
	 *                    raw * 36000 does not overflow 16 bits
	 *   U suffix      -> the constant is unsigned
	 *   /             -> integer division (the remainder is dropped)
	 * Example: raw 7450 -> 7450*36000/16384 = 16369 -> "163.69 deg".
	 * Integers are used because CONFIG_CBPRINTF_NANO cannot print floats. */
	uint32_t cdeg = ((uint32_t)raw * 36000U) / 16384U;

	/*   %5u   -> unsigned number, padded to 5 characters wide
	 *   %3u   -> whole degrees, 3 characters wide      (cdeg / 100)
	 *   %02u  -> 2 digits with leading zero            (cdeg % 100)
	 *   %     -> in C code (not in the text) means "remainder of division" */
	printk("AS5047D: angle raw %5u = %3u.%02u deg\n", raw, cdeg / 100U,
	       cdeg % 100U);
}

/* ---------------------------------------------------------------
 * 7. main() = where YOUR program starts.
 *    Zephyr runs its start-up first (clocks 170 MHz, GPIO, UART,
 *    SPI drivers) and then calls main() in the "main thread".
 *    It returns int (an integer); here it never returns in practice.
 * --------------------------------------------------------------- */
int main(void)
{
	uint32_t tick = 0;       /* counts printed lines: 1, 2, 3, ...        */
	bool led_state = true;   /* tracks the LED phase, used to print every
				  * second toggle                              */

	/* Check that both GPIO port drivers are ready before using them.
	 *   ||  = logical OR: true if EITHER side is true
	 *   so: "if led0 is NOT ready OR led1 is NOT ready". */
	if (!gpio_is_ready_dt(&led0) || !gpio_is_ready_dt(&led1)) {
		printk("LED GPIO not ready\n");
		return 0;   /* stop: nothing more we can do */
	}

	/* Make both pins outputs and set their starting state.
	 *   GPIO_OUTPUT_ACTIVE   -> output, LED logically ON
	 *   GPIO_OUTPUT_INACTIVE -> output, LED logically OFF
	 * "Logically" means Zephyr applies ACTIVE_HIGH / ACTIVE_LOW from the
	 * devicetree: for D1 (active low) "ON" drives PC13 to 0 V.
	 * One LED starts ON and the other OFF, so they blink in anti-phase.
	 * Each call returns 0 on success or a negative error ( < 0 ). */
	if (gpio_pin_configure_dt(&led0, GPIO_OUTPUT_ACTIVE) < 0 ||
	    gpio_pin_configure_dt(&led1, GPIO_OUTPUT_INACTIVE) < 0) {
		printk("LED GPIO configure failed\n");
		return 0;
	}

	encoder_init();   /* call our function from section 5 (runs once) */

	/* while (1) = loop forever (1 is always "true").
	 * Firmware normally never ends: this loop runs until power-off. */
	while (1) {
		/* Sleep 5000 ms = 5 s. THIS NUMBER IS THE BLINK DELAY.
		 * The CPU is not busy here: Zephyr puts the thread to sleep
		 * and wakes it up when the time is over. */
		k_msleep(5000);

		gpio_pin_toggle_dt(&led0);   /* flip PB9:  on -> off, off -> on */
		gpio_pin_toggle_dt(&led1);   /* flip PC13: on -> off, off -> on */
		led_state = !led_state;      /* flip our variable: true <-> false */

		/* led_state is true on every SECOND toggle, so this prints
		 * once per 2 x 5 s = every 10 s. */
		if (led_state) {
			/* ++tick = add 1 to tick FIRST, then use the new value
			 * (so the first line prints "tick 1"). */
			printk("Gen4 inverter REV3 alive, tick %u\n", ++tick);
			encoder_print();     /* section 6: read and print angle */
		}
	}

	return 0;   /* never reached, but main() must return an int */
}
