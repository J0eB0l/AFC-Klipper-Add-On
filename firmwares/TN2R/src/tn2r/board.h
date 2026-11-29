// TurtleNeck 2 (TN2R) pin map and shared firmware state.
//
// STM32F072, 8 MHz crystal, USB on PA11/PA12, Katapult at 8 KiB.
//
// This file may be distributed under the terms of the GNU GPLv3 license.
#ifndef __TN2R_BOARD_H
#define __TN2R_BOARD_H

#include <stdint.h>

#define TGPIO(PORT, NUM) (((PORT)-'A') * 16 + (NUM))

#define FW_NAME "AFC-TN2R"
#define FW_VERSION "0.1.0"
#define FW_PROTO "tn2r-1"

// Analog inputs: the board's own compensator (PSF) and five extra inputs
// for more compensators (ES1-ES5). Index order is the order in "v".
#define NUM_ADC 6
#define ADC_PINS { TGPIO('A', 0), TGPIO('A', 3), TGPIO('A', 4), \
                   TGPIO('A', 5), TGPIO('A', 6), TGPIO('A', 7) }
#define ADC_NAMES { "psf", "es1", "es2", "es3", "es4", "es5" }

// Switches: trailing and advance, pulled up.
enum { SW_TRL = 0, SW_ADV, SW_COUNT };
#define SW_PINS { TGPIO('A', 1), TGPIO('A', 2) }
#define SW_NAMES_INIT { "trailing", "advance" }

#define PIN_RGB TGPIO('B', 1)
#define PIN_STATUS_LED TGPIO('C', 13)

/****************************************************************
 * Inputs (inputs.c)
 ****************************************************************/

extern const char * const SW_NAMES[SW_COUNT];
extern const char * const ADC_NAME[NUM_ADC];

void inputs_init(void);
// Milliseconds since power up (counted by the input timer).
uint32_t uptime(void);
// Debounced switch state, bit n = switch n triggered.
uint32_t inputs_sw(void);
void inputs_set_invert(int sw, int invert);
void inputs_set_debounce(int ms);
// Averages since the last call, raw 12-bit (0..4095). An input with no new
// sample keeps its last value. Returns the number of samples taken.
int inputs_take_adc(uint16_t out[NUM_ADC]);
// The latest average without clearing it.
void inputs_peek_adc(uint16_t out[NUM_ADC]);

/****************************************************************
 * LED (led.c)
 ****************************************************************/

void led_init(void);
// order "GRB", "GRBW", "RGB" or "RGBW"; count 0..LED_MAX. Returns 0 on
// bad input.
#define LED_MAX 8
int led_config(int count, const char *order);
int led_set(int first, int count, uint8_t r, uint8_t g, uint8_t b,
            uint8_t w);
void led_commit(void);
int led_count(void);

#endif // board.h
