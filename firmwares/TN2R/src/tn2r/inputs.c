// Analog and switch sampling for the TN2R firmware.
//
// A 1 ms timer reads the last ADC conversion, starts the next input's,
// and debounces the switches. Each input is sampled about every 6 ms;
// the stream task takes the averages.
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "board/gpio.h" // gpio_adc_setup
#include "board/irq.h" // irq_disable
#include "board/misc.h" // timer_read_time
#include "sched.h" // DECL_TASK
#include "board.h"

const char * const SW_NAMES[SW_COUNT] = SW_NAMES_INIT;
const char * const ADC_NAME[NUM_ADC] = ADC_NAMES;

static struct gpio_adc adc_gpio[NUM_ADC];
static struct gpio_in sw_gpio[SW_COUNT];
static volatile uint32_t adc_sum[NUM_ADC];
static volatile uint16_t adc_n[NUM_ADC], adc_last[NUM_ADC];
static uint8_t adc_ch, adc_started;
static volatile uint32_t sw_state, uptime_ms, sample_total;
static uint32_t sw_invert;
static uint8_t sw_count[SW_COUNT], debounce_ms = 3;
static struct timer input_timer;

static void
adc_step(void)
{
    struct gpio_adc g = adc_gpio[adc_ch];
    if (adc_started) {
        if (gpio_adc_sample(g))
            return; // still converting; try again next tick
        uint16_t v = gpio_adc_read(g);
        adc_sum[adc_ch] += v;
        adc_n[adc_ch]++;
        sample_total++;
        adc_ch = (adc_ch + 1) % NUM_ADC;
        g = adc_gpio[adc_ch];
    }
    // Starts the conversion (returns nonzero while it runs).
    gpio_adc_sample(g);
    adc_started = 1;
}

static void
sw_step(void)
{
    uint32_t state = sw_state;
    int i;
    for (i = 0; i < SW_COUNT; i++) {
        int raw = !!gpio_in_read(sw_gpio[i]);
        int trig = raw ^ ((sw_invert >> i) & 1);
        if (trig == (int)((state >> i) & 1)) {
            sw_count[i] = 0;
            continue;
        }
        if (++sw_count[i] >= debounce_ms) {
            sw_count[i] = 0;
            state ^= 1 << i;
        }
    }
    sw_state = state;
}

static uint_fast8_t
input_event(struct timer *t)
{
    uptime_ms++;
    adc_step();
    sw_step();
    t->waketime += timer_from_us(1000);
    return SF_RESCHEDULE;
}

void
inputs_init(void)
{
    static const uint8_t apins[NUM_ADC] = ADC_PINS;
    static const uint8_t spins[SW_COUNT] = SW_PINS;
    int i;
    for (i = 0; i < NUM_ADC; i++)
        adc_gpio[i] = gpio_adc_setup(apins[i]);
    for (i = 0; i < SW_COUNT; i++)
        sw_gpio[i] = gpio_in_setup(spins[i], 1);
    // Let the pull-ups settle before the first reading.
    uint32_t start = timer_read_time();
    while (timer_read_time() - start < timer_from_us(200))
        ;
    uint32_t state = 0;
    for (i = 0; i < SW_COUNT; i++)
        if (gpio_in_read(sw_gpio[i]))
            state |= 1 << i;
    sw_state = state;
    input_timer.func = input_event;
    input_timer.waketime = timer_read_time() + timer_from_us(1000);
    irq_disable();
    sched_add_timer(&input_timer);
    irq_enable();
}

uint32_t
uptime(void)
{
    return uptime_ms;
}

uint32_t
inputs_sw(void)
{
    return sw_state;
}

void
inputs_set_invert(int sw, int invert)
{
    if (sw < 0 || sw >= SW_COUNT)
        return;
    irq_disable();
    uint32_t bit = 1 << sw;
    if (!!(sw_invert & bit) != !!invert) {
        sw_invert ^= bit;
        sw_state ^= bit; // the pin did not change, so the state flips now
    }
    irq_enable();
}

void
inputs_set_debounce(int ms)
{
    if (ms < 1)
        ms = 1;
    if (ms > 50)
        ms = 50;
    debounce_ms = ms;
}

int
inputs_take_adc(uint16_t out[NUM_ADC])
{
    int i, total = 0;
    for (i = 0; i < NUM_ADC; i++) {
        irq_disable();
        uint32_t sum = adc_sum[i], n = adc_n[i];
        adc_sum[i] = 0;
        adc_n[i] = 0;
        irq_enable();
        if (n)
            adc_last[i] = (sum + n / 2) / n;
        out[i] = adc_last[i];
        total += n;
    }
    return total;
}

void
inputs_peek_adc(uint16_t out[NUM_ADC])
{
    int i;
    for (i = 0; i < NUM_ADC; i++) {
        irq_disable();
        uint32_t sum = adc_sum[i], n = adc_n[i];
        irq_enable();
        out[i] = n ? (sum + n / 2) / n : adc_last[i];
    }
}
