// The WS2812/SK6812 LED on the RGB header.
//
// The bit timing follows Klipper's src/neopixel.c (Kevin O'Connor, GPLv3).
// The string is sent from task context; a send that an interrupt
// disturbed is retried a few times.
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <string.h>
#include "compiler.h" // DIV_ROUND_UP
#include "board/gpio.h" // gpio_out_setup
#include "board/irq.h" // irq_disable
#include "board/misc.h" // timer_read_time
#include "sched.h" // DECL_TASK
#include "board.h"

static struct gpio_out led_pin;
static uint8_t led_n, led_bpp = 4, led_order[4] = {1, 0, 2, 3}, led_dirty;
static uint8_t led_data[LED_MAX * 4];
static uint32_t last_send;
static struct task_wake led_wake;

static uint32_t
ns_ticks(uint32_t ns)
{
    return DIV_ROUND_UP(timer_from_us(ns * 1000), 1000000);
}

static inline void
delay_from(uint32_t start, uint32_t ticks)
{
    while (timer_read_time() - start < ticks)
        ;
}

static int
send_string(void)
{
    uint32_t long_t = ns_ticks(800), edge_t = ns_ticks(200);
    uint32_t bit_t = ns_ticks(1250), max_t = ns_ticks(4000);
    uint32_t reset_t = ns_ticks(80000);
    while (timer_read_time() - last_send < reset_t)
        irq_poll();
    struct gpio_out pin = led_pin;
    uint8_t *data = led_data;
    int len = led_n * led_bpp;
    uint32_t last = timer_read_time();
    while (len--) {
        uint8_t byte = *data++;
        int bits = 8;
        while (bits--) {
            if (byte & 0x80) {
                delay_from(last, bit_t);
                irq_disable();
                uint32_t start = timer_read_time();
                gpio_out_toggle_noirq(pin);
                irq_enable();
                if (start - last >= max_t)
                    goto fail;
                last = start;
                delay_from(start, long_t);
                irq_disable();
                gpio_out_toggle_noirq(pin);
                irq_enable();
                delay_from(timer_read_time(), edge_t);
            } else {
                delay_from(last, bit_t);
                irq_disable();
                uint32_t start = timer_read_time();
                gpio_out_toggle_noirq(pin);
                delay_from(start, edge_t);
                gpio_out_toggle_noirq(pin);
                irq_enable();
                if (start - last >= max_t)
                    goto fail;
                last = start;
            }
            byte <<= 1;
        }
    }
    last_send = timer_read_time();
    return 0;
fail:
    gpio_out_write(pin, 0);
    last_send = timer_read_time();
    return -1;
}

int
led_config(int count, const char *order)
{
    if (count < 0 || count > LED_MAX)
        return 0;
    int bpp = strlen(order), i;
    if (bpp != 3 && bpp != 4)
        return 0;
    uint8_t ord[4] = {0, 0, 0, 0};
    for (i = 0; i < bpp; i++) {
        switch (order[i]) {
        case 'R': ord[i] = 0; break;
        case 'G': ord[i] = 1; break;
        case 'B': ord[i] = 2; break;
        case 'W': ord[i] = 3; break;
        default: return 0;
        }
    }
    memcpy(led_order, ord, 4);
    led_bpp = bpp;
    led_n = count;
    memset(led_data, 0, sizeof(led_data));
    led_commit();
    return 1;
}

int
led_set(int first, int count, uint8_t r, uint8_t g, uint8_t b, uint8_t w)
{
    if (first < 0 || count < 1 || first + count > led_n)
        return 0;
    uint8_t rgbw[4] = {r, g, b, w};
    int i, j;
    for (i = first; i < first + count; i++)
        for (j = 0; j < led_bpp; j++)
            led_data[i * led_bpp + j] = rgbw[led_order[j]];
    return 1;
}

void
led_commit(void)
{
    led_dirty = 1;
    sched_wake_task(&led_wake);
}

int
led_count(void)
{
    return led_n;
}

void
led_init(void)
{
    led_pin = gpio_out_setup(PIN_RGB, 0);
    // One GRBW LED, dark until the host sets a color.
    led_config(1, "GRBW");
}

void
led_task(void)
{
    if (!sched_check_wake(&led_wake) || !led_dirty)
        return;
    led_dirty = 0;
    if (!led_n)
        return;
    int tries;
    for (tries = 0; tries < 3; tries++)
        if (!send_string())
            break;
}
DECL_TASK(led_task);
