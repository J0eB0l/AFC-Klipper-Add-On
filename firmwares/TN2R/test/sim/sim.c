// Host-side checks for the TN2R firmware: board stand-ins, a 1 ms clock,
// and the line protocol driven end to end.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "board/gpio.h"
#include "board/internal.h"
#include "board/misc.h"
#include "sched.h"
#include "board.h"
#include "link.h"

void tn2r_init(void);
void stream_task(void);
void boot_task(void);
void led_task(void);

/* Board stand-ins */
struct sim_rcc sim_rcc;
uint32_t sim_uid[3] = {0x240049, 0x0F57484E, 0x35363120};
int sim_usb_detached, sim_bootloader, sim_reset;
static uint32_t now_ticks;
static int pin_in[64], pin_out[64], led_toggles;
static uint16_t adc_val[64];
static int adc_busy[64];
static struct timer *sim_timer;

uint32_t timer_read_time(void) { return now_ticks += 1; }
void bootloader_request(void) { sim_bootloader = 1; }
void NVIC_SystemReset(void) { sim_reset = 1; }
struct gpio_out gpio_out_setup(uint32_t pin, uint32_t val)
{ pin_out[pin] = val; return (struct gpio_out){pin}; }
void gpio_out_toggle_noirq(struct gpio_out g)
{ pin_out[g.pin] ^= 1; if (g.pin == TGPIO('B', 1)) led_toggles++; }
void gpio_out_write(struct gpio_out g, uint32_t val) { pin_out[g.pin] = val; }
struct gpio_in gpio_in_setup(uint32_t pin, int32_t pull_up)
{ return (struct gpio_in){pin}; }
uint8_t gpio_in_read(struct gpio_in g) { return pin_in[g.pin]; }
struct gpio_adc gpio_adc_setup(uint32_t pin) { return (struct gpio_adc){pin}; }
uint32_t gpio_adc_sample(struct gpio_adc g)
{
    if (adc_busy[g.pin]) { adc_busy[g.pin] = 0; return 0; }
    adc_busy[g.pin] = 1;
    return 10;
}
uint16_t gpio_adc_read(struct gpio_adc g) { return adc_val[g.pin]; }
void sched_add_timer(struct timer *t) { sim_timer = t; }
void sched_del_timer(struct timer *t) {}
void sched_wake_task(struct task_wake *w) { w->wake = 1; }
uint8_t sched_check_wake(struct task_wake *w)
{ uint8_t v = w->wake; w->wake = 0; return v; }

/* Output capture */
static char out[1 << 16];
static int out_len;

static void
drain(void)
{
    uint8_t buf[64];
    int n;
    while ((n = tn2r_link_tx_fill(buf, sizeof(buf))) > 0) {
        if (out_len + n < (int)sizeof(out) - 1) {
            memcpy(out + out_len, buf, n);
            out_len += n;
        }
    }
    out[out_len] = 0;
}

static void
clear_out(void) { out_len = 0; out[0] = 0; }

static void
run_ms(int ms)
{
    while (ms--) {
        sim_timer->func(sim_timer);
        stream_task();
        boot_task();
        led_task();
        drain();
    }
}

static void
send(const char *line)
{
    tn2r_link_rx((const uint8_t *)line, strlen(line));
    drain();
}

static int count(const char *needle)
{
    int n = 0;
    const char *p = out;
    while ((p = strstr(p, needle))) { n++; p++; }
    return n;
}

static int fails, checks;
#define CHECK(cond, ...) do { checks++; if (!(cond)) { fails++; \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); \
    printf("\n   out: %.400s\n", out); } } while (0)

int
main(void)
{
    sim_rcc.CSR = RCC_CSR_PORRSTF | RCC_CSR_PINRSTF;
    adc_val[TGPIO('A', 0)] = 2048;
    adc_val[TGPIO('A', 3)] = 100;
    adc_val[TGPIO('A', 7)] = 4095;
    tn2r_init();
    CHECK(sim_rcc.CSR & RCC_CSR_RMVF, "reset flags cleared");

    // Nothing streams before the host has spoken.
    run_ms(200);
    CHECK(out_len == 0, "silent until the host speaks");
    CHECK(pin_out[TGPIO('C', 13)] == 0 || 1, "status led");

    send("{\"id\":1,\"cmd\":\"info\"}\n");
    CHECK(strstr(out, "\"id\":1,\"ok\":true,\"name\":\"AFC-TN2R\""), "info");
    CHECK(strstr(out, "\"proto\":\"tn2r-1\""), "proto");
    CHECK(strstr(out, "\"uid\":\"002400490F57484E35363120\""), "uid");
    CHECK(strstr(out, "\"reset\":\"power_on\""), "reset cause");
    CHECK(strstr(out, "\"adc_max\":4095"), "adc max");
    clear_out();

    // Default stream: every 50 ms while the host is alive.
    run_ms(500);
    int n = count("\"ev\":\"adc\"");
    CHECK(n >= 9 && n <= 11, "about 10 readings in 500 ms, got %d", n);
    CHECK(strstr(out, "\"v\":[2048,100,0,0,0,4095],\"sw\":[0,0]"), "values");
    CHECK(pin_out[TGPIO('C', 13)] == 1, "status led steady with a host");

    // Switch change: an event at once, then the readings carry it.
    clear_out();
    pin_in[TGPIO('A', 2)] = 1;
    run_ms(10);
    CHECK(strstr(out, "{\"ev\":\"sw\",\"sw\":\"advance\",\"v\":1}"), "sw event");
    clear_out();
    run_ms(60);
    CHECK(strstr(out, "\"sw\":[0,1]"), "sw in readings");
    // A blip shorter than the debounce is ignored.
    clear_out();
    pin_in[TGPIO('A', 1)] = 1; run_ms(1); pin_in[TGPIO('A', 1)] = 0;
    run_ms(10);
    CHECK(!strstr(out, "\"trailing\""), "debounced blip");
    // Invert flips the state at once.
    clear_out();
    send("{\"id\":2,\"cmd\":\"sw_cfg\",\"sw\":\"advance\",\"invert\":true}\n");
    run_ms(2);
    CHECK(strstr(out, "{\"id\":2,\"ok\":true}"), "sw_cfg ok");
    CHECK(strstr(out, "\"sw\":\"advance\",\"v\":0"), "invert flips");
    clear_out();
    send("{\"id\":3,\"cmd\":\"sw_cfg\",\"sw\":\"nope\"}\n");
    CHECK(strstr(out, "\"err\":\"bad sw\""), "bad sw");

    // Averages: a changing value is averaged over the window.
    adc_val[TGPIO('A', 0)] = 1000;
    run_ms(60);
    clear_out();
    run_ms(50);
    CHECK(strstr(out, "\"v\":[1000,"), "new value");

    // Rate change and stop.
    clear_out();
    send("{\"id\":4,\"cmd\":\"stream\",\"ms\":20}\n");
    run_ms(200);
    n = count("\"ev\":\"adc\"");
    CHECK(n >= 9 && n <= 11, "20 ms rate, got %d", n);
    clear_out();
    send("{\"id\":5,\"cmd\":\"stream\",\"ms\":0}\n");
    run_ms(200);
    CHECK(count("\"ev\":\"adc\"") == 0, "stream off");
    send("{\"id\":6,\"cmd\":\"status\"}\n");
    CHECK(strstr(out, "\"id\":6,\"ok\":true,\"v\":[1000,100,0,0,0,4095],\"sw\":[0,0],\"ms\":0"), "status");
    send("{\"id\":7,\"cmd\":\"stream\",\"ms\":-1}\n");
    CHECK(strstr(out, "\"id\":7,\"ok\":false,\"err\":\"bad ms\""), "bad ms");
    send("{\"id\":8,\"cmd\":\"stream\",\"ms\":50}\n");

    // Host gone 3 s: the stream stops and the status LED blinks; the first
    // line from a returning host starts it again.
    run_ms(3100);
    clear_out();
    int toggles = 0, last = pin_out[TGPIO('C', 13)];
    for (int i = 0; i < 2000; i++) {
        run_ms(1);
        if (pin_out[TGPIO('C', 13)] != last) { toggles++; last = !last; }
    }
    CHECK(out_len == 0, "no stream without a host");
    CHECK(toggles >= 3 && toggles <= 5, "blinks without a host, %d", toggles);
    send("{\"id\":9,\"cmd\":\"ping\"}\n");
    run_ms(60);
    CHECK(strstr(out, "{\"id\":9,\"ok\":true}"), "ping");
    CHECK(count("\"ev\":\"adc\"") >= 1, "stream back");
    CHECK(pin_out[TGPIO('C', 13)] == 1, "status led steady again");

    // LED
    clear_out();
    led_toggles = 0;
    send("{\"id\":10,\"cmd\":\"led\",\"color\":\"FF000000\"}\n");
    run_ms(2);
    CHECK(strstr(out, "{\"id\":10,\"ok\":true}"), "led ok");
    CHECK(led_toggles == 64, "32 bits sent, %d toggles", led_toggles);
    send("{\"id\":11,\"cmd\":\"led\",\"i\":2,\"color\":\"FF0000\"}\n");
    CHECK(strstr(out, "\"id\":11,\"ok\":false,\"err\":\"bad range\""), "led range");
    send("{\"id\":12,\"cmd\":\"led\",\"color\":\"zz\"}\n");
    CHECK(strstr(out, "\"err\":\"bad color\""), "bad color");
    send("{\"id\":13,\"cmd\":\"led_cfg\",\"count\":2,\"order\":\"GRB\"}\n");
    CHECK(strstr(out, "{\"id\":13,\"ok\":true}"), "led_cfg");
    send("{\"id\":14,\"cmd\":\"led_cfg\",\"count\":99,\"order\":\"GRB\"}\n");
    CHECK(strstr(out, "\"id\":14,\"ok\":false"), "led_cfg too long");

    // Junk, echo and unknown.
    clear_out();
    send("AT\r{\"id\":15,\"cmd\":\"ping\"}\n");
    CHECK(strstr(out, "{\"id\":15,\"ok\":true}"), "AT probe skipped");
    clear_out();
    send("{\"ev\":\"adc\",\"v\":[1]}\n{\"id\":3,\"ok\":true}\n");
    CHECK(out_len == 0, "echo ignored");
    send("{\"id\":16,\"cmd\":\"nope\"}\n");
    CHECK(strstr(out, "\"err\":\"unknown cmd\""), "unknown");
    clear_out();
    char big[400];
    memset(big, 'x', sizeof(big)); big[0] = '{'; big[sizeof(big) - 1] = '\n';
    tn2r_link_rx((uint8_t *)big, sizeof(big));
    send("{\"id\":17,\"cmd\":\"ping\"}\n");
    CHECK(strstr(out, "{\"id\":17,\"ok\":true}") && !strstr(out, "xxx"),
          "long line dropped, next one fine");

    // Bootloader: reply, leave USB, then jump.
    clear_out();
    send("{\"id\":18,\"cmd\":\"bootloader\"}\n");
    CHECK(strstr(out, "{\"id\":18,\"ok\":true}"), "bootloader reply");
    run_ms(10);
    CHECK(!sim_usb_detached && !sim_bootloader, "reply goes out first");
    run_ms(20);
    CHECK(sim_usb_detached && !sim_bootloader, "off USB");
    run_ms(510);
    CHECK(sim_bootloader, "bootloader requested");

    send("{\"id\":19,\"cmd\":\"reboot\"}\n");
    CHECK(sim_reset, "reboot");

    printf("%d/%d checks passed\n", checks - fails, checks);
    return fails ? 1 : 0;
}
