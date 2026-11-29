// Host command handling and the reading stream (protocol tn2r-1).
//
// Every request is one JSON line with "cmd" and an optional "id". Every
// reply echoes the id and carries "ok". See PROTOCOL.md.
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <string.h>
#include "board/gpio.h" // gpio_out_setup
#include "board/internal.h" // RCC, USB, NVIC_SystemReset
#include "board/misc.h" // bootloader_request
#include "sched.h" // DECL_INIT
#include "board.h"
#include "json.h"
#include "link.h"

#ifndef TN2R_UID_ADDR
#define TN2R_UID_ADDR 0x1FFFF7AC // 96-bit unique id on the STM32F0
#endif
#ifndef TN2R_USB_DETACH
#define TN2R_USB_DETACH() (USB->BCDR &= ~USB_BCDR_DPPU)
#endif

// The host counts as gone after this long without a line from it. The
// stream stops then, so a host that comes back gets fresh readings, not a
// backlog.
#define HOST_TIMEOUT_MS 3000
#define RATE_MIN_MS 10
#define RATE_MAX_MS 1000

static const char *reset_cause = "unknown";
static uint16_t rate_ms = 50;
static uint8_t streaming = 1;
static struct gpio_out status_led;

static void
read_reset_cause(void)
{
    uint32_t csr = RCC->CSR;
    if (csr & (RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF))
        reset_cause = "watchdog";
    else if (csr & RCC_CSR_SFTRSTF)
        reset_cause = "software";
    else if (csr & RCC_CSR_PORRSTF)
        reset_cause = "power_on";
    else if (csr & RCC_CSR_LPWRRSTF)
        reset_cause = "low_power";
    else if (csr & RCC_CSR_PINRSTF)
        reset_cause = "reset_pin";
    RCC->CSR |= RCC_CSR_RMVF;
}

static void
chip_uid(char *out)
{
    const uint32_t *uid = (const uint32_t *)TN2R_UID_ADDR;
    static const char hex[] = "0123456789ABCDEF";
    int i, j, n = 0;
    for (i = 0; i < 3; i++)
        for (j = 28; j >= 0; j -= 4)
            out[n++] = hex[(uid[i] >> j) & 0xf];
    out[n] = 0;
}

static int
host_alive(void)
{
    uint32_t last = link_last_rx();
    return last && (uptime() - last) < HOST_TIMEOUT_MS;
}

/****************************************************************
 * Reply helpers
 ****************************************************************/

struct reply {
    struct jw w;
    char buf[384];
};

static void
reply_begin(struct reply *r, const char *line)
{
    jw_begin(&r->w, r->buf, sizeof(r->buf));
    int32_t id;
    if (json_get_int(line, "id", &id))
        jw_int(&r->w, "id", id);
}

static void
reply_send(struct reply *r)
{
    link_send(r->buf, jw_end(&r->w));
}

static void
reply_ok(const char *line)
{
    struct reply r;
    reply_begin(&r, line);
    jw_bool(&r.w, "ok", 1);
    reply_send(&r);
}

static void
reply_err(const char *line, const char *err)
{
    struct reply r;
    reply_begin(&r, line);
    jw_bool(&r.w, "ok", 0);
    jw_str(&r.w, "err", err);
    reply_send(&r);
}

// "[a,b,...]" from n numbers.
static void
num_array(char *out, int size, const uint16_t *v, int n)
{
    // jw has no array writer; build it by hand (values are 0..65535).
    int o = 0, i;
    out[o++] = '[';
    for (i = 0; i < n && o < size - 8; i++) {
        if (i)
            out[o++] = ',';
        char d[6];
        int k = 0;
        uint16_t x = v[i];
        do {
            d[k++] = '0' + x % 10;
            x /= 10;
        } while (x);
        while (k)
            out[o++] = d[--k];
    }
    out[o++] = ']';
    out[o] = 0;
}

static void
sw_array(char *out, int size)
{
    uint16_t s[SW_COUNT];
    uint32_t st = inputs_sw();
    int i;
    for (i = 0; i < SW_COUNT; i++)
        s[i] = (st >> i) & 1;
    num_array(out, size, s, SW_COUNT);
}

/****************************************************************
 * Commands
 ****************************************************************/

static void
cmd_info(char *line)
{
    struct reply r;
    char uid[25];
    chip_uid(uid);
    reply_begin(&r, line);
    jw_bool(&r.w, "ok", 1);
    jw_str(&r.w, "name", FW_NAME);
    jw_str(&r.w, "fw", FW_VERSION);
    jw_str(&r.w, "proto", FW_PROTO);
    jw_str(&r.w, "board", "tn2r");
    jw_raw(&r.w, "adc", "[\"psf\",\"es1\",\"es2\",\"es3\",\"es4\",\"es5\"]");
    jw_raw(&r.w, "sw", "[\"trailing\",\"advance\"]");
    jw_int(&r.w, "adc_max", 4095);
    jw_str(&r.w, "uid", uid);
    jw_str(&r.w, "reset", reset_cause);
    jw_int(&r.w, "up", uptime());
    jw_int(&r.w, "dropped", link_dropped());
    jw_int(&r.w, "rx", link_rx_lines());
    jw_int(&r.w, "tx", link_tx_lines());
    reply_send(&r);
}

static void
cmd_status(char *line)
{
    struct reply r;
    uint16_t v[NUM_ADC];
    char a[48], s[12];
    inputs_peek_adc(v);
    num_array(a, sizeof(a), v, NUM_ADC);
    sw_array(s, sizeof(s));
    reply_begin(&r, line);
    jw_bool(&r.w, "ok", 1);
    jw_raw(&r.w, "v", a);
    jw_raw(&r.w, "sw", s);
    jw_int(&r.w, "ms", streaming ? rate_ms : 0);
    jw_int(&r.w, "up", uptime());
    reply_send(&r);
}

// {"cmd":"stream","ms":50}; 0 stops it.
static void
cmd_stream(char *line)
{
    int32_t ms;
    if (!json_get_int(line, "ms", &ms) || ms < 0 || ms > RATE_MAX_MS) {
        reply_err(line, "bad ms");
        return;
    }
    streaming = ms > 0;
    if (ms)
        rate_ms = ms < RATE_MIN_MS ? RATE_MIN_MS : ms;
    reply_ok(line);
}

static int
parse_hex(const char *s, uint8_t *out, int maxbytes)
{
    int n = 0;
    while (s[0] && s[1] && n < maxbytes) {
        int v = 0, k;
        for (k = 0; k < 2; k++) {
            char c = s[k];
            v <<= 4;
            if (c >= '0' && c <= '9')
                v |= c - '0';
            else if (c >= 'a' && c <= 'f')
                v |= c - 'a' + 10;
            else if (c >= 'A' && c <= 'F')
                v |= c - 'A' + 10;
            else
                return -1;
        }
        out[n++] = v;
        s += 2;
    }
    return s[0] ? -1 : n;
}

// {"cmd":"led","i":1,"n":1,"color":"FF0000"} (i 1-based, color RRGGBB or
// RRGGBBWW). "send":false holds the update for a later led.
static void
cmd_led(char *line)
{
    int32_t first = 1, count = 1;
    char color[12];
    json_get_int(line, "i", &first);
    json_get_int(line, "n", &count);
    uint8_t c[4] = {0, 0, 0, 0};
    if (!json_get_str(line, "color", color, sizeof(color))
        || parse_hex(color, c, 4) < 3) {
        reply_err(line, "bad color");
        return;
    }
    if (!led_set(first - 1, count, c[0], c[1], c[2], c[3])) {
        reply_err(line, "bad range");
        return;
    }
    int send = 1;
    json_get_bool(line, "send", &send);
    if (send)
        led_commit();
    reply_ok(line);
}

// {"cmd":"led_cfg","count":1,"order":"GRBW"}
static void
cmd_led_cfg(char *line)
{
    int32_t count;
    char order[8];
    if (!json_get_int(line, "count", &count)
        || !json_get_str(line, "order", order, sizeof(order))
        || !led_config(count, order)) {
        reply_err(line, "bad led_cfg");
        return;
    }
    reply_ok(line);
}

// {"cmd":"sw_cfg","sw":"advance","invert":true} and/or "debounce_ms":3
static void
cmd_sw_cfg(char *line)
{
    char name[16];
    int inv, i;
    int32_t db;
    if (json_get_str(line, "sw", name, sizeof(name))) {
        for (i = 0; i < SW_COUNT; i++)
            if (!strcmp(name, SW_NAMES[i]))
                break;
        if (i == SW_COUNT) {
            reply_err(line, "bad sw");
            return;
        }
        if (json_get_bool(line, "invert", &inv))
            inputs_set_invert(i, inv);
    }
    if (json_get_int(line, "debounce_ms", &db))
        inputs_set_debounce(db);
    reply_ok(line);
}

// A bootloader request replies, then leaves USB for BOOT_DETACH_MS before
// the restart, so the host is done with this device before the
// bootloader's takes its place on the port.
#define BOOT_REPLY_MS 20
#define BOOT_DETACH_MS 500

static uint8_t boot_stage; // 1: the reply is going out, 2: off USB
static uint32_t boot_at;

static void
cmd_bootloader(char *line)
{
    reply_ok(line);
    streaming = 0;
    boot_stage = 1;
    boot_at = uptime() + BOOT_REPLY_MS;
}

void
boot_task(void)
{
    if (!boot_stage || (int32_t)(uptime() - boot_at) < 0)
        return;
    if (boot_stage == 1) {
        TN2R_USB_DETACH();
        boot_stage = 2;
        boot_at = uptime() + BOOT_DETACH_MS;
        return;
    }
    boot_stage = 0;
    bootloader_request();
}
DECL_TASK(boot_task);

static void
cmd_reboot(char *line)
{
    reply_ok(line);
    NVIC_SystemReset();
}

static void
cmd_ping(char *line)
{
    reply_ok(line);
}

static const struct {
    const char *name;
    void (*fn)(char *line);
} COMMANDS[] = {
    { "info", cmd_info },
    { "ping", cmd_ping },
    { "status", cmd_status },
    { "stream", cmd_stream },
    { "led", cmd_led },
    { "led_cfg", cmd_led_cfg },
    { "sw_cfg", cmd_sw_cfg },
    { "bootloader", cmd_bootloader },
    { "reboot", cmd_reboot },
};

void
proto_handle_line(char *line)
{
    char cmd[16];
    // Skip anything before the object: the tail of a half line, or a modem
    // probe ("AT"). A line with no object is ignored.
    while (*line && *line != '{')
        line++;
    if (!*line)
        return;
    if (!json_get_str(line, "cmd", cmd, sizeof(cmd))) {
        // Our own line coming back (a tty that echoes until the host puts
        // it in raw mode). Answering it would echo forever.
        char ev[8];
        int ok;
        if (json_get_str(line, "ev", ev, sizeof(ev))
            || json_get_bool(line, "ok", &ok))
            return;
        reply_err(line, "no cmd");
        return;
    }
    unsigned i;
    for (i = 0; i < sizeof(COMMANDS) / sizeof(COMMANDS[0]); i++) {
        if (!strcmp(cmd, COMMANDS[i].name)) {
            COMMANDS[i].fn(line);
            return;
        }
    }
    reply_err(line, "unknown cmd");
}

/****************************************************************
 * Stream
 ****************************************************************/

static uint32_t next_report, last_sw, led_blink_at;
static uint8_t led_steady, led_blink;

static void
send_sw_event(int sw, int v)
{
    char buf[64];
    struct jw w;
    jw_begin(&w, buf, sizeof(buf));
    jw_str(&w, "ev", "sw");
    jw_str(&w, "sw", SW_NAMES[sw]);
    jw_int(&w, "v", v);
    link_send(buf, jw_end(&w));
}

static void
send_reading(void)
{
    char buf[128], a[48], s[12];
    uint16_t v[NUM_ADC];
    int n = inputs_take_adc(v);
    num_array(a, sizeof(a), v, NUM_ADC);
    sw_array(s, sizeof(s));
    struct jw w;
    jw_begin(&w, buf, sizeof(buf));
    jw_str(&w, "ev", "adc");
    jw_int(&w, "t", uptime());
    jw_int(&w, "n", n);
    jw_raw(&w, "v", a);
    jw_raw(&w, "sw", s);
    link_send(buf, jw_end(&w));
}

void
stream_task(void)
{
    uint32_t now = uptime();
    int alive = host_alive();
    // Status LED: steady with a host, slow blink without one.
    if (alive) {
        if (!led_steady) {
            led_steady = 1;
            gpio_out_write(status_led, 1);
        }
    } else if (led_steady || (int32_t)(now - led_blink_at) >= 0) {
        led_steady = 0;
        led_blink = !led_blink;
        gpio_out_write(status_led, led_blink);
        led_blink_at = now + 500;
    }
    uint32_t st = inputs_sw(), changed = st ^ last_sw;
    if (changed) {
        last_sw = st;
        int i;
        for (i = 0; i < SW_COUNT; i++)
            if (alive && (changed & (1 << i)))
                send_sw_event(i, (st >> i) & 1);
    }
    if (!streaming || !alive || (int32_t)(now - next_report) < 0)
        return;
    next_report = now + rate_ms;
    send_reading();
}
DECL_TASK(stream_task);

void
tn2r_init(void)
{
    read_reset_cause();
    status_led = gpio_out_setup(PIN_STATUS_LED, 0);
    inputs_init();
    led_init();
    last_sw = inputs_sw();
}
DECL_INIT(tn2r_init);
