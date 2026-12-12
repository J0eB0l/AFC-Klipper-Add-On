// USB line link for the TN2R firmware.
//
// Bytes from the host are cut into lines at '\n' or '\r' and handed to
// proto_handle_line() from task context. Output lines go into a ring that
// the USB bulk-in task drains.
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "generic/usb_cdc.h" // usb_notify_bulk_in
#include "board.h" // uptime
#include "link.h"

#define LINE_MAX 256
#define TX_SIZE 1024

static char rx_line[LINE_MAX];
static int rx_len, rx_overflow;
static uint32_t last_rx, rx_lines, tx_lines;

int
tn2r_link_rx(const uint8_t *data, int len)
{
    int i;
    for (i = 0; i < len; i++) {
        char c = data[i];
        // '\r' ends a line too, so a modem probe ("AT\r") never runs into
        // the next JSON line.
        if (c == '\n' || c == '\r') {
            if (!rx_overflow && rx_len) {
                rx_line[rx_len] = 0;
                rx_lines++;
                last_rx = uptime() | 1;
                proto_handle_line(rx_line);
            }
            rx_len = 0;
            rx_overflow = 0;
            continue;
        }
        if (rx_len >= LINE_MAX - 1) {
            rx_overflow = 1;
            continue;
        }
        rx_line[rx_len++] = c;
    }
    return len;
}

uint32_t
link_last_rx(void)
{
    return last_rx;
}

/****************************************************************
 * Output ring
 ****************************************************************/

static uint8_t tx_ring[TX_SIZE];
static uint32_t tx_head, tx_tail; // head = write, tail = read (free-running)
static uint32_t tx_dropped;

int
link_send(const char *line, int len)
{
    if (len <= 0)
        return 0;
    if (TX_SIZE - (tx_head - tx_tail) < (uint32_t)len) {
        tx_dropped++;
        return 0;
    }
    int i;
    for (i = 0; i < len; i++)
        tx_ring[(tx_head + i) % TX_SIZE] = line[i];
    tx_head += len;
    tx_lines++;
    usb_notify_bulk_in();
    return 1;
}

int
tn2r_link_tx_fill(uint8_t *dst, int space)
{
    int n = 0;
    while (n < space && tx_tail != tx_head) {
        dst[n++] = tx_ring[tx_tail % TX_SIZE];
        tx_tail++;
    }
    return n;
}

uint32_t
link_dropped(void)
{
    return tx_dropped;
}

uint32_t
link_rx_lines(void)
{
    return rx_lines;
}

uint32_t
link_tx_lines(void)
{
    return tx_lines;
}
