// USB line link for the TN2R firmware.
//
// This file may be distributed under the terms of the GNU GPLv3 license.
#ifndef __TN2R_LINK_H
#define __TN2R_LINK_H

#include <stdint.h>

// Called by the patched generic/usb_cdc.c.
// Consumes received bytes; returns how many were taken.
int tn2r_link_rx(const uint8_t *data, int len);
// Copies queued output into dst; returns how many bytes.
int tn2r_link_tx_fill(uint8_t *dst, int space);

// Queues one whole line for the host. Lines are dropped whole, never cut,
// when the queue is full. Returns 1 if queued.
int link_send(const char *line, int len);
// uptime() in ms of the last line from the host (0 = none yet).
uint32_t link_last_rx(void);
uint32_t link_dropped(void);
uint32_t link_rx_lines(void);
uint32_t link_tx_lines(void);

// Implemented in proto.c: handles one received line (no newline).
void proto_handle_line(char *line);

#endif // link.h
