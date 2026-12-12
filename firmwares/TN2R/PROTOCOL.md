# tn2r-1 protocol

The TurtleNeck 2 board (TN2R, STM32F072) running this firmware is a USB CDC
serial device (`/dev/serial/by-id/usb-AFC_TN2R_<uid>-if00`), not a Klipper
MCU, so unplugging it never shuts Klipper down. Both directions carry one
flat JSON object per line. The firmware ends its lines with `\n`; it takes
`\n` or `\r` from the host and skips anything before the first `{` of a
line. Lines longer than 255 bytes are dropped.

The USB interface does not claim the modem (AT) protocol, so ModemManager
leaves the port alone without a udev rule.

## Inputs

| name | pin | what |
|---|---|---|
| `psf` | PA0 | the board's own compensator (ADC) |
| `es1`..`es5` | PA3..PA7 | extra compensators (ADC) |
| `trailing` | PA1 | switch, pulled up |
| `advance` | PA2 | switch, pulled up |
| RGB | PB1 | WS2812/SK6812 LEDs, one GRBW until `led_cfg` |
| status | PC13 | on while a host is talking, blinks once a second without one |

Readings are 12-bit (0 to 4095), averaged over the time since the last
reading. Each input is sampled about every 6 ms.

## Requests and replies

Every request has `"cmd"` and may have `"id"`. Every reply echoes the `id`
and carries `"ok"`; a failed request also carries `"err"`.

```
> {"id":1,"cmd":"info"}
< {"id":1,"ok":true,"name":"AFC-TN2R","fw":"0.1.0","proto":"tn2r-1","board":"tn2r","adc":["psf","es1","es2","es3","es4","es5"],"sw":["trailing","advance"],"adc_max":4095,"uid":"...","reset":"power_on","up":5123,"dropped":0,"rx":1,"tx":0}
```

`reset` is why the board last started: `power_on`, `reset_pin`, `software`,
`watchdog`, `low_power`, `unknown`. Send a `\n` before the first request
after opening the port, so a half line left in the board's buffer is ended.

| cmd | fields | what it does |
|---|---|---|
| `info` | | identity, version, reset cause, uptime (ms) |
| `ping` | | keeps the link alive |
| `status` | | `v` (the latest readings), `sw`, `ms` (stream period, 0 off), `up` |
| `stream` | `ms` (0, or 10 to 1000) | reading period; 0 stops the stream. Default 50 |
| `sw_cfg` | `sw`, `invert`, `debounce_ms` | switch polarity and debounce (1 to 50 ms, default 3) |
| `led_cfg` | `count` (0 to 8), `order` (`GRB`, `GRBW`, `RGB`, `RGBW`) | LED layout |
| `led` | `i` (first, 1-based), `n`, `color` (`RRGGBB` or `RRGGBBWW`), `send` | sets LEDs; `send:false` holds the update for the next `led` |
| `bootloader` | | replies, leaves USB for half a second, then restarts into Katapult |
| `reboot` | | restarts |

Lines with `ev` or `ok` and no `cmd` (the board's own lines echoed back) are
ignored.

## Events

| ev | fields | when |
|---|---|---|
| `adc` | `t` (ms since start), `n` (samples in this reading), `v` (psf, es1..es5), `sw` (trailing, advance) | every `stream` period while a host is talking |
| `sw` | `sw`, `v` | a switch changed (after debounce) |

## Link

The board counts the host as gone 3 s after the last line it sent and stops
the stream then, so a host that comes back reads fresh values, not a
backlog. A host keeps it going with `ping` (AFC sends one every 0.5 s).
The first line from a host starts the stream again.

## Flashing

The image links at 0x08002000, above an 8 KiB Katapult bootloader
(USB on PA11/PA12). `bootloader` (or a 1200 baud open of the port) restarts
the board into Katapult, which `flashtool.py` then writes. A board still on
Klipper is asked into Katapult by flashtool itself.
