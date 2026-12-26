# AFC firmware for a BMCU

Firmware 11.00.00.07 for a BMCU on a BridgeBox. A BMCU also works with AFC on
its stock firmware. This one adds:

- **Staging to a hub.** An insert feeds the filament to the lane's `dist_hub`,
  and an unload stops there. Set `dist_hub` in the `[AFC_BridgeBox ...]`
  section, or for one lane with `SET_HUB_DIST LANE=<lane> LENGTH=<mm>` and
  `SAVE_HUB_DIST LANE=<lane>`. It is measured from the BMCU's own lane switch.
- **A gentle stop at the extruder.** The feed slows as the buffer fills, and
  stops once it is full, so it does not grind the filament at the gears.
- **Unloads that end at a switch**, not after a fixed length. A switch that only
  blinks on the way does not end one.
- **Its own address.** The BMCU takes its number from the BridgeBox, so there
  are no A, B, C and D builds.

## Files

| file | what it is |
|---|---|
| `bmcu_afc_auto_p1s_dm_rgb_11.00.00.07.bin` | the firmware |
| `BMCU-C-afc-11.00.00.07-dm-rgb-source.zip` | its complete source |
| `LICENSE` | its license, GPL version 2 |

The image is for a BMCU with **two microswitches in each lane** and RGB lane
lights. It uses the P1S (high force) feed. Other builds of the BMCU need an
image of their own: see `platformio.ini` in the source.

SHA-256 of the image:

    c2a886e8adc7b45d7a2425aea1f344d506d71ab1c1583a74cc3236e6a40364e1

## Flashing

1. Unload the BMCU and take the filament out of all four lanes.
2. Turn off the power to the BridgeBox the BMCU is on, then unplug the BMCU
   from it. Never plug or unplug a BMCU while it has power.
3. Connect the BMCU's USB port to a computer.
4. Write the image with
   [BMCU Flasher](https://github.com/jarczakpawel/BMCU-Flasher): choose local
   flashing and the `.bin` above. From a command line it is

       python3 bmcu_flasher.py bmcu_afc_auto_p1s_dm_rgb_11.00.00.07.bin --mode usb

5. Unplug the USB, connect the BMCU to the BridgeBox again, and turn it on.
6. Calibrate it. Flashing clears the calibration, so this is needed each time.

## Calibrating

All four lanes must be empty.

1. Hold any one buffer for about 5 seconds, then let go of it and leave all
   four alone for a moment.
2. When a lane blinks blue, push its buffer all the way in, hold it for a
   second, and let go.
3. When it blinks red, pull its buffer all the way out, hold it for a second,
   and let go.
4. Do the same for each lane.

## In AFC

`AFC_BAMBU_UIDS` lists the BMCU with its firmware. Another firmware can give
the BMCU a new ID. AFC then shows it as a new unit, and this moves the old
unit's lanes to it:

    AFC_BRIDGEBOX_REPLACE CHAIN=<chain> UID=<new uid> OLD=<old unit>

## Source and credits

Built from [BMCU-C](https://github.com/jarczakpawel/BMCU-C-PJARCZAK) 11.00.00.00
by Paweł Jarczak, which comes from the BMCU firmware by 4061N and
[BMCU370x](https://github.com/Xing-C/BMCU370x), published under the GPL
version 2. To build it, unpack the source and run PlatformIO in it:

    pio run -e afc_auto_p1s_dm_rgb
