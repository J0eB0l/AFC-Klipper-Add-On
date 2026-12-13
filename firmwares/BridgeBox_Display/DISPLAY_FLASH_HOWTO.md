# BridgeBox display

A touchscreen that shows what the BridgeBox's AMS units hold: each bay's
color (every color of a multi-color spool, as a gradient or side by side),
material, weight and state, and each unit's humidity and temperature,
with the dryer controls one tap away. It runs on a **BTT K-Touch**. A **BTT
Panda Touch** is the same board under another name, so one left over from a
Bambu printer works too.

The display reads the printer through Moonraker over WiFi. It never touches the
AMS bus, so unplugging it, even mid-print, changes nothing on the printer.

## The files

Both are version AFC-1.70, in this folder, `firmwares/BridgeBox_Display/`.

| file | flash at | keeps the saved WiFi and printer | use it for |
|---|---|---|---|
| `bridgebox-full-0x0.bin` | `0x0` | no over USB, yes from the update page | the first flash, recovery, and bootloader changes |
| `bridgebox-update-app-0x10000.bin` | `0x10000` | yes | every update after that |

Flashed over USB, the full image erases the saved network and printer address,
so after it the display starts in setup again. Uploaded from the update page
(see Updating) it keeps them.

## First flash

This replaces the stock BTT firmware on the panel. It works from the
printer's Raspberry Pi over SSH, or from any computer with Python. These steps
use esptool 5, whose commands are spelled with dashes (`flash-id`,
`write-flash`); esptool 4 spelled them with underscores.

1. **Get esptool 5.** On a Pi (or any Debian-style Linux), plain
   `pip install` is refused, so put it in its own folder:

       python3 -m venv ~/esptool-venv
       ~/esptool-venv/bin/pip install "esptool>=5,<6"

   The commands below run it as `~/esptool-venv/bin/esptool`. If the Pi
   already has `~/esptool-venv`, skip this step. On Windows or a Mac,
   `pip install "esptool>=5,<6"` and run plain `esptool` instead.

2. **Download the images** (on the Pi, or save them from this folder on
   GitHub):

       mkdir -p ~/bridgebox_display && cd ~/bridgebox_display
       wget -O bridgebox-full-0x0.bin https://raw.githubusercontent.com/J0eB0l/AFC-Klipper-Add-On/BridgeBox/firmwares/BridgeBox_Display/bridgebox-full-0x0.bin
       wget -O bridgebox-update-app-0x10000.bin https://raw.githubusercontent.com/J0eB0l/AFC-Klipper-Add-On/BridgeBox/firmwares/BridgeBox_Display/bridgebox-update-app-0x10000.bin

3. **Connect the panel's USB-C and find its port.** It is a CH340 serial
   port. On Linux list the ports by name:

       ls -l /dev/serial/by-id/

   The panel is `usb-1a86_USB_Serial-if00-port0`. A printer has other USB
   serial boards; if more than one `1a86` port is listed, unplug the panel,
   list again and take the one that went away. Never flash a port Klipper
   uses: that overwrites the board on it. On Windows it is a `COM` port (older
   Windows may need the CH340 driver), on a Mac `/dev/cu.wchusbserial...`.
   Use your port in place of `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`
   below.

4. **Check it is the right board.** This only reads:

       ~/esptool-venv/bin/esptool --chip esp32s3 -p /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 flash-id

   Look for `Chip type: ESP32-S3` and `Detected flash size: 16MB`.

5. **Flash the full image.** `--erase-all` clears the whole chip first, so
   nothing of the stock firmware is left behind:

       ~/esptool-venv/bin/esptool --chip esp32s3 -p /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 -b 460800 --after watchdog-reset write-flash --erase-all 0x0 bridgebox-full-0x0.bin

   It ends with `Hash of data verified.` and the panel restarts into setup.

## Setup on the panel

The panel walks through this on its first start:

1. **Choose your network.** Tap the network the printer is on.
2. **Password**, then the tick. Leave it blank for an open network. The panel
   joins the network to check the password before going on.
3. **Moonraker address**: the printer the BridgeBox is plugged into, for
   example `http://192.168.1.50`. A port typed on the end (`:7125`) moves to
   the next step, and a missing `http://` is added.
4. **Port**: `7125` unless you moved Moonraker.
5. **API key**: usually blank. See the table below if the panel reports
   `HTTP 401 -- API key?`.

It saves, restarts and connects. The units appear by themselves once the
printer reports them.

The screen shows one unit at a time. The **Unit** button in the top bar names
it and says which of how many it is. Tap it for a list of every unit with its
bays, then tap a unit to show it. Each bay's **T# / Runout** button sets its
tool number and its infinite-runout lane, from every lane on the printer.

Tick **All AFC units** in that list to add the printer's other AFC units (Box
Turtle, ACE, OpenAMS, EMU and the rest). Their cards show each lane and its
T# / Runout button, plus temperature and humidity when the unit reports them,
and the unit's buffer when it has one (its state, and a gauge when the buffer
has a position sensor). An ACE or ACE 2 card also has a **Dryer Menu** (see
Drying), and any lane a tag reader covers, a Bambu bay or another unit's
lane alike, has **Scan Tag**, which sends `AFC_RFID_SCAN LANE=`: AFC runs that
reader's own scan and applies the tag to the lane. The lanes come from AFC's
`AFC_RFID_scan` object, which also says whether each read can run now. A read
that pulls the spool in past the reader (a Bambu bay, OpenAMS, Box Turtle,
ACE 2) can't run on the lane in the tool, which shows Tool loaded instead; a
read in place (ViViD, a V1 ACE's firmware, the U1's toolhead readers) runs
there too.
A unit with more than four lanes has a **Lanes 1-4 of N** button that shows the
next four.

## Drying

A unit with a heater has a **Dryer Menu**. On an AMS HT it sits on the card
under the dryer's state: a ring with the humidity, the temperature and, while
drying, the time left. The menu is laid out and works like OrcaSlicer's AMS
drying window:

- Pick the filament type (PLA, PETG, ABS, ASA, PC, HIPS, PA, PA-CF, TPU, PVA,
  PP, PPS) and the temperature and time come from OrcaSlicer's drying table
  for that unit, the values Bambu's filament profiles give an AMS 2 Pro and an
  AMS HT (and their lower values while the unit feeds a print). Either can be
  changed, from 45 C up to the unit's maximum (65 C on an AMS 2 Pro, 85 C on
  an AMS HT) and from 1 to 24 h; an ACE takes 40 C up and 1 to 12 h. It starts
  on the coolest setting among the spools in the unit, and a filament type it
  doesn't know counts as PLA.
- **Next** checks the spools: each one whose heat distortion temperature is
  below the setting is marked, and **Start drying** stays off until those
  spools are taken out (on an ACE the marks are only advice). The **Rotate spool when drying** switch is here; it is
  off while a lane is at the hub or in the toolhead.
- **Start drying** sends `AFC_BAMBU_HEATER_START` (`AFC_ACE_DRY` on an ACE)
  and shows OrcaSlicer's start steps until the unit reports drying or refuses.
- A unit that can't dry says why: not connected, its bus supply already used
  by another boxed unit, or an AMS HT with its filament in the toolhead (with
  **Unload** when nothing is printing). **Stop** is always there.

## Filament switch

A unit on a filament switch inlet carries a **SWITCH** chip naming the
extruders its outlets feed (`SWITCH E0/E1`), and each of its bays says which
extruder that lane loads to (`Loads to E1`). **Load** on such a lane asks which
extruder to load it into. Picking the one the lane is set to loads it; picking
the other moves the lane there first, unloading it if needed, then loads it
(`AFC_BRIDGEBOX_SWITCH_ASSIGN LANE=... EXTRUDER=... UNLOAD=1`, then
`CHANGE_TOOL LANE=...`, the same commands OrcaSlicer sends). The question only
comes up while the switch is present, answering and calibrated with both
outlets set.

## Printers

The panel keeps every printer it has logged into, up to eight. The printer
button in the top bar names the one it shows, the way Mainsail or Fluidd names
it (their printer name, else the printer's hostname). Tap it for the list, with
each printer's state and print progress, then tap a printer to switch to it.
The panel switches on the spot, without restarting, on the same WiFi.

**+ Add printer** asks for the new printer's address, port and API key, as in
setup, then restarts on it. Swipe a saved printer left to show its **Delete**
button. The printer on screen cannot be deleted; switch to another first.

**Settings > Change WiFi** moves the panel to another network and keeps the
saved printers. **Settings > Log out** forgets the network and every saved
printer and starts setup again.

## Flash AMS

**Settings > Flash AMS** updates a Bambu AMS unit's own firmware from the panel.
It lists the units with their model and firmware, and marks one with a newer
image out. Tap a unit, then one of the versions the printer offers for it, then
**Flash** on the page that confirms it. The printer writes the image while
Klipper keeps running, and the panel follows the update to its end. The update
page has the same thing on its **AMS** card.

Both need the AMS updater set up on the printer once: see
[AMS_FLASH_HOWTO.md](../Bambu_AMS/AMS_FLASH_HOWTO.md) in `firmwares/Bambu_AMS/`.
They refuse while a print is running or paused. If an update stops partway, the
unit waits in its bootloader and the menu offers **Finish** for it.

## Updating

Both ways keep the saved network and printer.

**From a browser.** The panel serves its own update page. Its address is on the
Settings sheet (the cog in the top bar). Open that address, choose
`bridgebox-update-app-0x10000.bin` on the **Panel** card and press
**Update panel**. The panel shows `Updating NN%`, then restarts on the new
version.

The panel also leaves that address and its version with the printer it shows,
in Moonraker's database (namespace `bridgebox_display`, one item per panel
under its MAC address). It writes them once the printer answers, again when
the address changes, and every ten minutes. OrcaSlicer's Update page lists the
panel from there and updates it through this page. Switching to another
printer, or Log out, takes the panel's item off the printer it leaves.

**Over USB**, with the port and esptool from the first flash:

    ~/esptool-venv/bin/esptool --chip esp32s3 -p /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 -b 460800 --after no-reset write-flash 0x10000 bridgebox-update-app-0x10000.bin
    ~/esptool-venv/bin/esptool --chip esp32s3 -p /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 --after watchdog-reset erase-region 0xe000 0x2000

The second command makes the panel start the image just written. After a
browser update it may be running from its other slot, and without it the USB
update would change nothing.

**The full image from the update page.** Since AFC-1.50 the page also takes
`bridgebox-full-0x0.bin`, and still keeps the saved network and printer. Use it
when a release changes the bootloader, as AFC-1.50 did (faster flash reads):
the app image alone leaves the old bootloader in place. The new app is checked
before anything else changes, and the bootloader is written last, in under a
second, from memory, so it does not depend on WiFi. Do not switch the panel off
while it says `Updating 100%`. A panel on AFC-1.49 or older refuses the full
image: upload the update image first, then the full one.

If a new version fails to start, the panel goes back to the version it was
running on the next start. This protection comes with the full image, so it
works on any panel that had its first flash from this folder.

## What can go wrong

| the panel shows | meaning |
|---|---|
| `No WiFi` | It cannot join the saved network: out of range, or the password changed. Use **Settings > Change WiFi**. |
| `No answer at that address` | The Moonraker address or port is wrong, or the printer is off. A printer with a static address whose netmask is narrower than the network (a `/24` on a `/22` network, say) does not answer a panel outside that range. |
| `HTTP 401 -- API key?` | Moonraker does not trust the panel. Either add the panel's network to `trusted_clients` under `[authorization]` in `moonraker.conf`, or add the printer again with Moonraker's API key (**+ Add printer**, then delete the old entry). |
| no units | The panel shows the Bambu AMS units the printer reports online, up to twelve (4 AMS and 8 AMS HT). Check the units are online in Mainsail or Fluidd first. |
| nothing, or it keeps restarting, after a USB flash | Flash the full image again. |

If esptool says `Failed to connect`, try again with `-b 115200`, or another
USB-C cable (some carry power only). `Permission denied` on the port means
your user is not in the `dialout` group: `sudo usermod -aG dialout $USER`,
then log in again.
