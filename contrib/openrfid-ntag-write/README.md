# OpenRFID: writing NTAG tags

Lets a **Snapmaker U1** program blank NTAG stickers with its own readers, so a
spool without a tag can get one. The U1's readers belong to
[OpenRFID](https://github.com/suchmememanyskill/OpenRFID), which reads NTAG tags
but does not write them. This adds the write, and a way for AFC to ask for it:
`AFC_RFID_WRITE` then works at the U1's four channels as it does at the readers
of a BoxTurtle, ACE 2, ViViD or OpenAMS.

## Installing it on a U1

1. Copy this folder to `/oem/printer_data/config/AFC/openrfid-ntag-write/`.
2. OpenRFID's files belong to root, so run the installer as root:

   ```sh
   sh /oem/printer_data/config/AFC/openrfid-ntag-write/install.sh
   ```

It only goes ahead when the five files it replaces are the ones of OpenRFID
`1a6f605`, which the Snapmaker U1 Extended Firmware ships, or already hold this
change. It keeps the stock files in `backup/` beside it, adds
`[file_write_watch afc]` to `openrfid_user.cfg`, makes the folder for the
requests and restarts OpenRFID.

The change survives a reboot. A firmware update can replace it; run the
installer again after one. `uninstall.sh`, also as root, puts the stock files
back.

## What it changes

| file | change |
|---|---|
| `src/reader/mifare_ultralight_reader.py` | `write_mifare_ultralight(scan_result, start_page, data)`. It is not abstract, so a reader that cannot write keeps working and answers `False`. |
| `src/reader/fm175xx/rfid.py` | The page write (`0xA2`) with retries, then a read back that compares every page. |
| `src/reader/gpio_enabled_rfid_reader.py` | Hands the write to the reader behind the GPIO pins, which is how the U1's four are set up. |
| `src/runtime.py` | `write_ntag(slot, start_page, data)`: scans for an NTAG or Ultralight tag, then writes it. A lock keeps the write and the scan loop apart on the one SPI bus. |
| `src/controllers/file_write_watch.py` | New: takes each `req-<token>.json` from a folder and answers it with `res-<token>.json`. |
| `src/main.py` | Registers the new controller as `file_write_watch`. |

AFC runs as another user than OpenRFID and cannot reach the reader, so a
request is a file in a folder both can use. The request is removed before the
write starts, so a crash cannot run it twice, and an answer is removed after two
minutes.

Only the user pages can be written. The pages around them hold the UID, the lock
bits, the configuration and the password, and a wrong value there can ruin the
tag for good.

## Applying it to an OpenRFID checkout

```sh
git clone https://github.com/suchmememanyskill/OpenRFID.git
cd OpenRFID
git checkout 1a6f605
git apply /path/to/openrfid-ntag-write.patch
cp /path/to/files/controllers/file_write_watch.py src/controllers/
```

`test_ntag_write.py` and `test_write_watch.py` need no hardware: copy them into
the checkout and run each with `python3`.

OpenRFID is GPL-3.0.
