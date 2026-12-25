# Updating the BridgeBox's firmware

The BridgeBox is updated from Klipper over the link it already uses, USB or
WiFi, with `AFC_BAMBU_FLASH`. No buttons, no cable swapping and no shell
access are needed. BridgeBoxes ship already flashed, so this is only for
updates.

## What you need

Two files, which always travel together. Which two depends on the chip on
your BridgeBox board (`AFC_BRIDGEBOX_STATUS` names it):

| BridgeBox | image | manifest |
|---|---|---|
| ESP32-S3 | `signed_s3.bin` | `signed_s3.bin.manifest.json` |
| ESP32-C3 | `signed_c3.bin` | `signed_c3.bin.manifest.json` |

All four are included in this folder, `firmwares/BridgeBox/`: the S3
image is AFC-3.06, the C3 image AFC-2.97. The BridgeBox runs only signed
images, and the manifest is the signature. AFC checks that the image is for
your board and that the manifest belongs to it before anything is sent.

**`bridgebox_flash.cfg`** (in this folder) gives you one command for it.
Upload it to your config folder, add `[include bridgebox_flash.cfg]` to
`printer.cfg` (or put it where your config already includes `*.cfg`), and
RESTART once. It only calls AFC's own `AFC_BAMBU_FLASH`: no shell access, no
paths to edit. Without it, the `AFC_BAMBU_FLASH` lines below do the same.

| command | does |
|---|---|
| `BRIDGEBOX_FLASH` | check: transfer and verify, then discard |
| `BRIDGEBOX_FLASH MODE=go` | update: write and reboot |
| `BRIDGEBOX_FLASH_ABORT` | clear a stuck transfer |

`BRIDGEBOX_FLASH` picks `signed_s3.bin` or `signed_c3.bin` by the chip the
BridgeBox reports. `BOARD=s3` or `BOARD=c3` picks one by hand, and `FILE=`
picks any other file. With more than one BridgeBox, add `UNIT=` with any AMS
unit on the one you mean, e.g. `UNIT=Bambu_AMS_1`; the command lists your
units if you leave it out.

## Update

1. **Make sure the printer is idle.** The command refuses to run during a
   print.

2. **Note the current version**:

       AFC_BAMBU_UIDS

   The first line names it, such as `firmware AFC-3.06`.

3. **Upload both files** for your board into your Klipper config folder, the
   one that holds `printer.cfg`. In Mainsail or Fluidd that is the Machine
   tab's file list; upload into the top level, not a subfolder.

4. **Dry run.** This transfers and checks the image, then throws it away. The
   BridgeBox keeps running what it had:

       BRIDGEBOX_FLASH

   or, without the cfg:

       AFC_BAMBU_FLASH UNIT=Bambu_AMS_1 FILE=signed_s3.bin APPLY=0

   (`signed_c3.bin` on a C3 BridgeBox.)

   `UNIT=` can be any Bambu AMS unit on that BridgeBox; it picks the
   BridgeBox, not the AMS. Look for:

       AFC_BAMBU_FLASH: signed manifest vNNN accepted
       AFC_BAMBU_FLASH: APPLY=0 -- the image transferred and verified, and was then discarded.

5. **Apply**:

       BRIDGEBOX_FLASH MODE=go

   or, without the cfg, the same `AFC_BAMBU_FLASH` line without `APPLY=0`:

       AFC_BAMBU_FLASH UNIT=Bambu_AMS_1 FILE=signed_s3.bin

   The BridgeBox writes its own flash and reboots. The link drops for about
   ten seconds and the AMS units go offline, then come back by themselves.
   The usual last message is `apply sent; the BridgeBox stopped answering
   without confirming`. That is normal: the BridgeBox reboots before its
   reply gets out.

6. **Confirm** once the units are back:

       AFC_BAMBU_UIDS

   The first line should name the new version. That line is the proof;
   nothing else is.

## What can go wrong

Nothing on the BridgeBox is erased until the whole image has arrived and its
checksum matches, so almost every failure leaves it running the old firmware.

| message | meaning |
|---|---|
| `is not beside the image` | The manifest was not uploaded, or has a different name. Upload it next to the image. |
| `belongs to another image` | The two files are from different versions. Upload both files of one version. |
| `is damaged` / `is not a BridgeBox firmware image` / `the BridgeBox rejected the manifest` | The file did not download or upload whole. Download it again and upload it once more. |
| `the image is for ESP32C3, the BridgeBox is ESP32S3` | The image is for the other board. Upload the files for yours. |
| `has not said which chip it has yet` | The BridgeBox has only just connected. Try again in a few seconds. |
| `the BridgeBox refused the image` | The signature does not match, or the image is older than what the BridgeBox runs (it will not go backwards). Nothing changed; the message says which. |
| `the BridgeBox would not start` | The BridgeBox turned the transfer down before it began. Nothing changed; the message says why. |
| `the link died mid-transfer` / `the image did not verify` | The transfer was interrupted. Nothing changed; run it again. |
| `busy: a transfer is already running` | A previous attempt is stuck. Clear it with `BRIDGEBOX_FLASH_ABORT` (or `AFC_BAMBU_FLASH UNIT=Bambu_AMS_1 ABORT=1`), then run it again. |
| the version did not change | The apply did not take. Run step 5 again. |

A power cut during step 5 is safe too: the new image goes into the
BridgeBox's spare slot, and the old one keeps running until the new one has
been checked, so it comes back on the old firmware. If a BridgeBox ever will
not start, ask for it to be recovered.

## Updating the AMS units themselves

That is a separate procedure, from the Flash AMS menu (`AFC_BAMBU_FIRMWARE`):
see [AMS_FLASH_HOWTO.md](../Bambu_AMS/AMS_FLASH_HOWTO.md) in
`firmwares/Bambu_AMS/`.
