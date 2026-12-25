# OpenRFID: BigTreeTech MMS and ViViD tags

Teaches [OpenRFID](https://github.com/suchmememanyskill/OpenRFID) the "BQ Tech"
filament tags of BigTreeTech's MMS and ViViD (`tag_version` 1000, MIFARE Classic
1K). A **Snapmaker U1** reads its tags through OpenRFID, so it needs this to know
them.

## Installing it

1. Copy `src/tag/bqtech/` into the same place in OpenRFID.
2. OpenRFID lists its tag processors in `src/main.py`. Add the import and a
   `case` to `create_configurable_entity`:

   ```diff
    from tag.bambu import BambuTagProcessor
    from tag.creality import CrealityTagProcessor
    from tag.snapmaker import SnapmakerTagProcessor
   +from tag.bqtech import BqTechTagProcessor

            case "snapmaker_tag_processor":
                return SnapmakerTagProcessor(config)
   +        case "bqtech_tag_processor":
   +            return BqTechTagProcessor(config)
   ```

3. Turn it on in `openrfid_user.cfg`. The tags use the public default key, so
   there is no key to set:

   ```ini
   [bqtech_tag_processor]
   ```

It reads a tag only when it answers to the default key and says `tag_version`
1000, so the tags of other brands stay with their own processors.

## What it reads

The manufacturer, the material and its variant, the color, the diameter, the
weight, the nozzle, bed and drying temperatures, the drying time and the
production date. A two-color spool gives its first color: the tag only names the
second one in words.

The field offsets come from
[BIGTREETECH_MMS](https://github.com/bigtreetech/BIGTREETECH_MMS)
(`klippy/extras/mms/hardware/mfrc522.py`).
