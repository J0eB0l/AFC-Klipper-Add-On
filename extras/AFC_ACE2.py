# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# This file includes an implementation of ACE2 commands adapted from the multiACE project. https://github.com/decay71/multiace
# Originally authored by decay71 and licensed under the GNU General Public License v3.0.
# Full license text available at: https://www.gnu.org/licenses/gpl-3.0.html
#
# AFC unit driver for the Anycubic ACE PRO 2 filament changer.
#
# The Pro 2 speaks a completely different wire protocol from the original ACE
# Pro: a binary, sequence-numbered, Protocol-Buffers-style framing (not the V1
# JSON protocol). That wire protocol, the framing, Kermit-style CRC16, the
# command opcodes, the per-command protobuf field layouts, and the response
# decoders, is adapted from the multiACE project:
#
#     multiACE, https://github.com/decay71/multiace (GPL-3.0)
#
# Everything else (lane load/unload, feed assist, RFID->Spoolman, dryer, the
# diagnostics) is inherited unchanged from the V1 AFC_ACE unit: this class just
# swaps the serial transport. multiACE's protocol maps the same V1 method names
# and returns V1-shaped result dicts, so the V1 unit code runs as-is.

from __future__ import annotations

import logging
import traceback

from configparser import Error as error
from typing import Any, Callable, Dict, Optional, Tuple, TYPE_CHECKING

from extras.AFC_ACE import afcACE, FEED_SPEED_CEILING

if TYPE_CHECKING:
    from configfile import ConfigWrapper
    from extras.AFC_lane import AFCLane
    from afc_lib.utils import AFCGcmd
    from gcode import GCodeCommand
    from reactor import SelectReactor as Reactor

try: from afc_lib.utils import ERROR_STR
except:
    error_str = (f"Error when trying to import afc_lib.utils.ERROR_STR\n"
                 f"{traceback.format_exc()}")
    raise error(error_str)

try: from afc_lib.unit.ace.v2 import ACE2_ENCODER_SCALE, ACE2Connection
except:
    error_str = ERROR_STR.format(import_lib="afc_lib.unit.ace.v2", trace=traceback.format_exc())
    raise error(error_str)

# An unload takes up about this much before its long unwind (rollback assist
# and the buffer's collapse), so the unwind that puts the tip back where a
# load starts is this much shorter than the feed a calibration measures.
CALIBRATE_UNLOAD_TAKEUP = 40.0
# A load's feed runs this far past where a calibration saw the filament touch
# the extruder gears, so it ends pressed into them.
CALIBRATE_PRESS = 35.0
# A move run until a check says so reads that check this often (s).
RUN_UNTIL_POLL = 0.1
# After a move the encoder is read until it stands still, this often at the most.
SETTLE_READS = 10
# A feed that looks for a lane's filament at a sensor runs this far (mm) past
# the lane's own way to its toolhead before it is given up.
FEED_TO_PAST = 500.0


class afcACE2(afcACE):
    """Anycubic ACE 2 Pro AFC unit. Reuses all of afcACE's AFC integration
    (load/unload, feed assist, RFID->Spoolman, dryer, diagnostics) and only
    swaps the serial transport to the V2 protocol."""

    _LOGO_TITLE = "ACE 2 PRO"
    # Unlike V1, the ACE 2's insert preload only grips the filament at the slot;
    # it does not advance it to the hub. Defer to prep_post_load's dist_hub feed
    # so the lane actually stages to the hub after a fresh insert settles.
    _preloads_to_hub_on_insert = False
    # The ACE 2 reads tags host-side over the MFRC522 passthrough
    # (AFC_ACE2_rfid), not through the firmware's get_filament_info, so it must
    # not do the V1 firmware inventory sweep at startup prep.
    _uses_firmware_rfid = False
    _SENSOR_AFC_TYPE = "ACE2"
    # The ACE 2 lets two slots feed assist at once, the ACE 1 only one
    MAX_ASSIST_SLOTS = 2
    _SENSOR_MAX_TEMP = 85

    def __init__(self, config: ConfigWrapper) -> None:
        """
        Initialize the ACE 2 Pro unit on top of the V1 ACE unit.

        :param config: ConfigWrapper for this unit; `type` defaults to `ACE2`
                       and the dryer set-point ceiling defaults to 70C.
        """
        super().__init__(config)
        self.type = config.get('type', 'ACE2')
        # Optional per-box pin for serial_port: auto: the STM32 UID from
        # discover_device as "uid1,uid2,uid3" (as in AFC_ACE_serial.log).
        # When omitted, ace_index picks by USB-topology (cable) order.
        self.ace_uid: Optional[Tuple[int, int, int]] = None
        _uid = config.get("ace_uid", None)
        if _uid:
            parts = tuple(p for p in _uid.replace(",", " ").split() if p)
            try:
                nums = tuple(int(p) for p in parts)
            except ValueError:
                nums = ()
            if len(nums) != 3:
                error_str = (f"[{config.get_name()}] ace_uid must be three integers "
                             f"'uid1,uid2,uid3' (copy them from the discover line in "
                             f"AFC_ACE_serial.log); got '{_uid}'")
                raise config.error(error_str)
            uid1, uid2, uid3 = nums
            self.ace_uid = (uid1, uid2, uid3)
        # ACE 2 Pro V2 serial runs at 230400 baud (the V1 ACE default is 115200)
        self.baud_rate = config.getint("baud_rate", 230400)
        self.max_dryer_temperature = config.getfloat("max_dryer_temperature", 70.0, minval=0.0)
        # Encoder feed-check (V2 SET_FEED_CHECK): at feed_error_length mm the
        # encoder must read at least feed_check_length, giving a slip tolerance of
        # ~feed_error_length - feed_check_length / 1.2342 (~23mm at 200/185).
        # Lower feed_check_length to widen it; 3 effectively disables the check.
        self.feed_check_length = config.getint("feed_check_length", 200, minval=3, maxval=254)
        self.feed_error_length = config.getint("feed_error_length", 185, minval=3, maxval=254)
        # The encoder can only reach feed_error_length * 1.2342, so a
        # feed_check_length at or above that would fail every feed.
        _expected = self.feed_error_length * ACE2_ENCODER_SCALE
        if self.feed_check_length >= _expected:
            error_str = (
                f"[{config.get_name()}] feed_check_length ({self.feed_check_length}) must be < "
                f"feed_error_length * {ACE2_ENCODER_SCALE:.4f} = {_expected:.0f}, otherwise "
                f"the encoder can never reach it and every feed raises FEED_ERROR. Lower "
                f"feed_check_length to widen tolerance (tolerance_mm ~= feed_error_length - "
                f"feed_check_length / {ACE2_ENCODER_SCALE:.4f}).")
            raise config.error(error_str)
        self._stuck_detection = config.getboolean("stuck_spool_detection", True)
        # A filament tip thicker than the filament (a formed or blobbed tip) can
        # catch the entry of the buffer plunger's tube and drag the plunger to
        # its end, which stops the filament and trips the slip check. Before a
        # load feed is resent after a feed error, back the lane off this far so
        # the plunger can spring back to rest. 0 turns it off. The idea and its
        # values come from tobecwb's ace2k firmware (github.com/tobecwb/ace2k).
        self.snag_backoff_length = config.getfloat("snag_backoff_length", 5.0,
                                                   minval=0.0, maxval=20.0)
        # Staging: skip_factory_autostage turns the factory identify off on
        # every slot.  AFC then stages an insert itself, stage_initial_dist mm into the unit
        # plus dist_hub.
        legacy = config.getsection("AFC_ACE2_rfid") if config.has_section("AFC_ACE2_rfid") else None
        skip_factory_stage = True
        legacy_stage_dist = 330.0
        if legacy:
            skip_factory_stage = legacy.getboolean("skip_factory_autostage", True)
            legacy_stage_dist = legacy.getfloat("stage_initial_dist", 330.0, minval=0.0)

        self.skip_factory_autostage = config.getboolean("skip_factory_autostage",
                                                        skip_factory_stage)
        stage_dist = config.getfloat("stage_initial_dist", legacy_stage_dist, minval=0.0)
        self.stage_initial_dist = stage_dist if self.skip_factory_autostage else 0.0
        # Force eject buffer to same as stage_initial_dist - 25, but still allow for users to
        # override.
        if self.stage_initial_dist > 0.0:
            default_eject_buffer = max(25, self.stage_initial_dist - 25)
            self.eject_buffer = config.getfloat("eject_buffer", default_eject_buffer, minval=0.0)
        # The unit turns the identify back on across a reset, so set it on every
        # connect and reconnect.
        self.printer.register_event_handler("afc_ace:connected", self._handle_ace_connected)
        self.gcode.register_mux_command('AFC_ACE_IDENTIFY', "UNIT", self.name,
                                        self.cmd_AFC_ACE_IDENTIFY,
                                        desc=self.cmd_AFC_ACE_IDENTIFY_help)

    def _apply_feed_check(self) -> None:
        """
        Push the encoder feed-check window to the ACE (V2 only). The unit
        forgets it across a reset, so this is sent on connect and reconnect.
        """
        if self._ace is None:
            return
        try:
            self._ace.send_command_async("set_feed_check", {
                "check_length": self.feed_check_length,
                "error_length": self.feed_error_length,
            })
            self.logger.info(
                f"ACE2 {self.name}: feed check set check_length={self.feed_check_length} "
                f"error_length={self.feed_error_length}")
        except Exception as e:
            self.logger.warning(f"ACE2 {self.name}: set_feed_check failed (non-fatal): {e}")

    def _handle_ace_connected(self, unit: Any, reconnected: bool) -> None:
        """
        `afc_ace:connected` handler: set this unit's factory identify, off for
        skip_factory_autostage, else on.

        :param unit: the ACE unit that connected.
        :param reconnected: True after a reset (unused).
        """
        if unit is not self or self._ace is None:
            return
        state = "off" if self.skip_factory_autostage else "on"
        try:
            self._ace.set_identify(not self.skip_factory_autostage)
            self.logger.info(f"ACE2 {self.name}: factory identify {state} for every slot")
        except Exception as e:
            self.logger.warning(
                f"ACE2 {self.name}: factory identify {state} failed (non-fatal): {e}")

    # How long the buffer plunger gets to settle after a back-off.
    _SNAG_SETTLE_TIME = 0.5

    def _buffer_reading(self, slot: int) -> str:
        """
        One slot's buffer switch bits as the unit reports them, for the tip
        snag log lines. Their polarity is not settled yet (a loaded lane at
        idle reads buf_rst=0 buf_back=0 bit16=1), so they are logged raw.

        :param slot: 0-based ACE slot index.
        :return str: e.g. "buf_rst=0 buf_back=0 bit16=1", or "unread" when the
            read fails.
        """
        try:
            state = self._ace.get_sensor_state()
            s = state['slot_sensors'][slot]
            return (f"buf_rst={int(s['buf_rst'])} buf_back={int(s['buf_back'])} "
                    f"bit16={int(state['buf_feed'])}")
        except Exception:
            return "unread"

    def _ram_buffer(self, cur_lane: AFCLane) -> Any:
        """
        The unit's buffer (an [AFC_buffer] with type: ace) when it is this
        lane's toolhead sensor (pin_tool_start: buffer).

        :param cur_lane: Lane being loaded.
        :return: the buffer, or None to load to the toolhead sensor as usual
        """
        buffer_obj = getattr(cur_lane, "buffer_obj", None)
        if (getattr(cur_lane.extruder_obj, "tool_start", None) == "buffer"
            and getattr(buffer_obj, "type", None) == "ace"):
            return buffer_obj
        return None

    def _advance_tool_stn(self, cur_lane: AFCLane, cur_extruder: Any, slot: int,
                          tool_stn: float) -> None:
        """
        Move the extruder tool_stn mm. A lane brought to the extruder on the unit's
        buffer is already against the gears with feed assist holding the buffer full,
        and a feed would end that assist, so the unit feeds nothing alongside.

        :param cur_lane: Lane being loaded.
        :param cur_extruder: Extruder the lane loads into.
        :param slot: 0-based ACE slot index of the lane.
        :param tool_stn: Distance in mm from the toolhead sensor to the nozzle.
        """
        if self._ram_buffer(cur_lane) is None:
            super()._advance_tool_stn(cur_lane, cur_extruder, slot, tool_stn)
            return
        cur_lane.activate_toolhead_extruder()
        self.afc.move_e_pos(tool_stn, cur_extruder.tool_load_speed, "tool stn")

    def _wait_for_feed_complete(self, slot_index: int, length_mm: float, speed_mm_s: float,
                                lane: Optional[AFCLane] = None, poll_interval: float = 0.5,
                                command_timed_out: bool = False) -> bool:
        """
        Wait for a feed or unwind to finish. A load feed for a lane whose
        toolhead sensor is the unit's buffer is watched meanwhile
        (`_watch_feed`) and stopped once the filament stalls against the
        buffer. Near the end of the feed that is the extruder, any earlier it
        is a feed error.

        :param slot_index: 0-based ACE slot index being moved.
        :param length_mm: Move length in mm.
        :param speed_mm_s: Move speed in mm/s.
        :param lane: Lane a load feed is for, else None.
        :param poll_interval: Status poll interval in seconds.
        :param command_timed_out: True when the reply to the move's command was
            lost, so an idle slot does not count as a short move that is done.
        :return bool: True once the move ended or was stopped; False on
            no-start or timeout.
        """
        buf = self._ram_buffer(lane) if lane is not None else None
        if (lane is None
            or buf is None):
            return super()._wait_for_feed_complete(slot_index, length_mm, speed_mm_s, lane,
                                                   poll_interval, command_timed_out)
        done, stall = self._watch_feed(slot_index, length_mm, speed_mm_s, buf, poll_interval,
                                       command_timed_out)
        if stall is None:
            return done
        left = length_mm - stall["length"]
        if left <= buf.max_extra_length:
            self.logger.info(f"ACE {self.name}: {lane.name} stopped by the extruder "
                             f"{left:.0f}mm before the end of its feed")
            return True
        self._last_move_error = "feed_error"
        self.logger.warning(f"ACE {self.name}: {lane.name} stalled against its buffer "
                            f"{stall['length']:.0f}mm into a {length_mm:.0f}mm feed")
        return True

    def _watch_feed(self, slot: int, length_mm: float, speed_mm_s: float, buf: Any,
                    poll_interval: float = 0.5,
                    command_timed_out: bool = False) -> Tuple[bool, Optional[Dict[str, Any]]]:
        """
        Wait for a feed to finish as `_wait_for_feed_complete` does, and stop
        it as soon as the slot's buffer is pressed forward and the drive turns
        without moving the filament. Left to run its length, the feed grinds
        the filament at the drive.

        :param slot: 0-based ACE slot index being fed.
        :param length_mm: Feed length in mm, used to bound the wait.
        :param speed_mm_s: Feed speed in mm/s, used to bound the wait.
        :param buf: The lane's ACE buffer, for its poll interval.
        :param poll_interval: Status poll interval in seconds.
        :param command_timed_out: True when the reply to the feed command was lost.
        :return tuple: (True once the feed ended or was stopped, False on
            no-start or timeout; the buffer read it was stopped on, None when
            it was not stopped)
        """
        from extras.AFC_ACE2_buffer import SlipWatch, read_slot
        reactor = self.afc.reactor
        self._last_move_error = None
        start = reactor.monotonic()
        if (self._ace is None
            or not self._ace.connected):
            return False, None
        expected = length_mm / min(max(speed_mm_s, 1.0), FEED_SPEED_CEILING)
        max_wait = expected * 1.5 + 15.0
        watch = SlipWatch()
        hw_status: Optional[Dict[str, Any]] = None
        started = False
        idle_reads = 0
        status_due = start
        while True:
            now = reactor.monotonic()
            if now - start > max_wait:
                self.logger.debug(f"ACE wait: timeout waiting for slot {slot} movement "
                                  f"({max_wait:.1f}s)")
                return False, None
            sample = read_slot(self, slot)
            if (sample is not None
                and watch.update(sample["length"], float(sample["decoder"]))
                and not sample["rest"]
                and not sample["back"]):
                self._stop_feed_at_sensor(slot)
                return True, sample
            if now >= status_due:
                try:
                    hw_status = self._ace.get_status(timeout=0.5)
                except Exception:
                    hw_status = None
                if hw_status is not None:
                    # The error can sit on a single frame; the heartbeat's copy
                    # covers one this poll missed, once it is newer than the move.
                    seen_frames = [hw_status]
                    if (self._hw_status_time or 0) > start:
                        seen_frames.append(self._cached_hw_status)
                    for seen in seen_frames:
                        if self._slot_in_error(seen, slot):
                            self._note_move_error(seen, slot)
                    if self._slot_is_moving(hw_status, slot):
                        started = True
                        idle_reads = 0
                    elif started:
                        idle_reads += 1
                        if idle_reads >= 2:
                            return True, None
                status_due = now + (poll_interval if started else 0.2)
            if (not started
                and now - start >= self.feed_departure_timeout):
                # A short feed can start and finish between polls. With the reply to
                # its command lost, the unit may as well never have got it.
                if (expected <= 2.0
                    and not command_timed_out
                    and hw_status is not None
                    and not self._slot_in_error(hw_status, slot)):
                    self.logger.debug(f"ACE wait: slot {slot} short feed ({length_mm:.0f}mm) "
                                      f"completed before motion was observed, treating as done")
                    return True, None
                self.logger.debug(f"ACE wait: slot {slot} never reported motion after its "
                                  f"feed command")
                return False, None
            reactor.pause(now + buf.poll_interval)

    def _smart_load_retry(self, cur_lane: AFCLane, slot: int, feed_dist: float, speed: float,
                          max_retries: int = 3) -> bool:
        """
        Resend a load feed that never ran. A lane whose toolhead sensor is the
        unit's buffer only reads as loaded once `_ram_to_buffer` has brought it
        to the extruder. So its resend stops as far short of the extruder as
        the first feed does, and the first one that runs is enough. One that
        ends in a feed error is sent on for what it has left.

        :param cur_lane: Lane being loaded.
        :param slot: 0-based ACE slot index.
        :param feed_dist: Distance in mm to the extruder.
        :param speed: Feed speed in mm/s of the stage whose attempt failed.
        :param max_retries: Maximum number of feed retries.
        :return bool: True once the filament is where `_ram_to_buffer` or the
            toolhead sensor takes over, else False.
        """
        buf = self._ram_buffer(cur_lane)
        if buf is None:
            return super()._smart_load_retry(cur_lane, slot, feed_dist, speed, max_retries)
        dist = feed_dist - max(self.load_approach_length, buf.approach_length)
        for attempt in range(max_retries):
            self.logger.info(f"Feed retry {attempt + 1}/{max_retries} for {cur_lane.name} "
                             f"({dist:.0f}mm)")
            errored = False
            try:
                errored, success = self._ace_feed_attempt(slot, dist, speed, cur_lane)
                if (success
                    and (not errored
                         or attempt + 1 == max_retries)):
                    return True
            except Exception as e:
                self.logger.debug(f"ACE {self.name}: feed retry {attempt + 1} for "
                                  f"{cur_lane.name} failed: {e}",
                                  traceback=traceback.format_exc())
            if errored:
                fed = self._last_feed_length(slot)
                if (fed is not None
                    and 0 < fed < dist):
                    dist -= fed
                if dist < 0.5:
                    return True
                self._clear_tip_snag(slot, cur_lane)
            self.afc.reactor.pause(self.afc.reactor.monotonic() + 1.0)
        return False

    def _ram_to_buffer(self, slot: int, cur_lane: AFCLane, approach: float) -> str:
        """
        Bring the filament the last stretch to the extruder in feed assist.
        Feed assist stops by itself once the unit's buffer is full, so the
        filament has arrived when the full switch is on and the encoder has
        stopped. Not full and not moving is a jam.

        :param slot: 0-based ACE slot index being loaded.
        :param cur_lane: Lane being loaded.
        :param approach: How far short of the extruder the feed stopped, in mm.
        :return str: '' once it arrived, else why it did not
        """
        from extras.AFC_ACE2_buffer import decoder_step, read_slot
        buf = cur_lane.buffer_obj
        reactor = self.afc.reactor
        self._start_feed_assist(slot)
        if slot not in self._feed_assist_active:
            return f"feed assist would not start on slot {slot}"
        max_push = approach + buf.max_extra_length
        pushed = 0.0
        last_dec = None
        still_since = None
        start = reactor.monotonic()
        deadline = start + buf.arrival_timeout
        reason = ""
        while True:
            now = reactor.monotonic()
            if now > deadline:
                reason = (f"the buffer did not fill within {buf.arrival_timeout:.0f}s "
                          f"({pushed:.0f}mm pushed)")
                break
            sample = read_slot(self, slot)
            if sample is not None:
                step = decoder_step(last_dec, sample["decoder"])
                pushed += step
                if last_dec is not None:
                    if step <= buf.still_eps_mm:
                        still_since = still_since if still_since is not None else now
                    else:
                        still_since = None
                last_dec = sample["decoder"]
                still_for = (now - still_since) if still_since is not None else 0.0
                if (sample["full"]
                    and still_for >= buf.still_seconds):
                    self.logger.info(f"ACE {self.name}: {cur_lane.name} reached the extruder, "
                                     f"buffer full after {pushed:.0f}mm of feed assist")
                    buf.mark_arrival(cur_lane, self, slot, pushed)
                    break
                if (not sample["full"]
                    and still_for >= buf.stall_seconds):
                    reason = (f"the filament stopped after {pushed:.0f}mm of feed assist "
                              f"without filling the buffer, check for a jam")
                    break
                if pushed > max_push:
                    reason = (f"feed assist pushed {pushed:.0f}mm without filling the "
                              f"buffer, check the bowden length")
                    break
            reactor.pause(reactor.monotonic() + buf.poll_interval)
        if reason:
            self._stop_feed_assist(slot)
        # On arrival assist keeps running: _confirm_engaged needs it to hold
        # the buffer full until the extruder takes the filament.
        return reason

    def _confirm_engaged(self, slot: int, cur_lane: AFCLane, distance: float,
                         speed: float) -> str:
        """
        Confirm the extruder took the filament. Feed assist holds the buffer
        full against whatever stopped the filament, so it only drains when
        the extruder pulls filament out of it. Still full once the tool_stn
        move is done means the extruder never gripped it: then push again,
        a short feed (the motor's full force, which feed assist does not
        use, stopped once it stalls) while the extruder turns another
        tool_stn, and watch a further tool_stn pull, up to engage_retries
        times.

        :param slot: 0-based ACE slot index being loaded.
        :param cur_lane: Lane being loaded.
        :param distance: How far the extruder pulls (tool_stn), in mm.
        :param speed: Its speed, in mm/s.
        :return str: '' once the buffer drained, else why not
        """
        buf = cur_lane.buffer_obj
        if distance <= 0:
            self.logger.warning(f"ACE {self.name}: {cur_lane.name} has no tool_stn move, so "
                                f"there is nothing to confirm the extruder took it")
            if not self._use_feed_assist(cur_lane):
                self._stop_feed_assist(slot)
            return ""
        reason = self._wait_for_drain(slot, buf, distance, speed)
        tries = 0
        while (reason == "full"
               and tries < buf.engage_retries):
            tries += 1
            self.logger.info(f"ACE {self.name}: {cur_lane.name} not taken by the extruder yet, "
                             f"pushing {buf.engage_push_length:.0f}mm again "
                             f"(try {tries}/{buf.engage_retries})")
            try:
                self._stop_feed_assist(slot)
                self.afc.move_e_pos(distance, speed, "engage retry")
                self._wait_for_ace_ready()
                self._ace.feed_filament(slot, buf.engage_push_length, self.load_approach_speed)
                self._watch_feed(slot, buf.engage_push_length, self.load_approach_speed, buf)
                # Then watch for the drain on a fresh pull, assist holding the buffer full.
                self._start_feed_assist(slot)
                self.afc.move_e_pos(distance, speed, "engage check")
            except Exception as e:
                self.logger.warning(f"ACE {self.name}: {cur_lane.name} push retry failed: {e}")
            reason = self._wait_for_drain(slot, buf, distance, speed)
        if reason == "full":
            reason = (f"the buffer stayed full while the extruder pulled {distance:.0f}mm"
                      + (f" and after {tries} more push{'es' if tries > 1 else ''}"
                         if tries else "")
                      + ", so the filament is stopped short of the gears "
                        "(check for a catch or snag)")
        elif not reason:
            self.logger.info(f"ACE {self.name}: {cur_lane.name} taken by the extruder, "
                             f"the buffer drained")
        if (reason
            or not self._use_feed_assist(cur_lane)):
            self._stop_feed_assist(slot)
        return reason

    def _wait_for_drain(self, slot: int, buf: Any, distance: float, speed: float) -> str:
        """
        Watch the buffer while the extruder pulls distance mm.

        :param slot: 0-based ACE slot index.
        :param buf: the lane's ACE buffer
        :param distance: the extruder move, in mm
        :param speed: its speed, in mm/s
        :return str: '' when it drained, 'full' when it stayed full, else why
            it could not be read
        """
        from extras.AFC_ACE2_buffer import read_slot
        reactor = self.afc.reactor
        deadline = reactor.monotonic() + distance / max(speed, 1.0) + buf.engage_extra_seconds
        read_any = False
        while reactor.monotonic() < deadline:
            reactor.pause(reactor.monotonic() + buf.poll_interval)
            sample = read_slot(self, slot)
            if sample is None:
                continue
            read_any = True
            if not sample["full"]:
                return ""
        return "full" if read_any else "the unit's buffer could not be read"

    def _clear_tip_snag(self, slot: int, cur_lane: AFCLane) -> None:
        """
        Back the lane off snag_backoff_length mm before a load feed is resent
        after a feed error, so a tip caught at the buffer tube's entry lets go
        and the plunger springs back. The buffer switches are logged before
        and after.

        :param slot: 0-based ACE slot index.
        :param cur_lane: Lane being loaded.
        """
        dist = self.snag_backoff_length
        if (dist <= 0
            or self._ace is None
            or not self._ace.connected):
            return
        before = self._buffer_reading(slot)
        self.logger.info(f"ACE load: {cur_lane.name} backing off {dist:.0f}mm to free a "
                         f"caught tip (buffer {before})")
        try:
            self._wait_for_ace_ready()
            self._ace.unwind_filament(slot, dist, self.retract_speed)
            self._wait_for_feed_complete(slot, dist, self.retract_speed)
        except Exception as e:
            self.logger.warning(f"ACE load: {cur_lane.name} back-off failed: {e}")
            return
        reactor = self.afc.reactor
        reactor.pause(reactor.monotonic() + self._SNAG_SETTLE_TIME)
        after = self._buffer_reading(slot)
        self.logger.info(f"ACE load: {cur_lane.name} after back-off, buffer {after}")

    def _calibrate_bowden_inner(self, cur_lane: AFCLane, cur_hub: Any,
                                slot: int) -> Tuple[bool, str, float]:
        """
        A lane whose toolhead sensor is the unit's buffer has no sensor to
        feed up to, so its bowden is measured on the unit's encoder: feed
        until the extruder gears stop the filament (_feed_to_gears), unwind
        what was fed, and save both lengths. afc_bowden_length is set so a
        load's feed ends with the filament pressed against the gears, and
        afc_unload_bowden_length so an unload leaves the tip where a load
        starts. Any other lane calibrates to its toolhead sensor as usual.

        :param cur_lane: Lane to calibrate.
        :param cur_hub: Hub object the measured lengths are saved to.
        :param slot: 0-based ACE slot index for the lane.
        :return tuple: (success, message, afc_bowden_length).
        """
        buf = self._ram_buffer(cur_lane)
        if buf is None:
            return super()._calibrate_bowden_inner(cur_lane, cur_hub, slot)
        if cur_lane.get_toolhead_pre_sensor_state():
            return False, "Filament is already at the extruder, unload first", 0
        # The unit drives one slot at a time: a feed is not answered while
        # another slot runs feed assist.
        for other_slot in list(self._feed_assist_active):
            if other_slot != slot:
                self._stop_feed_assist(other_slot)
        max_distance = 6000
        self.logger.raw(f"Calibrating afc_bowden_length for {cur_lane.name} on its buffer "
                        f"and encoder (max {max_distance}mm)")
        contact, fed, reason = self._feed_to_gears(slot, buf, max_distance)
        ratio = self._unwind_measured(slot, fed)
        # The unit unwinds a little less than it is told: cover what that
        # left, so the tip is back where the feed started.
        self._unwind_measured(slot, fed * (ratio - 1.0))
        if reason:
            return False, f"{cur_lane.name} did not reach the extruder: {reason}", contact

        # A lane not staged at its hub is loaded with dist_hub added to both.
        offset = 0.0 if cur_lane.loaded_to_hub else cur_lane.dist_hub
        bowden = round(contact + CALIBRATE_PRESS + buf.approach_length - offset, 2)
        unload = round((fed - CALIBRATE_UNLOAD_TAKEUP) * ratio - offset, 2)
        old_bowden = getattr(cur_hub, "afc_bowden_length", 0)
        old_unload = getattr(cur_hub, "afc_unload_bowden_length", 0)
        cur_hub.afc_bowden_length = bowden
        cur_hub.afc_unload_bowden_length = unload
        self.afc.function.ConfigRewrite(cur_hub.fullname, "afc_bowden_length", bowden,
                                        f"\n afc_bowden_length: New: {bowden} Old: {old_bowden}")
        self.afc.function.ConfigRewrite(
            cur_hub.fullname, "afc_unload_bowden_length", unload,
            f"\n afc_unload_bowden_length: New: {unload} Old: {old_unload}")
        return (True, f"afc_bowden_length calibration: {bowden}mm (was {old_bowden}mm), "
                      f"afc_unload_bowden_length: {unload}mm (was {old_unload}mm)", bowden)

    def _feed_to_gears(self, slot: int, buf: Any, max_distance: float,
                       seen: Optional[Callable[[], bool]] = None) -> Tuple[float, float, str]:
        """
        Feed until the extruder gears stop the filament, then stop the feed.
        The filament has arrived when the slot's buffer is pressed forward
        and, for the buffer's still_seconds, the encoder counts less than
        half of what the motor feeds. An encoder that stops with the motor,
        or without the buffer pressed, is a feed the unit ended or a jam.

        :param slot: 0-based ACE slot index.
        :param buf: the lane's ACE buffer, for its poll and stillness settings
        :param max_distance: the longest feed to try, in mm
        :param seen: a check that also ends the feed once it is True, None
            to feed up to the gears
        :return tuple: (mm the unit had fed, by its own count, when the
            filament last moved freely, mm the encoder counted in all, '' or
            why the filament did not arrive)
        """
        from extras.AFC_ACE2_buffer import read_slot
        reactor = self.afc.reactor
        sample = read_slot(self, slot)
        if (sample is None
            or not sample["rest"]):
            return 0.0, 0.0, "its buffer is not at rest, unload the lane first"
        try:
            self._wait_for_ace_ready()
            self._ace.feed_filament(slot, max_distance, self.feed_speed)
        except Exception as e:
            return 0.0, 0.0, f"the feed did not start: {e}"
        length = 0.0
        contact = 0.0
        last_dec: Optional[float] = None
        still_since: Optional[float] = None
        slipped = False
        reason = ""
        deadline = reactor.monotonic() + 2.0 * max_distance / max(self.feed_speed, 1.0) + 15.0
        while True:
            now = reactor.monotonic()
            if now > deadline:
                reason = f"no arrival after {length:.0f}mm, the unit's buffer could not be read"
                break
            if (seen is not None
                and seen()):
                break
            sample = read_slot(self, slot)
            if sample is not None:
                dec = float(sample["decoder"])
                moved = sample["length"] - length
                length = sample["length"]
                if (last_dec is not None
                    and dec - last_dec <= max(buf.still_eps_mm, moved / 2.0)):
                    still_since = still_since if still_since is not None else now
                    slipped = slipped or moved / 2.0 > buf.still_eps_mm
                else:
                    still_since = None
                    slipped = False
                    contact = length
                last_dec = dec
                still_for = (now - still_since) if still_since is not None else 0.0
                if (slipped
                    and not sample["rest"]
                    and not sample["back"]
                    and still_for >= buf.still_seconds):
                    break
                if still_for >= buf.stall_seconds:
                    reason = f"the feed stopped after {length:.0f}mm"
                    break
            reactor.pause(reactor.monotonic() + buf.poll_interval)
        self._stop_feed_at_sensor(slot)
        sample = read_slot(self, slot)
        fed = float(sample["decoder"]) if sample is not None else (last_dec or 0.0)
        return contact, fed, reason

    def _unwind_measured(self, slot: int, distance: float) -> float:
        """
        Unwind what a calibration feed pushed out, and compare the command
        with what the encoder counted: the unit covers a little less than an
        unwind tells it to.

        :param slot: 0-based ACE slot index.
        :param distance: mm to unwind
        :return float: commanded mm per mm the encoder counted, 1.0 when that
            could not be measured
        """
        from extras.AFC_ACE2_buffer import read_slot
        if distance < 1.0:
            return 1.0
        self.logger.info(f"ACE calibrate: unwinding {distance:.0f}mm")
        try:
            self._wait_for_ace_ready()
            self._ace.unwind_filament(slot, distance, self.retract_speed)
            self._wait_for_feed_complete(slot, distance, self.retract_speed)
            self._wait_for_ace_ready(timeout=15.0)
        except Exception as e:
            self.logger.error(f"ACE calibrate: unwind failed: {e}")
            return 1.0
        sample = read_slot(self, slot)
        unwound = -float(sample["decoder"]) if sample is not None else 0.0
        ratio = distance / unwound if unwound > 0 else 1.0
        if (ratio < 0.9
            or ratio > 1.1):
            return 1.0
        return ratio

    def _settled_counts(self, slot: int) -> Optional[Dict[str, Any]]:
        """
        Read a slot's counts until its encoder stands still: the filament
        springs back a little after a stop.

        :param slot: 0-based ACE slot index.
        :return Optional[dict]: read_slot's values, None when the unit gives none
        """
        from extras.AFC_ACE2_buffer import read_slot
        reactor = self.afc.reactor
        sample = read_slot(self, slot)
        for _ in range(SETTLE_READS):
            reactor.pause(reactor.monotonic() + RUN_UNTIL_POLL)
            last, sample = sample, read_slot(self, slot)
            if (last is not None
                and sample is not None
                and last["decoder"] == sample["decoder"]):
                break
        return sample

    def _run_until(self, slot: int, distance: float, speed: float,
                   stop: Callable[[], bool] = lambda: False) -> Tuple[Optional[float], str]:
        """
        Run one feed or unwind and stop it once a check says so. The unit's
        encoder, not its motor, says how far the filament went.

        :param slot: 0-based ACE slot index.
        :param distance: Signed distance in mm; positive feeds, negative unwinds.
        :param speed: Speed of the move in mm/s.
        :param stop: Called while the move runs, True to stop it.
        :return tuple: (mm the filament went, negative when it was unwound and
            None when the unit could not say, '' or why the move did not run
            as asked)
        """
        from extras.AFC_ACE2_buffer import read_slot
        reactor = self.afc.reactor
        length = abs(distance)
        self._wait_for_ace_ready()
        sample = read_slot(self, slot)
        if sample is None:
            return 0.0, "the unit's encoder could not be read"
        # The unit counts each move from zero, so another count is this move's.
        before = sample["length"]
        reason = ""
        started = stopped = ran_out = False
        try:
            if distance > 0:
                self._ace.feed_filament(slot, length, speed)
            else:
                self._ace.unwind_filament(slot, length, speed)
        except Exception as e:
            reason = str(e)
        last_moving = reactor.monotonic()
        deadline = last_moving + 1.5 * length / min(max(speed, 1.0), FEED_SPEED_CEILING) + 15.0
        while not reason:
            if stop():
                stopped = True
                break
            now = reactor.monotonic()
            try:
                moving = self._slot_is_moving(self._ace.get_status(timeout=2.0), slot)
                started = started or moving
            except Exception:
                moving = True
            if moving:
                last_moving = now
            else:
                sample = read_slot(self, slot)
                if (sample is not None
                    and sample["length"] != before
                    and sample["length"] >= max(1.0, 0.9 * length - 5.0)):
                    ran_out = True
                    break
            # A move that never started, or that the unit gave up, shows no
            # motion for the unit's departure timeout.
            if (now > deadline
                or now - last_moving >= self.feed_departure_timeout):
                break
            reactor.pause(now + RUN_UNTIL_POLL)
        # Also for a refused move: its answer can get lost while the unit runs it.
        if not ran_out:
            self._stop_feed_at_sensor(slot)
        sample = self._settled_counts(slot)
        if sample is None:
            return None, reason or "the unit's encoder could not be read"
        if (not started
            and sample["length"] == before):
            return 0.0, reason or ("" if stopped else "the unit did not run it")
        moved = float(sample["decoder"])
        motor = sample["length"] if distance > 0 else -sample["length"]
        if (not reason
            and abs(moved - motor) > max(10.0, sample["length"] / 2.0)):
            reason = "the filament did not follow"
        return moved, reason

    def feed_to(self, lane: AFCLane, seen: Callable[[], bool], gcmd: AFCGcmd) -> bool:
        """
        Feed a lane in one move until a check sees its filament, stop it
        there, and unwind what the encoder counted, so the tip is back where
        it started. The feed also ends where a load's would: at the lane's
        toolhead sensor, or at the extruder gears for a lane whose toolhead
        sensor is the unit's buffer.

        :param lane: a lane with filament in its slot that is not loaded
        :param seen: called while the lane feeds, True once its filament was seen
        :param gcmd: command context, unused here but accepted for interface parity
        :return bool: True when the check saw the filament
        """
        if (not self._ace
            or not self._ace.connected):
            self.logger.warning(f"ACE {self.name}: not connected, {lane.name} is not fed")
            return False
        slot = self._get_slot(lane.name)
        distance = lane.dist_hub + FEED_TO_PAST
        if lane.hub_obj is not None:
            distance += lane.hub_obj.afc_bowden_length
        buf = self._ram_buffer(lane)
        with self._operation():
            # The unit drives one slot at a time: a feed is not answered while
            # another slot runs feed assist.
            for other_slot in list(self._feed_assist_active):
                if other_slot != slot:
                    self._stop_feed_assist(other_slot)
            if buf is not None:
                _contact, fed, reason = self._feed_to_gears(slot, buf, distance, seen)
            else:
                fed, reason = self._feed_to_sensor(slot, lane, distance, seen)
            found = bool(seen())
            if reason:
                self.logger.warning(f"ACE {self.name}: feed of {lane.name} to a sensor: {reason}")
            ratio = self._unwind_measured(slot, fed)
            # The unit unwinds a little less than it is told: cover what that
            # left, so the tip is back where the feed started.
            self._unwind_measured(slot, fed * (ratio - 1.0))
        return found

    def _feed_to_sensor(self, slot: int, lane: AFCLane, max_distance: float,
                        seen: Callable[[], bool]) -> Tuple[float, str]:
        """
        Feed until a check sees the filament or the lane's toolhead sensor
        reads it, then stop the feed.

        :param slot: 0-based ACE slot index.
        :param lane: the lane that is fed, which has a toolhead sensor
        :param max_distance: the longest feed to try, in mm
        :param seen: called while the lane feeds, True once its filament was seen
        :return tuple: (mm the encoder counted, '' or why the feed did not run
            as asked)
        """
        fed, reason = self._run_until(slot, max_distance, self.feed_speed,
                                      lambda: self._fed_far_enough(lane, seen))
        return fed or 0.0, reason

    @staticmethod
    def _fed_far_enough(lane: AFCLane, seen: Callable[[], bool]) -> bool:
        """
        Whether a feed that looks for a lane's filament can stop: a check saw
        it, or the lane's toolhead sensor reads it, where a load stops too.

        :param lane: the lane that is fed
        :param seen: the check, True once the lane's filament was seen
        :return bool: True to stop the feed
        """
        return (bool(seen())
                or bool(lane.get_toolhead_pre_sensor_state()))

    cmd_AFC_ACE_IDENTIFY_help = "Blink an ACE 2's lane LEDs to show which unit it is"
    def cmd_AFC_ACE_IDENTIFY(self, gcmd: GCodeCommand) -> None:
        """
        Blink the four lane LEDs of this ACE 2 for about 6 seconds, to tell
        which physical unit a config name belongs to. Only the LEDs change;
        no motor, dryer or slot setting is touched.

        Usage
        -------
        `AFC_ACE_IDENTIFY UNIT=<unit>`

        Example
        -------
        ```
        AFC_ACE_IDENTIFY UNIT=Ace2_1
        ```
        """
        if (not self._ace
            or not self._ace.connected):
            gcmd.respond_info("ACE not connected")
            return
        try:
            self._ace.send_command("flash_led")
            gcmd.respond_info(f"{self.name}: blinking its lane LEDs")
        except Exception as e:
            gcmd.respond_info(f"Error blinking {self.name}: {e}")

    # ACE2 slot states that mean the encoder/odometer disagrees with the
    # commanded motor move, a real upstream jam, tangle, slip, or motor fault.
    # The unit's OdometerTimer task derives these, so they are hardware-accurate.
    _ENCODER_JAM_STATES = ('stuck_error', 'tangled_error', 'assist_error', 'motor_error')

    def _check_stuck(self, result: Dict[str, Any]) -> None:
        """
        ACE2 stuck/tangle detection from the firmware odometer verdict.

        The ACE2 carries a filament encoder; its OdometerTimer task compares the
        commanded motor steps against the measured encoder movement and reports a
        per-slot error state (stuck/tangled/assist/motor error) when they
        diverge. That is a true mechanical-jam signal, so we react to it directly
        instead of inferring a jam from how long feed-assist has run (the V1
        `_check_stuck` heuristic, which this overrides). Gated to the active
        assist lane's slot, the one being driven during a print, so an idle
        slot's stale error can never pause a healthy print. The caller skips this
        during load/unload (`_operation_active`), where feed/rollback errors
        are part of normal operation.

        :param result: Decoded GET_STATUS dict with a per-slot `slots` list.
        """
        if not self._stuck_detection:
            return
        if (not self.afc.function.in_print()
            or self.afc.function.is_paused()):
            self._stuck_tripped = False
            return
        name = self._active_assist_lane()
        if name is None:
            self._stuck_tripped = False
            return
        slot = self._slot_map.get(name)
        slots = result.get("slots")
        if (slot is None
            or not isinstance(slots, list)
            or slot >= len(slots)
            or not isinstance(slots[slot], dict)):
            return
        state = slots[slot].get("slot_status")
        if state not in self._ENCODER_JAM_STATES:
            self._stuck_tripped = False
            return
        if self._stuck_tripped:
            return
        self._stuck_tripped = True
        self.afc.reactor.register_callback(
            lambda et, n=name, s=slot, st=state: self._handle_encoder_jam(n, s, st))

    def _handle_encoder_jam(self, name: str, slot: int, state: str) -> None:
        """
        Stop assist on the jammed slot and pause the print (deferred from
        `_check_stuck`) for an ACE2 firmware-reported encoder jam.

        :param name: Lane name whose slot reported the jam.
        :param slot: ACE2 slot index for that lane.
        :param state: The firmware slot_status that tripped (e.g. `stuck_error`).
        """
        try:
            self._stop_feed_assist(slot)
        except Exception:
            pass
        pretty = {'stuck_error': 'stuck spool (encoder saw no movement while feeding)',
                  'tangled_error': 'tangled spool',
                  'assist_error': 'feed-assist slip (encoder fell behind the motor)',
                  'motor_error': 'motor error'}.get(state, state)
        msg = (f"ACE2 {self.name} lane {name}: {pretty}. The unit's filament encoder reports "
               "the spool is not moving with the motor, likely a jam or tangle at "
               "the unit. Clear the snag, then resume. Run AFC_ACE_STUCK_SPOOL_DETECTION "
               "ENABLE=0 to disable this check.")
        try:
            self.afc.error.AFC_error(msg, pause=True, gcmd="callback")
        except Exception:
            self.logger.error(msg)
            self.afc.run_script("PAUSE", gcmd="callback")

    def _make_connection(self, reactor: Reactor, serial_port: str, logger: logging.Logger,
                         baud_rate: int) -> ACE2Connection:
        """
        Create the V2 transport used in place of the V1 ACE connection.

        :param reactor: Klipper reactor for scheduling I/O.
        :param serial_port: Serial device path for the ACE 2 Pro.
        :param logger: Logger passed to the connection.
        :param baud_rate: Serial baud rate.
        :return ACE2Connection: A configured :class:`ACE2Connection` instance.
        """
        return ACE2Connection(reactor=reactor, serial_port=serial_port, logger=logger,
                              baud_rate=baud_rate, ace_index=self.ace_index, ace_uid=self.ace_uid,
                              debug=self.debug)

    def _reader_sibling_slot(self, slot: int) -> Optional[int]:
        """
        ACE 2 Pro has 2 MFRC522 readers, each covering a slot pair (0/1 -> r0,
        2/3 -> r1). The paired slot shares the reader, so a static read of one can
        return the other's tag, used to skip ambiguous startup RFID reads.

        :param slot: 0-based slot index
        :return Optional[int]: the slot sharing this slot's reader, or None
        """
        sib = int(slot) ^ 1
        return sib if 0 <= sib < self.SLOTS_PER_UNIT else None


def load_config_prefix(config: ConfigWrapper) -> afcACE2:
    """
    Klipper entry point that instantiates the ACE 2 Pro unit.

    :param config: ConfigWrapper for the unit section.
    :return afcACE2: A new :class:`afcACE2` instance.
    """
    return afcACE2(config)
