# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.

# This file include code inspired/modified from OpenAms Project.
# https://github.com/OpenAMSOrg/klipper_openams
# Originally authored by JR Lomas(aka KnightRadiant) and licensed under the MIT license
# Full license text available at: https://mit-license.org/

# This code was updated and contributed by lindnjoe(aka J0eB0l)

"""
Follower motor controller for OpenAMS units.
"""

from __future__ import annotations

from typing import Any, Callable, Dict, Optional, Tuple, TYPE_CHECKING

if TYPE_CHECKING:
    from afc_lib.utils import AFC_logger
    from extras.AFC_OAMS import AFC_OAMS
    from reactor import SelectReactor as Reactor


class FollowerState:
    """Track follower motor state for a single OAMS unit."""
    def __init__(self) -> None:
        """
        Initialize follower tracking with no last-sent command.
        """
        self.coasting   = False
        # (enable, direction) to avoid redundant MCU commands
        self.last_state: Optional[Tuple[int, int]] = None


class FollowerController:
    """
    Controls OAMS follower motors, LED errors, and rate-limited MCU commands.

    Created and owned by AFC_OpenAMS. Operates on OAMS hardware objects
    directly: no AFC policy decisions, just hardware control.
    """

    def __init__(
        self, oams_dict: Dict[str, AFC_OAMS], reactor: Reactor, logger: AFC_logger
    ) -> None:
        """
        Initialize follower/LED/MCU-command tracking state for all OAMS units.

        :param oams_dict: Dict of OAMS hardware objects keyed by name
        :param reactor: Klipper reactor for timers
        :param logger: AFC logger instance
        """
        self.oams: Dict[str, AFC_OAMS] = oams_dict
        self.reactor: Reactor = reactor
        self.logger: AFC_logger = logger
        self.follower_state: Dict[str, FollowerState] = {}
        self._mcu_command_queue: Dict[str, list] = {}
        self._mcu_command_in_flight: Dict[str, bool] = {}
        self._mcu_command_poll_timers: Dict[str, Any] = {}
        self._led_error_state: Dict[str, int] = {}

    def get_follower_state(self, oams_name: str) -> FollowerState:
        """
        Get or create follower state tracking for an OAMS unit.

        :param oams_name: OAMS hardware name.
        :return FollowerState: the (possibly newly created) state record.
        """
        if oams_name not in self.follower_state:
            self.follower_state[oams_name] = FollowerState()
        return self.follower_state[oams_name]

    def is_mcu_ready(self, oams: Optional[AFC_OAMS]) -> bool:
        """
        Check if OAMS MCU is ready for commands.

        :param oams: OAMS hardware object.
        :return bool: True if its MCU is connected and not shut down.
        """
        if oams is None:
            return False
        try:
            mcu = getattr(oams, 'mcu', None)
            if mcu is None:
                return False
            if hasattr(mcu, 'is_shutdown'):
                return not mcu.is_shutdown()
            if hasattr(mcu, 'get_last_clock'):
                last_clock = mcu.get_last_clock()
                return last_clock is not None and last_clock > 0
            return True
        except Exception:
            return False

    # Follower motor control

    def enable_follower(
        self, fps_state: Optional[Any], oams: Optional[AFC_OAMS], direction: int,
        context: str, force: bool = False
    ) -> None:
        """
        Enable follower motor in the given direction.

        :param fps_state: FPS state (unused; kept for interface symmetry).
        :param oams: OAMS hardware object to drive.
        :param direction: 0 or 1 (defaults to 1 if out of range).
        :param context: short description logged with the command.
        :param force: send even if the state appears unchanged.
        """
        if oams is None:
            return
        direction = direction if direction in (0, 1) else 1
        oams_name = getattr(oams, 'name', None)
        if oams_name:
            self._set_follower_if_changed(oams_name, oams, 1, direction, context, force=force)

    def set_follower_state(
        self, fps_state: Optional[Any], oams: Optional[AFC_OAMS], enable: int, direction: int,
        context: str, force: bool = False
    ) -> None:
        """
        Set follower state directly.

        :param fps_state: FPS state (unused; kept for interface symmetry).
        :param oams: OAMS hardware object to drive.
        :param enable: enable flag for the follower motor.
        :param direction: 0 or 1 (defaults to 1 if out of range).
        :param context: short description logged with the command.
        :param force: send even if the state appears unchanged.
        """
        if oams is None:
            return
        oams_name = getattr(oams, 'name', None)
        if not oams_name:
            return
        direction = direction if direction in (0, 1) else 1
        self._set_follower_if_changed(oams_name, oams, enable, direction, context, force=force)

    def _set_follower_if_changed(
        self, oams_name: str, oams: AFC_OAMS, enable: int, direction: int,
        context: str, force: bool = False
    ) -> None:
        """
        Send follower MCU command only if state changed (or force=True).

        :param oams_name: OAMS hardware name (state key).
        :param oams: OAMS hardware object to drive.
        :param enable: enable flag for the follower motor.
        :param direction: follower direction.
        :param context: short description logged with the command.
        :param force: send even if the (enable, direction) state is unchanged.
        """
        state = self.get_follower_state(oams_name)
        new_state = (enable, direction)

        if (not force
            and state.last_state == new_state):
            return

        self.logger.debug(
            f"Follower command for {oams_name}: enable={enable} direction={direction} "
            f"context={context or 'no context'} forced={force}")

        try:
            oams.set_oams_follower(enable, direction)
            state.last_state = new_state
            word = "enabled" if enable else "disabled"
            self.logger.debug(f"Follower {word} for {oams_name} ({context})")
        except Exception as e:
            self.logger.error(f"Failed to set follower on {oams_name}: {e}")

    # LED error control

    def set_led_error_if_changed(
        self, oams: AFC_OAMS, oams_name: str, spool_idx: int, error_state: int, context: str = ""
    ) -> None:
        """
        Set LED error state on hardware, deduplicating repeated calls.

        :param oams: OAMS hardware object.
        :param oams_name: OAMS hardware name (dedup key prefix).
        :param spool_idx: spool/bay index whose LED is affected.
        :param error_state: target error state to set.
        :param context: short description logged with the command.
        """
        key = f"{oams_name}_{spool_idx}"
        current = self._led_error_state.get(key)
        if current == error_state:
            return
        self._led_error_state[key] = error_state
        try:
            self.rate_limited_mcu_command(oams_name, oams.set_led_error, spool_idx, error_state)
            self.logger.debug(
                f"LED error {'set' if error_state else 'cleared'} for {oams_name} "
                f"spool {spool_idx} ({context})")
        except Exception as e:
            self.logger.error(f"Failed to set LED error on {oams_name}: {e}")

    def clear_error_led(
        self, oams: AFC_OAMS, oams_name: str, spool_idx: int, context: str = ""
    ) -> None:
        """
        Clear LED error state.

        :param oams: OAMS hardware object.
        :param oams_name: OAMS hardware name.
        :param spool_idx: spool/bay index whose LED is cleared.
        :param context: short description logged with the command.
        """
        self.set_led_error_if_changed(oams, oams_name, spool_idx, 0, context)

    # Rate-limited MCU command queue

    def rate_limited_mcu_command(
        self, oams_name: str, command_fn: Callable, *args: Any, **kwargs: Any
    ) -> None:
        """
        Queue an MCU command with completion-aware rate limiting.

        :param oams_name: OAMS hardware name (queue key).
        :param command_fn: callable to invoke on the MCU.
        :param args: positional arguments forwarded to `command_fn`.
        :param kwargs: keyword arguments forwarded to `command_fn`.
        """
        oams = self.oams.get(oams_name)
        if (oams is None
            or not self.is_mcu_ready(oams)):
            return

        if oams_name not in self._mcu_command_queue:
            self._mcu_command_queue[oams_name] = []
            self._mcu_command_in_flight[oams_name] = False

        self._mcu_command_queue[oams_name].append((command_fn, args, kwargs))
        self._process_mcu_command_queue(oams_name)

    def _process_mcu_command_queue(self, oams_name: str) -> None:
        """
        Process queued MCU commands, one at a time.
        Defers while a command is in flight or the OAMS reports a busy
        `action_status`, retrying via a short reactor timer.

        :param oams_name: OAMS hardware name whose queue is processed.
        """
        oams = self.oams.get(oams_name)
        if oams is None:
            return
        if self._mcu_command_in_flight.get(oams_name, False):
            return

        queue = self._mcu_command_queue.get(oams_name, [])
        if not queue:
            return

        if getattr(oams, "action_status", None) is not None:
            def _retry(eventtime: float) -> float:
                """
                Timer callback: re-attempt the queue once the OAMS is no longer busy.

                :param eventtime: reactor time the timer fired.
                :return: `reactor.NEVER` (one-shot timer).
                """
                self._mcu_command_in_flight[oams_name] = False
                self._process_mcu_command_queue(oams_name)
                return self.reactor.NEVER

            if oams_name in self._mcu_command_poll_timers:
                try:
                    self.reactor.unregister_timer(self._mcu_command_poll_timers[oams_name])
                except Exception:
                    pass
            self._mcu_command_poll_timers[oams_name] = self.reactor.register_timer(
                _retry, self.reactor.NOW + 0.1)
            return

        command_fn, args, kwargs = queue.pop(0)
        self._mcu_command_in_flight[oams_name] = True
        try:
            command_fn(*args, **kwargs)
        except Exception as e:
            self.logger.error(f"MCU command failed for {oams_name}: {e}")

        def _done(eventtime: float) -> float:
            """
            Timer callback: mark the command complete and process the next one.

            :param eventtime: reactor time the timer fired.
            :return: `reactor.NEVER` (one-shot timer).
            """
            self._mcu_command_in_flight[oams_name] = False
            self._process_mcu_command_queue(oams_name)
            return self.reactor.NEVER
        self.reactor.register_timer(_done, self.reactor.NOW + 0.05)

    def cleanup(self) -> None:
        """
        Clean up timers on disconnect.
        """
        for oams_name, timer in list(self._mcu_command_poll_timers.items()):
            try:
                self.reactor.unregister_timer(timer)
            except Exception:
                pass
        self._mcu_command_poll_timers.clear()
        self._mcu_command_queue.clear()
        self._mcu_command_in_flight.clear()
