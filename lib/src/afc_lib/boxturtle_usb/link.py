# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.

"""
The serial (or BridgeHub tcp://) link to a BoxTurtle USB board.
"""

from __future__ import annotations

import errno
import fcntl
import glob
import json
import os
import select
import socket
import termios
from typing import Any, Callable, Dict, Optional, TYPE_CHECKING

from afc_lib.hub.link import (AUTH_REPLY_TIME, GREETING_TIME, HubLinkError, TCP_SCHEME,
                              hub_answer, hub_verdict, is_auth, parse_tcp)
from afc_lib.boxturtle_usb.protocol import LINE_MAX, PORT_GLOB, PROTO, encode_line

if TYPE_CHECKING:
    from reactor import ReactorCompletion
    from extras.AFC_BoxTurtleUSB import afcBoxTurtleUSB


class TurtleLink:
    """
    The USB link: opens the board's tty (or connects to a raw TCP serial server) without blocking,
    reads JSON lines in a reactor fd handler, matches replies to requests by id, and keeps the
    board's link-loss timer fed with pings.
    """
    PROTO = PROTO
    PING_TIME = 0.5
    RX_TIMEOUT = 3.0
    # A BridgeHub's greeting and its answer to a key (afc_lib.hub.link).
    GREETING_TIME = GREETING_TIME
    AUTH_REPLY_TIME = AUTH_REPLY_TIME
    CONNECT_POLL_TIME = 0.05
    RETRY_TIME = 2.0
    FAST_RETRY_TIME = 0.1
    FAST_RETRY_WINDOW = 10.0

    def __init__(self, unit: "afcBoxTurtleUSB", port: str, uid: Optional[str]) -> None:
        """
        :param unit: The unit that owns this link
        :param port: tty path, "auto" to find the board by its USB name, or tcp://<ip>:<port> for a
        board on a raw TCP serial server
        :param uid: Chip serial to pick one board when several are plugged in
        """
        self.unit = unit
        self.reactor = unit.reactor
        self.logger = unit.logger
        self.port_cfg = port
        self.uid = uid
        self.fd: Optional[int] = None
        self.sock: Optional[socket.socket] = None
        self.connecting = False
        self.fd_handle = None
        self.port: Optional[str] = None
        self.connected = False
        self.info: Dict[str, Any] = {}
        self.last_error = ""
        # The board waited in its bootloader when it was last looked for.
        self.bootloader = False
        self._rx = b""
        self._tx = b""
        self._next_id = 1
        self._pending: Dict[int, Any] = {}
        self._waiters: list = []
        self._last_rx = 0.0
        self._dropped_at: Optional[float] = None
        # A BridgeHub's auth lines, the handshake waiting for one, and whether a tcp_key with no hub
        # to take it was logged.
        self._auth_lines: list = []
        self._auth_wait = None
        self._key_unused_logged = False
        self.timer = self.reactor.register_timer(self._timer_cb)

    def start(self) -> None:
        """
        Starts trying to reach the board.
        """
        self.reactor.update_timer(self.timer, self.reactor.NOW)

    def stop(self) -> None:
        """
        Closes the link for good (Klipper shutting down).
        """
        self.reactor.update_timer(self.timer, self.reactor.NEVER)
        self.close("klipper stopping", notify=False)

    def find_port(self) -> Optional[str]:
        """
        Finds the board's tty.

        :return str: The tty path (or the tcp:// address, which is always tried), or None when the
        board is not plugged in
        """
        if self.port_cfg.startswith(TCP_SCHEME):
            return self.port_cfg
        if self.port_cfg != "auto":
            return self.port_cfg if os.path.exists(self.port_cfg) else None
        ports = sorted(glob.glob(PORT_GLOB))
        if self.uid:
            ports = [p for p in ports if self.uid in p]
        return self.unit.pick_port(ports)

    def _timer_cb(self, eventtime: float) -> float:
        """
        Opens the port when the board shows up, pings it while connected and drops a link that went
        quiet.

        :param eventtime: Reactor time
        :return float: Next wake time
        """
        if self.fd is None:
            port = self.find_port()
            if port is not None:
                self.open(port)
            self.bootloader = (self.fd is None
                               and self.unit.in_bootloader())
            if self.connecting:
                return eventtime + self.CONNECT_POLL_TIME
            return eventtime + self.retry_time(eventtime)
        if self.connecting:
            if self._connect_pending(eventtime):
                return eventtime + self.CONNECT_POLL_TIME
            if self.fd is None:
                return eventtime + self.retry_time(eventtime)
            return eventtime + self.PING_TIME
        if eventtime - self._last_rx > self.RX_TIMEOUT:
            self.close("no reply for 3 s")
            return eventtime + self.retry_time(eventtime)
        if self.connected:
            self.send("ping")
        return eventtime + self.PING_TIME

    def retry_time(self, eventtime: float) -> float:
        """
        How long until the next look for the board.

        :param eventtime: Reactor time
        :return float: FAST_RETRY_TIME for a while after a drop, else RETRY_TIME
        """
        if (self._dropped_at is not None
                and eventtime - self._dropped_at < self.FAST_RETRY_WINDOW):
            return self.FAST_RETRY_TIME
        return self.RETRY_TIME

    def open(self, port: str) -> bool:
        """
        Opens the tty raw, non-blocking and exclusive (TIOCEXCL, so other programs that probe serial
        ports can't steal replies), then starts the handshake.

        :param port: tty path, or tcp://<ip>:<port>
        :return bool: True when the port opened (or the connect started)
        """
        if port.startswith(TCP_SCHEME):
            return self._open_tcp(port)
        try:
            fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except OSError as e:
            self._warn_once(f"{self.unit.name}: cannot open {port}: {e}")
            return False
        try:
            fcntl.ioctl(fd, termios.TIOCEXCL)
            attrs = termios.tcgetattr(fd)
            attrs[0] = 0
            attrs[1] = 0
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] = 0
            # Any speed but 1200, which asks the board into its bootloader.
            attrs[4] = attrs[5] = termios.B115200
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
        except (OSError, termios.error) as e:
            os.close(fd)
            msg = f"{self.unit.name}: cannot set up {port}: {e}"
            self.logger.warning(msg)
            self.last_error = msg
            return False
        self._attach(fd, port)
        self.reactor.register_callback(self._handshake)
        return True

    def _open_tcp(self, port: str) -> bool:
        """
        Starts a non-blocking connect to a raw TCP serial server (ser2net in raw mode, or a USB host
        box that serves the board's bytes as they are); the timer finishes it and starts the
        handshake.

        :param port: tcp://<ip>:<port>
        :return bool: True when the connect started
        """
        host, number = parse_tcp(port)
        family = socket.AF_INET6 if ":" in host else socket.AF_INET
        try:
            sock = socket.socket(family, socket.SOCK_STREAM)
        except OSError as e:
            self._warn_once(f"{self.unit.name}: cannot open {port}: {e}")
            return False
        sock.setblocking(False)
        # Short JSON lines: send each one now, not when a segment fills.
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        err = sock.connect_ex((host, number))
        if err not in (0, errno.EINPROGRESS):
            sock.close()
            self._warn_once(f"{self.unit.name}: cannot connect to {port}: "
                            f"{os.strerror(err)}")
            return False
        self.sock = sock
        self.connecting = True
        self._attach(sock.fileno(), port)
        return True

    def _connect_pending(self, eventtime: float) -> bool:
        """
        Checks a TCP connect in progress.

        :param eventtime: Reactor time
        :return bool: True while the connect is still in progress
        """
        if not select.select([], [self.fd], [], 0)[1]:
            if eventtime - self._last_rx > self.RX_TIMEOUT:
                self.close("connect timed out")
                return False
            return True
        err = self.sock.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR)
        if err:
            self.close(f"cannot connect: {os.strerror(err)}")
            return False
        self.connecting = False
        self._last_rx = eventtime
        self.reactor.register_callback(self._handshake)
        return False

    def _attach(self, fd: int, port: str) -> None:
        """
        Takes an opened port into use and starts reading it.

        :param fd: File descriptor of the tty or socket
        :param port: What was opened, for the log
        """
        self.fd = fd
        self.port = port
        self._rx = self._tx = b""
        self._auth_lines = []
        self._last_rx = self.reactor.monotonic()
        self.fd_handle = self.reactor.register_fd(fd, self._read_cb)

    def _warn_once(self, msg: str) -> None:
        """
        Logs a warning unless it is the last one logged, so a board that stays away doesn't fill the
        log.

        :param msg: The warning
        """
        if msg != self.last_error:
            self.logger.warning(msg)
            self.last_error = msg

    def _handshake(self, eventtime: float) -> None:
        """
        Passes a BridgeHub's link key check (TCP only), ends any half line in the board's buffer,
        asks for info and checks the protocol, then lets the unit push its settings.

        :param eventtime: Reactor time
        """
        if (self.sock is not None
            and not self._hub_auth()):
            return
        self._write(b"\n")
        reply = self.request("info", timeout=2.0)
        if not reply.get("ok"):
            self.close(f"no answer to info ({reply.get('err')})")
            return
        if reply.get("proto") != self.PROTO:
            msg = (f"{self.unit.name}: board at {self.port} speaks "
                   f"{reply.get('proto')}, not {self.PROTO}; flash the matching firmware")
            self.close(msg)
            return
        self.info = reply
        self.connected = True
        self.last_error = ""
        if not self.unit.handle_link_up(reply):
            self.close("settings were refused")

    def _auth_line(self, timeout: float) -> Optional[Dict[str, Any]]:
        """
        Waits for the hub's next auth line.

        :param timeout: Seconds to wait
        :return dict: The line, or None on timeout or a closed link
        """
        if (not self._auth_lines
            and self.fd is not None):
            self._auth_wait = self.reactor.completion()
            self._auth_wait.wait(self.reactor.monotonic() + timeout, None)
            self._auth_wait = None
        return self._auth_lines.pop(0) if self._auth_lines else None

    def _hub_auth(self) -> bool:
        """
        A BridgeHub greets each connection before any of the unit's bytes (see afc_lib.hub.link): a
        challenge is answered with this unit's key, an open hub is claimed with it (made and saved
        the first time).

        :return bool: False when the link was closed
        """
        name = self.unit.name
        greeting = self._auth_line(self.GREETING_TIME)
        if self.fd is None:
            return False
        if greeting is None:
            if (self.unit.tcp_key
                and not self._key_unused_logged):
                self.logger.warning(f"{name}: {self.port} asked for no link key, "
                                    f"so tcp_key is not used")
                self._key_unused_logged = True
            return True
        try:
            line, claimed = hub_answer(greeting, self.unit.link_key)
        except HubLinkError as e:
            self.close(str(e))
            return False
        self._write(line)
        reply = self._auth_line(self.AUTH_REPLY_TIME)
        if self.fd is None:
            return False
        try:
            hub_verdict(reply)
        except HubLinkError as e:
            self.close(str(e))
            return False
        if claimed:
            self.logger.info(f"{name}: link key stored on the hub at {self.port}")
        return True

    def close(self, reason: str, notify: bool = True) -> None:
        """
        Closes the port and fails everything still waiting on the board.

        :param reason: Why, for the log
        :param notify: False to skip telling the unit (shutdown)
        """
        if self.fd is None:
            return
        was_connected = self.connected
        if (notify
            and reason != self.last_error):
            self.logger.warning(f"{self.unit.name}: closed {self.port}: {reason}")
        self.last_error = reason
        if self.fd_handle is not None:
            self.reactor.unregister_fd(self.fd_handle)
            self.fd_handle = None
        try:
            if self.sock is not None:
                self.sock.close()
            else:
                os.close(self.fd)
        except OSError:
            pass
        self.fd = None
        self.sock = None
        self.connecting = False
        self.connected = False
        if self._auth_wait is not None:
            self._auth_wait.complete(None)
        for completion in self._pending.values():
            completion.complete({"ok": False, "err": "disconnected"})
        self._pending = {}
        waiters, self._waiters = self._waiters, []
        for _, completion in waiters:
            completion.complete({"ev": "link_down"})
        if (notify
            and was_connected):
            # Look for the board again at once.
            self._dropped_at = self.reactor.monotonic()
            self.reactor.update_timer(self.timer, self.reactor.NOW)
        if notify:
            self.unit.handle_link_down(reason, was_connected)

    def _read_cb(self, eventtime: float) -> None:
        """
        Reactor fd handler; never blocks.

        :param eventtime: Reactor time
        """
        if self.connecting:
            self._connect_pending(eventtime)
            return
        try:
            if not select.select([self.fd], [], [], 0)[0]:
                return
            data = os.read(self.fd, 4096)
        except BlockingIOError:
            return
        except OSError as e:
            self.close(f"read failed: {e}")
            return
        if not data:
            self.close("port closed")
            return
        self._last_rx = eventtime
        self._rx += data
        while b"\n" in self._rx:
            line, self._rx = self._rx.split(b"\n", 1)
            self._handle_line(line.strip(), eventtime)
        if len(self._rx) > 4096:
            self._rx = b""
        if self._tx:
            self._write(b"")

    def _handle_line(self, line: bytes, eventtime: float) -> None:
        """
        Routes one line from the board: replies to their request, events to any waiter and then to
        the unit.

        :param line: One line without its newline
        :param eventtime: Reactor time
        """
        if not line.startswith(b"{"):
            return
        try:
            msg = json.loads(line)
        except ValueError:
            return
        if is_auth(msg):
            # A BridgeHub's link key exchange (see _hub_auth).
            self._auth_lines.append(msg)
            if self._auth_wait is not None:
                self._auth_wait.complete(msg)
            return
        if "ev" in msg:
            for waiter in list(self._waiters):
                predicate, completion = waiter
                if predicate(msg):
                    self._waiters.remove(waiter)
                    completion.complete(msg)
            self.unit.handle_event(msg, eventtime)
            return
        completion = self._pending.pop(msg.get("id"), None)
        if completion is not None:
            completion.complete(msg)

    def _write(self, data: bytes) -> None:
        """
        Writes to the tty, keeping what the kernel didn't take for later.

        :param data: Bytes to add to the outgoing buffer
        """
        if self.fd is None:
            return
        self._tx += data
        try:
            while self._tx:
                count = os.write(self.fd, self._tx)
                self._tx = self._tx[count:]
        except BlockingIOError:
            pass
        except OSError as e:
            self.close(f"write failed: {e}")

    def send(self, cmd: str, **fields: Any) -> None:
        """
        Sends a request without waiting for its reply.

        :param cmd: Firmware command
        :param fields: Command fields
        """
        if self.fd is None:
            return
        rid = self._next_id
        self._next_id += 1
        line = encode_line({"id": rid, "cmd": cmd, **fields})
        if self._too_long(cmd, line):
            return
        self._write(line)

    def _too_long(self, cmd: str, line: bytes) -> bool:
        """
        The board drops a line over LINE_MAX, so it is never sent.

        :param cmd: Firmware command
        :param line: The encoded line
        :return bool: True when the line is too long (logged)
        """
        if len(line) <= LINE_MAX:
            return False
        self.logger.error(f"{self.unit.name}: {cmd} line is {len(line)} bytes, "
                          f"over the board's {LINE_MAX}; not sent")
        return True

    def request(self, cmd: str, timeout: float = 1.0, **fields: Any) -> Dict[str, Any]:
        """
        Sends a request and waits for its reply.

        :param cmd: Firmware command
        :param timeout: Seconds to wait for the reply
        :param fields: Command fields
        :return dict: The reply, or {"ok": False, "err": ...}
        """
        if self.fd is None:
            return {"ok": False, "err": "not connected"}
        rid = self._next_id
        self._next_id += 1
        line = encode_line({"id": rid, "cmd": cmd, **fields})
        if self._too_long(cmd, line):
            return {"ok": False, "err": "line too long"}
        completion = self.reactor.completion()
        self._pending[rid] = completion
        self._write(line)
        reply = completion.wait(self.reactor.monotonic() + timeout, None)
        self._pending.pop(rid, None)
        if reply is None:
            return {"ok": False, "err": "timeout"}
        return reply

    def wait_up(self, timeout: float) -> bool:
        """
        Waits for the link to be up (handshake done), such as after a drop.

        :param timeout: Seconds to wait
        :return bool: True when connected
        """
        end = self.reactor.monotonic() + timeout
        while not self.connected:
            now = self.reactor.monotonic()
            if now >= end:
                return False
            self.reactor.pause(now + 0.05)
        return True

    def expect(self, predicate: Callable[[Dict[str, Any]], bool]) -> ReactorCompletion:
        """
        Registers a wait for an event before the request that causes it is sent, so a fast event
        can't slip past.

        :param predicate: Returns True for the event to wait for
        :return ReactorCompletion: Completion that gets the event, or {"ev": "link_down"}
        """
        completion = self.reactor.completion()
        if self.fd is None:
            completion.complete({"ev": "link_down"})
        else:
            self._waiters.append((predicate, completion))
        return completion

    def wait(self, completion: ReactorCompletion, timeout: float) -> Optional[Dict[str, Any]]:
        """
        Waits for an event registered with expect.

        :param completion: From expect
        :param timeout: Seconds to wait
        :return dict: The event, or None on timeout
        """
        msg = completion.wait(self.reactor.monotonic() + timeout, None)
        if msg is None:
            self._waiters = [w for w in self._waiters if w[1] is not completion]
        return msg
