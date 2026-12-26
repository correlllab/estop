#!/usr/bin/env python3
import glob
import importlib
import os
import time
from dataclasses import dataclass
from typing import Callable, Optional

try:
    serial = importlib.import_module("serial")
    SerialException = getattr(serial, "SerialException", Exception)
except Exception:
    serial = None
    SerialException = Exception

try:
    list_ports = importlib.import_module("serial.tools.list_ports")
except Exception:
    list_ports = None

# USB vendor and product of the Arduino UNO
ARDUINO_UNO = (0x2341, 0x0043)


def _usb_id(vid: Optional[int], pid: Optional[int]) -> str:
    """Return a USB vendor and product number as the parameters take them, "any" for one not asked for."""
    return ":".join("any" if part is None or part < 0 else str(part) for part in (vid, pid))


MAX_LINE = 200   # bytes: more without a line's end is garbage, of which only the last are kept


def parse_estop_line(line: str) -> Optional[bool]:
    if line.startswith("ESTOP,"):
        value = line.split(",", 1)[1].strip()
        if value == "1":
            return True
        if value == "0":
            return False
        return None

    upper = line.upper()
    if "E-STOP TRIGGERED" in upper:
        return True
    if "E-STOP CLEAR" in upper or "E-STOP RELEASED" in upper:
        return False
    return None


@dataclass
class EstopSerialConfig:
    serial_port: str = ""
    serial_port_candidates: list = None
    serial_number: str = ""
    # An Arduino UNO's, which the box is; -1: any
    usb_vid: int = ARDUINO_UNO[0]
    usb_pid: int = ARDUINO_UNO[1]
    baud_rate: int = 115200
    serial_timeout_sec: float = 0.02
    probe_timeout_sec: float = 3.0
    probe_max_lines: int = 200
    post_open_delay_sec: float = 0.25
    require_estop_signature: bool = True
    line_stale_timeout_sec: float = 10.0
    stale_connect_grace_sec: float = 1.5
    stale_reopen_timeout_sec: float = 20.0
    reconnect_interval_sec: float = 1.0
    allow_fallback_from_explicit_port: bool = False
    state_debounce_sec: float = 0.08

    def __post_init__(self) -> None:
        if self.serial_port_candidates is None:
            self.serial_port_candidates = [
                "/dev/serial/by-id/*",
                "/dev/ttyACM*",
                "/dev/ttyUSB*",
            ]


class EstopSerialInterface:
    def __init__(
        self,
        config: EstopSerialConfig,
        log_info: Callable[[str], None] = lambda _m: None,
        log_warn: Callable[[str], None] = lambda _m: None,
        log_error: Callable[[str], None] = lambda _m: None,
    ) -> None:
        self.config = config
        self._log_info = log_info
        self._log_warn = log_warn
        self._log_error = log_error

        self._serial = None
        self._half_line = b""   # what has arrived of a line without its end
        self.connected_port = ""
        self.next_connect_try = 0.0
        self.last_line_time = 0.0
        self.connected_since = 0.0
        self.stale_active = False

        # None: unknown. SAFETY: never to be read or published as "not pressed".
        self.triggered = None
        self._missing_text = ""  # the last "no estop box" warning, and when it was given
        self._missing_at = 0.0
        self._raw_triggered = True
        self._pending_state: Optional[bool] = None
        self._pending_since = 0.0
        self.plugged_in = None

        while self.triggered is None and self.plugged_in is None:
            self.tick()




    def tick(self) -> None:
        now = time.monotonic()

        if self._serial is None:
            self._connect(now)
            return

        self._read_lines(now)
        self._update_stale(now)

    def status(self, triggered_when_unplugged: bool) -> Optional[tuple]:
        """
        Return what to publish, (triggered, plugged_in), or None to say nothing.

        SAFETY: connected, but the button's state is not known yet: say nothing, since either answer
        may be wrong. golem_safety engages no input before its first sample.
        """
        if not self.plugged_in:
            return bool(triggered_when_unplugged), False
        if self.triggered is None:
            return None
        return self.triggered, True

    def close(self) -> None:
        self._disconnect("shutdown", warn=False)

    def _candidate_ports(self) -> list:
        """
        Return the ports to try, the explicit one or those of devices that match the USB filter.

        SAFETY: opening a port sets its baud rate, also under a program that has it open, so a gripper
        board opened here stops answering. A port whose device doesn't match the filter, or can't be
        looked up, is not opened. Without any filter every port that fits the patterns is tried.
        """
        explicit = self.config.serial_port.strip()
        if explicit and not self.config.allow_fallback_from_explicit_port:
            return [explicit]

        candidates = []
        for pattern in self.config.serial_port_candidates:
            candidates.extend(glob.glob(str(pattern)))
        if self._filters_usb():
            matching = self._matching_devices()
            # A /dev/serial/by-id entry is a link to its device.
            candidates = [port for port in candidates if os.path.realpath(port) in matching]
            candidates.extend(matching)
        if explicit:
            candidates.append(explicit)

        # Prefer stable /dev/serial/by-id entries over ephemeral tty names.
        return sorted(
            set(candidates), key=lambda p: (0 if "/dev/serial/by-id/" in p else 1, p)
        )

    def _filters_usb(self) -> bool:
        """Return whether a USB vendor, product or serial number is asked for."""
        return (
            self.config.usb_vid >= 0
            or self.config.usb_pid >= 0
            or bool(self.config.serial_number)
        )

    def _matching_devices(self) -> set:
        """Return the device paths whose USB vendor, product and serial number are the ones asked for."""
        if list_ports is None:
            return set()
        try:
            ports = list(list_ports.comports())
        except Exception:
            return set()
        return {
            info.device
            for info in ports
            if info.device
            and (self.config.usb_vid < 0 or info.vid == self.config.usb_vid)
            and (self.config.usb_pid < 0 or info.pid == self.config.usb_pid)
            and (
                not self.config.serial_number
                or (info.serial_number or "") == self.config.serial_number
            )
        }

    def _connect(self, now: float) -> None:
        if serial is None:
            self.plugged_in = False
            self._log_error("pyserial is not installed; cannot read estop serial")
            self.next_connect_try = now + self.config.reconnect_interval_sec
            return

        if now < self.next_connect_try:
            return

        candidates = self._candidate_ports()
        if not candidates:
            self.plugged_in = False
            self._report_missing([])
            self.next_connect_try = now + self.config.reconnect_interval_sec
            return

        for port in candidates:
            self._forget_state()
            ser = self._open_and_probe(port)
            if ser is None:
                continue

            self._serial = ser
            self._half_line = b""
            try:
                # Use non-blocking reads during steady-state operation so the ROS
                # executor can honor higher publish rates.
                self._serial.timeout = 0.0
            except Exception:
                pass
            self.connected_port = port
            now_connected = time.monotonic()
            self.last_line_time = now_connected
            self.connected_since = now_connected
            self.stale_active = False
            self.plugged_in = True
            self._log_info(f"Connected to estop device on {port}")
            return

        self.plugged_in = False
        self._report_missing(candidates)
        self.next_connect_try = now + self.config.reconnect_interval_sec

    def _report_missing(self, tried: list) -> None:
        """
        Say that no estop box was found, what was looked for, which ports were tried and which left alone.

        Once per change and every 10 s, since this is asked every reconnect_interval_sec.
        """
        if self.config.serial_port.strip() and not self.config.allow_fallback_from_explicit_port:
            wanted = f"serial_port {self.config.serial_port.strip()}"
        elif self._filters_usb():
            wanted = f"a USB device {_usb_id(self.config.usb_vid, self.config.usb_pid)}"
            if self.config.serial_number:
                wanted += f" with serial number {self.config.serial_number}"
        else:
            wanted = "any serial port that sends estop lines"
        text = f"NO ESTOP BOX FOUND, looking for {wanted}. "
        text += f"Without an answer: {', '.join(tried)}. " if tried else "None is plugged in. "
        others = []
        try:
            opened = {os.path.realpath(port) for port in tried}
            others = [
                f"{info.device} ({_usb_id(info.vid, info.pid)} {info.product or info.description or ''})"
                for info in (list_ports.comports() if list_ports is not None else [])
                if info.vid is not None and os.path.realpath(info.device) not in opened
            ]
        except Exception:
            pass
        if others:
            text += (
                f"Not opened, another device: {', '.join(sorted(others))}. If one of them is the box, "
                "set usb_vid and usb_pid to its numbers. "
            )
        text += "Until then the estop counts as pressed and unplugged."
        now = time.monotonic()
        if text != self._missing_text or now - self._missing_at >= 10.0:
            self._missing_text, self._missing_at = text, now
            self._log_error(text)

    def _open_and_probe(self, port: str):
        if "://" in port:
            # A pyserial URL (socket://host:port: the sims' estop box) has no
            # exclusive lock or baud rate to set.
            try:
                ser = serial.serial_for_url(port, timeout=self.config.serial_timeout_sec)
                ser.reset_input_buffer()
            except Exception:
                return None
            return self._probe(ser)
        try:
            ser = serial.Serial(
                port,
                self.config.baud_rate,
                timeout=self.config.serial_timeout_sec,
                exclusive=True,
            )
            ser.reset_input_buffer()
        except TypeError:
            try:
                ser = serial.Serial(
                    port,
                    self.config.baud_rate,
                    timeout=self.config.serial_timeout_sec,
                )
                ser.reset_input_buffer()
            except Exception:
                return None
        except Exception:
            return None

        if self.config.post_open_delay_sec > 0.0:
            time.sleep(self.config.post_open_delay_sec)
            # SAFETY: opening the port restarts the Arduino, which is then silent for about a second.
            # What has arrived by now was sent before that, when the button may have stood otherwise.
            try:
                ser.reset_input_buffer()
            except Exception:
                return None
        return self._probe(ser)

    def _probe(self, ser):
        """Return ser once it prints an estop line within the probe timeout, else close it."""
        if not self.config.require_estop_signature:
            return ser

        deadline = time.monotonic() + max(0.05, self.config.probe_timeout_sec)
        lines = 0
        try:
            while time.monotonic() < deadline and lines < max(
                1, self.config.probe_max_lines
            ):
                raw = ser.readline()
                if not raw:
                    time.sleep(0.001)
                    continue

                lines += 1
                decoded = raw.decode("utf-8", errors="replace").strip()
                if decoded.startswith("ESTOP,BOOT"):
                    return ser

                parsed = parse_estop_line(decoded)
                if parsed is not None:
                    self._raw_triggered = parsed
                    self._apply_debounced_state(parsed, time.monotonic())
                    return ser
        except Exception:
            pass

        try:
            ser.close()
        except Exception:
            pass
        return None

    def _read_lines(self, now: float) -> None:
        try:
            got_data = False
            while True:
                waiting = 0
                try:
                    waiting = int(getattr(self._serial, "in_waiting", 0))
                except Exception:
                    waiting = 0

                # In non-blocking mode, skip readline when no bytes are pending.
                if waiting <= 0:
                    break

                raw = self._serial.readline()
                if not raw:
                    break

                # SAFETY: a read in the middle of a line returns its first half. It is kept for the rest: thrown away,
                # a few such lines in a row would look like a silent box and release the motors.
                raw = self._half_line + raw
                self._half_line = b"" if raw.endswith(b"\n") else raw[-MAX_LINE:]
                if self._half_line:
                    continue

                line_now = time.monotonic()
                line = raw.decode("utf-8", errors="replace").strip()
                parsed = parse_estop_line(line)
                # SAFETY: only a line that tells the button's state is a sign of life. Another program that opens the
                # port changes its baud rate, and the garbage that then arrives says nothing about the button.
                if parsed is not None:
                    got_data = True
                    self.last_line_time = line_now
                    self._raw_triggered = parsed
                    self._apply_debounced_state(parsed, line_now)

            if got_data and self.stale_active:
                self.stale_active = False
                self._log_info(
                    f"Estop serial stream recovered on {self.connected_port}"
                )

            if got_data:
                self.plugged_in = True
        except (SerialException, OSError) as exc:
            self._disconnect(str(exc))

    def _update_stale(self, now: float) -> None:
        if now - self.connected_since < max(0.0, self.config.stale_connect_grace_sec):
            return

        age = now - self.last_line_time
        if age <= self.config.line_stale_timeout_sec:
            return

        if not self.stale_active:
            self.stale_active = True
            self.plugged_in = False
            self._forget_state()
            self._log_warn("Serial data stale; waiting for stream recovery")

        reopen_timeout = self.config.stale_reopen_timeout_sec
        if reopen_timeout > 0 and age > reopen_timeout:
            self._disconnect("serial data stale too long; reopening port")

    def _forget_state(self) -> None:
        """Take the button's state as unknown until it has been read for state_debounce_sec again."""
        self.triggered = None
        self._pending_state = None
        self._half_line = b""

    def _apply_debounced_state(self, parsed: bool, now: float) -> None:
        # Require state to remain stable for a short window before committing.
        # This suppresses contact bounce and serial jitter-induced flip-flops.
        if parsed == self.triggered:
            self._pending_state = None
            return

        if self._pending_state != parsed:
            self._pending_state = parsed
            self._pending_since = now
            return

        if now - self._pending_since >= max(0.0, self.config.state_debounce_sec):
            self.triggered = parsed
            self._pending_state = None

    def _disconnect(self, reason: str, warn: bool = True) -> None:
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass

        self._serial = None
        self.connected_port = ""
        self.plugged_in = False
        self.connected_since = 0.0
        self.stale_active = False
        self.next_connect_try = time.monotonic() + self.config.reconnect_interval_sec

        if warn:
            self._log_warn(f"Serial disconnected: {reason}")
