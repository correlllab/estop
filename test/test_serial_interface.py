"""
Test what the reader says about the button in the first seconds, and which ports it opens, on scripted ports.

FakeBox plays the Arduino Uno: opening its port restarts it, so it sends nothing for a while, then ESTOP,BOOT and the
button every 20 ms. What it had sent before the restart may still lie in the computer's buffer.
"""

import time
import types

import pytest

from estop import serial_interface
from estop.serial_interface import EstopSerialConfig, EstopSerialInterface

# estop_node's parameters
CONFIG = dict(line_stale_timeout_sec=0.1, stale_connect_grace_sec=1.5, stale_reopen_timeout_sec=3.0,
              state_debounce_sec=0.08)
PRESSED, CLEAR = True, False


class FakeBox:
    """Stand in for serial.Serial on the box."""

    def __init__(self, button, old=None, restart=0.6, late=0.0, silent=False):
        """Open the port. button: a state, or a function of s since opening. old: the state its old lines tell, which
        come up to late s after opening. restart: s of silence. silent: only BOOT comes."""
        self.button = button if callable(button) else lambda _: button
        self.opened, self.sent = time.monotonic(), 0
        self.old = [] if old is None else [(k * late / 6, f'ESTOP,{int(old)}') for k in range(7)]
        self.restart, self.silent, self.flushed_at, self.timeout = restart, silent, -1.0, 0.02

    def _lines(self):
        """Return every line sent until now and not flushed, as (s since opening, text)."""
        now = time.monotonic() - self.opened
        lines = [line for line in self.old if line[0] <= now]
        if now >= self.restart:
            lines.append((self.restart, 'ESTOP,BOOT'))
            if not self.silent:
                lines += [(t, f'ESTOP,{int(self.button(t))}') for t in
                          (self.restart + 0.02 * k for k in range(1, int((now - self.restart) / 0.02) + 1))]
        return [line for line in lines if line[0] > self.flushed_at]

    @property
    def in_waiting(self):
        """Return the number of lines waiting."""
        return max(0, len(self._lines()) - self.sent)

    def readline(self):
        """Return the next line, or nothing."""
        lines = self._lines()
        if self.sent >= len(lines):
            return b''
        self.sent += 1
        return lines[self.sent - 1][1].encode() + b'\r\n'

    def reset_input_buffer(self):
        """Throw away what waits."""
        self.flushed_at, self.sent = time.monotonic() - self.opened, 0

    def close(self):
        """Do nothing."""


def _watch(monkeypatch, boxes, seconds):
    """Return [(s, what estop_node publishes, or None)], one per change, from the first connect on."""
    opened = []

    def serial(*_, **__):
        """Open the next box, the last one again and again."""
        opened.append(boxes[min(len(opened), len(boxes) - 1)]())
        return opened[-1]

    monkeypatch.setattr(serial_interface, 'serial', types.SimpleNamespace(Serial=serial))
    monkeypatch.setattr(serial_interface, 'list_ports', None)
    start = time.monotonic()
    reader = EstopSerialInterface(EstopSerialConfig(serial_port='/dev/box', **CONFIG))
    seen = []
    while time.monotonic() - start < seconds:
        reader.tick()
        now = reader.status(True)
        if not seen or seen[-1][1] != now:
            seen.append((time.monotonic() - start, now))
        time.sleep(0.005)
    return seen


@pytest.mark.parametrize('restart', [0.3, 0.6, 1.2, 2.0])
@pytest.mark.parametrize('old, late', [(None, 0.0), (CLEAR, 0.0), (CLEAR, 0.2), (PRESSED, 0.2)])
@pytest.mark.parametrize('button', [PRESSED, CLEAR])
def test_the_first_state_is_the_buttons_own(monkeypatch, button, old, late, restart):
    """
    SAFETY: a button pressed before the connect never reads as clear, whatever the box's old lines say.

    Nothing is published until the box has restarted and told the button's state for state_debounce_sec.
    """
    seen = _watch(monkeypatch, [lambda: FakeBox(button, old, restart, late)], restart + 0.6)
    assert [state for _, state in seen] == [None, (button, True)]
    assert restart < seen[1][0] < restart + 0.3


def test_a_button_pressed_during_the_restart_reads_as_pressed(monkeypatch):
    """SAFETY: nor does one pressed between opening the port and the first line."""
    seen = _watch(monkeypatch, [lambda: FakeBox(lambda t: t > 0.5, CLEAR, 0.6, 0.2)], 1.2)
    assert [state for _, state in seen] == [None, (PRESSED, True)]


def test_a_box_that_boots_and_says_nothing_is_unplugged(monkeypatch):
    """SAFETY: such a box never reads as clear: nothing is said, then it counts as unplugged."""
    seen = _watch(monkeypatch, [lambda: FakeBox(CLEAR, restart=0.3, silent=True)], 2.4)
    assert [state for _, state in seen] == [None, (True, False)]


def test_a_box_that_comes_back_pressed_never_reads_as_clear(monkeypatch):
    """SAFETY: once the stream has stopped, the state from before is forgotten."""
    def once():
        """Return a box whose button is clear, and which falls silent 1.2 s after opening."""
        box = FakeBox(CLEAR, restart=0.3)
        lines = box._lines
        box._lines = lambda: [line for line in lines() if line[0] < 1.2]
        return box

    seen = _watch(monkeypatch, [once, lambda: FakeBox(PRESSED, CLEAR, 0.3, 0.2)], 7.0)
    states = [state for _, state in seen]
    assert states[:3] == [None, (CLEAR, True), (True, False)]
    assert (CLEAR, True) not in states[3:] and states[-1] == (PRESSED, True)


def test_lines_that_cannot_be_read_are_no_sign_of_life(monkeypatch):
    """
    SAFETY: a box of which only garbage arrives counts as unplugged, not as clear.

    Another program that opens the port changes its baud rate for everyone: the gripper's port search does. The
    button is pressed after that and nobody can read it. Once the port has been opened anew it can be read again.
    """
    def garbled():
        """Return a box whose lines are garbage from 2.2 s after opening on; the button is pressed at 2.4 s."""
        box = FakeBox(lambda t: t > 2.4, restart=0.3)
        read = box.readline

        def readline():
            line = read()
            return line if time.monotonic() - box.opened < 2.2 else line and b'\xf8\x00\x9e\n'

        box.readline = readline
        return box

    seen = _watch(monkeypatch, [garbled, lambda: FakeBox(PRESSED, restart=0.3)], 8.0)
    assert [state for _, state in seen] == [None, (CLEAR, True), (True, False), None, (PRESSED, True)]
    assert 2.2 < seen[2][0] < 2.4     # line_stale_timeout_sec after the last line, before the button is pressed


@pytest.mark.parametrize('piece', [1, 3, 6, 8])
def test_a_line_that_comes_in_pieces_is_one_line(monkeypatch, piece):
    """
    SAFETY: lines that are always read in two halves keep a box alive, and its button is read.

    The port is read without waiting for the end of a line, so a read in the middle of one returns its first half.
    Taking such lines for garbage would release the motors of a standing robot. piece: characters of the first half.
    """
    def torn():
        """Return a box whose every line comes as its first piece characters, then the rest."""
        box = FakeBox(lambda t: t > 2.6, restart=0.3)
        read, waiting, rest = box.readline, type(box).in_waiting.fget, []

        def readline():
            if rest:
                return rest.pop()
            line = read()
            if not line or box.timeout:     # waits for the end of a line, as the probe does
                return line
            rest.append(line[piece:])
            return line[:piece]

        box.readline = readline
        monkeypatch.setattr(FakeBox, 'in_waiting', property(lambda self: waiting(self) + len(rest)))
        return box

    seen = _watch(monkeypatch, [torn], 3.2)
    assert [state for _, state in seen] == [None, (CLEAR, True), (PRESSED, True)]
    assert 2.6 < seen[2][0] < 2.8


@pytest.mark.parametrize('after', ['nothing', 'halves'])
def test_a_half_line_is_no_sign_of_life(monkeypatch, after):
    """
    SAFETY: a box that stops in the middle of a line, or sends only first halves, is unplugged 0.1 s after its last whole
    line, and the halves never join into a line that says clear.
    """
    box = FakeBox(CLEAR, restart=0.3)
    read = box.readline

    def readline():
        """Return whole lines until 2.2 s after opening, then one half or halves alone."""
        line = read()
        if time.monotonic() - box.opened < 2.2 or not line:
            return line
        half = b'' if after == 'nothing' and getattr(box, 'stopped', False) else line[:6]
        box.stopped = True
        return half

    box.readline = readline
    seen = _watch(monkeypatch, [lambda: box], 3.2)
    assert [state for _, state in seen] == [None, (CLEAR, True), (True, False)]
    assert 2.25 < seen[2][0] < 2.4


@pytest.mark.parametrize('parts, told', [
    (['ESTOP,', 'ESTOP,0\r\n'], None),          # the end of the first line was lost
    (['ESTOP,1', 'ESTOP,0\r\n'], None),
    (['ESTOP,1\r', '\n', '0\r\n'], PRESSED),       # and a rest without its beginning tells nothing
    (['ESTOP,0', '\xf8\x00\n'], None),
    (['0\r\n'], None),
])
def test_halves_of_different_lines_never_say_clear(parts, told):
    """SAFETY: what is left when characters are lost is no line, so it neither says clear nor counts as life."""
    waiting, said = [part.encode('latin-1') for part in parts], []

    class Port:
        """Give one part at each read."""

        in_waiting = property(lambda self: len(waiting))

        def readline(self):
            """Return the next part."""
            return waiting.pop(0)

    reader = EstopSerialInterface.__new__(EstopSerialInterface)
    reader._serial = Port()
    reader._half_line, reader.stale_active, reader.last_line_time = b'', False, 0.0
    reader._apply_debounced_state = lambda parsed, now: said.append(parsed)
    reader._read_lines(1.0)
    assert said == ([] if told is None else [told])
    assert (reader.last_line_time > 0.0) == (told is not None)


def test_a_press_while_it_runs_is_told_within_the_debounce_time(monkeypatch):
    """SAFETY: a press in normal running is published after state_debounce_sec, and so is its release."""
    seen = _watch(monkeypatch, [lambda: FakeBox(lambda t: 1.0 < t < 1.6, restart=0.3)], 2.1)
    assert [state for _, state in seen] == [None, (CLEAR, True), (PRESSED, True), (CLEAR, True)]
    assert 1.0 < seen[2][0] < 1.15 and 1.6 < seen[3][0] < 1.75


def test_a_box_that_is_not_there_is_unplugged(monkeypatch):
    """SAFETY: without a port the first answer is already unplugged and triggered."""
    def none():
        """Fail as serial.Serial does without the device."""
        raise OSError('no such port')

    assert [state for _, state in _watch(monkeypatch, [none], 0.3)] == [(True, False)]


UNO, OPENRB = (0x2341, 0x0043, '5533'), (0x2F5D, 0x2202, 'B093')


@pytest.fixture
def dev(monkeypatch, tmp_path):
    """Return ports(devices, **config) -> the ports the reader would try, on a made-up /dev."""
    (tmp_path / 'by-id').mkdir()

    def ports(devices, listed=True, **config):
        """Plug in devices {tty name: (vendor, product, serial number)}, each with its by-id link."""
        infos = []
        for name, (vid, pid, number) in devices.items():
            (tmp_path / name).touch()
            (tmp_path / 'by-id' / f'usb-{vid:04x}_{pid:04x}_{number}').symlink_to(tmp_path / name)
            infos.append(types.SimpleNamespace(device=str(tmp_path / name), vid=vid, pid=pid, serial_number=number,
                                               product='OpenRB-150' if vid == OPENRB[0] else 'USB Serial'))
        monkeypatch.setattr(serial_interface, 'list_ports',
                            types.SimpleNamespace(comports=lambda: infos) if listed else None)
        reader = EstopSerialInterface.__new__(EstopSerialInterface)
        reader.config = EstopSerialConfig(
            serial_port_candidates=[f'{tmp_path}/by-id/*', f'{tmp_path}/ttyACM*'], **config)
        ports.reader = reader
        return [port.replace(f'{tmp_path}/', '') for port in reader._candidate_ports()]

    return ports


def test_no_port_of_another_device_is_opened(dev):
    """
    SAFETY: with the box and both gripper boards plugged in, only the box's ports are tried, and without it none.

    Opening a gripper board's port would set its baud rate under the program that is using it.
    """
    grippers = {'ttyACM1': OPENRB, 'ttyACM2': (*OPENRB[:2], '77E7')}
    assert dev(grippers) == []
    assert dev({'ttyACM0': UNO}) == ['by-id/usb-2341_0043_5533', 'ttyACM0']


def test_ports_that_cannot_be_looked_up_are_not_opened(dev):
    """SAFETY: without pyserial's port list nothing tells whose a port is."""
    assert dev({'ttyACM0': UNO, 'ttyACM1': OPENRB}, listed=False) == []


def test_the_filter_can_name_one_box_or_be_turned_off(dev):
    """A serial number picks one of two UNOs, a named port needs no lookup, and -1 tries everything."""
    assert dev({'ttyACM0': UNO, 'ttyACM1': (*UNO[:2], '9999')}, serial_number='9999') == [
        'by-id/usb-2341_0043_9999', 'ttyACM1']
    assert dev({}, serial_port='/dev/box', listed=False) == ['/dev/box']
    assert len(dev({'ttyACM2': OPENRB}, usb_vid=-1, usb_pid=-1)) == 6


def test_a_box_with_another_board_is_named_as_not_opened(dev, monkeypatch):
    """
    SAFETY: with no UNO there the operator reads that no box was found, what was left alone and what to do.

    Said once, and again only when it changes or after 10 s.
    """
    said = []
    monkeypatch.setattr(serial_interface, 'serial', types.SimpleNamespace(Serial=lambda *_, **__: 1 / 0))
    assert dev({'ttyACM0': (0x1A86, 0x7523, ''), 'ttyACM1': OPENRB}) == []
    reader = dev.reader
    reader.__init__(reader.config, log_error=said.append)
    for _ in range(3):
        reader.next_connect_try = 0.0
        reader.tick()
    (text,) = said
    assert text.startswith('NO ESTOP BOX FOUND, looking for a USB device 9025:67. None is plugged in.')
    assert 'ttyACM0 (6790:29987 USB Serial)' in text and 'ttyACM1 (12125:8706 OpenRB-150)' in text
    assert 'set usb_vid and usb_pid' in text
    assert reader.status(True) == (True, False)
    reader._missing_at -= 10.0
    reader.next_connect_try = 0.0
    reader.tick()
    assert len(said) == 2


def test_a_box_that_does_not_answer_is_named_as_tried(dev, monkeypatch):
    """A UNO that sends no estop line is named as the port without an answer, the gripper as not opened."""
    said = []
    monkeypatch.setattr(serial_interface, 'serial', types.SimpleNamespace(Serial=lambda *_, **__: 1 / 0))
    dev({'ttyACM0': UNO, 'ttyACM1': OPENRB})
    dev.reader.__init__(dev.reader.config, log_error=said.append)
    (text,) = said
    assert 'Without an answer: ' in text and 'usb-2341_0043_5533' in text
    assert 'Not opened, another device: ' in text and 'ttyACM1' in text.split('Not opened')[1]
    assert 'ttyACM0' not in text.split('Not opened')[1]
