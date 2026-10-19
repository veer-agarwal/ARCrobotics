"""Terminal keys for the controller: control.tokenize (escape sequences, arrow keys) and
autoaim_control.read_keys (an escape sequence split across reads, a lone ESC). No ROS.

    python3 -m pytest test/test_keys.py
"""
import importlib.util
import os
import sys
import threading
import time

import pytest

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
from sentry_autoaim_sim.control import (ESC, KEY_DOWN, KEY_LEFT, KEY_RIGHT, KEY_UP,  # noqa: E402
                                        tokenize)

_spec = importlib.util.spec_from_file_location('autoaim_control',
                                               os.path.join(PKG, 'scripts', 'autoaim_control.py'))
autoaim_control = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(autoaim_control)


@pytest.mark.parametrize('sequence, key', [
    ('\x1b[A', KEY_UP), ('\x1b[B', KEY_DOWN), ('\x1b[C', KEY_RIGHT), ('\x1b[D', KEY_LEFT),
    ('\x1bOA', KEY_UP), ('\x1bOD', KEY_LEFT),                    # SS3 (application cursor mode)
    ('\x1b[1;2C', KEY_RIGHT), ('\x1b[1;5D', KEY_LEFT),           # with Shift, with Ctrl
])
def test_arrow_keys_become_named_keys(sequence, key):
    assert tokenize(sequence) == ([key], '')


def test_plain_characters_pass_through_in_order():
    assert tokenize('wasd IJKL') == (list('wasd IJKL'), '')


def test_arrows_mixed_with_letters_keep_their_order():
    assert tokenize('i\x1b[Dj\x1b[Ak') == (['i', KEY_LEFT, 'j', KEY_UP, 'k'], '')


def test_other_escape_sequences_are_dropped():
    assert tokenize('\x1b[15~w') == (['w'], '')        # F5
    assert tokenize('\x1b[Hw') == (['w'], '')          # Home
    assert tokenize('\x1bOPw') == (['w'], '')          # F1 (SS3)


def test_alt_key_is_dropped_not_esc():
    """Alt+W arrives as ESC w; it must not quit the controller."""
    assert tokenize('\x1bw') == ([], '')


def test_lone_esc_waits_for_more_then_is_esc():
    assert tokenize('w\x1b') == (['w'], ESC)            # maybe the start of a sequence
    assert tokenize('w\x1b', final=True) == (['w', ESC], '')


def test_cut_off_sequences_wait_or_are_dropped_when_final():
    assert tokenize('\x1b[') == ([], '\x1b[')
    assert tokenize('\x1b[1;') == ([], '\x1b[1;')
    assert tokenize('\x1bO') == ([], '\x1bO')
    assert tokenize('\x1b[1;', final=True) == ([], '')
    keys, rest = tokenize('\x1b[1;')
    assert tokenize(rest + '2C') == ([KEY_RIGHT], '')   # completed by the next read


def test_double_esc_is_one_esc_key_then_a_pending_one():
    assert tokenize('\x1b\x1b') == ([ESC], ESC)


def _pipe(*chunks, delay=0.0):
    read_fd, write_fd = os.pipe()

    def writer():
        for chunk in chunks:
            os.write(write_fd, chunk)
            time.sleep(delay)
        os.close(write_fd)

    thread = threading.Thread(target=writer)
    thread.start()
    return read_fd, thread


def test_read_keys_completes_a_sequence_split_across_reads():
    fd, thread = _pipe(b'\x1b[', b'A', delay=0.01)
    try:
        assert autoaim_control.read_keys(fd) == [KEY_UP]
    finally:
        thread.join()
        os.close(fd)


def test_read_keys_turns_a_lone_esc_into_the_esc_key():
    read_fd, write_fd = os.pipe()
    try:
        os.write(write_fd, b'w\x1b')                    # nothing follows within ESC_WAIT_S
        assert autoaim_control.read_keys(read_fd) == ['w', ESC]
    finally:
        os.close(write_fd)
        os.close(read_fd)


def test_read_keys_reports_a_closed_terminal():
    read_fd, write_fd = os.pipe()
    os.close(write_fd)
    try:
        assert autoaim_control.read_keys(read_fd) is None
    finally:
        os.close(read_fd)
