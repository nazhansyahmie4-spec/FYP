"""Runs the control window's serial side against the real firmware source (no hardware, no screen)."""
import os
import subprocess
import sys
import time

import pytest

from test_rig import HOST, firmware  # noqa: F401  (firmware is a fixture)

sys.path.insert(0, str(HOST))


def wait(check, seconds=10):
    end = time.monotonic() + seconds
    while not check():
        assert time.monotonic() < end, "timed out"
        time.sleep(0.01)


@pytest.fixture
def board(firmware, tmp_path):  # noqa: F811
    """start(first=...) -> (rig, firmware process, function that reads the PWM log)"""
    import tty

    import control_window
    master, slave = os.openpty()
    tty.setraw(slave)
    log = tmp_path / "pwm.txt"
    procs, rigs = [], []

    def boot():
        procs.append(subprocess.Popen([firmware], stdin=master, stdout=master,
                                      env={**os.environ, "PWM_LOG": str(log)}))
        return procs[-1]

    def start(running_already=False, **kw):
        if running_already:
            boot()
            time.sleep(1.5)  # its READY is thrown away when the port is opened
            import termios
            termios.tcflush(slave, termios.TCIFLUSH)
        rigs.append(control_window.Rig(os.ttyname(slave), **kw))
        if not running_already:
            boot()
        return rigs[-1]

    start.boot, start.procs = boot, procs
    start.say = lambda text: os.write(master, text)  # as if the board had sent it
    start.pwm = lambda: [tuple(map(int, l.split())) for l in log.read_text().splitlines()]
    yield start
    for r in rigs:
        r.close()
    for p in procs:
        p.kill()
        p.wait()
    os.close(master)
    os.close(slave)


def deg(count):
    return (count - 102) * 180 / 410


def test_follows_target_at_limited_speed_and_only_that_servo(board):
    rig = board()
    wait(lambda: rig.state == "ready")
    rig.speed = 30
    t0 = time.monotonic()
    rig.set_target(1, 30)
    wait(lambda: rig.pos == rig.target)
    assert 0.8 < time.monotonic() - t0 < 1.6
    time.sleep(0.2)
    moves = board.pwm()[3:]
    assert {ch for ch, _ in moves} == {2}
    angles = [0] + [deg(v) for _, v in moves]
    assert angles[-1] == pytest.approx(30, abs=0.5)
    assert max(b - a for a, b in zip(angles, angles[1:])) < 2.5  # no jumps


def test_stop_holds_and_home_returns(board):
    rig = board()
    wait(lambda: rig.state == "ready")
    rig.speed = 60
    rig.set_target(0, 500)
    assert rig.target[0] == 135
    wait(lambda: rig.pos[0] > 20)
    rig.stop()
    time.sleep(0.3)
    held = board.pwm()[-1]
    assert deg(held[1]) < 35
    time.sleep(0.4)
    assert board.pwm()[-1] == held
    rig.home()
    wait(lambda: not any(rig.pos))
    time.sleep(0.2)
    assert board.pwm()[-1] == (1, 102)


def test_closing_finishes_the_last_step(board):
    rig = board()
    wait(lambda: rig.state == "ready")
    rig.set_target(0, 3)
    wait(lambda: rig.pos[0] == 3)
    rig.close()
    assert deg(board.pwm()[-1][1]) == pytest.approx(3, abs=0.5)


def test_needs_home_when_the_board_was_already_running(board):
    rig = board(running_already=True)
    wait(lambda: rig.state == "need_home")
    n = len(board.pwm())
    rig.set_target(0, 40)
    time.sleep(0.3)
    assert len(board.pwm()) == n and rig.target == [0, 0, 0]  # locked
    rig.home()
    wait(lambda: rig.state == "ready")


def test_board_reset_during_a_move_does_not_resume_it(board):
    rig = board()
    wait(lambda: rig.state == "ready")
    rig.set_target(2, 100)
    wait(lambda: rig.pos[2] > 5)
    board.procs[-1].kill()
    board.procs[-1].wait()
    board.boot()
    changes = rig.changes
    wait(lambda: rig.changes > changes)
    time.sleep(0.4)
    assert rig.state == "ready" and rig.pos == [0, 0, 0]
    assert dict(board.pwm()) == {1: 102, 2: 102, 3: 102}


def test_silent_board_is_reported(board):
    rig = board()
    wait(lambda: rig.state == "ready")
    board.procs[-1].kill()
    rig.set_target(0, 10)
    wait(lambda: rig.state == "lost")
    assert "stopped answering" in rig.error


def test_missing_servo_driver_blocks_moves(board):
    rig = board()
    wait(lambda: rig.state == "ready")
    board.say(b"PCA9685 NOT FOUND - check wires\r\nREADY\r\n")
    wait(lambda: rig.state == "no_driver")
    rig.home()
    rig.set_target(0, 10)
    time.sleep(0.3)
    assert rig.state == "no_driver" and rig.target == [0, 0, 0]


def test_swapped_default_plugs_need_no_home(board):
    rig = board()
    wait(lambda: rig.state == "ready")
    rig.speed = 60
    rig.set_target(0, 10)
    wait(lambda: rig.pos == rig.target)
    rig.set_plugs((3, 2, 1))
    assert rig.state == "ready" and rig.pos == rig.target == [0, 0, 10]
    rig.set_target(0, 20)
    wait(lambda: rig.pos == rig.target)
    time.sleep(0.2)
    last = dict(board.pwm())
    assert [round(deg(last[p])) for p in (1, 2, 3)] == [10, 0, 20]


def test_other_plugs_need_home_and_then_move_alone(board):
    rig = board(plugs=(1, 2, 4))
    wait(lambda: rig.state == "need_home")
    rig.home()
    wait(lambda: rig.state == "ready")
    n = len(board.pwm())
    rig.set_target(2, 15)
    wait(lambda: rig.pos == rig.target)
    time.sleep(0.2)
    moves = board.pwm()[n:]
    assert {p for p, _ in moves} == {4}
    assert deg(moves[-1][1]) == pytest.approx(15, abs=0.5)


def test_old_firmware_falls_back_to_the_default_plugs(board, monkeypatch):
    import control_window
    rig = board()
    wait(lambda: rig.state == "ready")
    monkeypatch.setattr(control_window.Rig, "_command", lambda *a: "M,old firmware")
    rig.set_plugs((1, 2, 4))
    rig.home()
    wait(lambda: rig.notice)
    assert rig.plugs == (1, 2, 3) and rig.state == "ready"


def test_choosing_a_used_plug_swaps():
    from control_window import choose
    assert choose((1, 2, 3), 0, 3) == (3, 2, 1)
    assert choose((1, 2, 3), 2, 4) == (1, 2, 4)
