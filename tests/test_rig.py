"""Runs the real firmware source and host scripts against a simulated rig (no hardware)."""
import csv
import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
HOST = ROOT / "host"


def run(script, *args, cwd, **kw):
    return subprocess.run([sys.executable, HOST / script, *map(str, args)], cwd=cwd,
                          capture_output=True, text=True, timeout=120, **kw)


def write_csv(path, rows):
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def read_csv(path):
    with open(path) as f:
        return list(csv.DictReader(f))


# ------------------------------------------------------------- firmware ----
@pytest.fixture(scope="session")
def firmware(tmp_path_factory):
    if sys.platform == "win32":
        pytest.skip("the firmware simulator needs Linux or macOS")
    exe = tmp_path_factory.mktemp("fw") / "firmware"
    stub = ROOT / "tests" / "arduino_stub"
    subprocess.run(["g++", "-std=c++17", f"-I{stub}", f"-I{ROOT / 'firmware/esp32_servo_player'}",
                    stub / "main.cpp", "-o", exe], check=True)
    return exe


def talk(firmware, tmp_path, *lines):
    """send lines to the firmware; returns (replies after boot, [(channel, pwm), ...])"""
    log = tmp_path / "pwm.txt"
    p = subprocess.run([firmware], input="".join(l + "\n" for l in lines), text=True, timeout=20,
                       capture_output=True, env={**os.environ, "PWM_LOG": str(log)})
    out = p.stdout.split()
    return out[out.index("READY") + 1:], [tuple(map(int, l.split())) for l in log.open()]


def test_moves_home_and_clamps(firmware, tmp_path):
    replies, pwm = talk(firmware, tmp_path, "A,20,90,180,50")
    assert replies == ["OK"]
    assert pwm[:3] == [(1, 102), (2, 102), (3, 102)]  # boots to 0 deg
    last = dict(pwm)
    assert last == {1: 147, 2: 307, 3: 409}           # 180 is clamped to 135; channel 0 unused
    replies, pwm = talk(firmware, tmp_path, "A,20,90,135,50", "H,50")
    assert replies == ["OK", "OK"]
    assert dict(pwm) == {1: 102, 2: 102, 3: 102}


def test_bad_commands_and_times(firmware, tmp_path):
    replies, pwm = talk(firmware, tmp_path, "hello", "A,1,2,3", "A,1,2,3,4,5", "A,50,50,50,0",
                        "A,60,60,60,-100")
    assert replies == ["ERR", "ERR", "ERR", "OK", "OK"]
    assert all(102 <= v <= 409 for _, v in pwm)


def test_move_on_chosen_plugs(firmware, tmp_path):
    replies, pwm = talk(firmware, tmp_path, "M,4,90,0,180,2,20,50", "A,5,5,5,50",
                        "M,1,0,1,0,2,0,50", "M,16,0,1,0,2,0,50", "M,-1,0,1,0,2,0,50",
                        "M,1.5,0,1,0,2,0,50", "M,1,2,3,4,5,6", "M,1,2,3,4,5,6,7,8")
    assert replies == ["OK", "OK"] + ["ERR"] * 6
    assert dict(pwm) == {4: 307, 0: 409, 1: 113, 2: 113, 3: 113}
    moves = [v for ch, v in pwm if ch == 2]
    assert max(moves) == 147 and moves[-1] == 113  # A continues from where M left the servo


def test_run_chunk_plays_a_file(firmware, tmp_path):
    import tty
    write_csv(tmp_path / "c.csv", [dict(seq=1, label="ref", a1=20, a2=49, a3=135)])
    master, slave = os.openpty()
    tty.setraw(slave)
    fw = subprocess.Popen([firmware], stdin=master, stdout=master,
                          env={**os.environ, "PWM_LOG": str(tmp_path / "pwm.txt")})
    try:
        r = run("run_chunk.py", os.ttyname(slave), "c.csv", cwd=tmp_path, input="\n")
    finally:
        fw.kill()
        fw.wait()
        os.close(master)
        os.close(slave)
    assert r.returncode == 0, r.stderr
    row, = read_csv(tmp_path / "c_log.csv")
    assert (row["a1"], row["a2"], row["a3"]) == ("20", "49", "135")
    t = [float(row[k]) for k in ("t_move_start", "t_hold_start", "t_hold_end", "t_home_end")]
    assert np.diff(t) == pytest.approx([1.0, 3.0, 2.0], abs=0.3)


@pytest.mark.parametrize("angle", [136, -1, 49.5])
def test_run_chunk_refuses_angles_the_firmware_would_change(tmp_path, angle):
    write_csv(tmp_path / "c.csv", [dict(seq=1, label="grid", a1=20, a2=angle, a3=47)])
    r = run("run_chunk.py", "no_such_port", "c.csv", cwd=tmp_path)
    assert r.returncode != 0 and "Nothing was sent" in r.stderr


# ---------------------------------------------------------- make_chunks ----
def test_make_chunks(tmp_path):
    assert run("make_chunks.py", cwd=tmp_path).returncode == 0
    chunks = [read_csv(tmp_path / f"chunk{c}.csv") for c in (1, 2, 3)]
    for rows in chunks:
        labels = [r["label"] for r in rows]
        assert labels.count("ref") == 3 and labels[0] == labels[-1] == "ref"
        assert [int(r["seq"]) for r in rows] == list(range(1, len(rows) + 1))
    points = [(r["a1"], r["a2"], r["a3"]) for c in chunks for r in c if r["label"] != "ref"]
    assert len(points) == 125 + 16
    assert len(set(points)) == len(points)
    assert run("make_chunks.py", cwd=tmp_path).returncode != 0  # never overwrites


# --------------------------------------------------------- random_chunk ----
def test_random_chunk(tmp_path):
    assert run("random_chunk.py", "--seed", 7, cwd=tmp_path).returncode == 0
    assert run("random_chunk.py", "--seed", 7, "--chunks", 2, cwd=tmp_path).returncode == 0
    one, two, three = [read_csv(tmp_path / f"random{i}.csv") for i in (1, 2, 3)]
    assert one == two != three  # same seed, same first chunk; nothing overwritten
    assert list(one[0]) == ["seq", "label", "a1", "a2", "a3"]
    assert [r["seq"] for r in one] == [str(i) for i in range(1, 11)]
    assert all(10 <= int(r[k]) <= 30 for r in one + three for k in ("a1", "a2", "a3"))


def test_random_chunk_never_reuses_the_name_of_a_log(tmp_path):
    (tmp_path / "random1_log.csv").write_text("an earlier run")
    assert run("random_chunk.py", cwd=tmp_path).returncode == 0
    assert [p.name for p in tmp_path.glob("random?.csv")] == ["random2.csv"]


@pytest.mark.parametrize("args", [("--max", 136), ("--min", -1), ("--min", 40), ("--points", 0),
                                  ("--min", 10, "--max", 10, "--points", 2)])
def test_random_chunk_refuses_bad_options(tmp_path, args):
    assert run("random_chunk.py", *args, cwd=tmp_path).returncode != 0
    assert not list(tmp_path.iterdir())


# ----------------------------------------------- video -> points -> 3D ----
PPM, FPS, REST = 2.0, 30, (160, 150)
POINTS = [("ref", (78, 78, 91), (20, -25, 10)), ("grid", (135, 20, 47), (45, 5, 15)),
          ("ref", (78, 78, 91), (20, -25, 10)), ("test", (30, 100, 60), (-40, -30, 22)),
          ("ref", (78, 78, 91), (20, -25, 10))]


def fake_video(path, axis, log):
    """red tip that follows the log, with a swaying camera and a textured wall patch"""
    import cv2
    rng = np.random.default_rng(0)
    patch = cv2.resize(rng.integers(0, 255, (8, 8), np.uint8), (40, 40))
    out = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"MJPG"), FPS, (320, 240))
    start = 5.3  # Enter pressed 5 s into the video, plus the 0.3 s latency
    for i in range(int((start + log[-1]["t_home_end"] + 2) * FPS)):
        t = i / FPS - start
        pos = np.zeros(2)
        for (_, _, xyz), r in zip(POINTS, log):
            f = min((t - r["t_move_start"]) / 1.0, 1.0, (r["t_home_end"] - t) / 2.0)
            if f > 0:
                pos = f * np.array([xyz[axis], xyz[2]])
        sway = np.array([6 * np.sin(i / 200), 4 * np.sin(i / 330)])
        img = np.full((240, 320, 3), 200, np.uint8)
        shift = np.float32([[1, 0, 10 + sway[0]], [0, 1, 10 + sway[1]]])
        img = np.minimum(img, cv2.cvtColor(
            cv2.warpAffine(patch, shift, (320, 240), borderValue=255), cv2.COLOR_GRAY2BGR))
        c = np.array(REST) + sway + PPM * pos * [1, -1]
        cv2.circle(img, tuple(int(round(v * 16)) for v in c), 8 * 16, (20, 20, 220), -1,
                   cv2.LINE_AA, 4)
        out.write(img)
    out.release()


def test_tracking_and_merging_recover_known_positions(tmp_path):
    log = [dict(seq=i + 1, label=p[0], a1=p[1][0], a2=p[1][1], a3=p[1][2], t_move_start=7.0 * i,
                t_hold_start=7.0 * i + 1, t_hold_end=7.0 * i + 4, t_home_end=7.0 * i + 6)
           for i, p in enumerate(POINTS)]
    write_csv(tmp_path / "log.csv", log)
    for view, axis, folder in (("front", 0, "c1f"), ("side", 1, "c1s")):
        (tmp_path / folder).mkdir()
        video = f"{folder}/{view}.avi"
        fake_video(tmp_path / video, axis, log)
        r = run("tip_analysis.py", "setup", video, "--view", view, "--ruler-mm", 100,
                "--ruler-pts", 300, 20, 300, 220, "--roi", 60, 60, 220, 130,
                "--ref-roi", 14, 14, 32, 32, cwd=tmp_path)
        assert r.returncode == 0, r.stderr
        assert json.load(open(tmp_path / f"setup_{view}.json"))["px_per_mm"] == PPM
        r = run("tip_analysis.py", "track", video, "log.csv", f"setup_{view}.json",
                "--anchor-refs", cwd=tmp_path)
        assert r.returncode == 0, r.stderr
    r = run("merge_views.py", cwd=tmp_path)
    assert r.returncode == 0, r.stderr
    rows = read_csv(tmp_path / "dataset_3d.csv")
    assert len(rows) == len(POINTS)
    got = np.array([[float(r[k]) for k in "XYZ"] for r in rows])
    assert np.abs(got - [p[2] for p in POINTS]).max() < 0.5  # mm


# ----------------------------------------------------------- fit_models ----
def test_fit_models_reproduces_the_reference_result(tmp_path):
    r = run("fit_models.py", ROOT / "data" / "dataset_3d.csv", cwd=tmp_path)
    assert r.returncode == 0, r.stderr
    gp = next(r for r in read_csv(tmp_path / "model_results.csv") if r["model"].startswith("Gauss"))
    assert float(gp["test_mean_3d"]) == pytest.approx(1.97, abs=0.1)
    assert float(gp["cv_mean_3d"]) == pytest.approx(3.17, abs=0.1)
