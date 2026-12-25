"""Play one chunk on the ESP32 and log timestamps.

Usage: python run_chunk.py COM5 chunk1.csv [home_hold_seconds]   (default 1.0)
       python run_chunk.py /dev/ttyACM0 chunk1.csv               (Linux/macOS)
Needs: pip install pyserial

Routine
 1. Start the phone recording, let the arm rest 5 s, then press Enter.
 2. For each row: move to the point (1 s) -> hold 3 s -> go home (2 s) -> hold 1 s.
Output: <chunk>_log.csv with times (s) measured from the Enter press.
Use the hold window (t_hold_start..t_hold_end) to pick video frames.
Input CSV columns: seq,label,a1,a2,a3   (label: grid | test | ref)
Angles must be whole degrees from 0 to 135. The firmware rounds and clamps anything else, so
the log would not match what the servos did; such files are refused before the arm moves.
Make chunk files with make_chunks.py.
"""
import csv
import sys
import time

import serial

MOVE_MS, HOLD_S, HOME_MS, HOME_HOLD_S = 1000, 3.0, 2000, 1.0
ANGLE_LIMIT = 135  # same as ANGLE_LIMIT in the firmware

port, path = sys.argv[1], sys.argv[2]
if len(sys.argv) > 3:
    HOME_HOLD_S = float(sys.argv[3])  # seconds to wait at home after each point

rows = list(csv.DictReader(open(path)))
if not rows:
    sys.exit(f"{path} has no points.")
for r in rows:
    for k in ("a1", "a2", "a3"):
        v = float(r[k])
        if v != int(v) or not 0 <= v <= ANGLE_LIMIT:
            sys.exit(f"Point {r['seq']}: {k} = {r[k]} is not a whole number of degrees "
                     f"from 0 to {ANGLE_LIMIT}. Nothing was sent to the arm.")

ser = serial.Serial()
ser.port, ser.baudrate, ser.timeout = port, 115200, 10
ser.dtr = False  # keep the USB-serial chip from resetting the ESP32
ser.rts = False
ser.open()
time.sleep(1.0)
ser.reset_input_buffer()  # throw away any boot text


def send(line):
    ser.write((line + "\n").encode())
    seen = []
    while True:
        reply = ser.readline().decode(errors="replace").strip()
        if reply == "OK":
            return
        if reply == "ERR":
            raise RuntimeError(f"ESP32 rejected the command: {line}")
        if reply == "":
            raise RuntimeError(f"No OK from ESP32 (timeout). Received: {seen}")
        seen.append(reply)  # boot text or other lines are ignored


out = None
try:
    send("H,1500")
    input("Arm at home. Start recording, wait 5 s at rest, then press Enter "
          "(Ctrl+C at any time stops the run safely)...")
    t0 = time.perf_counter()
    now = lambda: round(time.perf_counter() - t0, 3)

    out = open(path.replace(".csv", "_log.csv"), "w", newline="")
    w = csv.writer(out)
    w.writerow(["seq", "label", "a1", "a2", "a3", "t_move_start", "t_hold_start",
                "t_hold_end", "t_home_end", "wall_clock_at_t0"])
    wall = time.strftime("%Y-%m-%d %H:%M:%S")

    for r in rows:
        t_ms = now()
        send(f"A,{r['a1']},{r['a2']},{r['a3']},{MOVE_MS}")
        t_hs = now()
        time.sleep(HOLD_S)
        t_he = now()
        send(f"H,{HOME_MS}")
        t_hm = now()
        time.sleep(HOME_HOLD_S)
        w.writerow([r["seq"], r["label"], r["a1"], r["a2"], r["a3"],
                    t_ms, t_hs, t_he, t_hm, wall])
        out.flush()
        print(f"{r['seq']:>3} {r['label']:<4} {r['a1']:>3} {r['a2']:>3} {r['a3']:>3}")

    print("Done. Stop the recording.")
except KeyboardInterrupt:
    print("\nStopped (Ctrl+C). Sending the arm home... (press Ctrl+C again to skip)")
    try:
        ser.reset_input_buffer()
        send("H,1500")
        print("Arm is home. The log contains every point finished before the stop.")
    except KeyboardInterrupt:
        print("Exited without homing.")
    except Exception as e:
        print("Could not send the arm home:", e)
finally:
    if out:
        out.close()
    ser.close()
