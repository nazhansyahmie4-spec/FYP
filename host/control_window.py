"""Window for moving the servos by hand: a slider per servo, a speed limit, Home and Stop.

Usage: python control_window.py
Needs: pip install pyserial   (tkinter comes with the python.org installer on Windows)

The servos follow the sliders at no more than the chosen speed. The window sends the firmware many
0.1 s moves instead of one long move, so Stop takes effect at once and a pulled USB cable stops
the arm. Stop holds the servos where they are, still powered. In an emergency cut the 12 V.
The first Home after connecting is one 5 s move that Stop cannot interrupt, because the firmware
cannot say where the servos were left.
Close every other program that uses the port (Serial Monitor, run_chunk.py) before connecting.
"""
import sys
import threading
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial is missing. Run:  python -m pip install pyserial")

ANGLE_LIMIT = 135    # same as ANGLE_LIMIT in the firmware
STEP_MS = 100        # length of one small move
FIRST_HOME_MS = 5000
BOOT_S = 2.5         # time for the board to start, in case connecting resets it
SPEEDS = (5, 60, 15)  # slowest, fastest, default (deg/s)


class Rig:
    """Talks to the board from its own thread. The window only reads and sets the fields below.

    state: starting | need_home | homing | ready | no_driver | lost
    pos and target are commanded angles in degrees. Nothing on the rig measures them.
    """

    def __init__(self, port):
        self.lock = threading.RLock()
        self.pos, self.target = [0.0] * 3, [0.0] * 3
        self.speed = SPEEDS[2]
        self.state, self.error = "starting", ""
        self.changes = 0          # goes up when target changes other than by set_target
        self.running = True
        self.ser = serial.Serial()
        self.ser.port, self.ser.baudrate = port, 115200
        self.ser.timeout, self.ser.write_timeout = 0.05, 2
        self.ser.dtr = False      # keep the USB-serial chip from resetting the ESP32
        self.ser.rts = False
        self.ser.open()
        self.opened = time.monotonic()
        self.buf = b""
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    # ---- called by the window
    def set_target(self, i, deg):
        with self.lock:
            if self.state == "ready":
                self.target[i] = float(min(max(deg, 0), ANGLE_LIMIT))

    def home(self):
        with self.lock:
            if self.state == "ready":
                self._retarget([0.0] * 3)
            elif self.state == "need_home":
                self.state = "homing"

    def stop(self):
        with self.lock:
            if self.state == "ready":
                self._retarget([float(round(p)) for p in self.pos])

    def close(self):
        self.running = False
        self.thread.join(timeout=2)
        self.ser.close()

    # ---- serial thread
    def _retarget(self, target):
        self.target = target
        self.changes += 1

    def _read_line(self):
        """one line from the board, or None if none is complete yet"""
        if b"\n" not in self.buf:
            self.buf += self.ser.read(self.ser.in_waiting or 1)
        if b"\n" not in self.buf:
            return None
        line, self.buf = self.buf.split(b"\n", 1)
        line = line.decode(errors="replace").strip()
        with self.lock:
            if "PCA9685 NOT FOUND" in line:
                self.state = "no_driver"
            elif "PCA9685 found" in line:
                self.state = "starting"
            elif line == "READY":        # the board has just started and put the servos at 0
                self.pos = [0.0] * 3
                self._retarget([0.0] * 3)
                if self.state != "no_driver":
                    self.state = "ready"
        return line

    def _send(self, line, ms):
        """send a move and wait until the board says it is finished"""
        self.ser.write((line + "\n").encode())
        end = time.monotonic() + ms / 1000 + 3
        # when closing, let a small step finish but do not wait for the long first Home
        while time.monotonic() < end and (self.running or ms <= STEP_MS):
            reply = self._read_line()
            if reply == "OK":
                return True
            if reply == "READY":         # the board restarted, so the move is gone
                return False
            if reply == "ERR":
                break
        if self.running:
            raise OSError("The board stopped answering. Check the USB cable and the port.")
        return False

    def _next_step(self):
        with self.lock:
            if self.state != "ready" or self.pos == self.target:
                return None
            most = self.speed * STEP_MS / 1000
            # stored before sending, so that Stop holds the end of the step already under way
            self.pos = [p + min(max(t - p, -most), most) for p, t in zip(self.pos, self.target)]
            return "A,{:.2f},{:.2f},{:.2f},{}".format(*self.pos, STEP_MS)

    def _run(self):
        try:
            while self.running:
                step = self._next_step()
                if step:
                    self._send(step, STEP_MS)
                elif self.state == "homing":
                    if self._send(f"H,{FIRST_HOME_MS}", FIRST_HOME_MS):
                        with self.lock:
                            self.pos = [0.0] * 3
                            self._retarget([0.0] * 3)
                            self.state = "ready"
                else:
                    self._read_line()
                    with self.lock:
                        if self.state == "starting" and time.monotonic() - self.opened > BOOT_S:
                            self.state = "need_home"
        except (OSError, serial.SerialException) as e:
            with self.lock:
                self.state, self.error = "lost", str(e)


MESSAGES = {
    "off": "Choose the board's port and click Connect. Keep clear: the servos may jump to 0°.",
    "starting": "Connecting...",
    "need_home": "Connected. Click Home to unlock the sliders. The servos take 5 s to reach 0°.",
    "homing": "Going to 0°. Stop cannot interrupt this move.",
    "ready": "Ready. The servos follow the sliders.",
    "no_driver": "The board cannot find the servo driver (PCA9685). Check its wires and power, "
                 "then press the board's reset button.",
}
USB_CHIPS = (0x303A, 0x10C4, 0x1A86, 0x0403)  # Espressif, CP210x, CH34x, FTDI


def main():
    try:
        import tkinter as tk
        from tkinter import messagebox, ttk
    except ImportError:
        sys.exit("tkinter is missing from this Python. Install Python from python.org and run "
                 "this script with it.")

    if sys.platform == "win32":
        try:
            import ctypes
            ctypes.windll.shcore.SetProcessDpiAwareness(1)  # sharp text on high-DPI screens
        except (AttributeError, OSError):
            pass

    root = tk.Tk()
    root.title("Servo control")
    root.resizable(False, False)
    rig, seen, closing = None, -1, False
    ports = {}

    top = ttk.Frame(root, padding=12)
    top.grid(sticky="ew")
    top.columnconfigure(0, weight=1)
    port_box = ttk.Combobox(top, state="readonly", width=46)
    port_box.grid(row=0, column=0, sticky="ew")

    def refresh():
        found = sorted(list_ports.comports(), key=lambda p: p.vid not in USB_CHIPS)
        ports.clear()
        ports.update({f"{p.device}  {p.description}": p.device for p in found})
        port_box["values"] = list(ports)
        port_box.set(next(iter(ports), ""))

    def connect():
        nonlocal rig, seen
        if rig:
            if rig.state == "ready":
                rig.stop()
            rig.close()
            rig = None
            return
        if not port_box.get():
            messagebox.showinfo("No port", "Plug in the board's USB cable, then click Refresh.")
            return
        try:
            rig = Rig(ports[port_box.get()])
            rig.speed = speed.get()
            seen = -1
        except (OSError, serial.SerialException) as e:
            messagebox.showerror("Cannot open the port", "Close any Serial Monitor or other "
                                 f"program that uses the board, then try again.\n\n{e}")

    refresh_btn = ttk.Button(top, text="Refresh", command=refresh)
    refresh_btn.grid(row=0, column=1, padx=6)
    connect_btn = ttk.Button(top, text="Connect", command=connect)
    connect_btn.grid(row=0, column=2)

    mid = ttk.Frame(root, padding=(12, 0))
    mid.grid(sticky="ew")
    sliders, now_labels = [], []

    def slide(i, value):
        if rig:
            rig.set_target(i, float(value))

    def nudge(i, by):
        sliders[i].set(sliders[i].get() + by)

    for i in range(3):
        ttk.Label(mid, text=f"Servo {i + 1}\nplug {i + 1}").grid(row=i, column=0, padx=(0, 10))
        minus = ttk.Button(mid, text="−1°", width=4, command=lambda i=i: nudge(i, -1))
        minus.grid(row=i, column=1)
        s = tk.Scale(mid, from_=0, to=ANGLE_LIMIT, orient="horizontal", length=380,
                     tickinterval=45, command=lambda v, i=i: slide(i, v))
        s.grid(row=i, column=2, padx=6, pady=4)
        plus = ttk.Button(mid, text="+1°", width=4, command=lambda i=i: nudge(i, 1))
        plus.grid(row=i, column=3)
        lab = ttk.Label(mid, width=9, anchor="e")
        lab.grid(row=i, column=4, padx=(8, 0))
        sliders.append(s)
        now_labels.append(lab)

    def set_speed(value):
        if rig:
            rig.speed = float(value)

    ttk.Label(mid, text="Speed\n(°/s)").grid(row=3, column=0, padx=(0, 10))
    speed = tk.Scale(mid, from_=SPEEDS[0], to=SPEEDS[1], orient="horizontal", length=380,
                     command=set_speed)
    speed.set(SPEEDS[2])
    speed.grid(row=3, column=2, padx=6, pady=(4, 10))

    low = ttk.Frame(root, padding=12)
    low.grid(sticky="ew")
    low.columnconfigure((0, 1), weight=1)
    home_btn = ttk.Button(low, text="Home (all to 0°)", command=lambda: rig and rig.home())
    home_btn.grid(row=0, column=0, sticky="ew", padx=(0, 6), ipady=8)
    stop_btn = ttk.Button(low, text="Stop (Esc)", command=lambda: rig and rig.stop())
    stop_btn.grid(row=0, column=1, sticky="ew", ipady=8)
    root.bind("<Escape>", lambda e: rig and rig.stop())
    status = ttk.Label(low, wraplength=560)
    status.grid(row=1, column=0, columnspan=2, sticky="w", pady=(12, 4))
    ttk.Label(low, wraplength=560, text="Stop holds the servos where they are, still powered. "
              "In an emergency, cut the 12 V.").grid(row=2, column=0, columnspan=2, sticky="w")

    def update():
        nonlocal seen
        state = "off"
        if rig:
            with rig.lock:
                state, pos, target, changes = rig.state, rig.pos, list(rig.target), rig.changes
            if state == "ready" and changes != seen:
                seen = changes
                for s, t in zip(sliders, target):
                    s.config(state="normal", fg="black")  # a disabled Scale ignores set()
                    s.set(t)
            for lab, p in zip(now_labels, pos):
                lab["text"] = f"now {p:.0f}°" if state == "ready" else ""
        else:
            for lab in now_labels:
                lab["text"] = ""
        for s in sliders:
            on = state == "ready" and not closing
            s.config(state="normal" if on else "disabled", fg="black" if on else "gray60")
        home_btn["state"] = "normal" if state in ("ready", "need_home") else "disabled"
        stop_btn["state"] = "normal" if state == "ready" else "disabled"
        connect_btn["text"] = "Disconnect" if rig else "Connect"
        port_box["state"] = "disabled" if rig else "readonly"
        refresh_btn["state"] = "disabled" if rig else "normal"
        status["text"] = (f"Connection lost. Click Disconnect, then Connect. {rig.error}"
                          if state == "lost" else MESSAGES[state])
        if closing and (state != "ready" or not any(pos)):
            rig.close()
            root.destroy()
            return
        root.after(50, update)

    def on_close():
        nonlocal closing
        if rig and rig.state == "ready" and any(rig.pos) and not closing:
            go = messagebox.askyesnocancel(
                "Return to 0° first?", "The servos are not at 0°. If they stay there, they can "
                "jump to 0° at full speed the next time the board starts.\n\nGo to 0° first?")
            if go is None:
                return
            if go:
                closing = True
                rig.home()
                return
        if rig:
            rig.close()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    refresh()
    update()
    root.mainloop()


if __name__ == "__main__":
    main()
