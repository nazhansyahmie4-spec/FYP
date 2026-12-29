"""Window for moving the servos by hand: a slider per servo, a speed limit, Home and Stop.

Usage: python control_window.py
Needs: pip install pyserial   (tkinter comes with the python.org installer on Windows)

The servos follow the sliders at no more than the chosen speed. The window sends the firmware many
0.1 s moves instead of one long move, so Stop takes effect at once and a pulled USB cable stops
the arm. Stop holds the servos where they are, still powered. In an emergency cut the 12 V.
Each servo's plug on the PCA9685 is chosen in the window and remembered in control_window.json.
Plugs other than 1, 2 and 3 need the firmware that knows the M command. run_chunk.py always uses
plugs 1, 2, 3 in that order, whatever is chosen here.
The first Home after connecting is one 5 s move that Stop cannot interrupt, because the firmware
cannot say where the servos were left.
Close every other program that uses the port (Serial Monitor, run_chunk.py) before connecting.
"""
import json
import sys
import threading
import time
from pathlib import Path

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial is missing. Run:  python -m pip install pyserial")

ANGLE_LIMIT = 135    # same as ANGLE_LIMIT in the firmware
STEP_MS = 100        # length of one small move
FIRST_HOME_MS = 5000
BOOT_S = 2.5         # time for the board to start, in case connecting resets it
DEFAULT_PLUGS = (1, 2, 3)   # what the firmware homes at boot and the A and H commands use
SETTINGS = Path(__file__).with_suffix(".json")
SPEEDS = (5, 60, 15)  # slowest, fastest, default (deg/s)
THEME = {                # every colour in the window
    "bg": "#16202b",         # window
    "field": "#223142",      # buttons, lists and locked slider tracks
    "hover": "#30455c",
    "border": "#3d5269",
    "text": "#e8eef4",
    "off": "#75879a",        # text of anything disabled
    "accent": "#2dd4bf",     # slider tracks and the Home button
    "accent_hover": "#5eead4",
    "on_accent": "#0b1f1d",  # text on the accent colour
    "stop": "#d32f3f",
    "stop_hover": "#b32534",
    "on_stop": "#ffffff",
}


class Rig:
    """Talks to the board from its own thread. The window only reads and sets the fields below.

    state: starting | need_home | homing | ready | no_driver | lost
    pos and target are commanded angles in degrees. Nothing on the rig measures them.
    """

    def __init__(self, port, plugs=DEFAULT_PLUGS):
        self.lock = threading.RLock()
        self.plugs = tuple(plugs)
        self.angle = [0.0] * 16   # commanded angle of each plug
        self.known = set()        # plugs whose angle above is right
        self.target = [0.0] * 3
        self.notice = ""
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

    @property
    def pos(self):
        with self.lock:
            return [self.angle[p] for p in self.plugs]

    # ---- called by the window
    def set_plugs(self, plugs):
        """choose the plug of each servo; whatever was moving stops where it is"""
        with self.lock:
            if self.state == "homing" or tuple(plugs) == self.plugs:
                return
            self.plugs, self.notice = tuple(plugs), ""
            if self.state in ("ready", "need_home"):
                self._settle()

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
    def _settle(self):
        """unlock the sliders if the angle of every chosen plug is known"""
        self._retarget(self.pos)
        self.state = "ready" if self.known.issuperset(self.plugs) else "need_home"

    def _command(self, angles, ms):
        if set(self.plugs) == set(DEFAULT_PLUGS):   # works with every firmware version
            by_plug = dict(zip(self.plugs, angles))
            return "A,{:.2f},{:.2f},{:.2f},{}".format(*(by_plug[p] for p in DEFAULT_PLUGS), ms)
        pairs = ",".join(f"{p},{a:.2f}" for p, a in zip(self.plugs, angles))
        return f"M,{pairs},{ms}"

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
                self.angle = [0.0] * 16
                self.known = set(DEFAULT_PLUGS)
                self._retarget([0.0] * 3)
                if self.state != "no_driver":
                    self._settle()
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
            if reply == "ERR" and line[0] == "M":
                with self.lock:          # firmware from before the M command
                    self.notice = ("The firmware on the board only knows plugs 1, 2 and 3. Upload "
                                   "the new firmware to use the others.")
                    self.plugs = DEFAULT_PLUGS
                    self._settle()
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
            new = [p + min(max(t - p, -most), most) for p, t in zip(self.pos, self.target)]
            for plug, a in zip(self.plugs, new):
                self.angle[plug] = a
            return self._command(new, STEP_MS)

    def _run(self):
        try:
            while self.running:
                step = self._next_step()
                if step:
                    self._send(step, STEP_MS)
                elif self.state == "homing":
                    if self._send(self._command([0.0] * 3, FIRST_HOME_MS), FIRST_HOME_MS):
                        with self.lock:
                            for p in self.plugs:
                                self.angle[p] = 0.0
                            self.known.update(self.plugs)
                            self._settle()
                else:
                    self._read_line()
                    with self.lock:
                        if self.state == "starting" and time.monotonic() - self.opened > BOOT_S:
                            self._settle()
        except (OSError, serial.SerialException) as e:
            with self.lock:
                self.state, self.error = "lost", str(e)


MESSAGES = {
    "off": "Choose the board's port and click Connect. Keep clear: the servos may jump to 0°.",
    "starting": "Connecting...",
    "need_home": "Keep clear and click Home to unlock the sliders. It takes 5 s. A servo on a plug that "
                 "has not been used since the board started can jump to 0°.",
    "homing": "Going to 0°. Stop cannot interrupt this move.",
    "ready": "Ready. The servos follow the sliders.",
    "no_driver": "The board cannot find the servo driver (PCA9685). Check its wires and power, "
                 "then press the board's reset button.",
}
USB_CHIPS = (0x303A, 0x10C4, 0x1A86, 0x0403)  # Espressif, CP210x, CH34x, FTDI


def load_plugs():
    try:
        plugs = tuple(json.loads(SETTINGS.read_text())["plugs"])
        if len(plugs) == len(set(plugs)) == 3 and all(p in range(16) for p in plugs):
            return plugs
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return DEFAULT_PLUGS


def choose(plugs, i, plug):
    """plugs after giving servo i this plug; a servo that already had it takes the old one"""
    return tuple(plug if k == i else plugs[i] if p == plug else p for k, p in enumerate(plugs))


def apply_theme(root, ttk):
    c = THEME
    root.configure(bg=c["bg"])
    style = ttk.Style(root)
    style.theme_use("clam")  # the native Windows and macOS themes ignore button colours
    style.configure(".", background=c["bg"], foreground=c["text"], bordercolor=c["border"],
                    lightcolor=c["field"], darkcolor=c["field"], focuscolor=c["accent"])

    def button(name, bg, hover, fg):
        style.configure(name, background=bg, foreground=fg, lightcolor=bg, darkcolor=bg,
                        focuscolor=fg)
        # the first match wins, so disabled comes first
        fill = [("disabled", c["bg"]), ("active", hover)]
        style.map(name, background=fill, lightcolor=fill, darkcolor=fill,
                  foreground=[("disabled", c["off"])])

    button("TButton", c["field"], c["hover"], c["text"])
    button("Home.TButton", c["accent"], c["accent_hover"], c["on_accent"])
    button("Stop.TButton", c["stop"], c["stop_hover"], c["on_stop"])
    style.configure("TCombobox", arrowcolor=c["text"], background=c["field"],
                    fieldbackground=c["field"], selectbackground=c["field"],
                    selectforeground=c["text"])
    style.map("TCombobox",
              fieldbackground=[("disabled", c["bg"]), ("readonly", c["field"])],
              background=[("disabled", c["bg"]), ("active", c["hover"])],
              foreground=[("disabled", c["off"]), ("readonly", c["text"])],
              selectforeground=[("disabled", c["off"])],
              selectbackground=[("disabled", c["bg"])],
              arrowcolor=[("disabled", c["off"])])
    # the drop-down list and its scroll bar are separate widgets
    style.configure("TScrollbar", background=c["field"], troughcolor=c["bg"],
                    arrowcolor=c["text"])
    style.map("TScrollbar", background=[("active", c["hover"])])
    root.option_add("*TCombobox*Listbox.background", c["field"])
    root.option_add("*TCombobox*Listbox.foreground", c["text"])
    root.option_add("*TCombobox*Listbox.selectBackground", c["accent"])
    root.option_add("*TCombobox*Listbox.selectForeground", c["on_accent"])


def scale_colours(on):
    """colours of a slider (a tk widget, which the ttk style does not reach)"""
    c = THEME   # tk paints the handle in the same colour as the area around the track
    return {"fg": c["text"] if on else c["off"], "bg": c["bg"],
            "troughcolor": c["accent"] if on else c["field"],
            "activebackground": c["hover"], "highlightthickness": 1,
            "highlightbackground": c["bg"], "highlightcolor": c["accent"]}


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
    apply_theme(root, ttk)
    rig, seen, closing = None, -1, False
    plugs, notice = load_plugs(), ""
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
        nonlocal rig, seen, notice
        notice = ""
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
            rig = Rig(ports[port_box.get()], plugs)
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
    sliders, now_labels, plug_boxes = [], [], []

    def slide(i, value):
        if rig:
            rig.set_target(i, float(value))

    def nudge(i, by):
        sliders[i].set(sliders[i].get() + by)

    def pick(i):
        nonlocal plugs, notice
        plugs, notice = choose(plugs, i, int(plug_boxes[i].get())), ""
        plug_boxes[i].selection_clear()
        if rig:
            rig.set_plugs(plugs)
        try:
            SETTINGS.write_text(json.dumps({"plugs": plugs}))
        except OSError:
            pass  # only means the choice is not remembered

    for i in range(3):
        name = ttk.Frame(mid)
        name.grid(row=i, column=0, padx=(0, 10))
        ttk.Label(name, text=f"Servo {i + 1}").grid(row=0, column=0, columnspan=2, sticky="w")
        ttk.Label(name, text="on plug").grid(row=1, column=0, padx=(0, 4))
        box = ttk.Combobox(name, state="readonly", width=3, values=list(range(16)))
        box.grid(row=1, column=1)
        box.bind("<<ComboboxSelected>>", lambda e, i=i: pick(i))
        plug_boxes.append(box)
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

    ttk.Label(mid, text="Speed\n(°/s)").grid(row=3, column=0, sticky="w", padx=(0, 10))
    speed = tk.Scale(mid, from_=SPEEDS[0], to=SPEEDS[1], orient="horizontal", length=380,
                     command=set_speed)
    speed.config(**scale_colours(True))
    speed.set(SPEEDS[2])
    speed.grid(row=3, column=2, padx=6, pady=(4, 10))

    low = ttk.Frame(root, padding=12)
    low.grid(sticky="ew")
    low.columnconfigure((0, 1), weight=1)
    home_btn = ttk.Button(low, text="Home (all to 0°)", style="Home.TButton",
                          command=lambda: rig and rig.home())
    home_btn.grid(row=0, column=0, sticky="ew", padx=(0, 6), ipady=8)
    stop_btn = ttk.Button(low, text="Stop (Esc)", style="Stop.TButton",
                          command=lambda: rig and rig.stop())
    stop_btn.grid(row=0, column=1, sticky="ew", ipady=8)
    root.bind("<Escape>", lambda e: rig and rig.stop())
    status = ttk.Label(low, wraplength=660)
    status.grid(row=1, column=0, columnspan=2, sticky="w", pady=(12, 4))
    ttk.Label(low, wraplength=660, text="Stop holds the servos where they are, still powered. "
              "In an emergency, cut the 12 V.").grid(row=2, column=0, columnspan=2, sticky="w")

    def update():
        nonlocal seen, plugs, notice
        state = "off"
        if rig:
            with rig.lock:
                state, pos, target, changes = rig.state, rig.pos, list(rig.target), rig.changes
                if rig.notice:           # the board refused the chosen plugs
                    plugs, notice = rig.plugs, rig.notice
            if state == "ready" and changes != seen:
                seen = changes
                for s, t in zip(sliders, target):
                    s.config(state="normal", **scale_colours(True))  # a disabled Scale ignores set()
                    s.set(t)
            for lab, p in zip(now_labels, pos):
                lab["text"] = f"now {p:.0f}°" if state == "ready" else ""
        else:
            for lab in now_labels:
                lab["text"] = ""
        for box, p in zip(plug_boxes, plugs):
            box.set(p)
            box["state"] = "disabled" if state == "homing" or closing else "readonly"
        for s in sliders:
            on = state == "ready" and not closing
            s.config(state="normal" if on else "disabled", **scale_colours(on))
        home_btn["state"] = "normal" if state in ("ready", "need_home") else "disabled"
        stop_btn["state"] = "normal" if state == "ready" else "disabled"
        connect_btn["text"] = "Disconnect" if rig else "Connect"
        port_box["state"] = "disabled" if rig else "readonly"
        refresh_btn["state"] = "disabled" if rig else "normal"
        status["text"] = (f"Connection lost. Click Disconnect, then Connect. {rig.error}"
                          if state == "lost" else MESSAGES[state])
        if state != "lost" and notice:
            status["text"] = f"{notice} {status['text']}"
        elif state == "ready" and plugs != DEFAULT_PLUGS:
            status["text"] += " run_chunk.py still uses plugs 1, 2, 3 in that order."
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
