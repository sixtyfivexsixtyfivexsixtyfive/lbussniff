#!/usr/bin/env python3
"""Checks lbus.py without a camera: made-up LBUS traffic, and a fake CANable on a pseudo terminal."""
import os, pty, random, subprocess, sys, threading, time, tty
HERE = os.path.dirname(os.path.abspath(__file__)); TOOL = os.path.join(HERE, "..", "lbus.py")
sys.path.insert(0, os.path.join(HERE, ".."))
import lbus

fails = 0
def check(name, ok, extra=""):
    global fails; fails += not ok
    print(("PASS " if ok else "FAIL ") + name + (f"  {extra}" if extra else ""))


def traffic(t, rec, rnd, style):
    """Messages at time t (ms). The record state hides in different places per style."""
    c = int(t / 10)
    out = [("101", bytes([c & 255, c >> 8 & 255, rnd.randrange(256), 0x40])),              # counter + motor position
           ("102", bytes([0x01, 0x80 | (int(t / 40) % 24), int(t / 1000) % 60, 0]))]        # timecode-like
    if style == "plain": out.append(("2A0", bytes([5, 0, 0x04 if rec else 0x02, 0xFF])))
    if style == "mux":
        k = c % 4; out.append(("300", bytes([k, 0x11, (1 if rec else 0) if k == 2 else rnd.randrange(2), 9])))
    if style == "mux2":
        k = c % 4; out.append(("18FF0102", bytes([7, k, 0xF0, (0x00 if rec else 0x80) if k == 3 else rnd.randrange(256)])))
    return out


def make(style, takes, seed=1, late=(150, 700), dur=6000, onchange=False):
    rnd = random.Random(seed); msgs, marks, t, state = [], [], 0.0, False
    real, flips = [], []
    for k in range(2 * takes + 1):
        t += dur + rnd.randrange(3000); real.append(t)
    end = real.pop()
    marks = [(r + rnd.randint(*late), k % 2 == 0, "") for k, r in enumerate(real)]
    t = 0.0; prev = None
    while t < end:
        rec = sum(r <= t for r in real) % 2 == 1
        for i, d in traffic(t, rec, rnd, style): msgs.append((t, i, d))
        if onchange and rec != prev: msgs.append((t, "444", bytes([0xAA, 1 if rec else 0])))
        prev = rec; t += 10
    return msgs, marks, end


def best(style, takes=5, **kw):
    m, k, e = make(style, takes, **kw); return lbus.find(m, k, e)[0]


r = best("plain")
check("plain bit found first", r and r[0]["id"] == "2A0" and r[0]["byte"] == 2 and r[0]["score"] == 1, str(r[0]) if r else "")
check("  and nothing else matches fully", {x["id"] for x in r if x["score"] >= .999} == {"2A0"})
r = best("mux")
check("bit behind a first-byte selector", r and (r[0]["id"], r[0]["prefix"], r[0]["byte"], r[0]["bit"], r[0]["on"]) == ("300", "02", 2, 0, 1), str(r[0]) if r else "")
r = best("mux2")
check("inverted bit behind a second-byte selector, long id", r and (r[0]["id"], r[0]["prefix"], r[0]["byte"], r[0]["bit"], r[0]["on"]) == ("18FF0102", "0703", 3, 7, 0), str(r[0]) if r else "")
r = [x for x in best("none", onchange=True) if x["score"] >= .999]
check("message sent only when the state changes", r and r[0]["id"] == "444" and r[0]["byte"] == 1, str(r[0]) if r else "")
r = [x for x in best("none") if x["score"] >= .999]
check("no record bit -> no false match", not r, str(r[:2]))
false = sum(bool([x for x in best("none", seed=s) if x["score"] >= .999]) for s in range(2, 8))
check("  same with 6 other random runs", false == 0, f"{false} false")
r = best("plain", late=(-600, 1200))
check("sloppy key presses", r and r[0]["id"] == "2A0" and r[0]["score"] == 1 and len(r[0]["lag"]) == 10)
for bad in (b"t12", b"t1239AA", b"t1232AA", b"\x07", b"T123", b"t1232AABBCC", b"r1230"):
    check(f"broken line {bad!r} ignored", lbus.parse(bad) is None)
check("whole lines read", lbus.parse(b"t1232AABB") == (0x123, False, b"\xaa\xbb") and lbus.parse(b"T18FF01020") == (0x18FF0102, True, b""))


class FakeCanable(threading.Thread):
    """Behaves like the CANable 2.5 slcan firmware; hears whole messages at one speed only.
    kind "old": the firmware that drops the silent setting on opening. kind "liar": says it is new, but opens in normal mode."""
    def __init__(self, speed, kind="new"):
        super().__init__(daemon=True); self.m, self.sl = pty.openpty(); tty.setraw(self.m); tty.setraw(self.sl)
        os.set_blocking(self.m, False); self.port = os.ttyname(self.sl); self.speed = speed; self.kind = kind; self.debug = False
        self.cmds, self.open_, self.silent, self.s, self.loud = [], False, False, None, False; self.rec = False; self.go = True
    def run(self):
        buf, rnd, t0 = b"", random.Random(3), time.monotonic()
        while self.go:
            try: buf += os.read(self.m, 4096)
            except (BlockingIOError, OSError): pass
            *ls, buf = buf.split(b"\r")
            for l in ls:
                c = l.decode("ascii", "replace")
                if not c: continue
                self.cmds.append(c)
                if c == "C": self.open_ = False; self.silent = self.debug = False; continue
                elif c[0] == "S": self.s = c
                elif c == "M1": self.silent = not self.open_
                elif c == "MD": self.debug = True
                elif c == "O":
                    if self.kind != "new": self.silent = False
                    self.open_ = True; self.loud |= not self.silent
                elif c == "V":
                    os.write(self.m, b"16e7497-dirty github.com/normaldotcom/canable2.git\r" if self.kind == "old" else
                             b"+Board: Multiboard\tMCU: STM32G431\tDevID: 1128\tFirmware: 2491680\tSlcan: 101\tClock: 160\tChannels: 1\tQuartz: No\tLimits: 512,256,128,128,32,32,16,16\tHAL: 1.2.5\tSerial: 20SECRET47\r"); continue
                if self.kind != "old": os.write(self.m, b"\r")
                if c == "O" and self.debug and self.kind != "old":
                    os.write(self.m, (b">Operation Mode: Monitoring\r" if self.silent else b"") + b">Nominal: 500k baud, 87.5%\r")
            if self.open_ and self.s == self.speed:
                for i, d in traffic((time.monotonic() - t0) * 1000, self.rec, rnd, "mux"):
                    try: os.write(self.m, f"t{i}{len(d)}{d.hex().upper()}\r".encode())
                    except BlockingIOError: pass
            time.sleep(0.005)


def session(speed, args, keys=(), kind="new"):
    fake = FakeCanable(speed, kind); fake.start()
    p = subprocess.Popen([sys.executable, TOOL, *args, "--port", fake.port, "--dwell", "0.3"], stdin=subprocess.PIPE,
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    if keys:
        while not fake.open_ or fake.s != speed: time.sleep(.05)
        time.sleep(1.2)
        for k in keys:
            if k != "q": fake.rec = not fake.rec; time.sleep(.1)
            p.stdin.write(k + "\n"); p.stdin.flush(); time.sleep(1.2)
    out = p.communicate(timeout=60)[0]; fake.go = False; fake.join(1)
    return fake, out, p.returncode

log = os.path.join(HERE, "tmp-e2e.csv")
f, out, rc = session("S6", ["listen", log, "--guard", "300"], ["hi5", "", "grip", "", "body", "", "", "", "", "", "q"])
os.path.exists(log) and os.remove(log)
check("whole run with a fake adapter: right speed", "Bus speed: 500 kbit/s" in out)
check("  finds the record bit", "id 300, byte 2, bit 0 (only messages that begin with 02): 1 = recording" in out)
check("  only listening commands were sent", set(f.cmds) <= lbus.ALLOWED, str(sorted(set(f.cmds))))
check("  silent mode set before every open", not f.loud)
check("  adapter closed at the end", f.cmds[-1] == "C")
if fails: print(out)
f, out, rc = session("none", ["speed"])
check("quiet bus: says what to check", "Nothing heard" in out and rc == 1 and not f.loud)
for what in ("check", "speed", "listen", "record"):
    f, out, rc = session("S6", [what], kind="old")
    check(f"firmware that ignores silent mode: '{what}' stops, bus never opened", rc == 1 and "cannot listen silently" in out and "O" not in f.cmds, out[-200:])
f, out, rc = session("S6", ["speed"], kind="liar")
check("adapter that does not confirm silent mode: closed at once", rc == 1 and "closed again" in out and f.cmds.count("O") == 1 and f.cmds[-1] == "C")
f, out, rc = session("S6", ["check"])
check("firmware 2.5 accepted, its serial number not shown", rc == 0 and "Ready to listen" in out and "Multiboard" in out and "SECRET" not in out, out)
from serial.tools import list_ports
keep = sys.platform, list_ports.comports, subprocess.run
sys.platform, list_ports.comports = "darwin", lambda: []
for usb, want in (('"USB Product Name" = "DFU in FS Mode"', "BOOT mode"), ('"USB Product Name" = "Keyboard"', "No CANable found")):
    subprocess.run = lambda *a, **k: subprocess.CompletedProcess(a, 0, stdout=usb)
    try: lbus.find_port(); said = ""
    except SystemExit as e: said = str(e)
    check(f"no port: says '{want}'", want in said, said[:60])
sys.platform, list_ports.comports, subprocess.run = keep
a = lbus.Adapter.__new__(lbus.Adapter)
for c in ("t1230", "T000000010", "r1230", "M0", "O1", "L", "A1"):
    try: a._send(c); ok = False
    except RuntimeError: ok = True
    except AttributeError: ok = False
    check(f"refuses to send {c}", ok)
print("ALL PASS" if not fails else f"{fails} FAILED"); sys.exit(bool(fails))
