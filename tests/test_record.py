#!/usr/bin/env python3
"""Checks the full recorder and its report without a camera. Independent of test_lbus.py; both can run at once."""
import csv, json, os, pty, random, shutil, struct, subprocess, sys, tempfile, threading, time, tty
HERE = os.path.dirname(os.path.abspath(__file__)); TOOL = os.path.join(HERE, "..", "lbus.py")
sys.path.insert(0, os.path.join(HERE, ".."))
import lbus
fails = 0
def check(name, ok, extra=""):
    global fails; fails += not ok
    print(("PASS " if ok else "FAIL ") + name + (f"  {extra}" if extra else ""))

NAME = b"SIGNATURE PRIME 47 T1.8  "
def bus(c, st, rnd):
    """All messages of one 10 ms tick, as adapter lines."""
    out = [("t", "101", bytes([c & 255, c >> 8 & 255, rnd.randrange(256)])), ("t", "120", bytes([0x10, 1 if st["rec"] else 0])),
           ("t", "2B0", bytes([3]) + struct.pack(">I", st["iso"])) if c % 3 == 0 else ("t", "2B0", bytes([4]) + struct.pack("<H", round(st["shutter"] * 10)) + b"\0\0"),
           ("T", "18EF0102", struct.pack("<f", st["focus"]) + b"\1\2")]
    k = c % 5; out.append(("t", "3C0", NAME[k * 5:k * 5 + 5]))
    lines = [f"{a}{i}{len(d)}{d.hex().upper()}" for a, i, d in out]
    if c % 20 == 0: lines.append("r7012")
    return lines

# one adapter line -> one log line
check("log line, short id", lbus.candump(b"t1232AABB", 12.5) == "(12.500000) can0 123#AABB")
check("log line, long id", lbus.candump(b"T18ef01020", 1) == "(1.000000) can0 18EF0102#")
check("log line, request", lbus.candump(b"r7012", 1) == "(1.000000) can0 701#R2")
check("broken lines refused", not any(lbus.candump(b, 1) for b in (b"t1233AABB", b"t12", b"r7012AA", b"x", b"T1232AABB")))

# a made-up session on disk, no waiting
tmp = tempfile.mkdtemp(prefix="lbus-test-"); d = os.path.join(tmp, "s"); os.makedirs(d)
rnd = random.Random(2); st = dict(rec=False, iso=800, shutter=172.8, focus=1.5); T0 = 1.8e9
acts, notes = [], []
def step(name, t, changes):
    notes.append((t, "begin", name, ""))
    for k, (key, v) in enumerate(changes):
        at = t + 3 + 5 * k; acts.append((at, key, v))
        notes.append((at + .8, "mark", "REC" if v else "STBY", "") if key == "rec" else (at + .8, "value", name, f"{v}"))
    e = t + 5 + 5 * len(changes); notes.append((e, "end", name, "")); return e
t = step("quiet", 0, [])
t = step("takes", t, [("rec", x % 2 == 0) for x in range(10)])
t = step("focus", t, [("focus", v) for v in (0.6, 2.4, 9.5)])
t = step("iso", t, [("iso", v) for v in (1600, 400, 3200)])
t = step("shutter", t, [("shutter", v) for v in (90, 45.5, 180)])
t = step("playback", t, [])
with open(os.path.join(d, "raw.log"), "w") as f:
    for c in range(int(t * 100)):
        now = c / 100
        while acts and acts[0][0] <= now: st[acts[0][1]] = acts[0][2]; acts.pop(0)
        for l in bus(c, st, rnd): f.write(lbus.candump(l.encode(), T0 + now) + "\n")
    f.write("(18000")                                     # cut off, as after a crash
with open(os.path.join(d, "notes.csv"), "w", newline="") as f:
    w = csv.writer(f); w.writerow(["time", "kind", "step", "text"]); w.writerows([(f"{T0 + a:.6f}", *b) for a, *b in notes])
s = time.time(); R = lbus.full_report(d, say=lambda x: None); took = time.time() - s; txt = "\n".join(R)
def line(start): return next((x for x in R if x.strip().startswith(start)), "")
after = lambda head: "\n".join(R[R.index(next(x for x in R if x.strip().startswith(head))) + 1:][:6])
check("report: every id listed", all(line(i) for i in ("101", "120", "2B0", "3C0", "18EF0102")) and "701" in txt and "x request" in txt)
check("report: ISO step names its message", line("iso:").strip() == "iso: 2B0 byte 3-4", line("iso:"))
check("report: focus step names its message", "18EF0102 byte 0-3" in line("focus:"), line("focus:"))
check("report: untouched step changes nothing", line("playback:").strip() == "playback: nothing in the known messages", line("playback:"))
check("report: clocks listed apart", "101 byte" in line("all the time:") and txt.count("101 byte") == 1, line("all the time:"))
check("typed ISO found", "id 2B0, from byte 1, 4 bytes, high first, in messages that begin with 03" in after("iso ("), after("iso (").split("\n")[0])
check("typed shutter found, value x 10", "id 2B0, from byte 1, 2 bytes, low first, value x 10, in messages that begin with 04" in after("shutter ("))
check("typed focus found as float", "id 18EF0102, from byte 0, float, low first" in after("focus ("))
check("lens name put together, once", txt.count("SIGNATURE PRIME 47 T1.8") == 1)
check("record bit found", "id 120, byte 1, bit 0: 1 = recording" in txt)
check("report saved, cut-off last line survived", os.path.exists(os.path.join(d, "report.txt")), f"{took:.1f} s")
try:
    import can
    n = sum(1 for _ in can.LogReader(os.path.join(d, "good.log"))) if shutil.copy(os.path.join(d, "raw.log"), os.path.join(d, "good.log")) and \
        open(os.path.join(d, "good.log"), "r+").write(open(os.path.join(d, "raw.log")).read().rsplit("\n", 1)[0] + "\n      ") else 0
    check("raw.log opens in another CAN program (python-can)", n == sum("#" in l for l in open(os.path.join(d, "raw.log"))), f"{n} messages")
except ImportError: print("SKIP python-can not installed")
check("wrong typed values are not 'found'", lbus.look_up(lbus.load_folder(d)[0], [(60000, "777"), (65000, "1234"), (70000, "5678")]) == [])

# the real program, talking to a fake adapter
class Fake(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True); self.m, sl = pty.openpty(); tty.setraw(self.m); tty.setraw(sl); self.sl = sl
        os.set_blocking(self.m, False); self.port = os.ttyname(sl); self.cmds, self.on, self.silent, self.loud, self.s, self.debug = [], False, False, False, None, False
        self.st = dict(rec=False, iso=800, shutter=172.8, focus=1.5); self.sent = 0; self.go = True
    def run(self):
        buf, c, r = b"", 0, random.Random(1)
        while self.go:
            try: buf += os.read(self.m, 4096)
            except (BlockingIOError, OSError): pass
            *ls, buf = buf.split(b"\r")
            for l in filter(None, ls):
                x = l.decode("ascii", "replace"); self.cmds.append(x)
                if x == "C": self.on = self.silent = self.debug = False; continue
                elif x[0] == "S": self.s = x
                elif x == "M1": self.silent = not self.on
                elif x == "MD": self.debug = True
                elif x == "O": self.on = True; self.loud |= not self.silent
                elif x == "V": os.write(self.m, b"+Board: Multiboard\tFirmware: 2491680\tSlcan: 101\tSerial: 20SECRET47\r"); continue
                os.write(self.m, b"\r" + (b">Operation Mode: Monitoring\r>Nominal: 250k baud, 87.5%\r" if x == "O" and self.debug and self.silent else b""))
            if self.on and self.s == "S5":
                out = bus(c, self.st, r) + (["t12"] if c == 50 else []); c += 1
                try: os.write(self.m, "".join(x + "\r" for x in out).encode()); self.sent += len(out)
                except BlockingIOError: pass
            time.sleep(.01)

def run(script, folder):
    f = Fake(); f.start()
    p = subprocess.Popen([sys.executable, "-u", TOOL, "record", folder, "--port", f.port, "--speed", "250000", "--guard", "200"],
                         stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
    for l in ("ALEXA Mini LF", "7.3", "47 mm", "Hi-5, cforce"): p.stdin.write(l + "\n")
    p.stdin.flush()
    while not f.on: time.sleep(.02)
    for wait, act, text in script:
        time.sleep(wait)
        if act: f.st.update(act); time.sleep(.15)
        try: p.stdin.write(text + "\n"); p.stdin.flush()
        except BrokenPipeError: break
    out = p.communicate(timeout=60)[0]; f.go = False; f.join(1); return f, out
takes = [(.9, {"rec": k % 2 == 0}, "") for k in range(10)] + [(.9, None, "next")]
f, out = run([(1.5, None, "")] + takes + [(.3, None, "skip"), (.2, None, "skip"), (.2, None, "skip"), (.2, None, "skip"), (.2, None, "Zeiss 35"), (.2, None, ""),
              (.5, {"iso": 1600}, "1600"), (.5, {"iso": 400}, "400"), (.5, {"iso": 3200}, "ISO 3200"), (.4, None, ""), (.3, None, "quit")], os.path.join(tmp, "e2e"))
e = os.path.join(tmp, "e2e"); J = json.load(open(os.path.join(e, "session.json")))
got = sum(1 for _ in open(os.path.join(e, "raw.log")))
seq = [int(l.split("#")[1][:2], 16) for l in open(os.path.join(e, "raw.log")) if " 101#" in l]
check("whole run: nothing lost", f.sent == got + J["broken_lines"] and all((b - a) % 256 == 1 for a, b in zip(seq, seq[1:])), f"sent {f.sent}, saved {got} + {J['broken_lines']} broken")
check("  broken line kept in its own file", J["broken_lines"] == 1 and "t12" in open(os.path.join(e, "broken.txt")).read())
check("  session facts saved", J["camera"] == "ALEXA Mini LF" and J["bus_speed"] == 250000 and J["steps_done"] == ["quiet", "takes", "lens", "iso"] and J["steps_skipped"][-1] == "shutter", str(J["steps_done"]))
check("  adapter named without its serial number", "Multiboard" in J["adapter"] and "SECRET" not in json.dumps(J), J["adapter"])
check("  report shows ISO and the record bit", "id 2B0, from byte 1, 4 bytes, high first" in out and "id 120, byte 1, bit 0: 1 = recording" in out)
check("  only listening commands, silent before open", set(f.cmds) <= lbus.ALLOWED and not f.loud and f.cmds[-1] == "C")
if fails: print(out[-3500:]); print(txt[:2500])
shutil.rmtree(tmp)
print("ALL PASS" if not fails else f"{fails} FAILED"); sys.exit(bool(fails))
