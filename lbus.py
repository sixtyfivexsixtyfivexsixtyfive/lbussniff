#!/usr/bin/env python3
"""Listen to an ARRI LBUS (CAN bus) with a CANable and find the message that follows the camera's record state.

  python3 lbus.py check                 is the adapter there, and can it listen?
  python3 lbus.py speed                 find the bus speed
  python3 lbus.py listen                log everything; press Enter when the camera starts and when it stops
  python3 lbus.py find logs/NAME.csv    which bit follows the record state
  python3 lbus.py record                save EVERYTHING on the bus, with a guided list of things to do
  python3 lbus.py report logs/FOLDER    what is on the bus, and what each step changed (record runs it too)
  python3 lbus.py upload logs/FOLDER    put a recording on GitHub for everyone (record offers it too)

It never sends anything to the bus. Adapter._send refuses every command that is not in ALLOWED, and the
adapter is put in its silent mode (M1) before each open. Needs pyserial. Log times are milliseconds.
"""
import argparse, base64, collections, csv, glob, gzip, itertools, json, math, os, re, struct, subprocess, sys, threading, time

SPEEDS = {1000000: "S8", 500000: "S6", 250000: "S5", 125000: "S4", 800000: "S7", 100000: "S3", 50000: "S2", 20000: "S1", 10000: "S0"}
ALLOWED = {"C", "O", "V", "M1", "MD"} | set(SPEEDS.values())
CANABLE_IDS = {(0x16D0, 0x117E), (0xAD50, 0x60C4)}
FRAME = re.compile(rb"^(?:t([0-9A-Fa-f]{3})|T([0-9A-Fa-f]{8}))([0-8])((?:[0-9A-Fa-f]{2})*)$")
GUARD_MS = 1500


def parse(line):
    """One slcan line -> (id, extended, data) or None."""
    m = FRAME.match(line)
    if not m or len(m[4]) != 2 * int(m[3]):
        return None
    return int(m[1] or m[2], 16), bool(m[2]), bytes.fromhex(m[4].decode())


# ------------------------------------------------------------------------------- adapter
NOT_SILENT = """STOPPED, nothing was opened: this CANable cannot listen silently.
Its firmware accepts the silent setting but then ignores it. It would answer messages on the camera's
bus and, at a wrong speed, disturb them. Do not connect it to a camera with this firmware.
It needs the "CANable 2.5" slcan firmware. How to change it: see "Firmware" in README.md"""


class NotSilent(Exception):
    pass


class Adapter:
    def __init__(self, port):
        import serial
        self.s = serial.Serial(port, 115200, timeout=0.05)
        self.buf = b""
        self.bad = 0
        self.can_be_silent = False
        self.s.write(b"\r")
        self._send("C")

    def _send(self, cmd):
        if cmd not in ALLOWED:
            raise RuntimeError(f"refused: {cmd!r} is not a listening command")
        self.s.write(cmd.encode() + b"\r")
        self.s.flush()
        time.sleep(0.05)

    def version(self):
        self._send("C")
        self.s.reset_input_buffer()
        self._send("V")
        time.sleep(0.2)
        v = self.s.read(400).decode("ascii", "replace").strip()
        self.can_be_silent = v.startswith("+Board:") and "Slcan:" in v
        return re.sub(r"\s*Serial:.*", "", v).lstrip("+").replace("\t", ", ")      # without the adapter's own serial number

    def open(self, speed):
        """Opens the bus silently: no acknowledge, no error flags, nothing sent. Closes it at once if the adapter does not confirm that."""
        if not self.can_be_silent:               # canable-fw and canable2 switch back to normal mode when they open
            raise NotSilent(NOT_SILENT)
        self._send("C")
        self._send(SPEEDS[speed])
        self._send("M1")                         # silent
        self._send("MD")                         # report the mode that is really used
        self.s.reset_input_buffer()
        self.buf = b""
        self._send("O")
        early, mode, end = [], None, time.monotonic() + 1
        while mode is None and time.monotonic() < end:
            for l in self.lines():
                if l.startswith(b">Operation Mode:"):
                    mode = l
                else:
                    early.append(l)              # messages that came along with the answer are kept
        if mode == b">Operation Mode: Monitoring":
            self.buf = b"".join(e + b"\r" for e in early) + self.buf
            return
        self._send("C")
        raise NotSilent(NOT_SILENT.replace("nothing was opened", "the bus was closed again at once"))

    def lines(self):
        """Whole lines of text that arrived since the last call."""
        self.buf += self.s.read(max(1, self.s.in_waiting))
        *lines, self.buf = self.buf.split(b"\r")
        return [l for l in (l.strip(b"\n\x07\x00") for l in lines) if l and not l.startswith(b">Nominal")]

    def frames(self):
        """Data messages that arrived since the last call."""
        out = []
        for l in self.lines():
            f = parse(l)
            if f:
                out.append(f)
            else:
                self.bad += 1
        return out

    def close(self):
        try:
            self._send("C")
        except Exception:
            pass                                 # already unplugged
        self.s.close()


def find_port(explicit=None):
    if explicit:
        return explicit
    from serial.tools import list_ports
    ports = list(list_ports.comports())
    hits = [p.device for p in ports if (p.vid, p.pid) in CANABLE_IDS or "canable" in f"{p.description} {p.product}".lower()]
    if len(hits) == 1:
        return hits[0]
    others = [p.device for p in ports if "usbmodem" in p.device or "ttyACM" in p.device]
    if hits or others:
        sys.exit("Not sure which one is the CANable: " + ", ".join(hits or others) + "\nAdd --port and the right name.")
    if sys.platform == "darwin":
        usb = subprocess.run(["ioreg", "-p", "IOUSB", "-l", "-w0"], capture_output=True, text=True).stdout
        if "DFU in FS Mode" in usb:
            sys.exit("The CANable is in BOOT mode (only its red light is on).\nUnplug it, wait a few seconds and plug it in again. A quick replug starts BOOT mode on some boards.")
        if re.search(r'"idVendor" = 7504\b', usb) and re.search(r'"idProduct" = 24687\b', usb):
            sys.exit("CANable found, but with the candleLight firmware, which a Mac cannot use as a serial port.\nThis script needs the slcan firmware on the CANable.")
    sys.exit("No CANable found. Is it plugged in?")


def scan(ad, seconds=2.0, say=print):
    """Listen at every speed; the right one is the one with whole messages."""
    counts = {}
    for sp in SPEEDS:
        ad.open(sp)
        ad.bad = 0
        n, ids, end = 0, set(), time.monotonic() + seconds
        while time.monotonic() < end:
            for i, _, _ in ad.frames():
                n += 1
                ids.add(i)
        counts[sp] = n
        say(f"  {sp // 1000:5d} kbit/s: {n} messages, {len(ids)} different")
        if n >= 20:
            break
    best = max(counts, key=counts.get)
    return best if counts[best] else None


QUIET = """Nothing heard at any speed. Check, in this order:
  - a grip, OCU-1 or lens motor is connected and powered as well (with the camera alone nothing answers it,
    and a listener then gets no whole messages)
  - CAN-L is on LBUS pin 2, CAN-H on pin 4, ground on pin 1
  - CAN-L and CAN-H are not swapped"""


# ------------------------------------------------------------------------------- listen
def listen(ad, speed, path, inp=sys.stdin, say=print):
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    ad.open(speed)
    t0, stop, lock, n = time.monotonic(), threading.Event(), threading.Lock(), [0]
    f = open(path, "w", newline="")
    w = csv.writer(f)
    w.writerow(["ms", "kind", "id", "data"])
    w.writerow([0, "speed", speed, ""])
    now = lambda: round((time.monotonic() - t0) * 1000, 1)
    err = []

    def reader():
        try:
            while not stop.is_set():
                fr = ad.frames()
                if fr:
                    t = now()
                    with lock:
                        for i, ext, d in fr:
                            w.writerow([t, "msg", f"{i:08X}" if ext else f"{i:03X}", d.hex().upper()])
                        n[0] += len(fr)
        except Exception as e:
            err.append(e)

    th = threading.Thread(target=reader, daemon=True)
    th.start()
    say("Listening. The camera must be in STANDBY now.\n"
        "Press Enter each time it starts and each time it stops. You can type how you did it first (hi5, grip, body).\n"
        "Do at least 5 takes, each a few breaths long. Type q and Enter when done.")
    rec = False
    while True:
        say(f"[{'REC ' if rec else 'STBY'}] {n[0]} messages. Enter = it {'STOPPED' if rec else 'STARTED'}, q = done")
        line = inp.readline()
        t = now()
        if err:
            say(f"The adapter stopped answering: {err[0]}")
            break
        if not line or line.strip().lower() == "q":
            break
        rec = not rec
        with lock:
            w.writerow([t, "mark", "REC" if rec else "STBY", line.strip()])
            f.flush()
    stop.set()
    th.join(2)
    with lock:
        w.writerow([now(), "end", "", ""])
        f.close()
    if ad.bad:
        say(f"Note: {ad.bad} broken lines were skipped.")
    say(f"Saved {n[0]} messages in {path}")
    return n[0]


# ------------------------------------------------------------------------------- find
def load(path):
    msgs, marks, end = [], [], 0.0
    for r in csv.DictReader(open(path, newline="")):
        t = float(r["ms"])
        end = max(end, t)
        if r["kind"] == "msg":
            msgs.append((t, r["id"], bytes.fromhex(r["data"])))
        elif r["kind"] == "mark":
            marks.append((t, r["id"] == "REC", r["data"]))
    return msgs, marks, end


def find(msgs, marks, end, guard=GUARD_MS):
    """Rank every bit of every message by how well it follows the marks.

    Time is cut into stretches between marks, without `guard` ms at each mark (a hand on a key is late).
    A message can hold different things depending on its first bytes, so every id is also tried split by its
    first byte and by its first two. A bit's score is its WORST stretch, so one lucky take cannot win.
    If a message was not sent in a stretch, its last value still counts.
    """
    edges = [0.0] + [m[0] for m in marks] + [end]
    states = [False] + [m[1] for m in marks]
    spans = [(a + (guard if k else 0), b - (guard if k < len(marks) else 0), s)
             for k, (a, b, s) in enumerate(zip(edges, edges[1:], states))]
    short = [k for k, (a, b, _) in enumerate(spans) if b - a < guard / 3]
    keys_of = lambda i, d: [(i, b"")] + ([(i, d[:1])] if d else []) + ([(i, d[:2])] if len(d) > 1 else [])
    seen = [collections.defaultdict(collections.Counter) for _ in spans]
    held = []
    last, m = {}, 0
    for k, (a, b, _) in enumerate(spans):
        while m < len(msgs) and msgs[m][0] <= b:
            t, i, d = msgs[m]
            for key in keys_of(i, d):
                last[key] = d
                if t >= a and k not in short:
                    seen[k][key][d] += 1
            m += 1
        held.append(dict(last))
    use = [k for k in range(len(spans)) if k not in short]
    rows = []
    allkeys = set().union(*[seen[k].keys() for k in use]) if use else set()
    allkeys |= set(held[-1]) if held else set()
    for key in allkeys:
        per, sent = [], 0
        for k in use:
            c = seen[k].get(key)
            if c:
                sent += 1
            elif key in held[k]:
                c = {held[k][key]: 1}
            else:
                per = None
                break
            per.append(c)
        if not per:
            continue
        size = min(len(d) for c in per for d in c)
        for byte in range(len(key[1]), size):
            frac = [[0.0] * 8 for _ in use]
            for x, c in enumerate(per):
                tot = sum(c.values())
                for d, cnt in c.items():
                    for bit in range(8):
                        if d[byte] >> bit & 1:
                            frac[x][bit] += cnt / tot
            for bit in range(8):
                on = min(frac[x][bit] if spans[k][2] else 1 - frac[x][bit] for x, k in enumerate(use))
                off = min(1 - frac[x][bit] if spans[k][2] else frac[x][bit] for x, k in enumerate(use))
                score = max(on, off)
                if score >= 0.9:
                    rows.append(dict(id=key[0], prefix=key[1].hex().upper(), byte=byte, bit=bit, on=int(on >= off),
                                     score=round(score, 3), sent=sent, stretches=len(use)))
    whole = {(r["id"], r["byte"], r["bit"]) for r in rows if not r["prefix"] and r["score"] >= 0.999}
    one = {(r["id"], r["prefix"], r["byte"], r["bit"]) for r in rows if len(r["prefix"]) == 2 and r["score"] >= 0.999}
    rows = [r for r in rows if not (r["prefix"] and (r["id"], r["byte"], r["bit"]) in whole)
            and not (len(r["prefix"]) == 4 and (r["id"], r["prefix"][:2], r["byte"], r["bit"]) in one)]
    for r in rows:
        r["lag"] = lags(msgs, marks, r, guard)
        r["steady"] = max(r["lag"]) - min(r["lag"]) if len(r["lag"]) == len(marks) else 9e9
    rows.sort(key=lambda r: (-r["score"], r["steady"], -r["sent"], len(r["prefix"])))
    rec_only = sorted({k for k in allkeys if not k[1]
                       and all((k in seen[x]) == spans[x][2] for x in use)} if len(use) > 2 else [])
    return rows, [k[0] for k in rec_only], len(use), len(short)


def lags(msgs, marks, r, guard):
    """For each mark: when the bit really changed, in ms after the key press (negative = before it)."""
    pre, out = bytes.fromhex(r["prefix"]), []
    vals = [(t, d[r["byte"]] >> r["bit"] & 1) for t, i, d in msgs
            if i == r["id"] and d.startswith(pre) and len(d) > r["byte"]]
    for t, rec, _ in marks:
        want = r["on"] if rec else 1 - r["on"]
        prev = None
        for vt, v in vals:
            if vt > t + 2 * guard:
                break
            if vt >= t - 2 * guard and v == want and prev is not None and prev != want:
                out.append(vt - t)
                break
            prev = v
    return out


def report(path, guard=GUARD_MS, top=8, say=print):
    return _report(*load(path), guard, top, say)


def _report(msgs, marks, end, guard, top, say):
    ids = collections.Counter(i for _, i, _ in msgs)
    say(f"{len(msgs)} messages, {len(ids)} different ids, {len(marks)} key presses.")
    if len(marks) < 2:
        say("Too few key presses to compare. Record at least 5 takes.")
        return []
    rows, rec_only, used, short = find(msgs, marks, end, guard)
    if short:
        say(f"{short} stretch(es) were too short to use. Leave a few breaths between start and stop.")
    if used < 7:
        say(f"Only {used} usable stretches: a match can still be luck. 5 takes give 11.")
    sure = [r for r in rows if r["score"] >= 0.999]
    if not sure:
        say("No bit follows the record state all the way through.")
    for r in (sure or rows)[:top]:
        where = f"id {r['id']}, byte {r['byte']}, bit {r['bit']}"
        if r["prefix"]:
            where += f" (only messages that begin with {r['prefix']})"
        lag = f"; changes {sorted(r['lag'])[len(r['lag']) // 2]:+.0f} ms from the key press" if r["lag"] else ""
        say(f"  {r['score'] * 100:5.1f}%  {where}: {r['on']} = recording{lag}; {len(r['lag'])} of {len(marks)} changes seen")
    if len(sure) > top:
        say(f"  ... and {len(sure) - top} more that match fully")
    if rec_only:
        say("Sent only while recording: " + ", ".join(rec_only[:20]))
    return rows


# ------------------------------------------------------------------------------- record everything
# (short name, what to do, are the typed lines values that can be looked up in the data?)
STEPS = [
    ("quiet", "Camera on, in standby. Touch nothing for a few breaths.", False),
    ("takes", None, False),
    ("focus", "Turn focus slowly from one end to the other, and stop at 3 or more marks. Type each distance.", True),
    ("iris", "Close and open the iris. Type each stop, like 2.8.", True),
    ("zoom", "Zoom, if there is a zoom lens or motor. Type each focal length.", True),
    ("calibrate", "Calibrate the lens motors from the hand unit.", False),
    ("lens", "Change the lens, or load another lens file. Type its name.", False),
    ("iso", "Change the ISO (EI) three times. Type each value.", True),
    ("shutter", "Change the shutter angle three times. Type each value, like 172.8.", True),
    ("fps", "Change the frame rate three times. Type each value.", True),
    ("wb", "Change the white balance three times. Type each Kelvin value.", True),
    ("tint", "Change the tint (CC) three times. Type each value.", True),
    ("nd", "Change the ND filter through all its steps. Type each value.", True),
    ("buttons", "Press each user button and grip button once. Type its name after each press.", False),
    ("playback", "Play a clip, then go back to live.", False),
    ("card", "Take the media out, wait for the camera to notice, put it back.", False),
    ("units", "Unplug one LBUS device (motor, grip) and plug it back in. Type which one.", False),
    ("restart", "Turn the camera off and on again. Wait until it is back in standby.", False),
    ("other", "Anything else worth knowing. Type what you did after each thing.", False),
]
RAW = re.compile(rb"^(?:([tr])([0-9A-Fa-f]{3})|([TR])([0-9A-Fa-f]{8}))([0-8])((?:[0-9A-Fa-f]{2})*)$")


def candump(line, t, chan="can0"):
    """One adapter line -> one line of the usual Linux CAN log, which other CAN programs read too. None if broken."""
    m = RAW.match(line)
    if not m:
        return None
    ident, n = (m[2] or m[4]).decode().upper(), int(m[5])
    if (m[1] or m[3]) in b"rR":                  # a request for data, which carries none itself
        return None if m[6] else f"({t:.6f}) {chan} {ident}#R{n}"
    return f"({t:.6f}) {chan} {ident}#{m[6].decode().upper()}" if len(m[6]) == 2 * n else None


class Recorder:
    """Writes every line from the adapter to raw.log, and what the person did to notes.csv."""
    def __init__(self, ad, folder):
        os.makedirs(folder)
        self.ad, self.dir = ad, folder
        self.raw = open(os.path.join(folder, "raw.log"), "w")
        self.broken = open(os.path.join(folder, "broken.txt"), "w")
        self.nf = open(os.path.join(folder, "notes.csv"), "w", newline="")
        self.nw = csv.writer(self.nf)
        self.nw.writerow(["time", "kind", "step", "text"])
        self.n = self.bad = 0
        self.last = None
        self.err = None
        self.go = True
        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()

    def _loop(self):
        flushed = time.monotonic()
        try:
            while self.go:
                for l in self.ad.lines():
                    t = time.time()
                    c = candump(l, t)
                    if c:
                        self.raw.write(c + "\n")
                        self.n += 1
                        self.last = t
                    else:
                        self.broken.write(f"{t:.6f} {l!r}\n")
                        self.bad += 1
                if time.monotonic() - flushed > 1:
                    self.raw.flush()
                    self.broken.flush()
                    flushed = time.monotonic()
        except Exception as e:
            self.err = e

    def note(self, kind, step, text=""):
        self.nw.writerow([f"{time.time():.6f}", kind, step, text])
        self.nf.flush()

    def close(self):
        self.go = False
        self.th.join(2)
        for f in (self.raw, self.broken, self.nf):
            f.close()


def record(ad, speed, folder, about, inp=sys.stdin, say=print, steps=STEPS):
    ad.open(speed)
    r = Recorder(ad, folder)
    info = dict(about, bus_speed=speed, started=time.strftime("%Y-%m-%d %H:%M:%S %z"), steps_done=[], steps_skipped=[])

    def save():
        info.update(messages=r.n, broken_lines=r.bad, ended=time.strftime("%Y-%m-%d %H:%M:%S %z"))
        json.dump(info, open(os.path.join(folder, "session.json"), "w"), indent=1)

    def ask(prompt):
        say(prompt)
        line = inp.readline()
        if r.err:
            raise RuntimeError(f"the adapter stopped answering ({r.err})")
        return "quit" if not line else line.strip()

    save()
    say("\nEverything on the bus is being saved. For each step:\n"
        "  type a value or a note + Enter = saved with the time    Enter alone = next step\n"
        "  skip = leave this step out                              quit = finish now\n")
    try:
        for k, (name, what, _) in enumerate(steps, 1):
            head = f"[{k}/{len(steps)}] {name.upper()}  ({r.n} messages so far)\n  "
            r.note("begin", name)
            before, did, word = r.n, 0, ""
            if name == "takes":
                rec = False
                say(head + "Do 5 takes or more, each a few breaths long, started in different ways (hand unit, grip, camera button).\n"
                    "  Press Enter each time it starts and each time it stops; you may type how first. Type next when done.")
                while True:
                    word = ask(f"  {'RECORDING' if rec else 'STANDBY'}. Enter = it {'stopped' if rec else 'started'}, next = done")
                    if word.lower() in ("next", "skip", "quit"):
                        break
                    rec = not rec
                    did += 1
                    r.note("mark", "REC" if rec else "STBY", word)
                if rec:
                    say("  (The last take was still running. That's fine.)")
            else:
                word = ask(head + what)
                while word and word.lower() not in ("skip", "next", "quit"):
                    did += 1
                    r.note("value", name, word)
                    word = ask("  Saved. Next one, or Enter for the next step")
            skipped = word.lower() in ("skip", "quit") and not did
            r.note("skip" if skipped else "end", name)
            info["steps_skipped" if skipped else "steps_done"].append(name)
            if not skipped and r.n == before:
                say("  Careful: nothing at all came from the bus during this step.")
            save()
            if word.lower() == "quit":
                break
    except (KeyboardInterrupt, RuntimeError) as e:
        say(f"\nStopped early: {e or 'Ctrl-C'}. What came in until now is saved.")
    if not r.err:
        ad._send("C")                            # stop listening first, then write down what is still on its way
        time.sleep(0.2)
    r.close()
    save()
    say(f"\nSaved {r.n} messages in {folder}" + (f" ({r.bad} broken lines kept in broken.txt)" if r.bad else ""))
    return r.n


# ------------------------------------------------------------------------------- report
def raw_files(folder):
    """raw.log as it was recorded, or the packed files of an uploaded recording."""
    p = os.path.join(folder, "raw.log")
    return [p] if os.path.exists(p) else sorted(glob.glob(os.path.join(glob.escape(folder), "raw*.log.gz")))


def raw_lines(folder):
    for p in raw_files(folder):
        with (gzip.open(p, "rt") if p.endswith(".gz") else open(p)) as f:
            yield from f


def load_folder(folder):
    """-> messages [(ms, id, data)], requests Counter, steps [(name, from, to)], values {step: [(ms, text)]}, marks, end"""
    msgs, asks, t0 = [], collections.Counter(), None
    for l in raw_lines(folder):
        try:
            t, _, f = l.split()
            i, d = f.split("#")
            t = float(t[1:-1])
            t0 = t if t0 is None else t0
            if d.startswith("R"):
                asks[i] += 1
            else:
                msgs.append(((t - t0) * 1000, i, bytes.fromhex(d)))
        except ValueError:
            continue                             # the last line can be cut off after a crash
    notes = list(csv.DictReader(open(os.path.join(folder, "notes.csv"), newline="")))
    t0 = t0 if t0 is not None else (float(notes[0]["time"]) if notes else 0)
    steps, values, marks, begun = [], collections.defaultdict(list), [], {}
    end = msgs[-1][0] if msgs else 0.0
    for n in notes:
        t = (float(n["time"]) - t0) * 1000
        end = max(end, t)
        if n["kind"] == "begin":
            begun = {n["step"]: t}
        elif n["kind"] == "end" and n["step"] in begun:
            steps.append((n["step"], begun.pop(n["step"]), t))
        elif n["kind"] == "value":
            values[n["step"]].append((t, n["text"]))
        elif n["kind"] == "mark":
            marks.append((t, n["step"] == "REC", n["text"]))
    steps += [(k, t, end) for k, t in begun.items() if t < end]
    return msgs, asks, steps, values, marks, end


def runs(numbers):
    """[1, 2, 3, 6] -> '1-3, 6'"""
    out, ns = [], sorted(numbers)
    for x in ns:
        if out and out[-1][1] == x - 1:
            out[-1][1] = x
        else:
            out.append([x, x])
    return ", ".join(str(a) if a == b else f"{a}-{b}" for a, b in out)


def fields(d):
    """Every number a message could hold: (place, how it is written, value)"""
    for o in range(len(d)):
        yield o, "1 byte", d[o]
        if o + 2 <= len(d):
            yield o, "2 bytes, high first", d[o] << 8 | d[o + 1]
            yield o, "2 bytes, low first", d[o + 1] << 8 | d[o]
        if o + 4 <= len(d):
            for kind, fmt in (("4 bytes, high first", ">i"), ("4 bytes, low first", "<i"), ("float, high first", ">f"), ("float, low first", "<f")):
                v = struct.unpack_from(fmt, d, o)[0]
                if v == v and abs(v) < 1e9:
                    yield o, kind, v


def changes(by, steps, quiet):
    """Per step: which bytes took a value that they had neither while nothing was touched nor just before the step.
    Bytes that do so in every step (clocks, counters) are listed apart."""
    rest = [(n, a, b) for n, a, b in steps if n != "quiet"]
    out = [(n, collections.defaultdict(set), set()) for n, _, _ in rest]
    for i, fr in by.items():
        calm = {kv for t, d in fr if any(a <= t <= b for a, b in quiet) for kv in enumerate(d)}
        held, m = {}, 0                          # last message per first byte, since that often says what follows
        for (name, a, b), (_, known, fresh) in zip(rest, out):
            while m < len(fr) and fr[m][0] < a:
                held[fr[m][1][:1]] = fr[m][1]
                m += 1
            ok = calm | {kv for d in held.values() for kv in enumerate(d)}
            here = [d for t, d in fr[m:] if t <= b] if m < len(fr) and fr[m][0] <= b else []
            if here and not ok:
                fresh.add(i)
            elif here:
                k = {k for d in here for k, v in enumerate(d) if (k, v) not in ok}
                if k:
                    known[i] = k
    always = {}
    if len(rest) >= 3:
        for i in by:
            k = set.intersection(*[known.get(i, set()) for _, known, _ in out])
            if k:
                always[i] = k
                for _, known, _ in out:
                    known[i] -= k
                    if not known[i]:
                        del known[i]
    return out, always


def look_up(msgs, noted, slack=300):
    """Where do the typed values stand in the data? The value in force when a line was typed is compared with it."""
    want = []
    for t, text in noted:
        m = re.search(r"-?\d+(?:[.,]\d+)?", text)
        if m:
            want.append((t + slack, float(m[0].replace(",", "."))))
    if len({w for _, w in want}) < 2:
        return []
    alive, last, k = None, {}, 0
    for t, w in want:
        while k < len(msgs) and msgs[k][0] <= t:
            _, i, d = msgs[k]
            for p in (b"", d[:1], d[:2]):
                last[(i, p)] = d
            k += 1
        hits = set()
        for key, d in last.items():
            for o, kind, v in fields(d):
                if o < len(key[1]):
                    continue
                for scale in (1, 10, 100, 1000, 10000):
                    if math.isclose(v, w * scale, rel_tol=1e-4, abs_tol=0.01 if "float" in kind else 0):
                        hits.add((key[0], key[1].hex().upper(), o, kind, scale))
        alive = hits if alive is None else alive & hits
    short = {(h[0], h[2], h[3], h[4]) for h in alive if not h[1]}
    alive = [h for h in alive if not h[1] or (h[0], h[2], h[3], h[4]) not in short]
    one = {(h[0], h[1], h[2], h[3], h[4]) for h in alive if len(h[1]) == 2}
    return sorted((h for h in alive if not (len(h[1]) == 4 and (h[0], h[1][:2], *h[2:]) in one)), key=lambda h: (len(h[1]), h))


def texts(msgs, least=5):
    """Readable words, also when they run on over several messages of the same id (lens names, serial numbers)."""
    out = collections.OrderedDict()
    prev, joined = {}, collections.defaultdict(bytes)
    for _, i, d in msgs:
        if prev.get(i) != d and len(joined[i]) < 200000:
            joined[i] += d
            prev[i] = d
    for i, b in joined.items():
        found = set()
        for m in re.finditer(rb"[A-Za-z0-9 ._/+:()-]{%d,}" % least, b):
            w = m[0].decode()
            again = (w + w).find(w[:24], 1) if len(w) >= 48 else len(w)      # the same text sent over and over: once is enough
            w = w[:again].strip()
            if len(w) >= least and re.search("[A-Za-z]{3}", w):
                found.add(w)
        if found:
            out[i] = sorted(found, key=len, reverse=True)[:5]
    return out


def full_report(folder, guard=GUARD_MS, say=print):
    msgs, asks, steps, values, marks, end = load_folder(folder)
    lines = []
    def put(x=""):
        lines.append(x)
        say(x)
    put(f"LBUS report for {os.path.basename(os.path.normpath(folder))}")
    if not msgs:
        put("No messages were recorded.")
        return lines
    by = collections.defaultdict(list)
    for t, i, d in msgs:
        by[i].append((t, d))
    put(f"{len(msgs)} messages in {end / 1000:.0f} s, {len(by)} different ids, {sum(asks.values())} requests\n")
    quiet = [(a, b) for n, a, b in steps if n == "quiet"]
    put("WHAT IS ON THE BUS")
    for i in sorted(by, key=lambda x: (len(x), x)):
        fr = by[i]
        size = sorted({len(d) for _, d in fr})
        vals = [{d[k] for _, d in fr if len(d) > k} for k in range(max(size))]
        same, moving = [k for k, v in enumerate(vals) if len(v) == 1], [k for k, v in enumerate(vals) if len(v) > 1]
        gaps = sorted(b[0] - a[0] for a, b in zip(fr, fr[1:]))
        put(f"  {i:>8}  {len(fr):7} x" + (f", every {gaps[len(gaps) // 2]:.0f} ms" if len(gaps) > 5 else "") +
            f", {'/'.join(map(str, size))} bytes" + (f", changing: {runs(moving)}" if moving else ", never changes") +
            (f"   e.g. {fr[0][1].hex(' ').upper()}" if fr[0][1] else ""))
    for i, n in sorted(asks.items()):
        put(f"  {i:>8}  {n:7} x request")
    put("\nWHAT EACH STEP CHANGED")
    if not quiet:
        put("  The quiet step is missing, so there is nothing to compare with.")
    else:
        moved, always = changes(by, steps, quiet)
        if always:
            put("  all the time: " + "; ".join(f"{i} byte {runs(k)}" for i, k in sorted(always.items())))
        for name, known, fresh in moved:
            put(f"  {name}: " + ("; ".join(f"{i} byte {runs(k)}" for i, k in sorted(known.items())) or "nothing in the known messages") +
                (f"; new messages: {', '.join(sorted(fresh))}" if fresh else ""))
    kinds = {n for n, _, v in STEPS if v}
    if any(k in kinds for k in values):
        put("\nWHERE YOUR TYPED VALUES STAND")
        for name, noted in values.items():
            if name in kinds:
                hits = look_up(msgs, noted)
                put(f"  {name} ({', '.join(x for _, x in noted)}): " + ("not found as a plain number" if not hits else ""))
                for i, p, o, kind, scale in hits[:6]:
                    put(f"    id {i}, from byte {o}, {kind}" + (f", value x {scale}" if scale > 1 else "") +
                        (f", in messages that begin with {p}" if p else ""))
    words = texts(msgs)
    if words:
        put("\nREADABLE TEXT")
        for i, w in words.items():
            put(f"  {i}: " + " | ".join(w))
    if len(marks) >= 2:
        put("\nRECORD STATE")
        a = min((x for n, x, _ in steps if n == "takes"), default=0.0)
        b = max((y for n, _, y in steps if n == "takes"), default=end)
        _report([(t - a, i, d) for t, i, d in msgs if a <= t <= b], [(t - a, r, x) for t, r, x in marks], b - a, guard, 8, put)
    open(os.path.join(folder, "report.txt"), "w").write("\n".join(lines) + "\n")
    return lines


# ------------------------------------------------------------------------------- upload
REPO = "sixtyfivexsixtyfivexsixtyfive/lbussniff"
PART = 1000000                                   # messages per uploaded file, since GitHub refuses files that are too large


class UploadError(Exception):
    pass


def gh(method, path, body=None):
    """One call to GitHub through its own program, which holds the login. This script never sees a password or token."""
    cmd = ["gh", "api", "--method", method, path] + (["--input", "-"] if body is not None else [])
    try:
        r = subprocess.run(cmd, input=json.dumps(body).encode() if body is not None else b"", capture_output=True, timeout=600)
    except FileNotFoundError:
        raise UploadError("GitHub's program 'gh' is missing. Install it from https://cli.github.com, then run: gh auth login")
    except subprocess.TimeoutExpired:
        raise UploadError("GitHub did not answer in time")
    if r.returncode:
        raise UploadError(r.stderr.decode("utf-8", "replace").strip() or f"gh stopped with code {r.returncode}")
    return json.loads(r.stdout) if r.stdout.strip() else None


def page(name, info, report):
    """The page that GitHub shows for a recording."""
    clean = lambda x: re.sub(r"\s+", " ", str(x)).replace("|", "/").replace("<", "&lt;") or "-"
    rows = [("Camera", "camera"), ("Camera software", "software"), ("Lens", "lens"), ("Connected devices", "devices"), ("Bus speed", "bus_speed"),
            ("Recorded", "started"), ("Messages", "messages"), ("Steps done", "steps_done"), ("Steps left out", "steps_skipped")]
    val = lambda v: ", ".join(map(str, v)) if isinstance(v, list) else v
    return (f"# {name}\n\n| | |\n|---|---|\n" + "".join(f"| {t} | {clean(val(info.get(k, '')))} |\n" for t, k in rows) +
            f"\nRead it again with `python3 lbus.py report recordings/{name}`. The packed raw log is in Linux candump format.\n\n"
            "````\n" + report.replace("````", "") + "\n````\n")


def pack(folder, name):
    """The files as they are uploaded: name -> content"""
    read = lambda n: open(os.path.join(folder, n), "rb").read() if os.path.exists(os.path.join(folder, n)) else b""
    info = json.loads(read("session.json") or b"{}")
    info.pop("uploaded", None)
    out = {n: c for n in ("notes.csv", "report.txt", "broken.txt") if (c := read(n))}
    out["session.json"] = json.dumps(info, indent=1).encode()
    out["README.md"] = page(name, info, read("report.txt").decode("utf-8", "replace")).encode()
    whole = (l for l in raw_lines(folder) if l.endswith("\n"))       # a last line cut off by a crash stays out
    parts = []
    while chunk := list(itertools.islice(whole, PART)):
        parts.append(gzip.compress("".join(chunk).encode(), 6, mtime=0))
    for k, c in enumerate(parts, 1):
        out["raw.log.gz" if len(parts) == 1 else f"raw-{k:03}.log.gz"] = c
    return out, info, bool(parts)


def commit(repo, branch, files, message, me, new_branch=None):
    """All files in one commit on top of the branch."""
    blobs = [{"path": p, "mode": "100644", "type": "blob",
              "sha": gh("POST", f"repos/{repo}/git/blobs", {"content": base64.b64encode(c).decode(), "encoding": "base64"})["sha"]} for p, c in files.items()]
    who = {"name": me["login"], "email": f"{me['id']}+{me['login']}@users.noreply.github.com"}       # not the real address
    for again in (True, True, False):
        head = gh("GET", f"repos/{repo}/git/ref/heads/{branch}")["object"]["sha"]
        base = gh("GET", f"repos/{repo}/git/commits/{head}")["tree"]["sha"]
        tree = gh("POST", f"repos/{repo}/git/trees", {"base_tree": base, "tree": blobs})["sha"]
        sha = gh("POST", f"repos/{repo}/git/commits", {"message": message, "tree": tree, "parents": [head], "author": who})["sha"]
        try:
            if new_branch:
                gh("POST", f"repos/{repo}/git/refs", {"ref": f"refs/heads/{new_branch}", "sha": sha})
            else:
                gh("PATCH", f"repos/{repo}/git/refs/heads/{branch}", {"sha": sha, "force": False})
            return sha
        except UploadError as e:                 # somebody else's upload came in between: put ours on top of it
            if new_branch or not again or "fast forward" not in str(e).lower():
                raise


def upload(folder, repo=REPO, branch="main", inp=sys.stdin, say=print):
    """Shows what would become public, asks, and uploads. Returns the address, or None if nothing was uploaded."""
    folder = os.path.normpath(folder)
    name = re.sub(r"[^A-Za-z0-9_-]+", "-", os.path.basename(os.path.abspath(folder))).strip("-")
    files, info, any_data = pack(folder, name)
    if not any_data:
        say("There are no messages in this recording, so there is nothing to upload.")
        return None
    report = files.get("report.txt", b"").decode("utf-8", "replace")
    words = report.split("READABLE TEXT\n", 1)[1].split("\n\n")[0].rstrip() if "READABLE TEXT\n" in report else "  none found"
    typed = [r["text"] for r in csv.DictReader(files.get("notes.csv", b"").decode("utf-8", "replace").splitlines()) if r.get("text")]
    say(f"\nUPLOAD TO GITHUB? Everyone will be able to see and use this: https://github.com/{repo}\n"
        f"  Camera: {info.get('camera') or '-'}, software {info.get('software') or '-'}\n  Lens: {info.get('lens') or '-'}\n  Devices: {info.get('devices') or '-'}\n"
        f"  {info.get('messages', '?')} messages, {sum(map(len, files.values())) / 1e6:.1f} MB\n"
        f"  Everything you typed: {', '.join(typed) or 'nothing'}\n  Text found in the data:\n{words}\n"
        "  Serial numbers of the camera, lens and motors can be in the data too.\n"
        "y = upload, Enter = keep it on this computer")
    if inp.readline().strip().lower() not in ("y", "yes"):
        say(f"Not uploaded. To do it later: python3 lbus.py upload {folder}")
        return None
    try:
        me, there = gh("GET", "user"), gh("GET", f"repos/{repo}")
        try:
            gh("GET", f"repos/{repo}/contents/recordings/{name}?ref={branch}")
            say("This recording is already on GitHub.")
            return None
        except UploadError as e:
            if "404" not in str(e):
                raise
        files = {f"recordings/{name}/{n}": c for n, c in files.items()}
        title = f"Add recording {name}"
        say("Uploading ...")
        if (there.get("permissions") or {}).get("push"):
            commit(repo, branch, files, title, me)
            url = f"https://github.com/{repo}/tree/{branch}/recordings/{name}"
            say(f"Uploaded: {url}")
        else:                                    # not the owner: send it from an own copy, as a request to the owner
            fork = gh("POST", f"repos/{repo}/forks", {"default_branch_only": True})["full_name"]
            for k in range(30):
                try:
                    gh("GET", f"repos/{fork}/git/ref/heads/{branch}")
                    break
                except UploadError:
                    if k == 29:
                        raise
                    time.sleep(2)
            gh("POST", f"repos/{fork}/merge-upstream", {"branch": branch})
            commit(fork, branch, files, title, me, new_branch=f"recording-{name}")
            url = gh("POST", f"repos/{repo}/pulls", {"title": title, "head": f"{me['login']}:recording-{name}", "base": branch,
                     "body": "A recording made with `lbus.py record`."})["html_url"]
            say(f"Sent. The owner of the repository still has to accept it: {url}")
    except UploadError as e:
        say(f"NOT uploaded: {e}\nThe recording is safe in {folder}. Try again with: python3 lbus.py upload {folder}")
        return None
    path = os.path.join(folder, "session.json")
    if os.path.exists(path):
        json.dump(dict(json.load(open(path)), uploaded=url), open(path, "w"), indent=1)
    return url


# ------------------------------------------------------------------------------- command line
def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("what", choices=["check", "speed", "listen", "find", "record", "report", "upload"])
    p.add_argument("log", nargs="?")
    p.add_argument("--port")
    p.add_argument("--speed", type=int, choices=sorted(SPEEDS))
    p.add_argument("--guard", type=int, default=GUARD_MS, help=argparse.SUPPRESS)
    p.add_argument("--dwell", type=float, default=2.0, help=argparse.SUPPRESS)
    a = p.parse_args()
    here = os.path.dirname(os.path.abspath(__file__))
    if a.what == "find":
        path = a.log or max(glob.glob(os.path.join(here, "logs", "*.csv")), key=os.path.getmtime, default=None)
        if not path:
            sys.exit("No log yet. Run: python3 lbus.py listen")
        report(path, a.guard)
        return
    if a.what in ("report", "upload"):
        folder = a.log or max((os.path.dirname(p) for p in glob.glob(os.path.join(here, "logs", "*", "raw.log"))), key=os.path.getmtime, default=None)
        if not folder:
            sys.exit("Nothing recorded yet. Run: python3 lbus.py record")
        if not raw_files(folder):
            sys.exit(f"There is no recording in {folder}")
        if a.what == "upload":
            sys.exit(0 if upload(folder) else 1)
        full_report(folder, a.guard)
        return
    port = find_port(a.port)
    ad = Adapter(port)
    try:
        v = ad.version()
        print(f"Adapter on {port}: {v or 'no version answer'}")
        if not v:
            sys.exit("It did not answer like a CANable, so nothing was opened.")
        if not ad.can_be_silent:
            sys.exit(NOT_SILENT)
        if a.what == "check":
            print("Ready to listen. This firmware can be silent, and every start checks that it is.")
            return
        speed = a.speed or scan(ad, a.dwell)
        if not speed:
            sys.exit(QUIET)
        print(f"Bus speed: {speed // 1000} kbit/s")
        if a.what == "record":
            about = {"adapter": v}
            for key, q in (("camera", "Camera model"), ("software", "Camera software version"), ("lens", "Lens"),
                           ("devices", "What is connected (Hi-5, motors, grips), and how")):
                print(q + ": ", end="", flush=True)
                about[key] = sys.stdin.readline().strip()
            tag = re.sub(r"[^A-Za-z0-9]+", "-", about["camera"]).strip("-").lower() or "camera"
            folder = a.log or os.path.join(here, "logs", time.strftime("%Y%m%d-%H%M%S-") + tag)
            if record(ad, speed, folder, about):
                print()
                full_report(folder, a.guard)
                upload(folder)
        if a.what == "listen":
            path = a.log or os.path.join(here, "logs", time.strftime("lbus-%Y%m%d-%H%M%S.csv"))
            if listen(ad, speed, path):
                report(path, a.guard)
    except NotSilent as e:
        sys.exit(str(e))
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        ad.close()


if __name__ == "__main__":
    main()
