#!/usr/bin/env python3
"""Checks the upload against a stand-in for GitHub's gh program. Nothing leaves the computer."""
import base64, csv, io, json, os, shutil, subprocess, sys, tempfile
HERE = os.path.dirname(os.path.abspath(__file__)); TOOL = os.path.join(HERE, "..", "lbus.py")
sys.path.insert(0, os.path.join(HERE, ".."))
import lbus
fails = 0
def check(name, ok, extra=""):
    global fails; fails += not ok
    print(("PASS " if ok else "FAIL ") + name + (f"  {extra}" if extra else ""))

# a stand-in for gh: keeps repositories in one json file
FAKE = '''#!%s
import base64, hashlib, json, os, re, sys
P = os.environ["FAKE_GH"]; S = json.load(open(P)); a = sys.argv[1:]
def stop(m, c=1): json.dump(S, open(P, "w")); print(m, file=sys.stderr); sys.exit(c)
def out(x): json.dump(S, open(P, "w")); print(json.dumps(x)); sys.exit(0)
S["calls"].append(a[3:4] and a[2] + " " + a[3])
if S.get("logged_out"): stop("To get started with GitHub CLI, please run:  gh auth login", 4)
assert a[:2] == ["api", "--method"]; m, path = a[2], a[3]
body = json.load(sys.stdin) if "--input" in a else None
def put(kind, x): h = hashlib.sha1(json.dumps([kind, x]).encode()).hexdigest(); S["obj"][h] = x; return h
if path == "user": out({"login": S["me"], "id": 42})
repo, rest = re.match(r"repos/([^/]+/[^/]+)/?(.*)", path).groups()
if repo not in S["repos"]: stop("gh: Not Found (HTTP 404)")
R = S["repos"][repo]
if not rest: out({"full_name": repo, "permissions": {"push": S["me"] == R["owner"]}})
if rest == "forks": S["repos"][S["me"] + "/lbussniff"] = {"owner": S["me"], "refs": dict(R["refs"])}; out({"full_name": S["me"] + "/lbussniff"})
if rest == "merge-upstream": out({})
if rest == "pulls": S["pulls"].append(body); out({"html_url": "https://github.com/%%s/pull/1" %% repo})
if m != "GET" and S["me"] != R["owner"]: stop("gh: Must have push access (HTTP 403)")
g = re.match(r"contents/(.*)\\?ref=(.*)", rest)
if g:
    tree = S["obj"][S["obj"][R["refs"][g[2]]]["tree"]]
    out([1]) if any(k.startswith(g[1] + "/") for k in tree) else stop("gh: Not Found (HTTP 404)")
if rest == "git/blobs": out({"sha": put("blob", body["content"])})
if rest == "git/trees": out({"sha": put("tree", dict(S["obj"][body["base_tree"]], **{t["path"]: t["sha"] for t in body["tree"]}))})
if rest == "git/commits": out({"sha": put("commit", body)})
if rest.startswith("git/commits/"): out({"tree": {"sha": S["obj"][rest[12:]]["tree"]}})
if rest.startswith("git/ref/heads/"): out({"object": {"sha": R["refs"][rest[14:]]}})
if rest == "git/refs": R["refs"][body["ref"][11:]] = body["sha"]; out({})
if m == "PATCH":
    b = rest[15:]
    if S["race"]:
        S["race"] -= 1; c = S["obj"][R["refs"][b]]
        R["refs"][b] = put("commit", dict(c, parents=[R["refs"][b]], message="somebody else", tree=put("tree", dict(S["obj"][c["tree"]], other="x")))); stop("gh: Update is not a fast forward (HTTP 422)")
    assert body["force"] is False and S["obj"][body["sha"]]["parents"] == [R["refs"][b]]
    R["refs"][b] = body["sha"]; out({})
stop("gh: Not Found (HTTP 404)")
''' % sys.executable
tmp = tempfile.mkdtemp(prefix="lbus-up-"); bindir = os.path.join(tmp, "bin"); os.makedirs(bindir)
open(os.path.join(bindir, "gh"), "w").write(FAKE); os.chmod(os.path.join(bindir, "gh"), 0o755)
STATE = os.path.join(tmp, "state.json"); os.environ["FAKE_GH"] = STATE; OLD = os.environ["PATH"]; os.environ["PATH"] = bindir + os.pathsep + OLD
def fresh(me="owner", **k):
    json.dump(dict(dict(me=me, calls=[], pulls=[], race=0, obj={"t0": {"lbus.py": "b0"}, "c0": {"tree": "t0", "parents": []}},
                        repos={lbus.REPO: {"owner": "owner", "refs": {"main": "c0"}}}), **k), open(STATE, "w"))
state = lambda: json.load(open(STATE))
def files(S, repo, ref): return {k: base64.b64decode(S["obj"][v]) for k, v in S["obj"][S["obj"][S["repos"][repo]["refs"][ref]]["tree"]].items() if k.startswith("recordings/")}

# a small recording
rec = os.path.join(tmp, "20260101-120000-test-camera"); os.makedirs(rec); T = 1.8e9
with open(os.path.join(rec, "raw.log"), "w") as f:
    for k in range(2500): f.write(f"({T + k / 100:.6f}) can0 120#10{int(k > 900):02X}\n({T + k / 100:.6f}) can0 3C0#{b'PRIME 47'.hex().upper()}\n")
    f.write("(18000")
with open(os.path.join(rec, "notes.csv"), "w", newline="") as f:
    w = csv.writer(f); w.writerow(["time", "kind", "step", "text"]); w.writerows([[T, "begin", "quiet", ""], [T + 5, "end", "quiet", ""], [T + 5, "begin", "iso", ""], [T + 9, "value", "iso", "800"], [T + 20, "end", "iso", ""]])
json.dump({"camera": "Test | Cam", "software": "1.0", "lens": "47 mm", "devices": "grip", "bus_speed": 500000, "messages": 5000, "started": "2026-01-01", "steps_done": ["quiet", "iso"], "steps_skipped": []}, open(os.path.join(rec, "session.json"), "w"))
lbus.full_report(rec, say=lambda x: None)
def go(answer="y\n", folder=rec):
    said = []; return lbus.upload(folder, inp=io.StringIO(answer), say=said.append), "\n".join(said)

for a in ("\n", "", "n\n"):
    fresh(); url, said = go(a)
    check(f"answer {a!r}: nothing sent, not even a question to GitHub", url is None and state()["calls"] == [] and "Not uploaded" in said)
check("shows what becomes public", all(x in said for x in ("Everyone", "Test | Cam", "800", "PRIME 47", "Serial numbers")))
fresh(); url, said = go(); S = state(); F = files(S, lbus.REPO, "main"); C = S["obj"][S["repos"][lbus.REPO]["refs"]["main"]]; base = "recordings/20260101-120000-test-camera/"
check("owner: one commit on main", url and url.endswith(base[:-1]) and C["parents"] == ["c0"] and "Uploaded" in said, str(url))
check("  the script in the repository is untouched", S["obj"][C["tree"]]["lbus.py"] == "b0")
check("  all files there", sorted(k[len(base):] for k in F) == ["README.md", "notes.csv", "raw.log.gz", "report.txt", "session.json"], str(sorted(F)))
check("  no real e-mail address", C["author"] == {"name": "owner", "email": "42+owner@users.noreply.github.com"})
check("  page is readable", b"| Camera | Test / Cam |" in F[base + "README.md"] and b"WHAT IS ON THE BUS" in F[base + "README.md"])
check("  address kept with the recording", json.load(open(os.path.join(rec, "session.json")))["uploaded"] == url)
got = os.path.join(tmp, "got"); os.makedirs(got)
for k, v in F.items(): open(os.path.join(got, os.path.basename(k)), "wb").write(v)
check("  what others download holds the same data", lbus.load_folder(got) == lbus.load_folder(rec) and len(lbus.load_folder(got)[0]) == 5000)
r = subprocess.run([sys.executable, TOOL, "report", got], capture_output=True, text=True)
check("  'report' works on the download", r.returncode == 0 and "PRIME 47" in r.stdout, r.stderr[-200:])
url, said = go(); check("second time: already there", url is None and "already" in said)
fresh(race=2); url, said = go(); S = state(); t = S["obj"][S["obj"][S["repos"][lbus.REPO]["refs"]["main"]]["tree"]]
check("somebody else uploads at the same moment: both kept", bool(url) and "other" in t and base + "raw.log.gz" in t)
fresh(me="guest"); url, said = go(); S = state()
check("not the owner: a request, main untouched", bool(url) and "/pull/1" in url and S["repos"][lbus.REPO]["refs"] == {"main": "c0"} and S["pulls"][0]["head"] == "guest:recording-20260101-120000-test-camera" and len(files(S, "guest/lbussniff", "recording-20260101-120000-test-camera")) == 5)
fresh(logged_out=True); url, said = go(); check("not logged in: says how, keeps the recording", url is None and "gh auth login" in said and "safe" in said)
os.environ["PATH"] = tmp; url, said = go(); os.environ["PATH"] = bindir + os.pathsep + OLD
check("gh missing: says where to get it", url is None and "cli.github.com" in said and "safe" in said)
lbus.PART = 1500; fresh(); url, said = go(); F = files(state(), lbus.REPO, "main"); d2 = os.path.join(tmp, "parts"); os.makedirs(d2)
for k, v in F.items(): open(os.path.join(d2, os.path.basename(k)), "wb").write(v)
check("long recording in parts, put together again", sum("raw-" in k for k in F) == 4 and lbus.load_folder(d2) == lbus.load_folder(rec))
fresh(); r = subprocess.run([sys.executable, TOOL, "upload", rec], input="y\n", capture_output=True, text=True)
check("command 'upload FOLDER'", r.returncode == 0 and "Uploaded: https://github.com/" in r.stdout, r.stdout[-200:] + r.stderr[-300:])
e = os.path.join(tmp, "empty"); os.makedirs(e); open(os.path.join(e, "raw.log"), "w"); fresh(); url, said = go(folder=e)
check("empty recording refused", url is None and "nothing to upload" in said and state()["calls"] == [])
shutil.rmtree(tmp)
print("ALL PASS" if not fails else f"{fails} FAILED"); sys.exit(bool(fails))
