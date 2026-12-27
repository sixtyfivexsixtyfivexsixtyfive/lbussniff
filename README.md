# lbussniff

Listens to an ARRI LBUS (a CAN bus) with a CANable USB adapter, saves every message, and helps work out what the messages mean.

It only listens. The script refuses every adapter command except close, open, speed, silent, mode report and version. Each time it
opens the bus, the adapter has to report that it's in silent mode. If it doesn't, the script closes the bus at once.

Recordings that people share go in the `recordings/` folder.

**Status:** tested with simulated traffic, and with a real adapter that had nothing connected. It hasn't been run on a real camera yet.

## What you need

- A CANable 2.0 (or a compatible adapter) with the **CANable 2.5 slcan firmware**, see [Firmware](#firmware)
- Python 3 and pyserial: `pip install -r requirements.txt`
- An LBUS cable with bare wires at one end (plug: LEMO FGG.0B.304)
- At least one other LBUS device on the bus, such as a grip or a lens motor. With the camera alone, nothing acknowledges its
  messages and a silent listener may get none.

## Firmware

**The firmware that most CANables come with can't listen silently.** In both [canable-fw](https://github.com/normaldotcom/canable-fw/blob/master/src/can.c)
and [canable2](https://github.com/normaldotcom/canable2/blob/main/src/can.c), `can_set_silent()` stores the silent setting, and then
`can_enable()` overwrites it with normal mode. Such an adapter acknowledges messages on the camera's bus, and at a wrong speed it
disturbs them. Python-can and other programs can't prevent this, because the fault is inside the adapter.

This script recognises that firmware and refuses to open the bus with it. It accepts the slcan version of
[CANable 2.5](https://github.com/Elmue/CANable-2.5-firmware-Slcan-and-Candlelight), which keeps the setting and reports it.
Its project page has the files for each board, an updater and a manual.

After the change, run `python3 lbus.py check` before you connect a camera.

Tried on a **Makerbase MKS CANable V2.0 Pro** with the file `Slcan2.5 - Multiboard - STM32G431.dfu`: it reports silent mode after each
silent open, and doesn't after a normal one. This board starts in BOOT mode (only the red light on) when USB power is cut for just a
moment. That's a way into BOOT mode without opening the case, and also a trap: to start normally, unplug it and wait a few seconds.

## Wiring

| LBUS pin | Signal | CANable |
|---|---|---|
| 1 | Ground | GND |
| 2 | CAN-L | CANL |
| 3 | +24 V | **Not connected. Insulate this wire.** |
| 4 | CAN-H | CANH |

![LBUS plug from the solder side and from the front, with each pin's connection to the CANable](images/lbus-plug.png)

The drawing shows the **plug on the cable**. A socket on a camera or grip, seen from the front, looks like the solder side here. Pin
positions are from the ARRI ALEXA 35 manual (SUP 6, page 140) and the LEMO B/K/T catalogue (page 25). The CANable is drawn as a
Makerbase V2.0 Pro. On other boards, go by the printed names, because the order can differ.

Camera → LBUS cable → grip → the grip's second LBUS socket → bare-wire cable → CANable → computer

- Pin 3 is live 24 V when the camera is on. Check each wire with a meter before you connect anything. Wire colours aren't standard.
- Switch the CANable's terminator off, and keep its wires short.
- Never connect both LBUS sockets of one camera in the same chain. ARRI warns that this can shut the camera down.

## Use

```
python3 lbus.py check      is the adapter there, and can it listen?
python3 lbus.py record     save everything, with a guided list of things to do
python3 lbus.py report     what is on the bus, and what each step changed (newest recording)
python3 lbus.py speed      find the bus speed
python3 lbus.py listen     only look for the record state: press Enter at each start and stop
python3 lbus.py find       read the newest listen log again
python3 lbus.py upload     put the newest recording on GitHub (record offers this too)
```

`record` goes through 19 steps: quiet, takes, focus, iris, zoom, lens change, ISO, shutter, frame rate, white balance, ND, buttons
and more. Type the values you set and they are saved with their time. Skip any step with `skip`, and stop with `quit`.

Each recording is a folder in `logs/`:

| File | What it holds |
|---|---|
| `raw.log` | Every message with its time, in the Linux `candump` format that other CAN programs read |
| `notes.csv` | What was done, and when |
| `session.json` | Camera, software, lens, connected devices, bus speed |
| `broken.txt` | Lines that arrived damaged |
| `report.txt` | Message ids and rates, what each step changed, where typed values stand in the data, readable text, the record bit |

## Share a recording

After each recording, the script shows what would become public and asks. Type `y` to upload it, or press Enter to keep it on your
computer. To upload one later: `python3 lbus.py upload logs/FOLDER`

- **Everyone can see an upload.** The data can hold serial numbers of the camera, lens and motors. What you typed is included too.
- It needs GitHub's own program, [`gh`](https://cli.github.com), logged in once with `gh auth login`. This script never sees your password.
- If you can't write to this repository, the script makes a copy under your account and sends a pull request.
- An upload lands in `recordings/`, with the raw log packed as `raw.log.gz`. `python3 lbus.py report recordings/FOLDER` reads it again.

`logs/` itself is in `.gitignore`, so nothing is shared by accident.

## Limits

- It hears only what the devices send by themselves. Connect as many as you can.
- Classic CAN only. If the bus uses CAN FD, this script can't read it.
- ARRI doesn't publish the LBUS protocol. Unknown messages are saved but not explained.

## Tests

No hardware needed. They use a stand-in adapter and a stand-in for GitHub, so nothing is uploaded. Run on macOS so far; Linux should work but hasn't been tried.

```
python3 tests/test_lbus.py
python3 tests/test_record.py
python3 tests/test_upload.py
```

Not affiliated with ARRI. Use it at your own risk.
