# lbussniff

Listens to an ARRI LBUS (a CAN bus) with a CANable USB adapter, saves every message, and helps work out what the messages mean.

It only listens. The script refuses every adapter command except close, open, speed, silent and version, and it puts the adapter
in silent mode before each open.

**Status:** tested with simulated traffic only. It hasn't been run on a real camera yet.

## What you need

- A CANable (or a compatible adapter) with **slcan** firmware, the kind that shows up as a serial port
- Python 3 and pyserial: `pip install -r requirements.txt`
- An LBUS cable with bare wires at one end (plug: LEMO FGG.0B.304)
- At least one other LBUS device on the bus, such as a grip or a lens motor. With the camera alone, nothing acknowledges its
  messages and a silent listener may get none.

## Wiring

| LBUS pin | Signal | CANable |
|---|---|---|
| 1 | Ground | GND |
| 2 | CAN-L | CANL |
| 3 | +24 V | **Not connected. Insulate this wire.** |
| 4 | CAN-H | CANH |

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

`logs/` is in `.gitignore`, because recordings can hold serial numbers.

## Limits

- It hears only what the devices send by themselves. Connect as many as you can.
- Classic CAN only. If the bus uses CAN FD, this script can't read it.
- ARRI doesn't publish the LBUS protocol. Unknown messages are saved but not explained.

## Tests

No hardware needed. They use a stand-in adapter. Run on macOS so far; Linux should work but hasn't been tried.

```
python3 tests/test_lbus.py
python3 tests/test_record.py
```

Not affiliated with ARRI. Use it at your own risk.
