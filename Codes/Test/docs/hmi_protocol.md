# HMI ↔ robot protocol, version 1

This is the contract between the laptop HMI and the robot's firmware (MegaPi). Both sides follow it, so either side can change its code without breaking the other. To change the protocol, agree with the firmware side first and bump the version number here.

**Status (1 Dec 2026):**
- The robot firmware answers START, STOP, RESUME, PING and CFG.
- It reports its state and a heartbeat.
- It doesn't drive any motors yet, so START only changes the state.
- The EVT reports come later, in the same format.

## 1. Connecting

The robot has a Makeblock dual-mode Bluetooth module. The laptop connects over **Bluetooth Low Energy (BLE)**, not classic Bluetooth.

| Item | Value |
| --- | --- |
| Device name | starts with `Makeblock_LE` |
| Service | `0000ffe1-0000-1000-8000-00805f9b34fb` |
| Robot → HMI | characteristic `0000ffe2-0000-1000-8000-00805f9b34fb` (**notify**) |
| HMI → robot | characteristic `0000ffe3-0000-1000-8000-00805f9b34fb` (**write**) |

- **One connection at a time.** If a phone is connected to the robot, the laptop won't find it. No pairing is needed.
- **Send in pieces of 20 bytes or less.** The default BLE payload is 20 bytes. Longer frames must be cut into 20-byte writes. The robot puts them back together.
- **Received data also arrives in pieces of up to 20 bytes.** Collect the bytes and split them on `\n`. A frame may arrive in two or three notifications.
- **Ignore anything that isn't a valid frame** (see section 2).

## 2. Frame format

Every message in both directions is one line:

```
$<body>*<CS>\n
```

- `<body>` is comma-separated ASCII text, at most 64 characters.
- `<CS>` is the **XOR of every byte of `<body>`**, written as two hexadecimal digits (upper case when sending; either case is accepted).
- The line ends with `\n`. A `\r` before it is ignored.
- A frame with a wrong checksum is **dropped silently**. The robot does not answer it.

Worked examples (checked by the firmware's unit tests):

| Body | Frame |
| --- | --- |
| `START,1` | `$START,1*5D` |
| `STOP,2` | `$STOP,2*06` |
| `RESUME,3` | `$RESUME,3*06` |
| `PING,4` | `$PING,4*08` |
| `STATE,WAIT_RESUME,1` | `$STATE,WAIT_RESUME,1*2B` |

Checksum in Python:

```python
def frame(body: str) -> bytes:
    cs = 0
    for b in body.encode("ascii"):
        cs ^= b
    return f"${body}*{cs:02X}\n".encode("ascii")
```

## 3. Commands (HMI → robot)

Every command carries a **sequence number** right after its name: `<NAME>,<seq>[,<args>]`. The seq is 0 to 65535. Add 1 per command and wrap to 0 after 65535. The robot echoes it in its answer, so the HMI knows which command was accepted.

| Command | Meaning | Allowed in |
| --- | --- | --- |
| `START,<seq>` | start the configured run (autotest by default) | READY |
| `STOP,<seq>` | emergency stop: motors off at once, then wait | **any state**; it is obeyed even with a missing or damaged seq |
| `RESUME,<seq>` | continue after a STOP | WAIT_RESUME |
| `PING,<seq>` | link check; send it every 500 ms | any state |
| `CFG,<seq>,<scenario>,<stability or ->,<length min>,<strategy>` | configure the next run. `<scenario>` = `AUTOTEST` or `MATCH`; the other fields are not used yet | READY |

## 4. Messages (robot → HMI)

| Frame | When |
| --- | --- |
| `ACK,<seq>` | the command was accepted |
| `NAK,<seq>,<reason>` | the command was refused. `<seq>` is `-` if it was missing. Reasons: `STATE` (not allowed in this state), `SEQ` (missing or bad seq), `ARGS` (bad CFG arguments), `UNKNOWN` (unknown command) |
| `STATE,<state>,<safe>` | on every state change. `<safe>` = 1 while the motors are not allowed to move |
| `HB,<t s>,<x cm>,<state>,<loop max ms>` | twice a second. `<t>` is the robot's clock; `<x>` is its position along the line (`-` until odometry exists); `<loop max ms>` is the slowest firmware loop in the last 0.5 s |
| `EVT,...` | **coming later**: `EVT,RES_SEEN,<W/E/M>`, `EVT,RES_TAKEN,<type>`, `EVT,TARGET,<zone>`, `EVT,RES_DEPOSITED,<zone>`, `EVT,INFRA_BUILT,<zone>`, `EVT,TERRITORY,<colour>`, `EVT,AUTOTEST_DONE`. These are the reports the governor scores. |

## 5. Robot states

```
BOOT ──> READY ──START──> RUNNING ──(run finished)──> END
                    │
 any state ──STOP──> ESTOP ──(motors stopped)──> WAIT_RESUME ──RESUME──> RECOVERY ──> RUNNING
```

- **RESUME never starts a run.** After a STOP sent in READY or END, RESUME goes back to READY or END.
- **ESTOP and RECOVERY are short.** For now they pass in the same instant; with motors, ESTOP lasts until the wheels have stopped.
- **On connecting, the HMI learns the current state** from the next `HB` (within 0.5 s).

**Suggested HMI buttons:**
- **START:** enabled only in READY.
- **RESUME:** enabled only in WAIT_RESUME.
- **STOP:** always enabled, big and red.
- Show the state and `safe` from the latest `STATE`/`HB`.

A sequence as it appears on the link:

```
HMI -> $START,1*5D            robot -> $ACK,1*54   $STATE,RUNNING,0*20
HMI -> $STOP,2*06             robot -> $ACK,2*57   $STATE,ESTOP,1*3B   $STATE,WAIT_RESUME,1*2B
HMI -> $START,3*5F            robot -> $NAK,3,STATE*20        (not allowed while stopped)
HMI -> $RESUME,4*01           robot -> $ACK,4*51   $STATE,RECOVERY,0*64   $STATE,RUNNING,0*20
```

## 6. Timing and link supervision

- **STOP must take effect within 3 s** (rules); **we target under 0.5 s**. The HMI should measure the time from sending STOP to receiving `STATE,ESTOP` or `STATE,WAIT_RESUME` and display it. These measurements go into the dossier.
- **The HMI sends PING every 500 ms.** The robot answers each one with ACK.
- **No frame from the robot for 1.5 s means the link is lost.** Heartbeats arrive every 0.5 s. Show that clearly. What the robot itself does when the link is lost is not decided yet (plan item O-03).

## 7. Reference client and testing

[`tools/hmi_client.py`](../tools/hmi_client.py) is a complete, small Python client that uses this protocol: connect, send commands, read frames, PING every 500 ms, detect link loss, and measure STOP time. Use it to check the link before integrating, and copy from it freely.

```
pip install bleak
python tools/hmi_client.py
```

Then type `g` (START), `s` (STOP), `r` (RESUME), `p` (PING), `h` (show heartbeats) or `q` (quit), each followed by Enter.

If the HMI is a **web page**, Chrome and Edge can do the same with Web Bluetooth:

```js
const SERVICE = 0xffe1, NOTIFY = 0xffe2, WRITE = 0xffe3;
const device = await navigator.bluetooth.requestDevice({
  filters: [{ namePrefix: "Makeblock" }], optionalServices: [SERVICE] });   // must follow a user click
const svc = await (await device.gatt.connect()).getPrimaryService(SERVICE);
const rx = await svc.getCharacteristic(NOTIFY);
const tx = await svc.getCharacteristic(WRITE);

let buffer = "";
rx.addEventListener("characteristicvaluechanged", (e) => {
  buffer += new TextDecoder().decode(e.target.value);
  let i;
  while ((i = buffer.indexOf("\n")) >= 0) {
    const line = buffer.slice(0, i).trim(); buffer = buffer.slice(i + 1);
    const m = /^\$(.*)\*([0-9A-Fa-f]{2})$/.exec(line);
    if (m && checksum(m[1]) === parseInt(m[2], 16)) onFrame(m[1]);   // e.g. "STATE,RUNNING,0"
  }
});
await rx.startNotifications();

function checksum(body) { let x = 0; for (const c of body) x ^= c.charCodeAt(0); return x; }
let seq = 0;
async function send(name, ...args) {
  seq = (seq + 1) % 65536;
  const body = [name, seq, ...args].join(",");
  const bytes = new TextEncoder().encode(`$${body}*${checksum(body).toString(16).toUpperCase().padStart(2, "0")}\n`);
  for (let i = 0; i < bytes.length; i += 20) await tx.writeValueWithoutResponse(bytes.slice(i, i + 20));
}
// send("START"); send("STOP"); send("RESUME");
```

(If `writeValueWithoutResponse` is refused, use `writeValueWithResponse`.)

**Without Bluetooth:** with the robot plugged in by USB, the serial monitor (115200 baud) shows every frame. You can type frames there without the checksum, for example `$START,1` then Enter. This shortcut only works on USB; over Bluetooth the checksum is always required.
