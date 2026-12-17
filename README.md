<div align="center">

<img src="title.png" alt="Electropolleitor" width="640">

**Electroporator for chicken embryo — Android app, BLE link, ESP32 firmware.**

</div>

---

## What this is

A reimplementation of a working legacy electroporator built for a biology lab.
The original is a good machine with one limitation: every parameter is set by
hand on the front panel. This project keeps the legacy analogue front end —
`LM317` regulator, mechanical relay, manual polarity switch — and replaces the
manual controls with an Android app talking to an ESP32 over Bluetooth Low
Energy.

The design goal throughout was **faithfulness to the original's electrical
behaviour**, not novelty. Where a modern part would have been better but would
have changed the delivered waveform, the legacy choice won.

> [!WARNING]
> This drives up to 45 V into electrodes placed in a living embryo. It is lab
> equipment, not a toy. Read [`electroporator_design_notes.md`](electroporator_design_notes.md)
> §7 *Safety* before wiring anything, and never substitute a latching relay
> into the gating path — it holds state through a crash, which leaves
> continuous DC in the embryo.

---

## Repository layout

| Path | What it is |
|---|---|
| `*.cpp` `*.h` `*.ui` `*.pro` | Qt 6 Widgets app (Android target, arm64-v8a) |
| `firmware/ble_link_test/` | Step 0 — NUS echo + heartbeat, for proving the link |
| `firmware/ble_params/` | Step 1 — parameter protocol + voltage telemetry |
| `firmware/electroporator/` | **The instrument.** Pulse train, voltage loop, full protocol — flash this one |
| `resources.qrc`, `*.png` | Title art and the five reaction-chicken states |
| `electroporator_design_notes.md` | **The real documentation.** Hardware, firmware, protocol, debugging lessons |
| `electroporator_design_review.md` | Architecture review that preceded the build |

The Qt project file is `Electoporator.pro` — the spelling predates the
`Electropolleitor` name and is left alone so no build path breaks.

---

## Hardware

```
Mains -> 48 V AC/DC brick (external, pre-existing)
           |
           +-- R-78HB5.0-0.5 --> 5 V rail (+ 470 uF bulk) --> Nano ESP32
           |
           +-- LM317HV --> sense divider --> AGN2004H (both poles)
                             |                    |
                          bleeder            polarity switch (manual DPDT)
                                                  |
                                             electrodes
                                                  |
                                             1 ohm shunt --> GND
```

### Nano ESP32 pins

| Function | Pin | GPIO | Notes |
|---|---|---|---|
| Voltage set (PWM) | D3 | 6 | 12-bit, 19.5 kHz; R7 pulls it high at boot, which holds the output at its ~1.9 V floor |
| Voltage readback (ADC) | A0 | 1 | 75k + 75k over 10k (÷16), follower on 3V3, 10k series |
| Pulse gate (relay driver) | D2 | 5 | R15 (47k, base to GND) keeps the relay off while the pin floats at boot |
| Fire pedal (J4) | D4 | 7 | active low, 1k5 pull-up + 1k/100 nF; must be held 150 ms |
| Gate mirror LED | D13 | 48 | onboard, no wiring |

Grounds are merged at a single point. The 48 V rail is SELV and already
isolated from mains by the AC/DC brick, so the isolated DC/DC originally
specified bought nothing once the ESP32 had no wired connection to the outside
world — **the wireless link is what makes this safe**.

> [!CAUTION]
> Reflashing over USB with the output connected to earthed equipment re-creates
> the ground loop that isolation was protecting you from. Unplug the output, or
> use a USB isolator.

Output voltage is set digitally without a potentiometer: a ground-referenced
`2N5551` steals current from the `LM317`'s ADJ node, driven by half an `LM358`
against a 12-bit PWM-as-DAC. Only the transistor's collector sees high voltage.
Full derivation, part values and the boot-safety argument are in the design
notes, §2.

---

## Protocol

Newline-terminated ASCII over the Nordic UART Service, so any generic BLE
terminal (nRF Connect, LightBlue) can drive the device before the app is
involved. That property is deliberate and worth preserving — it bisects
app-versus-firmware bugs in about thirty seconds.

```
Service  6E400001-B5A3-F393-E0A9-E50E24DCCA9E
RX       6E400002-...   app -> device, write
TX       6E400003-...   device -> app, notify
Name     EPORATOR01
```

| Direction | Message | Meaning |
|---|---|---|
| app → mcu | `SET NP 5` | pulse count, 2–7 |
| app → mcu | `SET PW 50` | pulse width, 10–70 ms |
| app → mcu | `SET PG 120` | gap, 25–200 ms |
| app → mcu | `SET PV 45.0` | voltage setpoint, 2–45 V |
| app → mcu | `GET ALL` | resend all current values |
| app → mcu | `FIRE` / `ABORT` | run / stop a pulse train |
| mcu → app | `ACK NP 5` | accepted, with the value actually stored |
| mcu → app | `NAK NP` | rejected (out of range, or not a number) |
| mcu → app | `NAK BUSY` | `SET` refused, train running |
| mcu → app | `ACK FIRE` | train starting |
| mcu → app | `NAK FIRE BUSY` / `VOLT` / `FAULT` / `PARAM` / `CAL` | refused: already running / not settled / fault latched / parameter out of spec / calibration mode |
| mcu → app | `PULSE 3/5` | progress |
| mcu → app | `DONE 5` / `DONE ABORT 2/5` | train finished / aborted after 2 of 5 delivered |
| mcu → app | `NAK ABORT IDLE` | `ABORT` with no train running |
| mcu → app | `FAULT VOLT TRIP` / `RAIL` / `NOCONV` | overvoltage / setpoint unreachable / loop not converging. Latched until the next `SET PV`; re-sent by `GET ALL` |
| mcu → app | `ACK FIRE BTN` / `NAK FIRE <why> BTN` | the device's fire button was pressed; the train that follows is identical to an app `FIRE` |
| app → mcu | `CAL D 0.10` | calibration mode: freeze the loop, set the PWM duty (0–1) directly. Replies `ACK CAL D 0.100`, or `NAK CAL` if malformed |
| app → mcu | `CAL OFF` | back to closed loop at the setpoint. Any `SET PV`, a trip, or a disconnect also leaves calibration mode |
| mcu → app | `WARN SIMULATED PLANT - not for use` | firmware built with `SIMULATE_PLANT=1` |
| mcu → app | `MV 44.83` | measured volts, streamed at 4 Hz |

**The GUI displays what the device confirmed, not what the user typed.** The
app sends a `SET`, the firmware clamps it and replies with the value it
actually stored, and only then does the readout change. Range validation lives
in exactly one place, a dropped BLE write cannot leave the display lying about
device state, and reconnect + `GET ALL` resyncs everything.

Both ends buffer and split on `\n`. BLE writes and notifications are not
line-aligned — a long reply can split across packets, and two lines can arrive
in one.

---

## Building the app

Requires **Qt 6.11** with the **Qt Connectivity** add-on, qmake, and the
Android arm64-v8a kit.

```bash
qmake Electoporator.pro
make            # or build from Qt Creator with the Android kit selected
```

Three things that will cost you an afternoon if you don't know them:

- **Qt Bluetooth is an optional add-on, installed per target ABI.** Installing
  it for Desktop leaves Android failing with an identical
  `Unknown module(s) in QT: bluetooth`. Verify that
  `<QtRoot>/6.11.x/android_arm64_v8a/mkspecs/modules/qt_lib_bluetooth.pri`
  actually exists.
- **Android 12+ needs `BLUETOOTH_SCAN` (with `neverForLocation`) and
  `BLUETOOTH_CONNECT`** in the manifest *and* a runtime request via
  `QBluetoothPermission`. Manifest alone returns an empty device list with no
  error at all.
- **Scanning must start inside the permission callback.** `requestPermission`
  is asynchronous.

The ESP32-S3 has no Bluetooth Classic — BLE 5.0 only. `BluetoothSerial.h` does
not compile, which invalidates most ESP32-plus-Android tutorials you will find.

## Flashing the firmware

Arduino IDE, board **Arduino Nano ESP32**, arduino-esp32 core 2.x. Open either
sketch under `firmware/` and upload. Start with `ble_link_test` and confirm the
echo and heartbeat from nRF Connect before touching the app.

Every sketch prints `__DATE__ " " __TIME__` in `setup()`. Keep that habit — it
removes "did the upload actually take?" from the list of things a bug could be.

---

## First power-up and calibration

Nothing connected to the output jacks for all of this. Plug the pedal in
before power, or leave it out.

1. Flash `firmware/electroporator/`. Serial monitor at 115200 shows the build
   date and the calibration line.
2. Apply 48 V with a DMM on `Vout`. Within a second it should sit near 10 V
   (the default setpoint) and `MV` should agree to a few tenths. A `FAULT VOLT
   NOCONV` here means the readback is not following the output (divider,
   follower, A0); `FAULT VOLT RAIL` means the output cannot reach the setpoint.
3. From a BLE terminal, newline-terminated:

   | Send | Expect on the DMM | Write down |
   |---|---|---|
   | `CAL D 1.0` | ≈ 1.9 V — the floor of this board | DMM |
   | `CAL D 0.60` | ≈ 12.3 V | DMM and `MV` |
   | `CAL D 0.10` | ≈ 43 V | DMM and `MV` |
   | `CAL OFF` | back to 10 V | |

   `CAL D 0.10` puts about 43 V on `Vout`. The relay stays open and `FIRE`
   and the pedal are refused while in calibration mode.
4. In `electroporator.ino` enter the two DMM readings as `CAL_V_B` (duty
   0.60) and `CAL_V_A` (duty 0.10), and set the read path from the same two
   points:

   ```
   VSENSE_GAIN   = (DMM_hi - DMM_lo) / (MV_hi - MV_lo)
   VSENSE_OFFSET = DMM_lo - VSENSE_GAIN * MV_lo
   ```

   Reflash once. (The `MV` figures must be taken with gain 1 and offset 0, as
   shipped.)
5. Check 2, 5, 20 and 45 V from the app against the DMM: within 1 % or
   0.15 V. If 2 V reports "voltage unreachable", the floor from step 3 is
   above it — raise `V_MIN`.
6. Fire with nothing on the outputs: the orange LED blinks and the relay
   clicks once per pulse. Then a dummy resistor, then the validation order
   under *Status*.

---

## Status

**Working**

- BLE transport end to end, app ↔ firmware
- Parameter set/get with firmware-side clamping and ACK echo
- Voltage telemetry at 4 Hz, driving a settle detector and the arming logic
- Full app UI: device picker, parameter entry, state machine, reaction chicken.
  The chicken tracks the voltage setpoint in four even bands over 2–45 V
  (happy → normal → asustado → freaking), switches to electrocuted for 3 s
  from every train start, and the GUI swaps to a dark firing theme for the
  same window. A fault shows freaking.
- Fire pedal on D4: must be held 150 ms, one train per press, ignored if held
  at power-up, same checks as an app `FIRE`. Works with no phone connected.
- Pulse train in `firmware/electroporator/`: `FIRE`/`ABORT`, gate on **D2**,
  sleep-then-spin timing, parameters snapshotted at fire time, `SET` locked
  during a train, regulator paused for the train plus 200 ms, overvoltage trip
  aborts a train in flight. Exercised on a host harness (stubbed Arduino/BLE,
  real threads): edges land within ±0.1 ms, ABORT cuts the gate in under
  1 ms. **Not yet run on the board.**

**Written, not yet bench-verified**

- Pulse train on real hardware — gate pin, relay driver, relay timing. The
  board's orange LED mirrors the gate.
- `SIMULATE_PLANT` is **0 by default** (real board). Set it to 1 only on a
  bare Nano ESP32 with nothing attached: the loop then closes around a model
  of the V1 board so `FIRE` is accepted and the app can be exercised.
- Closed-loop voltage control — implemented in `ble_params.ino` and carried
  into `electroporator.ino`, verified only
  against a simulated plant. Feed-forward jump from the measured line, a
  100 ms integrator hold while the RC filter catches up, then integral trim
  to 1 %, with a hard `V_TRIP` overvoltage backstop.

  **Two separate calibrations, and they are not interchangeable:**
  `CAL_D_A`/`CAL_V_A` and `CAL_D_B`/`CAL_V_B` describe the *set* path (two
  duty points against a DMM); `VSENSE_GAIN` / `VSENSE_OFFSET` describe the
  *read* path. An error in the first is corrected by the loop. An error in
  the second moves what the loop converges to — it will confidently hold the
  wrong voltage. Both ship with nominal values computed from the schematic;
  see *First power-up and calibration* below.

**Open questions**

- The firmware maximum is 45 V because the `LM317HV` needs ≈2 V of headroom
  from the 48 V supply. 48 V out would need the supply at 51–52 V (then raise
  `V_MAX` and `V_TRIP` together)
- Relay contact life at the real duty cycle (222–571 cpm against a 20 cpm test
  rating) — hinges on how often the legacy unit actually needs its relay
  replaced
- RF: −90 dBm at 50 cm, likely breadboard copper under the module's embedded
  antenna

The full checklist lives in design notes §10. Validation order is deliberate
and should not be shortcut: LED on the gate pin, then a scope, then the relay
alone, then a dummy resistive load compared against the legacy unit — and only
then, electrodes and an egg.

---

## Calibration

Calibrate against the legacy device, not against firmware numbers. Scope both
units into the same dummy load at the same nominal setting and match the
*delivered* waveform.
