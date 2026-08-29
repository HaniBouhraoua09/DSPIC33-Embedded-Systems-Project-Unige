# Autonomous Buggy Firmware

Firmware for a four-wheeled autonomous buggy built around the **dsPIC33EP512MU810** on a **MikroE Clicker 2** development board.

The buggy is teleoperated over a serial link from a PC, streams continuous telemetry back, and autonomously avoids obstacles detected by an infrared distance sensor.

---
 
## What the system does

The firmware implements three operating states (Halted / Moving / Obstacle Avoidance) controlled by the user button RE8 on the Clicker 2 and by the IR sensor. While running, the buggy:

- Receives motion commands `$PCREF,speed,yawrate*` from the PC at arbitrary rates.
- Drives four DC motors through a differential-drive controller.
- Streams telemetry to the PC: battery voltage at 1 Hz, IR distance and IMU-derived roll/pitch/yaw at 10 Hz.
- Detects obstacles within 20 cm of its front and executes an autonomous avoidance maneuver (rotate clockwise → drive forward 2 s → rotate counterclockwise → re-check).
- Reports software buffer occupancies on demand when the user button RE9 is pressed.

The entire system is paced by a 500 Hz multi-rate scheduler. Every periodic activity in the firmware — motor updates, IR sampling, IMU reads, telemetry, button polling — runs as a sub-rate task inside that scheduler.

---

## Hardware

| Component | Role |
|---|---|
| dsPIC33EP512MU810 | Microcontroller |
| MikroE Clicker 2 | Development board, hosts the dsPIC, RE8/RE9 buttons, LED A0 |
| 9DOF 3 Click (Mikrobus 1) | Carries the BMX055 IMU (accel + gyro + mag) |
| RS232 Click (Mikrobus 2) | UART-to-RS232 converter, serial link to PC |
| Sharp IR distance sensor | Mounted on the buggy's mikrobus socket (signal on AN14, enable on RB9) |
| 4× DC motors + H-bridges | Two per side, driven by PWM on RD1–RD4 |
| Battery + partitioner | Voltage sensed on AN11 through a 200 kΩ / 100 kΩ divider |

The dsPIC runs at **Fcy = 72 MHz** (PLL configured by the MikroBootloader). No `#pragma config` lines appear in firmware — bootloader configuration is respected.

---

## Architecture

A single hardware timer (**TIMER1**) ticks every 2 ms, defining a **500 Hz** main loop. Each iteration of the loop runs a fixed set of tasks, with a tick counter selecting which sub-rate tasks fire on which tick:

- **500 Hz** — button polling, FSM transitions, parser, IR sensor, motor actuation, TX flush trigger.
- **10 Hz** — IMU read (accel + mag), angle computation, queue `$MDIST` and `$MANGLE`.
- **1 Hz** — battery sense, queue `$MBATT`, heartbeat LED toggle, side-light blink.

The hardware UART runs interrupt-driven (one ISR for TX, one for RX), each with its own software circular buffer. The SPI driver is polled. The OA sub-FSM is a stand-alone module called from the main FSM.

Only two timers are used in the whole project — **TIMER1** for the scheduler base, **TIMER2** for the BMX055 startup delay. Motor PWM uses the Output Compare modules clocked directly from Fcy (no timer consumed). TIMER3 onwards stays unused.

---

## Subsystems

### Scheduler (Phase 1)

TIMER1 is configured with prescaler 1:8 and `PR1 = 17999`, giving a 2 ms period. The main loop blocks on `tmr_wait_period(TIMER1)`, which is a thin wrapper over polling the `T1IF` flag. The function returns 1 if the flag was already set on entry, providing built-in overrun detection.

The heartbeat LED A0 toggles every 250 ticks (= 500 ms), producing a 1 Hz blink that is always present regardless of state — a simple but effective indicator that the scheduler is alive.

### Lights and FSM (Phase 2)

The three-state FSM is implemented as a `typedef enum` (`STATE_HALTED`, `STATE_MOVING`, `STATE_OA`) rather than `#define` constants. This gives the compiler type information to catch missing `switch` cases and to display symbolic names in the debugger.

`lights_update(state, blink_on)` is a pure function: it applies the per-state light pattern (matching the spec table) with no hidden state and no global access. The OA pattern is included from the start even though OA is unreachable in Phase 2, so the FSM is complete before later phases extend the transitions.

Buttons RE8 and RE9 are **polled** at 500 Hz with software debouncing rather than handled via external interrupts. The debounce uses a rising-edge detector with a 15-tick (30 ms) lockout — longer than the worst-case mechanical bounce (~20 ms), shorter than human reaction time (~200 ms), and a clean multiple of the 2 ms tick. Both buttons are configured digital by clearing `ANSELE` (RE8/RE9 default to analog after reset; the digital input buffer is disabled in analog mode).

### Motor PWM (Phase 3)

Four Output Compare modules (OC1–OC4) generate the four motor PWM signals on RD1–RD4. Each OC is clocked **directly from Fcy** (`OCTSEL = 0b111`), not via a shared timer — this saves a timer and decouples the motors from any other timing concern.

For 10 kHz PWM: period = Fcy / 10 kHz = 7200 counts. The same value serves as the 100% duty point. Mode is edge-aligned PWM (`OCM = 0b110`).

The `motors_set(left_pwm, right_pwm)` function takes signed percentages in [-100, +100]. It saturates the inputs, takes the absolute value (the *sign* determines pin routing, the *magnitude* determines duty), and scales: `OCxR = |pwm| × 72`. The sign-to-pin routing matches the spec table exactly: positive `left_pwm` drives the forward pin and leaves the backward pin at zero, and vice versa.

### ADC: battery and IR (Phase 4)

A single ADC module (ADC1) is shared between two channels by manually switching the input multiplexer between samples — no auto-scan mode, no DMA. This keeps the sampling timing entirely under the scheduler's control.

10-bit resolution is sufficient (~3 mV at the pin, far below sensor noise and battery precision requirements). Manual sample, auto-convert (`SSRC = 7`, `ASAM = 0`). Sample time is 16 Tad ≈ 2 µs, chosen to settle the high-impedance battery partitioner (~67 kΩ source impedance).

**Battery voltage** (AN11, RB11) is sampled at 1 Hz. The 200 kΩ / 100 kΩ divider scales `V_bat` by ÷3 to fit the 3.3 V ADC range; firmware undoes this with `V_bat = code × 9.9 / 1023`.

**IR distance** (AN14, RB14) is sampled at 500 Hz. The Sharp module's non-linear voltage-to-distance response is converted using a 4th-order polynomial fit:
```
d_m = 2.34 − 4.74·V + 4.06·V² − 1.60·V³ + 0.24·V⁴
```
The polynomial coefficients were inherited from a calibration on the same physical sensor in a previous-year project. They are sensor-specific, not derivable from first principles — they encode the empirical fit of the Sharp module's published voltage-vs-distance curve.

The IR enable pin (RB9) is driven high once at boot and stays on.

### UART + Circular Buffers + Parser (Phase 5)

This is the largest single subsystem. UART1 runs at **115200 baud**, 8N1, with both TX and RX interrupt-driven.

#### Circular buffer abstraction

A single struct type `circular_buffer_t` carries `{data, head, tail, count, capacity}`. Push and pop operations advance the indices modulo the per-instance `capacity` and return success/failure rather than silently dropping bytes. The buffer is interrupt-agnostic — protection is the caller's responsibility, not baked into the structure.

Two instances exist as file-scope `static volatile` variables in the UART module: the TX buffer (128 bytes) and the RX buffer (64 bytes).

#### Symmetric FIFO ISRs

Both UART ISRs drain or fill the hardware FIFO in a `while` loop until it is empty (RX) or full (TX). This is the key fix versus the previous-year reference, which serviced only one byte per interrupt and lost bytes under sustained load. The TX ISR is "kicked" once by `uart_tx_push_byte` after the first byte is queued; from then on it self-sustains as long as the SW buffer has data.

#### Buffer sizing

**RX = 64 bytes.** At 115200 baud, up to 23 bytes can arrive between two parser runs (one main-loop tick = 2 ms). 64 is the next power of two above that, leaving ~2.8× safety margin against jitter and ISR latency. Powers of two also make wraparound arithmetic cheap.

**TX = 128 bytes.** The worst-case single-tick burst (10 Hz telemetry tasks + a 1 Hz battery + an MBUF press all colliding) is ~61 bytes. 128 is the next power of two above that, leaving 2× safety margin.

The arithmetic for both sizes is documented as a comment in the code so the rationale survives independent code review.

#### Baud rate

**115200** chosen for two reasons:
1. The spec says the firmware must not lose a message even when bandwidth is saturated. Lower baud would shrink the time before incoming `$PCREF` traffic exceeds the link capacity (combined with outgoing telemetry).
2. At lower baud, the TX software buffer needs to be **larger** (the hardware drains slower while the firmware queues at the same rate). 115200 minimizes RAM usage.

#### Parser

A three-state machine (`PARSE_IDLE` → `PARSE_TYPE` → `PARSE_PAYLOAD`) walks RX bytes one at a time. Static file-scope state lets a half-received message simply pause until more bytes arrive next tick. A `$` anywhere always resets to `PARSE_TYPE`, providing automatic recovery from line noise. On `*`, the type field is compared against `"PCREF"` and the payload is split into two integers via a small helper.

Wrong message types (e.g. `$WRONG,...*` or `$PCR,...*`) are silently discarded — no values are stored, no acknowledgment is sent.

#### Telemetry emitters

Four `sprintf`-based formatters: `$MBATT,X.YZ*` (1 Hz), `$MDIST,d*` (10 Hz), `$MANGLE,r,p,y*` (10 Hz), `$MBUF,tx,rx*` (on RE9). Each writes to a small stack buffer sized to its worst-case output, then pushes via `uart_tx_push_str`.

`$MBUF` reads both buffer counts under a critical section that disables both UART interrupts, so the snapshot is atomic.

### SPI + BMX055 IMU + Angles (Phase 6)

SPI1 talks to the BMX055 chip on the 9DOF 3 Click. The BMX055 packages three independent sensors (accelerometer, gyroscope, magnetometer); we use accel and mag only. Each has its own chip-select line — accel on RB3, gyro on RB4 (kept high, unused), mag on RD6.

SPI is configured in master mode, 8-bit transfers, Mode 3 (`CKP=1, CKE=0`), with prescalers `PPRE=64:1, SPRE=5:1` giving SCK ≈ 225 kHz. Well under the BMX055's 10 MHz limit; plenty fast at 10 Hz sample rate.

The accelerometer is initialised with ±2g range (highest tilt sensitivity, since the buggy never sees more than 1g vertical) and 62.5 Hz internal bandwidth (low-pass filters above our sample rate).

The magnetometer needs a wake-from-suspend sequence: write `0x01` to the POWER register, wait 2 ms (using `tmr_wait_ms` with TIMER2, called once before the main loop starts), then write `0x00` to the OPMODE register.

#### Angle computation

Tilt-compensated **roll**, **pitch**, **yaw**:
```
roll  = atan2(ay, az)                      (rotation around X, forward axis)
pitch = atan2(-ax, sqrt(ay² + az²))        (rotation around Y, side axis)
```
The magnetometer reading is rotated back into the horizontal plane using roll and pitch, then yaw is computed from the horizontal projection:
```
m_x_h = mx·cos(p) + mz·sin(p)
m_y_h = mx·sin(r)·sin(p) + my·cos(r) − mz·sin(r)·cos(p)
yaw   = atan2(−m_y_h, m_x_h)
```
Raw axis units don't matter — `atan2` only uses ratios, so no calibration is needed for the result to be physically meaningful (up to the chip's mounting orientation).

### Obstacle Avoidance (Phase 7)

When the main FSM transitions Moving → OA (triggered by `distance_cm < 20`), the OA sub-FSM takes over the motor command. It cycles through four sub-states:

1. **ROTATE_CW** — left/right = +80/−80 for `OA_ROTATE_TICKS` ticks (calibrated empirically to ~90°).
2. **FORWARD** — both wheels +50 for 1000 ticks (2 seconds, spec-mandated). Aborts to HALTED if a new obstacle is sensed.
3. **ROTATE_CCW** — mirror of ROTATE_CW, restores heading.
4. **CHECK** — instantaneous decision. Clear → return to MOVING. Still blocked and attempts < 3 → restart from ROTATE_CW. Else → HALTED.

Timing is **tick-based** (counts ticks of the existing 500 Hz scheduler) rather than driven by a separate timer. This keeps the sub-FSM's logic in one place, makes its phases readable as plain count comparisons, and leaves TIMER2 free.

Rotation is **time-calibrated**, not angle-tracked. The spec says "about 90 degrees", which calibration provides; angle-tracking via the magnetometer would be more accurate but more sensitive to metal interference around the buggy.

---

## Communication protocol

All messages share a common framing: `$` start, payload separated by `,`, terminator `*`.

### Outgoing (buggy → PC, in all states)

| Message | Rate | Example |
|---|---|---|
| `$MBATT,X.YZ*` | 1 Hz | `$MBATT,7.42*` |
| `$MDIST,d*` | 10 Hz | `$MDIST,87*` |
| `$MANGLE,r,p,y*` | 10 Hz | `$MANGLE,2,-1,143*` |
| `$MBUF,tx,rx*` | on RE9 press | `$MBUF,3,0*` |

### Incoming (PC → buggy, accepted in all states, applied only in MOVING)

`$PCREF,speed,yawrate*` — both fields are signed integers in `[−100, +100]`. The buggy computes `left = speed − yawrate`, `right = speed + yawrate`, saturates each to ±100, and drives the four motor pins accordingly. `$PCREF` is a *level* command: only the most recent one matters. The PC may send at any rate up to bandwidth saturation; the firmware will not drop any message.

---

## Design choices: summary table

| Decision | Choice | Why |
|---|---|---|
| Scheduler rate | 500 Hz | Spec; tight enough for IR reactivity, loose enough to fit IMU SPI bursts. |
| TIMER1 prescaler | 1:8 (PR1 = 17999) | Smallest prescaler whose PR1 fits in 16 bits → finest resolution. |
| State representation | `typedef enum` | Type safety, switch coverage warnings, debugger symbols. |
| Button handling | Polled + debounced | TIMER1 is taken; buttons are slow human-scale; hardware interrupt is overkill. |
| Debounce duration | 30 ms (15 ticks) | > bounce (~20 ms), << reaction (~200 ms), multiple of 2 ms tick. |
| Motor PWM clock | Fcy direct (`OCTSEL=0b111`) | Saves a timer; each OC fully independent. |
| ADC resolution | 10-bit | 3 mV resolution far exceeds sensor noise; saves Tad cycles. |
| Battery scaling | × 3 in firmware | Inverts the hardware partitioner. |
| IR distance | 4th-order polynomial | Sharp module is non-linear; coefficients inherited from prior calibration. |
| Baud rate | 115200 | Maximum standard rate; minimizes TX buffer size; survives saturation. |
| RX buffer | 64 bytes | Next power of 2 above the 23-byte worst case → ~2.8× margin. |
| TX buffer | 128 bytes | Next power of 2 above the ~61-byte worst case → ~2× margin. |
| UART ISRs | Symmetric FIFO loops | Prevents byte loss under load. |
| Parser | Three-state machine | Standard protocol parsing; resumes mid-message across ticks. |
| Yaw computation | Tilt-compensated | Stays correct even when the buggy is briefly tilted. |
| OA timing | Tick-based (no extra timer) | Keeps sub-FSM logic local; TIMER2 stays free. |
| OA rotation | Time-calibrated, not angle-tracked | Spec says "about 90°"; magnetometer is noisy near metal. |
| OA yawrate | 80 | Above friction floor, below saturation, controllable. |

---

## Project structure

Three files:

- **`main.c`** — `main()` only. Hardware init, scheduler loop, FSM transitions, sub-rate task dispatch.
- **`functions.h`** — pin aliases, register macros, types (`enum`, `struct`), all public prototypes.
- **`functions.c`** — driver implementations grouped by subsystem (timers, lights, buttons, motors, ADC, circular buffer, UART + ISRs, parser, telemetry, SPI + IMU, OA sub-FSM).

This single-pair `functions.c/.h` structure is intentional: it keeps the project navigable at a glance and matches the file layout of a working reference from the previous year. The previous-year team's structural choices (clean prototype headers, macro pin aliases, grouped driver implementations) were preserved; the implementation-level issues their grading flagged (single-byte UART ISRs, missing buffer struct, unjustified magic numbers, `__delay_ms` use, `#pragma config` collisions, excessive globals) were all explicitly avoided.

Comments use `///` per the project's prompt instructions; algorithmic steps are numbered `1/`, `2/`, etc.

---

## Building and flashing

1. Open the project in **MPLAB X IDE**.
2. Build with the **XC16** compiler.
3. Connect the Clicker 2 via USB and flash with the **MikroBootloader** tool.
4. Open a serial terminal (e.g. **Hterm**, **TeraTerm**, **PuTTY**) at **115200 baud, 8N1** on the COM port presented by the RS232 Click.

Telemetry should start streaming immediately on power-on.

---

## What was reused from the previous-year reference

A small set of hardware constants is genuinely hardware-specific and not derivable from the dsPIC datasheet alone:

- **PPS pin codes** for UART, SPI, and Output Compare remapping.
- **CS pin assignments** on the 9DOF 3 Click (RB3 / RB4 / RD6).
- **IR distance polynomial coefficients** — empirical calibration of the Sharp module.

These were taken from the previous-year project's source files. Everything else — the multi-rate scheduler, the FSM, the OA sub-FSM, the circular buffer struct, the symmetric ISRs, the angle computation, the buffer sizing arithmetic, the file structure, and every code-level decision — was designed afresh.
