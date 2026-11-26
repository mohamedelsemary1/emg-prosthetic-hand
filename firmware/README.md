# EMG prosthetic hand firmware

Open `EMG_Prosthetic_Hand.ino` in Arduino IDE 2.x. Select **Arduino Uno**, install the Arduino **Servo** library, then Verify or Upload. Open Serial Monitor at **115200 baud** with **Newline**. The sketch starts in `SIM` with servo signals detached and analog inputs unused. USB powers the Uno for the entire demonstration.

## Wiring

| Logical control | R7 motor | Uno pin | Connection |
| --- | ---: | --- | --- |
| 1 Thumb | 5 | D6 | MG90S signal |
| 2 Index | 2 | D3 | MG90S signal |
| 3 Middle | 3 | D4 | MG90S signal |
| 4 Ring | 1 | D2 | MG90S signal |
| 5 Little | 4 | D5 | MG90S signal |
| Wrist | — | D7 | Positional MG996R signal |
| Flexor envelope | — | A0 | Conditioned, protected, robot-side analog signal |
| Extensor envelope | — | A1 | Second independent acquisition channel, disabled in the shipped physical configuration |
| USB serial | — | D0/D1 | Reserved for UART |
| Servo rail | — | External | Regulated supply and return sized for simultaneous peak motor current |

Connect the servo signal ground to Uno ground on the robot side. Feed servo power directly from the external rail, with a suitably rated cutoff, wiring, fuse or current limit, and local bulk decoupling. Verify voltage and current against the actual units. Size for credible simultaneous startup/stall loads even with software staggering. Keep motor return current out of the Uno and ADC return paths. The Servo library uses Timer1 on the Uno and affects hardware PWM on D9/D10.

## Gesture mapping and recognition

| Selected mode | Flexor contraction | Extensor contraction |
| --- | --- | --- |
| POWER | Close thumb, index, middle, ring and little | Open all five |
| PRECISION | Close thumb and index | Open thumb and index |
| TRIPOD | Close thumb, index and middle | Open thumb, index and middle |
| POINT | Extend index and close thumb, middle, ring and little | Open all five |
| WRIST | Move to the calibrated clockwise limit | Move to the calibrated counterclockwise limit |

The dispatcher stages a grip as **open excluded digits → allow elastic return to settle → close participating digits**. During a transition, a new hand request returns `HAND BUSY`. Wrist commands run independently. `ACTIVE_GRIP` records the completed grip command so `RELEASE` opens its matching digits. A timed endpoint is an estimate and joint position, contact and force remain unmeasured.

Each conditioned envelope is sampled at 100 Hz. Separate rising and falling thresholds and 30 ms dwell qualify activity and relaxation. In **DUAL**, an isolated 150–350 ms short pulse or a 600–1500 ms sustained pulse dispatches once on release. The initial 300 ms co-contraction overlap takes precedence and advances POWER → PRECISION → TRIPOD → POINT → WRIST → POWER. The flexor/extensor action waits for the whole interaction to end. Overlap too brief to switch, ambiguous widths and holds over 1500 ms are rejected. Both channels must relax before another command, with 100 ms of quiet and a 250 ms post-event refractory period. A mode switch alone leaves the existing actuator targets in place.

In **SINGLE**, one short pulse selects precision, two select tripod, and three select power. An isolated sustained pulse releases the active grip. The firmware waits a 600 ms sequence window after the last qualified release. Each additional pulse must start inside that window, and a fourth short pulse or a mixed short/sustained sequence cancels the sequence. `PULSE_GRIPS` defines the mapping and `TRIPLE_ENABLED` controls the third-pulse option. Point and wrist are available by serial. These timing values are starting points for recording and tuning.

For the supervisor demonstration, trace **electrodes → differential amplification and filtering → rectification and smoothing → protected Uno ADC (or simulated ADC samples) → activity and pulse recognition → mode-based command → bounded servo drive**. One channel uses an explicit pulse code. Two channels identify flexor versus extensor activation and use the selected mode to determine the action. Independent grip intent and gesture accuracy remain unmeasured.

## USB-only demonstration

Send one command per line. Wait about **one real second** after each hand or wrist command for simulated travel, then use `STATUS`. For sample batches, wait for `OK ADC SIM` before entering the next line. Injections advance a virtual clock by 10 ms per sample. Servo motion estimates advance on the Uno's real clock.

| Demonstrate | Commands in order |
| --- | --- |
| Precision pinch and release | `GRIP PRECISION` → `STATUS` → `RELEASE` |
| Tripod pinch and release | `GRIP TRIPOD` → `STATUS` → `RELEASE` |
| Power grip and release | `GRIP POWER` → `STATUS` → `RELEASE` |
| Point and release | `POINT` → `STATUS` → `RELEASE` |
| Power to point transition | `GRIP POWER` → `POINT` → `STATUS` → `OPEN ALL`. Observe the index open while the other digits stay closed. |
| Wrist limits and neutral | `WRIST 90` → `WRIST -90` → `WRIST 0`. `WRIST 91` is rejected in simulation. |
| Single digit | `FINGER 1 CLOSE` → `FINGER 1 OPEN`. Use `STOP 1` during a fresh movement to stop the thumb. |
| Recognized event injection | `SIGNAL PRECISION`, `SIGNAL TRIPOD`, or `SIGNAL POWER` → `SIGNAL RELEASE` |
| Safety latch | `ESTOP` → `GRIP POWER` (inhibited) → `RESET` → `STATUS` (SIM, disarmed) |

**Two-channel sample test.** Start with the block below. It switches to PRECISION without closing the hand, then independently detects a flexor pinch and an extensor release. Pause one real second after the line that reports `GRIP PRECISION`. Each additional `EMG_SIM BOTH 430 430 40` / `EMG_SIM BOTH 120 120 35` pair advances one mode. You can also select a mode directly with `MODE POWER`, `MODE PRECISION`, `MODE TRIPOD`, `MODE POINT` or `MODE WRIST`.

```text
RESET
EMG_SIM BOTH 120 120 30
EMG_SIM BOTH 430 430 40
EMG_SIM BOTH 120 120 35
EMG_SIM FLEX 430 20
EMG_SIM FLEX 120 35
EMG_SIM EXT 430 20
EMG_SIM EXT 120 35
STATUS
```

**One-channel pulse test.** Begin each independent test with `RESET`, `STRATEGY SINGLE`, and `EMG_SIM FLEX 120 30`.

| Result | ADC samples to send |
| --- | --- |
| Precision | `EMG_SIM FLEX 430 20` → `EMG_SIM FLEX 120 95` |
| Tripod | `EMG_SIM FLEX 430 20` → `EMG_SIM FLEX 120 15` → `EMG_SIM FLEX 430 20` → `EMG_SIM FLEX 120 95` |
| Power | Send the first two commands of the tripod sequence twice, then `EMG_SIM FLEX 430 20` → `EMG_SIM FLEX 120 95` |
| Matching release | Wait for the virtual grip to finish in real time, then `EMG_SIM FLEX 430 70` → `EMG_SIM FLEX 120 35` |
| Overlong hold | `EMG_SIM FLEX 430 200` → `EMG_SIM FLEX 120 35`. Expect `HELD REJECTED` and no new movement. |
| ADC range fault | `EMG_SIM FLEX 1023 5` → `STATUS` → `RESET`. Expect a latched ADC fault before reset. |

`EMG_SIM FLEX/EXT <adc> [count]` keeps the other channel at its last value. `EMG_SIM BOTH <flex> <ext> [count]` changes both together. Counts default to 1 and accept 1–2000. Noise can be tested by alternating `EMG_SIM FLEX 216` and `EMG_SIM FLEX 221` after quiet in the default profile (activation threshold 220). No level persists long enough to pass onset dwell.

Use `HELP` for command syntax. `RELEASE POWER|PRECISION|TRIPOD|POINT` releases a specified gesture, and `RELEASE ALL` is equivalent to `OPEN ALL`. `STATUS` gives source, strategy, selected mode, grip, pending grip, output state, wrist current/target pulse and digit estimates. Hand phases 0–3 mean idle, preparing, closing and releasing. Fault codes 0–3 mean clear, ESTOP, ADC range and servo attach failure. The ADC fault mask uses 1 for flexor and 2 for extensor. A finger pulse of 0 in SIM means no physical pulse is generated.

## Actuator calibration and recovery

1. Keep tendons unloaded and use an independent servo tester with a physical cutoff to identify each MG90S type and measure its behavior. Leave `ACTUATORS_VERIFIED` false until startup references and all limits have been checked. Confirm the MG996R's usable span on the assembled wrist. CAD sampled −90° to +90°, and the intended configuration uses the smaller of the safe mechanical and actuator ranges.
2. For continuous rotation, fill each finger's `neutralUs`, `forwardUs` above neutral, `reverseUs` below neutral, and `invert` to make close wind the tendon. Determine `openMs`, `closeMs` and an unloaded safe `maxRunMs` for every digit. Firmware returns to calibrated neutral when the time ends and skips repeat runs toward the same estimated endpoint. Neutral can creep or lose grip force as the elastic pulls back. Software has no stall sensor. Stop a binding mechanism and inspect the tendon path before another run.
3. For confirmed positional fingers, set `POSITIONAL_FINGERS=true` and fill independent `lowUs`, `highUs`, `openUs`, `closedUs` and `stepUs`. Open and close order sets direction. Fill the wrist's `ccwUs`, `centerUs`, `cwUs`, signed angle limits and pulse step in either case. Steps are µs per 20 ms update. `RETURN_SETTLE_MS` covers the observed time for elastic return after a commanded opening. `FINGER_STAGGER_MS` spreads starts and can be set to zero.
4. Start unloaded with each finger manually open and the wrist physically at its calibrated center. After entering verified settings and uploading, send `MODE MANUAL` then `ARM READY` to confirm that reference and attach. Use individual finger commands to check each direction and return. Wrist angles interpolate between the configured reference points and are checked before motion.
5. `STOP` cancels travel without opening the hand. CR outputs command neutral and positional outputs hold their last pulse. `STOP 1` through `STOP 5` cancel the selected digit and any later grip phase, while other digits can finish the current phase. Stopping a timed move partway leaves that digit unknown. Disarm, manually re-establish the open/neutral reference, and explicitly arm again. `DISARM` detaches. `ESTOP` detaches and latches. `RESET` clears the latch and returns to disarmed simulation. After a physical interruption use the cutoff and manual tendon release as needed, inspect, then re-reference before arming. Detaching can remove holding torque. Cutting servo power can leave stored tendon tension. Software timing depends on the MCU continuing to run, so keep the hardware cutoff accessible.

R7 estimates 4.37 mm thumb take-up and 6.67 mm for each other digit in one sampled pose. The prototype spool has a nominal 4.75 mm winding radius. Both values describe CAD geometry. The 60°/s and 90°/s research examples did not set code speeds. Spool fit, backlash, friction, elastic return and fixed thumb opposition affect the physical movement. Check pinch contact and grasp retention unloaded before applying load.

## Connecting and calibrating EMG inputs

The Muscle Sensor v3 manual gives rectified and smoothed `SIG` from 0 V to `+Vs`. Check the actual module's pinout, supply rails, polarity and worst-case output including startup, gain extremes and faults before connecting A0/A1. The Uno default ADC maps 0–1023 to roughly 0–5 V. If `SIG` can exceed this range, use a verified divider or buffer and protective limiting on the robot side. Size scaling for the actual worst-case voltage with headroom, keep the ADC source impedance within the Uno ADC requirements, and verify negative transients, protection currents and behavior with either side powered off. Sharing a ground provides a signal reference, while isolation requires a reviewed design. **Use an injected bench signal for development. Human-electrode testing requires university approval and review of the isolation of the entire sensor, USB/laptop and servo supply arrangement.** [Muscle Sensor v3 manual](https://cdn.sparkfun.com/datasheets/Sensors/Biometric/Muscle%20Sensor%20v3%20Users%20Manual.pdf), [Arduino Uno R3 analog input](https://docs.arduino.cc/tutorials/uno-rev3-smd/AnalogInput).

- Set `FITTED_CHANNELS=2` only for two independent conditioned muscle inputs. Use `STRATEGY SINGLE` for one. Fill each fitted input's acceptable ADC range, highest plausible rest level, noise limit and separate activation/release margins in **EDIT SETTINGS HERE**. View them with `CONFIG FLEX` or `CONFIG EXT` in `MODE MANUAL` or `MODE ADC`. Keep the valid high limit below 1023. Set `ADC_INTERFACE_VERIFIED=true` after verifying the interface.
- With actuators disarmed, send `STRATEGY DUAL` or `STRATEGY SINGLE`, then `MODE ADC`. At rest, send `CALIBRATE` or `CALIBRATE FLEX REST` / `CALIBRATE EXT REST` separately. Each selected channel collects 1.5 s of samples. Excess baseline variability or a baseline above its configured bound rejects calibration. The relaxed peak plus the corresponding margin sets each threshold.
- Optionally apply a steady comfortable reference level and send `CALIBRATE FLEX REF` or `CALIBRATE EXT REF`. With a valid reference, the thresholds also respect one-third and one-sixth of the measured rest-to-reference range for activation and release respectively. `STATUS` displays ADC, activation, release, baseline mean, peak-to-peak noise, reference and validity. In a USB-only practice run, use `CALIBRATE FLEX REST`, `EMG_SIM FLEX 125 150`, `CALIBRATE FLEX REF`, `EMG_SIM FLEX 575 150`.
- Return to the relaxed level, inspect `STATUS`, send `VALIDATE`, then `MODE EMG`. The source remains disarmed until `ARM READY` with a verified mechanical reference and quiet calibrated channels. `MODE ADC` begins a fresh acquisition session, and reset clears the live calibration. Adjust margins and timing in the sketch based on recordings, re-upload and calibrate again.
- An out-of-range sample cancels recognition immediately. Five consecutive invalid samples latch the fault and detach actuator outputs. A floating ADC input can remain in range. Reliable cable-removal detection requires an electrical bias or separate detection circuit designed and verified for the actual interface.

The raw-EMG studies considered roughly 20–450 Hz and 50 Hz mains suppression, and approximately 2 kHz/channel for raw data. The Uno uses the conditioned envelope with hysteresis and dwell. The two ~1 s bursts in `EMG_Signals_test1.m` (4 kHz, 0.5–1.5 s and 2.1–3.1 s), and the Simulink 1.5 s period, 675 ms high time and 400 ms phase, are synthetic stimuli. The 675 ms high time quantizes to 680 ms in ten-millisecond injection steps. The 0.21 V and projected 1.05 V SIG examples are simulation illustrations. The earlier 150–250 ms and 250–400 ms recognition windows are provisional, as are the firmware's short, sustained, sequence and lockout settings.

## Verification report

| Check | Actual result |
| --- | --- |
| Uno R3 compile | Passed with Arduino CLI 1.6.0, AVR core 1.8.8, Servo 1.3.0 and warnings enabled. Default build used 16,108 of 32,256 bytes of program storage and 1,287 of 2,048 bytes of global SRAM. Temporary fixture builds also compiled for calibrated CR with two inputs and positional fingers with one input. |
| Manual and simulated motion | Passed host tests of the actual sketch with Arduino/Servo mocks. Covered all four grips and releases, staged grip switching, wrist limits and neutral, per-finger stop, startup, malformed input, status and documented sample sequences. |
| Recognition | Passed host tests for all five modes, co-contraction priority and lockout, isolated short and sustained pulses, single/double/triple arbitration, extra and mixed pulse rejection, threshold chatter, and overlong holds. Exercised simulated 1 s and quantized 680 ms envelope stimuli, baseline/reference calibration and unavailable second-channel handling. |
| Physical-output logic with mock hardware | Passed CR direction inversion, neutral on completion, runtime bounds and duplicate-command suppression, positional targets, calibrated arm gates, partial-attach recovery, ADC range latch, and ESTOP/reset recovery. Host checks ran with address and undefined-behavior sanitizers. |
| Hardware checks outstanding | Upload and Serial Monitor on a physical Uno, electrical isolation and clipping, actual servo type and pulse limits, rail current, mechanical reference and tendon return, and recorded EMG timing and reliability. The shipped hardware values remain `UNSET`. |
