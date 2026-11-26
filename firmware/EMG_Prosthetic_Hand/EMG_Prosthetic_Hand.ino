// BEng EMG prosthetic hand | Arduino Uno R3 | Arduino Servo library
#include <Arduino.h>
#include <Servo.h>
#include <avr/pgmspace.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

using Tick = uint32_t;
enum Digit : uint8_t { THUMB, INDEX, MIDDLE, RING, LITTLE, FINGER_COUNT };
enum Grip : uint8_t { POWER, PRECISION, TRIPOD, POINTING, WRIST_MODE, NO_GRIP };
enum Source : uint8_t { SIM, MANUAL, ADC_SETUP, EMG };
enum Action : uint8_t { CLOSE_GRIP, OPEN_GRIP, OPEN_HAND, WRIST_TARGET };
enum Pose : uint8_t { UNKNOWN, OPENED, CLOSED, OPENING, CLOSING };
enum HandPhase : uint8_t { HAND_IDLE, PREPARE_GRIP, FINISH_GRIP, RELEASE_HAND };
enum Fault : uint8_t { NO_FAULT, EMERGENCY, SIGNAL_FAULT, SERVO_FAULT };
enum CalStage : uint8_t { CAL_IDLE, CAL_REST, CAL_REF };

struct FingerSettings {
  uint8_t pin;
  uint16_t neutralUs, forwardUs, reverseUs;
  bool invert;
  uint16_t openMs, closeMs, maxRunMs;
  uint16_t lowUs, highUs, openUs, closedUs, stepUs;
};

struct WristSettings {
  uint8_t pin;
  uint16_t ccwUs, centerUs, cwUs, stepUs;
  int16_t ccwDeg, cwDeg;
};

struct InputSettings {
  uint8_t pin;
  uint16_t minAdc, maxAdc;  // Inclusive valid range after conditioning.
  uint16_t maxRest, maxNoise, onMargin, offMargin;
};

// ================================ EDIT SETTINGS HERE =========================
constexpr uint16_t UNSET = 0xFFFF;
constexpr int16_t ANGLE_UNSET = -32768;
constexpr bool POSITIONAL_FINGERS = false;  // Default hardware is provisional CR.
constexpr bool ACTUATORS_VERIFIED = false;  // Set true after unloaded measurements.
constexpr bool ADC_INTERFACE_VERIFIED = false;
constexpr uint8_t FITTED_CHANNELS = 1;     // Set 2 only with two independent inputs.
constexpr uint32_t BAUD = 115200;

// Logical order is thumb, index, middle, ring, little. R7 motors are 5,2,3,1,4.
// Pin, neutral, forward, reverse, invert, open ms, close ms, max run ms,
// positional low, high, open, closed, step (microseconds per servo update).
// Invert is an editable placeholder; confirm the tendon direction before arming.
constexpr FingerSettings FINGERS[FINGER_COUNT] = {
  {6, UNSET, UNSET, UNSET, false, UNSET, UNSET, UNSET, UNSET, UNSET, UNSET, UNSET, UNSET},
  {3, UNSET, UNSET, UNSET, false, UNSET, UNSET, UNSET, UNSET, UNSET, UNSET, UNSET, UNSET},
  {4, UNSET, UNSET, UNSET, false, UNSET, UNSET, UNSET, UNSET, UNSET, UNSET, UNSET, UNSET},
  {2, UNSET, UNSET, UNSET, false, UNSET, UNSET, UNSET, UNSET, UNSET, UNSET, UNSET, UNSET},
  {5, UNSET, UNSET, UNSET, false, UNSET, UNSET, UNSET, UNSET, UNSET, UNSET, UNSET, UNSET}
};
constexpr WristSettings WRIST = {7, UNSET, UNSET, UNSET, UNSET, ANGLE_UNSET, ANGLE_UNSET};
constexpr InputSettings INPUTS[2] = {
  {A0, UNSET, UNSET, UNSET, UNSET, UNSET, UNSET},
  {A1, UNSET, UNSET, UNSET, UNSET, UNSET, UNSET}
};
constexpr uint16_t FINGER_STAGGER_MS = 35; // Provisional. Set 0 for simultaneous starts.
constexpr uint16_t RETURN_SETTLE_MS = UNSET;  // Measure elastic return after command ends.
constexpr uint16_t SERVO_UPDATE_MS = 20;
constexpr uint16_t SAMPLE_MS = 10;          // 100 Hz per envelope channel.
constexpr uint16_t CAL_MS = 1500;
constexpr uint16_t DEBOUNCE_MS = 30;
constexpr uint16_t QUIET_MS = 100;
constexpr uint16_t REFRACTORY_MS = 250;
constexpr uint16_t SHORT_MIN_MS = 150, SHORT_MAX_MS = 350;
constexpr uint16_t SUSTAIN_MIN_MS = 600, MAX_CONTRACTION_MS = 1500;
constexpr uint16_t CO_MS = 300;             // Unvalidated 250–400 ms research example.
constexpr uint16_t SEQUENCE_MS = 600;
constexpr uint8_t FAULT_SAMPLES = 5;
constexpr bool TRIPLE_ENABLED = true;
constexpr Grip PULSE_GRIPS[3] = {PRECISION, TRIPOD, POWER}; // One, two, three short pulses.

// Dry-run fixture values only. No hardware pulse or threshold derives from these.
constexpr uint16_t SIM_OPEN_MS = 300, SIM_CLOSE_MS = 400, SIM_SETTLE_MS = 100;
constexpr WristSettings SIM_WRIST = {7, 1000, 1500, 2000, 20, -90, 90};
constexpr InputSettings SIM_INPUT = {A0, 5, 1018, 300, 35, 100, 50};
constexpr uint16_t SIM_REST = 120;
// ============================== END EDITABLE SETTINGS =========================

static_assert(FITTED_CHANNELS == 1 || FITTED_CHANNELS == 2, "Use one or two channels");
static_assert(SAMPLE_MS > 0 && DEBOUNCE_MS >= SAMPLE_MS && FAULT_SAMPLES > 0, "Sampling settings");
static_assert(SHORT_MIN_MS > DEBOUNCE_MS && SHORT_MIN_MS <= SHORT_MAX_MS &&
              SHORT_MAX_MS < SUSTAIN_MIN_MS && SUSTAIN_MIN_MS <= MAX_CONTRACTION_MS &&
              CO_MS < MAX_CONTRACTION_MS && SEQUENCE_MS > DEBOUNCE_MS, "Gesture timing settings");
static_assert(PULSE_GRIPS[0] < WRIST_MODE && PULSE_GRIPS[1] < WRIST_MODE &&
              PULSE_GRIPS[2] < WRIST_MODE && PULSE_GRIPS[0] != PULSE_GRIPS[1] &&
              PULSE_GRIPS[0] != PULSE_GRIPS[2] && PULSE_GRIPS[1] != PULSE_GRIPS[2],
              "Use distinct hand grips for one, two and three pulses");

constexpr uint8_t ALL_DIGITS = (1 << FINGER_COUNT) - 1;
constexpr uint8_t GRIP_MASKS[] = {ALL_DIGITS, 0x03, 0x07, 0x1D};
constexpr uint8_t R7_MOTORS[] = {5, 2, 3, 1, 4};

class SerialLog : public Print {
  static constexpr uint16_t CAPACITY = 512;
  char data[CAPACITY];
  uint16_t head = 0, tail = 0;

 public:
  uint16_t freeBytes() const { return (tail - head - 1) & (CAPACITY - 1); }

  size_t write(uint8_t byte) override {
    if (!freeBytes()) return 0;
    data[head] = byte;
    head = (head + 1) & (CAPACITY - 1);
    return 1;
  }

  void flushSome() {
    uint8_t budget = 24;
    while (tail != head && budget-- && Serial.availableForWrite() > 0) {
      Serial.write(data[tail]);
      tail = (tail + 1) & (CAPACITY - 1);
    }
  }
} logOut;

struct FingerState {
  Pose pose;
  bool queued;
  bool running;
  bool close;
  Tick queuedAt, startedAt;
  uint16_t startDelay, pulseUs;
};

struct Channel {
  uint16_t last, rest, restPeak, noise, ref, on, off;
  uint16_t calMin, calMax, calCount;
  uint32_t calSum;
  Tick edgeAt;
  bool calibrated, active, edgePending;
  uint8_t bad;
};

Servo fingers[FINGER_COUNT], wrist;
FingerState motor[FINGER_COUNT] = {};
Channel channel[2] = {};
Source source = SIM;
Grip selectedMode = POWER, ACTIVE_GRIP = NO_GRIP, requestedGrip = NO_GRIP;
Fault fault = NO_FAULT;
HandPhase handPhase = HAND_IDLE;
CalStage calStage = CAL_IDLE;
bool armed = false, singleStrategy = false, inputsValidated = false;
bool settlePending = false;
Tick motionTick, settleStarted, liveTick, simTick, calStarted;
uint16_t wristUs, wristGoalUs;
uint8_t calMask, faultChannels, attachedMask;
uint16_t simFlex = SIM_REST, simExt = SIM_REST, simRemaining;

// Recognition state shared by sampled ADC and injected ADC pairs.
Tick quietAt, lockAt, interactionAt, overlapAt, sequenceAt;
bool quietPending, locked, ready, overlapping, switched;
uint8_t seenChannels, pulseCount;
Tick lastReleaseAt;

bool elapsed(Tick now, Tick since, Tick period) {
  return now - since >= period;
}

const __FlashStringHelper *gripName(Grip grip) {
  switch (grip) {
    case POWER: return F("POWER");
    case PRECISION: return F("PRECISION");
    case TRIPOD: return F("TRIPOD");
    case POINTING: return F("POINT");
    case WRIST_MODE: return F("WRIST");
    default: return F("NONE");
  }
}

const __FlashStringHelper *sourceName() {
  switch (source) {
    case SIM: return F("SIM");
    case MANUAL: return F("MANUAL");
    case ADC_SETUP: return F("ADC");
    default: return F("EMG");
  }
}

const __FlashStringHelper *poseName(Pose pose) {
  switch (pose) {
    case OPENED: return F("OPEN_EST");
    case CLOSED: return F("CLOSED_EST");
    case OPENING: return F("OPENING");
    case CLOSING: return F("CLOSING");
    default: return F("UNKNOWN");
  }
}

bool error(const __FlashStringHelper *message) {
  if (logOut.freeBytes() >= 45) {
    logOut.print(F("ERR "));
    logOut.println(message);
  }
  return false;
}

bool servoPulseValid(uint16_t us) {
  return us >= MIN_PULSE_WIDTH && us <= MAX_PULSE_WIDTH;
}

bool actuatorSettingsValid() {
  if (!ACTUATORS_VERIFIED || RETURN_SETTLE_MS == UNSET) return false;
  if (WRIST.pin < 2 || WRIST.pin > 13 || !servoPulseValid(WRIST.ccwUs) ||
      !servoPulseValid(WRIST.centerUs) || !servoPulseValid(WRIST.cwUs) ||
      WRIST.ccwDeg < -180 || WRIST.ccwDeg >= 0 || WRIST.cwDeg <= 0 || WRIST.cwDeg > 180 ||
      WRIST.stepUs == 0 || WRIST.stepUs == UNSET) return false;
  if (!((WRIST.ccwUs < WRIST.centerUs && WRIST.centerUs < WRIST.cwUs) ||
        (WRIST.cwUs < WRIST.centerUs && WRIST.centerUs < WRIST.ccwUs))) return false;

  for (uint8_t i = 0; i < FINGER_COUNT; ++i) {
    const auto &cfg = FINGERS[i];
    if (cfg.pin < 2 || cfg.pin > 13 || cfg.pin == WRIST.pin) return false;
    for (uint8_t other = 0; other < i; ++other) {
      if (FINGERS[other].pin == cfg.pin) return false;
    }
    if (POSITIONAL_FINGERS) {
      if (!servoPulseValid(cfg.lowUs) || !servoPulseValid(cfg.highUs) ||
          cfg.lowUs >= cfg.highUs || cfg.openUs < cfg.lowUs || cfg.openUs > cfg.highUs ||
          cfg.closedUs < cfg.lowUs || cfg.closedUs > cfg.highUs ||
          cfg.openUs == cfg.closedUs || cfg.stepUs == 0 || cfg.stepUs == UNSET) return false;
    } else {
      if (!servoPulseValid(cfg.neutralUs) || !servoPulseValid(cfg.forwardUs) ||
          !servoPulseValid(cfg.reverseUs) ||
          !(cfg.reverseUs < cfg.neutralUs && cfg.neutralUs < cfg.forwardUs) ||
          cfg.openMs == 0 || cfg.closeMs == 0 || cfg.openMs > cfg.maxRunMs ||
          cfg.closeMs > cfg.maxRunMs || cfg.maxRunMs == UNSET) return false;
    }
  }
  return true;
}

uint8_t channelCount() {
  if (source == SIM) return singleStrategy ? 1 : 2;
  return singleStrategy ? 1 : FITTED_CHANNELS;
}

const InputSettings &inputSettings(uint8_t i) {
  return source == SIM ? SIM_INPUT : INPUTS[i];
}

bool adcSettingsValid() {
  if (!ADC_INTERFACE_VERIFIED || (!singleStrategy && FITTED_CHANNELS != 2)) return false;
  for (uint8_t i = 0; i < channelCount(); ++i) {
    const auto &cfg = INPUTS[i];
    if (cfg.pin < A0 || cfg.pin > A5 || (i && cfg.pin == INPUTS[0].pin) ||
        cfg.maxAdc >= 1023 || cfg.minAdc >= cfg.maxAdc || cfg.maxRest < cfg.minAdc ||
        cfg.maxRest >= cfg.maxAdc || cfg.maxNoise > 1023 || cfg.offMargin == 0 ||
        cfg.onMargin <= cfg.offMargin || cfg.onMargin >= cfg.maxAdc) return false;
  }
  return true;
}

uint16_t stepToward(uint16_t current, uint16_t target, uint16_t step) {
  if (current < target) return target - current <= step ? target : current + step;
  return current - target <= step ? target : current - step;
}

void fingerPulse(uint8_t digit, uint16_t us) {
  motor[digit].pulseUs = us;
  if (armed) fingers[digit].writeMicroseconds(us);
}

void stopFinger(uint8_t i) {
  auto &state = motor[i];
  if (state.running) {
    if (armed && !POSITIONAL_FINGERS) fingerPulse(i, FINGERS[i].neutralUs);
    state.pose = UNKNOWN;
  }
  state.running = state.queued = false;
}

void stopMotion() {
  for (uint8_t i = 0; i < FINGER_COUNT; ++i) {
    stopFinger(i);
  }
  if (handPhase != HAND_IDLE) ACTIVE_GRIP = NO_GRIP;
  requestedGrip = NO_GRIP;
  handPhase = HAND_IDLE;
  settlePending = false;
  wristGoalUs = wristUs;
}

void detachOutputs() {
  stopMotion();
  if (armed) {
    for (uint8_t i = 0; i < FINGER_COUNT; ++i) {
      if (attachedMask & (1 << i)) {
        fingers[i].detach();
        digitalWrite(FINGERS[i].pin, LOW);
        pinMode(FINGERS[i].pin, INPUT);
      }
      motor[i].pose = UNKNOWN;
      motor[i].pulseUs = 0;
    }
    if (attachedMask & (1 << FINGER_COUNT)) {
      wrist.detach();
      digitalWrite(WRIST.pin, LOW);
      pinMode(WRIST.pin, INPUT);
    }
    wristUs = wristGoalUs = 0;
    ACTIVE_GRIP = NO_GRIP;
  }
  attachedMask = 0;
  armed = false;
}

void initialPose() {
  for (uint8_t i = 0; i < FINGER_COUNT; ++i) {
    motor[i] = {};
    motor[i].pose = source == SIM ? OPENED : UNKNOWN;
  }
  ACTIVE_GRIP = NO_GRIP;
  wristUs = wristGoalUs = source == SIM ? SIM_WRIST.centerUs : 0;
}

bool canMove() {
  return fault == NO_FAULT && (source == SIM || armed);
}

bool handBusy() {
  for (const auto &state : motor) {
    if (state.queued || state.running) return true;
  }
  return false;
}

bool endpointsKnown(uint8_t mask) {
  // CR cannot infer the remaining travel after a stop. Positional endpoints can be re-commanded.
  if (source != SIM && POSITIONAL_FINGERS) return true;
  for (uint8_t i = 0; i < FINGER_COUNT; ++i) {
    if ((mask & (1 << i)) && motor[i].pose == UNKNOWN) return false;
  }
  return true;
}

bool queueFingers(uint8_t mask, bool close, Tick now) {
  uint16_t delayMs = 0;
  bool queued = false;
  for (uint8_t i = 0; i < FINGER_COUNT; ++i) {
    auto &state = motor[i];
    if (!(mask & (1 << i)) || state.pose == (close ? CLOSED : OPENED)) continue;
    state.close = close;
    state.queued = queued = true;
    state.queuedAt = now;
    state.startDelay = delayMs;
    delayMs += FINGER_STAGGER_MS;
  }
  return queued;
}

bool dispatch(Action action, Grip grip, int16_t angle, Tick now) {
  if (!canMove()) return error(F("MOVEMENT INHIBITED"));
  if (action == WRIST_TARGET) {
    const auto &cfg = source == SIM ? SIM_WRIST : WRIST;
    if (angle < cfg.ccwDeg || angle > cfg.cwDeg) return error(F("WRIST LIMIT"));
    int16_t endUs = angle < 0 ? cfg.ccwUs : cfg.cwUs;
    int16_t endAngle = angle < 0 ? cfg.ccwDeg : cfg.cwDeg;
    wristGoalUs = cfg.centerUs + ((int32_t(endUs) - cfg.centerUs) * angle) / endAngle;
    logOut.print(F("WRIST target_us="));
    logOut.println(wristGoalUs);
    return true;
  }

  if (handPhase != HAND_IDLE || handBusy()) return error(F("HAND BUSY"));
  if (grip >= WRIST_MODE && action != OPEN_HAND) return error(F("NO ACTIVE GRIP"));
  uint8_t mask = action == OPEN_HAND || grip == POINTING ? ALL_DIGITS : GRIP_MASKS[grip];
  if (!endpointsKnown(action == CLOSE_GRIP ? ALL_DIGITS : mask)) return error(F("RE-REFERENCE FINGERS"));
  if (action == CLOSE_GRIP) {
    requestedGrip = grip;
    ACTIVE_GRIP = NO_GRIP;
    handPhase = PREPARE_GRIP;
    settlePending = false;
    queueFingers(ALL_DIGITS & ~GRIP_MASKS[grip], false, now);
  } else {
    requestedGrip = NO_GRIP;
    if (action == OPEN_HAND || ACTIVE_GRIP == grip || ACTIVE_GRIP == POINTING ||
        (ACTIVE_GRIP < WRIST_MODE && (GRIP_MASKS[ACTIVE_GRIP] & mask))) ACTIVE_GRIP = NO_GRIP;
    handPhase = RELEASE_HAND;
    queueFingers(mask, false, now);
  }
  logOut.print(action == CLOSE_GRIP ? F("GRIP ") : F("RELEASE "));
  logOut.println(action == OPEN_HAND ? F("ALL") : gripName(grip));
  return true;
}

void serviceMotion(Tick now) {
  if (!canMove()) return;

  bool update = elapsed(now, motionTick, SERVO_UPDATE_MS);
  if (update) motionTick = now;
  for (uint8_t i = 0; i < FINGER_COUNT; ++i) {
    auto &state = motor[i];
    const auto &cfg = FINGERS[i];
    if (state.queued && elapsed(now, state.queuedAt, state.startDelay)) {
      state.queued = false;
      state.running = true;
      state.startedAt = now;
      state.pose = state.close ? CLOSING : OPENING;
      if (armed && !POSITIONAL_FINGERS) {
        fingerPulse(i, state.close != cfg.invert ? cfg.forwardUs : cfg.reverseUs);
      }
    }
    if (!state.running) continue;
    bool complete;
    if (source == SIM) {
      complete = elapsed(now, state.startedAt, state.close ? SIM_CLOSE_MS : SIM_OPEN_MS);
    } else if (POSITIONAL_FINGERS) {
      uint16_t target = state.close ? cfg.closedUs : cfg.openUs;
      if (update) fingerPulse(i, stepToward(state.pulseUs, target, cfg.stepUs));
      complete = state.pulseUs == target;
    } else {
      uint16_t duration = state.close ? cfg.closeMs : cfg.openMs;
      complete = elapsed(now, state.startedAt, min(duration, cfg.maxRunMs));
      if (complete) fingerPulse(i, cfg.neutralUs);
    }
    if (complete) {
      state.running = false;
      state.pose = state.close ? CLOSED : OPENED;
    }
  }
  if (update && wristUs != wristGoalUs) {
    wristUs = stepToward(wristUs, wristGoalUs, source == SIM ? SIM_WRIST.stepUs : WRIST.stepUs);
    if (armed) wrist.writeMicroseconds(wristUs);
  }

  if (handPhase == HAND_IDLE || handBusy()) return;
  if (handPhase == PREPARE_GRIP) {
    // Only start the closing phase after all excluded fingers settle at their opening command.
    if (!settlePending) {
      settleStarted = now;
      settlePending = true;
    }
    if (elapsed(now, settleStarted, source == SIM ? SIM_SETTLE_MS : RETURN_SETTLE_MS)) {
      queueFingers(GRIP_MASKS[requestedGrip], true, now);
      handPhase = FINISH_GRIP;
    }
  } else {
    if (handPhase == FINISH_GRIP) ACTIVE_GRIP = requestedGrip;
    handPhase = HAND_IDLE;
  }
}

void clearRecognition() {
  pulseCount = seenChannels = 0;
  ready = quietPending = overlapping = switched = locked = false;
  for (auto &input : channel) input.active = input.edgePending = false;
}

void latch(Fault reason) {
  // Latches survive serial mode changes. RESET explicitly clears them and disarms.
  if (fault == NO_FAULT || reason == EMERGENCY) fault = reason;
  detachOutputs();
  clearRecognition();
  inputsValidated = false;
  simRemaining = 0;
  calStage = CAL_IDLE;
  error(reason == EMERGENCY ? F("ESTOP LATCHED") :
        reason == SIGNAL_FAULT ? F("ADC RANGE LATCHED") : F("ATTACH LATCHED"));
}

void initSimulation() {
  source = SIM;
  simFlex = simExt = SIM_REST;
  simTick = 0;
  memset(channel, 0, sizeof(channel));
  for (auto &input : channel) {
    input.rest = input.last = SIM_REST;
    input.restPeak = SIM_REST;
    input.on = SIM_REST + SIM_INPUT.onMargin;
    input.off = SIM_REST + SIM_INPUT.offMargin;
    input.calibrated = true;
  }
  initialPose();
  clearRecognition();
}

bool inputsReady() {
  for (uint8_t i = 0; i < channelCount(); ++i) {
    const auto &input = channel[i];
    if (!input.calibrated || input.bad || input.last > input.off) return false;
  }
  return true;
}

bool armOutputs() {
  if (armed || fault != NO_FAULT || (source != MANUAL && source != EMG))
    return error(F("ARM MODE OR LATCH"));
  if (!actuatorSettingsValid()) return error(F("ACTUATOR SETTINGS UNVERIFIED"));
  if (source == EMG && (!inputsValidated || !inputsReady() || !ready))
    return error(F("VALIDATE RELAXED ADC FIRST"));
  clearRecognition();
  // The AVR Servo library retains a preloaded pulse on attach with its default bounds.
  armed = true;
  for (uint8_t i = 0; i < FINGER_COUNT; ++i) {
    motor[i] = {};
    motor[i].pose = OPENED;
    fingerPulse(i, POSITIONAL_FINGERS ? FINGERS[i].openUs : FINGERS[i].neutralUs);
    if (fingers[i].attach(FINGERS[i].pin) == INVALID_SERVO) {
      latch(SERVO_FAULT);
      return false;
    }
    attachedMask |= 1 << i;
  }
  wristUs = wristGoalUs = WRIST.centerUs;
  wrist.writeMicroseconds(wristUs);
  if (wrist.attach(WRIST.pin) == INVALID_SERVO) {
    latch(SERVO_FAULT);
    return false;
  }
  attachedMask |= 1 << FINGER_COUNT;
  logOut.println(F("OK ARMED AT OPEN/NEUTRAL REFERENCE"));
  return true;
}

// Calibration and recognition both consume unfiltered, conditioned envelope samples.
// The hysteresis and dwell suppress chatter without re-filtering the raw EMG band.
bool setThresholds(uint8_t i) {
  auto &input = channel[i];
  const auto &cfg = inputSettings(i);
  uint16_t referenceRange = input.ref > input.rest ? input.ref - input.rest : 0;
  uint16_t on = max(uint16_t(input.restPeak + cfg.onMargin), uint16_t(input.rest + referenceRange / 3));
  uint16_t off = max(uint16_t(input.restPeak + cfg.offMargin), uint16_t(input.rest + referenceRange / 6));
  if (on >= cfg.maxAdc || off >= on || (referenceRange && on >= input.ref)) return false;
  input.on = on;
  input.off = off;
  return true;
}

void collectCalibration(Tick now) {
  for (uint8_t i = 0; i < channelCount(); ++i) {
    if (!(calMask & (1 << i))) continue;
    auto &input = channel[i];
    input.calMin = min(input.calMin, input.last);
    input.calMax = max(input.calMax, input.last);
    input.calSum += input.last;
    ++input.calCount;
    if (!elapsed(now, calStarted, CAL_MS)) continue;

    const auto &cfg = inputSettings(i);
    uint16_t mean = input.calSum / input.calCount;
    bool ok;
    if (calStage == CAL_REST) {
      input.rest = mean;
      input.restPeak = input.calMax;
      input.noise = input.calMax - input.calMin;
      input.ref = 0;
      input.calibrated = input.noise <= cfg.maxNoise && input.calMax <= cfg.maxRest &&
                         setThresholds(i);
      ok = input.calibrated;
    } else {
      uint16_t referenceBefore = input.ref;
      input.ref = mean;
      ok = mean >= input.on && setThresholds(i);
      if (!ok) input.ref = referenceBefore;
    }
    logOut.print(F("CAL "));
    logOut.print(i ? F("EXT ") : F("FLEX "));
    logOut.println(ok ? F("OK") : F("REJECTED"));
  }
  if (elapsed(now, calStarted, CAL_MS)) {
    calStage = CAL_IDLE;
    clearRecognition();
  }
}

void updateChannel(Channel &input, Tick now) {
  bool crossed = input.active ? input.last <= input.off : input.last >= input.on;
  if (!crossed) {
    input.edgePending = false;
    return;
  }
  if (!input.edgePending) {
    input.edgeAt = now;
    input.edgePending = true;
  }
  if (elapsed(now, input.edgeAt, DEBOUNCE_MS)) {
    input.active = !input.active;
    input.edgePending = false;
    if (!input.active) lastReleaseAt = input.edgeAt;
  }
}

void holdRecognition(Tick now) {
  clearRecognition();
  locked = true;
  lockAt = now;
}

void dispatchEmg(bool flexor, Tick realNow) {
  if (source != SIM && !armed) return;
  if (selectedMode == WRIST_MODE) {
    const auto &cfg = source == SIM ? SIM_WRIST : WRIST;
    dispatch(WRIST_TARGET, NO_GRIP, flexor ? cfg.cwDeg : cfg.ccwDeg, realNow);
  } else {
    dispatch(flexor ? CLOSE_GRIP : OPEN_GRIP, selectedMode, 0, realNow);
  }
}

void finishSequence(Tick now, Tick realNow) {
  static_assert(sizeof(PULSE_GRIPS) / sizeof(PULSE_GRIPS[0]) == 3, "Three pulse slots");
  logOut.print(F("EMG PULSES "));
  logOut.println(pulseCount);
  if (source == SIM || armed) dispatch(CLOSE_GRIP, PULSE_GRIPS[pulseCount - 1], 0, realNow);
  holdRecognition(now);
}

void recognize(Tick now, Tick realNow) {
  uint8_t active = 0;
  bool relaxed = true;
  for (uint8_t i = 0; i < channelCount(); ++i) {
    updateChannel(channel[i], now);
    if (channel[i].active) active |= 1 << i;
    relaxed = relaxed && channel[i].last <= channel[i].off;
  }

  if (!ready) {
    if (!relaxed || active) quietPending = false;
    else if (!quietPending) {
      quietPending = true;
      quietAt = now;
    }
    if (quietPending && elapsed(now, quietAt, QUIET_MS) &&
        (!locked || elapsed(now, lockAt, REFRACTORY_MS))) {
      ready = true;
      locked = false;
    }
    return;
  }

  // If another onset starts before the window closes, give it time to debounce.
  if (singleStrategy && pulseCount && !seenChannels && elapsed(now, sequenceAt, SEQUENCE_MS)) {
    bool beforeDeadline = (active || channel[0].edgePending) &&
                          channel[0].edgeAt - sequenceAt < SEQUENCE_MS;
    if (!beforeDeadline) {
      finishSequence(now, realNow);
      return;
    }
  }

  if (active) {
    if (!seenChannels) {
      interactionAt = active & 1 ? channel[0].edgeAt : channel[1].edgeAt;
    }
    seenChannels |= active;
    // Require uninterrupted overlap including the start of any release edge.
    if (active == 3 && !switched && !channel[0].edgePending && !channel[1].edgePending) {
      if (!overlapping) {
        overlapAt = now;
        overlapping = true;
      }
      if (elapsed(now, overlapAt, CO_MS)) {
        selectedMode = Grip((selectedMode + 1) % (WRIST_MODE + 1));
        switched = true;
        logOut.print(F("EMG CO MODE "));
        logOut.println(gripName(selectedMode));
      }
    } else {
      overlapping = false;
    }
    bool releaseInProgress = active == 1 ? channel[0].edgePending :
                             active == 2 ? channel[1].edgePending :
                             channel[0].edgePending && channel[1].edgePending;
    if (!switched && !releaseInProgress && elapsed(now, interactionAt, MAX_CONTRACTION_MS + 1UL)) {
      logOut.println(F("EMG HELD REJECTED"));
      holdRecognition(now);
    }
    return;
  }
  if (!seenChannels || channel[0].edgePending ||
      (channelCount() == 2 && channel[1].edgePending)) return;

  Tick width = lastReleaseAt - interactionAt;
  bool shortPulse = width >= SHORT_MIN_MS && width <= SHORT_MAX_MS;
  bool sustained = width >= SUSTAIN_MIN_MS && width <= MAX_CONTRACTION_MS;
  if (switched) {
    holdRecognition(now);
  } else if (seenChannels == 3 || (!shortPulse && !sustained)) {
    logOut.println(F("EMG AMBIGUOUS REJECTED"));
    holdRecognition(now);
  } else if (!singleStrategy) {
    logOut.println(shortPulse ? F("EMG SHORT") : F("EMG SUSTAINED"));
    dispatchEmg(seenChannels == 1, realNow);
    holdRecognition(now);
  } else if (shortPulse) {
    ++pulseCount;
    if (pulseCount > (TRIPLE_ENABLED ? 3 : 2)) {
      logOut.println(F("EMG EXTRA PULSE REJECTED"));
      holdRecognition(now);
    } else {
      sequenceAt = now;
      seenChannels = 0;
    }
  } else {
    if (pulseCount) {
      logOut.println(F("EMG MIXED SEQUENCE REJECTED"));
    } else {
      logOut.println(F("EMG SUSTAINED RELEASE"));
      if ((source == SIM || armed) && ACTIVE_GRIP < WRIST_MODE)
        dispatch(OPEN_GRIP, ACTIVE_GRIP, 0, realNow);
    }
    holdRecognition(now);
  }
}

void consumeSample(uint16_t flex, uint16_t ext, Tick sampleTime, Tick now) {
  bool inRange = true;
  for (uint8_t i = 0; i < channelCount(); ++i) {
    auto &input = channel[i];
    const auto &cfg = inputSettings(i);
    input.last = i ? ext : flex;
    if (input.last < cfg.minAdc || input.last > cfg.maxAdc) {
      inRange = false;
      if (++input.bad >= FAULT_SAMPLES) {
        faultChannels |= 1 << i;
        latch(SIGNAL_FAULT);
        return;
      }
    } else {
      input.bad = 0;
    }
  }
  if (!inRange) {
    clearRecognition();
    if (calStage != CAL_IDLE) {
      if (calStage == CAL_REST) {
        for (uint8_t i = 0; i < channelCount(); ++i) {
          if (calMask & (1 << i)) channel[i].calibrated = false;
        }
      }
      calStage = CAL_IDLE;
      error(F("CAL ADC RANGE"));
    }
    return;
  }
  if (calStage != CAL_IDLE) {
    collectCalibration(sampleTime);
    return;
  }
  for (uint8_t i = 0; i < channelCount(); ++i) {
    if (!channel[i].calibrated) return;
  }
  // Acquisition mode qualifies quiet for validation without dispatching or changing modes.
  if (source == ADC_SETUP || (source == EMG && !armed)) {
    if (inputsReady()) {
      if (!quietPending) {
        quietPending = true;
        quietAt = sampleTime;
      }
      ready = elapsed(sampleTime, quietAt, QUIET_MS);
    } else {
      ready = quietPending = false;
    }
    return;
  }
  recognize(sampleTime, now);
}

void serviceSamples(Tick now) {
  if (fault != NO_FAULT) return;
  if (source == SIM && simRemaining) {
    --simRemaining;
    simTick += SAMPLE_MS;
    consumeSample(simFlex, simExt, simTick, now);
    if (!simRemaining && fault == NO_FAULT) logOut.println(F("OK ADC SIM"));
  } else if ((source == ADC_SETUP || source == EMG) && elapsed(now, liveTick, SAMPLE_MS)) {
    liveTick = now;
    uint16_t flex = analogRead(INPUTS[0].pin);
    uint16_t ext = channelCount() == 2 ? analogRead(INPUTS[1].pin) : 0;
    consumeSample(flex, ext, now, now);
  }
}

bool startCalibration(uint8_t mask, CalStage stage, Tick now) {
  if (armed || fault != NO_FAULT || calStage != CAL_IDLE || simRemaining ||
      (source != SIM && source != ADC_SETUP)) return error(F("CAL NEEDS IDLE SIM OR ADC"));
  if (!mask || mask & ~((1 << channelCount()) - 1)) return error(F("CHANNEL UNAVAILABLE"));
  if (stage == CAL_REF) {
    for (uint8_t i = 0; i < channelCount(); ++i) {
      if ((mask & (1 << i)) && !channel[i].calibrated) return error(F("CAL REST FIRST"));
    }
  }
  inputsValidated = false;
  for (uint8_t i = 0; i < channelCount(); ++i) {
    if (!(mask & (1 << i))) continue;
    auto &input = channel[i];
    input.calSum = input.calCount = input.calMax = 0;
    input.calMin = 1023;
    if (stage == CAL_REST) input.calibrated = false;
  }
  clearRecognition();
  calMask = mask;
  calStage = stage;
  calStarted = source == SIM ? simTick : now;
  logOut.println(stage == CAL_REST ? F("CAL REST START") : F("CAL REF START"));
  return true;
}

void status() {
  if (logOut.freeBytes() < 455) {
    error(F("TX BUSY"));
    return;
  }
  logOut.print(F("src=")); logOut.print(sourceName());
  logOut.print(F(" strategy=")); logOut.print(singleStrategy ? F("SINGLE") : F("DUAL"));
  logOut.print(F(" mode=")); logOut.print(gripName(selectedMode));
  logOut.print(F(" grip=")); logOut.print(gripName(ACTIVE_GRIP));
  logOut.print(F(" next=")); logOut.print(gripName(handPhase == HAND_IDLE ? NO_GRIP : requestedGrip));
  logOut.print(F(" armed=")); logOut.print(armed);
  logOut.print(F(" fault=")); logOut.print(fault);
  logOut.print(F(" adcFault=")); logOut.print(faultChannels);
  logOut.print(F(" validated=")); logOut.println(inputsValidated);
  logOut.print(F("phase=")); logOut.print(handPhase);
  logOut.print(F(" ready=")); logOut.print(ready);
  logOut.print(F(" cal=")); logOut.print(calStage);
  logOut.print(F(" wrist_us=")); logOut.print(wristUs);
  logOut.print('/'); logOut.println(wristGoalUs);
  for (uint8_t i = 0; i < FINGER_COUNT; ++i) {
    logOut.print(i + 1); logOut.print(F("/M")); logOut.print(R7_MOTORS[i]);
    logOut.print(' '); logOut.print(poseName(motor[i].pose));
    if (motor[i].queued) logOut.print(motor[i].close ? F(" Q_CLOSE") : F(" Q_OPEN"));
    logOut.print(F(" us=")); logOut.println(motor[i].pulseUs);
  }
  if (source == MANUAL) return;
  for (uint8_t i = 0; i < channelCount(); ++i) {
    const auto &input = channel[i];
    logOut.print(i ? F("EXT ") : F("FLEX "));
    logOut.print(F("adc/on/off/rest/noise/ref/good/active "));
    logOut.print(input.last); logOut.print('/');
    logOut.print(input.on); logOut.print('/');
    logOut.print(input.off); logOut.print('/');
    logOut.print(input.rest); logOut.print('/');
    logOut.print(input.noise); logOut.print('/');
    logOut.print(input.ref); logOut.print('/');
    logOut.print(input.calibrated); logOut.print('/');
    logOut.println(input.active);
  }
}

void help() {
  if (logOut.freeBytes() < 455) {
    error(F("TX BUSY"));
    return;
  }
  logOut.println(F("HELP STATUS STOP [1..5] ESTOP RESET ARM READY DISARM"));
  logOut.println(F("MODE MANUAL|EMG|SIM|ADC|POWER|PRECISION|TRIPOD|POINT|WRIST"));
  logOut.println(F("GRIP POWER|PRECISION|TRIPOD; POINT; RELEASE [grip|ALL]; OPEN ALL"));
  logOut.println(F("WRIST <degrees>|CW|CCW|CENTER; FINGER 1..5 OPEN|CLOSE"));
  logOut.println(F("STRATEGY DUAL|SINGLE; CALIBRATE [FLEX|EXT|ALL] [REST|REF]; VALIDATE"));
  logOut.println(F("EMG_SIM FLEX|EXT <adc> [count]; EMG_SIM BOTH <flex> <ext> [count]"));
  logOut.println(F("SIGNAL PRECISION|TRIPOD|POWER|RELEASE; CONFIG FLEX|EXT"));
}

int compareCommand(const char *input, PGM_P command) {
  return strcmp_P(input, command);
}

void printSetting(uint16_t value) {
  if (value == UNSET) logOut.print(F("UNSET"));
  else logOut.print(value);
}

void inputConfig(const char *word) {
  bool ext = !compareCommand(word, PSTR("EXT"));
  if (!ext && compareCommand(word, PSTR("FLEX"))) {
    error(F("CONFIG FLEX OR EXT"));
    return;
  }
  const auto &cfg = inputSettings(ext);
  logOut.print(F("CFG src=")); logOut.print(sourceName());
  logOut.print(F(" channel=")); logOut.print(ext ? F("EXT") : F("FLEX"));
  logOut.print(F(" available="));
  logOut.println(!ext || (source == SIM ? !singleStrategy : FITTED_CHANNELS == 2 && !singleStrategy));
  logOut.print(F("adcMin/Max/restMax/noiseMax/onMargin/offMargin "));
  printSetting(cfg.minAdc); logOut.print('/');
  printSetting(cfg.maxAdc); logOut.print('/');
  printSetting(cfg.maxRest); logOut.print('/');
  printSetting(cfg.maxNoise); logOut.print('/');
  printSetting(cfg.onMargin); logOut.print('/');
  printSetting(cfg.offMargin); logOut.println();
}

Grip parseGrip(const char *word) {
  if (!compareCommand(word, PSTR("POWER"))) return POWER;
  if (!compareCommand(word, PSTR("PRECISION"))) return PRECISION;
  if (!compareCommand(word, PSTR("TRIPOD"))) return TRIPOD;
  if (!compareCommand(word, PSTR("POINT"))) return POINTING;
  if (!compareCommand(word, PSTR("WRIST"))) return WRIST_MODE;
  return NO_GRIP;
}

bool number(const char *word, int16_t low, int16_t high, int16_t &result) {
  char *end;
  if (!*word || strlen(word) > 6) return false;
  long value = strtol(word, &end, 10);
  if (*end || value < low || value > high) return false;
  result = value;
  return true;
}

bool setMode(const char *word) {
  Grip grip = parseGrip(word);
  if (grip != NO_GRIP) {
    if (fault != NO_FAULT) return error(F("RESET LATCH FIRST"));
    selectedMode = grip;
    clearRecognition();
    logOut.print(F("OK MODE "));
    logOut.println(gripName(grip));
    return true;
  }
  if (armed || fault != NO_FAULT) return error(F("DISARM OR RESET FIRST"));
  if (!compareCommand(word, PSTR("EMG"))) {
    if (source != ADC_SETUP || !inputsValidated || !inputsReady() || !ready)
      return error(F("CALIBRATE AND VALIDATE IN ADC"));
    source = EMG;
  } else if (!compareCommand(word, PSTR("ADC"))) {
    if (singleStrategy == false && FITTED_CHANNELS == 1) return error(F("SECOND ADC UNFITTED"));
    if (!adcSettingsValid()) return error(F("ADC SETTINGS UNVERIFIED"));
    stopMotion();
    source = ADC_SETUP;
    initialPose();
    memset(channel, 0, sizeof(channel));
    inputsValidated = false;
    calStage = CAL_IDLE;
    clearRecognition();
  } else if (!compareCommand(word, PSTR("SIM"))) {
    stopMotion();
    inputsValidated = false;
    calStage = CAL_IDLE;
    initSimulation();
  } else if (!compareCommand(word, PSTR("MANUAL"))) {
    stopMotion();
    source = MANUAL;
    initialPose();
    calStage = CAL_IDLE;
    inputsValidated = false;
    clearRecognition();
  } else {
    return error(F("MODE VALUE"));
  }
  simRemaining = 0;
  logOut.print(F("OK SOURCE "));
  logOut.println(sourceName());
  return true;
}

bool setStrategy(const char *word) {
  if (armed || fault != NO_FAULT || simRemaining || calStage != CAL_IDLE ||
      (source != SIM && source != MANUAL)) return error(F("STRATEGY NEEDS IDLE SIM/MANUAL"));
  if (!compareCommand(word, PSTR("SINGLE"))) singleStrategy = true;
  else if (!compareCommand(word, PSTR("DUAL"))) singleStrategy = false;
  else return error(F("STRATEGY VALUE"));
  inputsValidated = false;
  clearRecognition();
  logOut.println(F("OK STRATEGY"));
  return true;
}

bool injectSamples(char *const *words, uint8_t count) {
  if (source != SIM || fault != NO_FAULT || simRemaining) return error(F("SIM ONLY OR BUSY"));
  bool both = !compareCommand(words[1], PSTR("BOTH"));
  bool ext = !compareCommand(words[1], PSTR("EXT"));
  if (!both && !ext && compareCommand(words[1], PSTR("FLEX"))) return error(F("ADC CHANNEL"));
  if (ext && singleStrategy) return error(F("EXT DISABLED"));
  uint8_t required = both ? 4 : 3;
  int16_t adc, other = simExt, repeats = 1;
  if ((count != required && count != required + 1) ||
      !number(words[2], 0, 1023, adc) || (both && !number(words[3], 0, 1023, other)) ||
      (count > required && !number(words[required], 1, 2000, repeats))) return error(F("ADC VALUE/COUNT"));
  if (ext) simExt = adc;
  else {
    simFlex = adc;
    if (both) simExt = other;
  }
  simRemaining = repeats;
  return true;
}

void runCommand(char *line, Tick now) {
  char *words[6];
  char *save;
  uint8_t count = 0;
  for (char *word = strtok_r(line, " \t", &save); word; word = strtok_r(nullptr, " \t", &save)) {
    if (count == 6) {
      error(F("TOO MANY WORDS"));
      return;
    }
    words[count++] = word;
  }
  if (!count) return;
  const char *cmd = words[0];

  if (count == 1 && !compareCommand(cmd, PSTR("ESTOP"))) {
    latch(EMERGENCY);
    return;
  }
  if (count == 1 && !compareCommand(cmd, PSTR("DISARM"))) {
    detachOutputs();
    clearRecognition();
    simRemaining = 0;
    logOut.println(F("OK DISARMED"));
    return;
  }
  if (count == 1 && !compareCommand(cmd, PSTR("RESET"))) {
    detachOutputs();
    fault = NO_FAULT;
    faultChannels = 0;
    simRemaining = 0;
    calStage = CAL_IDLE;
    inputsValidated = singleStrategy = false;
    selectedMode = POWER;
    initSimulation();
    logOut.println(F("OK RESET SIM DISARMED"));
    return;
  }
  if (!compareCommand(cmd, PSTR("STOP")) && (count == 1 || count == 2)) {
    int16_t digit;
    if (count == 1) stopMotion();
    else if (number(words[1], 1, FINGER_COUNT, digit)) {
      stopFinger(digit - 1);
      // Cancel any later phase and allow the other digits in this phase to finish.
      if (handPhase != HAND_IDLE) {
        requestedGrip = NO_GRIP;
        handPhase = HAND_IDLE;
      }
      ACTIVE_GRIP = NO_GRIP;
    } else {
      error(F("DIGIT 1..5"));
      return;
    }
    simRemaining = 0;
    clearRecognition();
    logOut.println(F("OK STOP"));
    return;
  }
  if (logOut.freeBytes() < 110) {
    error(F("TX BUSY"));
    return;
  }
  if (count == 1 && !compareCommand(cmd, PSTR("HELP"))) help();
  else if (count == 1 && !compareCommand(cmd, PSTR("STATUS"))) status();
  else if (count == 2 && !compareCommand(cmd, PSTR("CONFIG"))) {
    if (logOut.freeBytes() < 160) error(F("TX BUSY"));
    else inputConfig(words[1]);
  }
  else if (count == 2 && !compareCommand(cmd, PSTR("MODE"))) setMode(words[1]);
  else if (count == 2 && !compareCommand(cmd, PSTR("STRATEGY"))) setStrategy(words[1]);
  else if (count == 2 && !compareCommand(cmd, PSTR("ARM")) && !compareCommand(words[1], PSTR("READY"))) armOutputs();
  else if (count == 1 && !compareCommand(cmd, PSTR("VALIDATE"))) {
    if (source != ADC_SETUP || fault != NO_FAULT || calStage != CAL_IDLE ||
        !inputsReady() || !ready) error(F("NEED CALIBRATED QUIET ADC"));
    else {
      inputsValidated = true;
      logOut.println(F("OK ADC VALIDATED"));
    }
  } else if (!compareCommand(cmd, PSTR("EMG_SIM")) && count >= 3) injectSamples(words, count);
  else if (!compareCommand(cmd, PSTR("CALIBRATE")) && count <= 3) {
    uint8_t mask = (1 << channelCount()) - 1;
    if (count >= 2) {
      if (!compareCommand(words[1], PSTR("FLEX"))) mask = 1;
      else if (!compareCommand(words[1], PSTR("EXT"))) mask = 2;
      else if (compareCommand(words[1], PSTR("ALL"))) {
        error(F("CAL CHANNEL"));
        return;
      }
    }
    CalStage stage = CAL_REST;
    if (count == 3 && !compareCommand(words[2], PSTR("REF"))) stage = CAL_REF;
    else if (count == 3 && compareCommand(words[2], PSTR("REST"))) {
      error(F("CAL STAGE"));
      return;
    }
    startCalibration(mask, stage, now);
  } else if (!compareCommand(cmd, PSTR("POINT")) && count == 1) dispatch(CLOSE_GRIP, POINTING, 0, now);
  else if (!compareCommand(cmd, PSTR("SIGNAL")) && count == 2 && source != SIM) error(F("SIGNAL SIM ONLY"));
  else if (!compareCommand(cmd, PSTR("SIGNAL")) && count == 2 && !compareCommand(words[1], PSTR("RELEASE")))
    dispatch(OPEN_GRIP, ACTIVE_GRIP, 0, now);
  else if (count == 2 && (!compareCommand(cmd, PSTR("GRIP")) || !compareCommand(cmd, PSTR("SIGNAL")))) {
    Grip grip = parseGrip(words[1]);
    if (grip >= WRIST_MODE) error(F("GRIP VALUE"));
    else dispatch(CLOSE_GRIP, grip, 0, now);
  } else if (count == 2 && (!compareCommand(cmd, PSTR("OPEN")) || !compareCommand(cmd, PSTR("RELEASE"))) && !compareCommand(words[1], PSTR("ALL")))
    dispatch(OPEN_HAND, NO_GRIP, 0, now);
  else if ((count == 1 || count == 2) && !compareCommand(cmd, PSTR("RELEASE")))
    dispatch(OPEN_GRIP, count == 1 ? ACTIVE_GRIP : parseGrip(words[1]), 0, now);
  else if (count == 2 && !compareCommand(cmd, PSTR("WRIST"))) {
    const auto &cfg = source == SIM ? SIM_WRIST : WRIST;
    int16_t angle;
    if (!compareCommand(words[1], PSTR("CW"))) angle = cfg.cwDeg;
    else if (!compareCommand(words[1], PSTR("CCW"))) angle = cfg.ccwDeg;
    else if (!compareCommand(words[1], PSTR("CENTER"))) angle = 0;
    else if (!number(words[1], -180, 180, angle)) {
      error(F("WRIST VALUE"));
      return;
    }
    dispatch(WRIST_TARGET, NO_GRIP, angle, now);
  } else if (count == 3 && !compareCommand(cmd, PSTR("FINGER"))) {
    int16_t digit;
    bool close = !compareCommand(words[2], PSTR("CLOSE"));
    if (!number(words[1], 1, FINGER_COUNT, digit) || (!close && compareCommand(words[2], PSTR("OPEN"))))
      error(F("FINGER 1..5 OPEN/CLOSE"));
    else if (!canMove() || handPhase != HAND_IDLE || handBusy()) error(F("FINGER INHIBITED/BUSY"));
    else {
      uint8_t mask = 1 << (digit - 1);
      if (!endpointsKnown(mask)) error(F("RE-REFERENCE FINGER"));
      else {
        queueFingers(mask, close, now);
        ACTIVE_GRIP = NO_GRIP;
        logOut.println(F("OK FINGER"));
      }
    }
  } else error(F("COMMAND OR ARGUMENTS"));
}

void serviceSerial(Tick now) {
  static char line[64];
  static uint8_t used;
  static bool invalid;
  uint8_t budget = 24;
  while (budget-- && Serial.available() > 0) {
    int byte = Serial.read();
    if (byte == '\n' || byte == '\r') {
      if (invalid) error(F("INVALID LINE"));
      else if (used) {
        line[used] = '\0';
        runCommand(line, now);
      }
      used = 0;
      invalid = false;
      return;
    }
    if ((byte != '\t' && (byte < ' ' || byte > '~')) || used == sizeof(line) - 1) invalid = true;
    if (!invalid) line[used++] = toupper(byte);
  }
}

void setup() {
  Serial.begin(BAUD);
  analogReference(DEFAULT);
  initSimulation();
  logOut.println(F("EMG HAND SIM DISARMED | HELP"));
}

void loop() {
  Tick now = millis();
  serviceSerial(now);
  serviceSamples(now);
  serviceMotion(now);
  logOut.flushSome();
}
