/*
 * electroporator.ino - full device firmware
 * Target: Arduino Nano ESP32 (ESP32-S3), arduino-esp32 core 2.x (3.x also builds)
 *
 * Grown from ble_params.ino. Adds the pulse train (FIRE / ABORT), moves every
 * shared structure onto FreeRTOS queues, and pauses the voltage loop while a
 * train is on the electrodes.
 *
 * ble_link_test and ble_params stay in the repo as bring-up tools. This is
 * the sketch that runs the instrument.
 *
 * ---------------------------------------------------------------- task model
 *
 *   Bluedroid (core 0)  RX callback: frames bytes into lines, rxQ, nothing else
 *   loop()    (core 1)  parses lines, runs the regulator, samples MV, is the
 *                       ONLY caller of txLine()
 *   pulseTask (core 1)  priority 10, created per train, owns the gate pin
 *
 * Parsing moved out of the BLE callback into loop(). Every read and write of
 * P, the regulator state, and the train flags now happens on core 1, so the
 * only cross-task traffic is the two queues plus three volatile flags that
 * each have exactly one writer per direction.
 *
 * ------------------------------------------------------------------ protocol
 *
 *   SET NP|PW|PG|PV <v>  ->  ACK <key> <stored>  |  NAK <key>  |  NAK BUSY
 *   GET ALL              ->  four ACKs, then FAULT <why> if one is latched
 *   FIRE                 ->  ACK FIRE, PULSE i/n ..., DONE n
 *   ABORT                ->  DONE ABORT i/n (from the train) | NAK ABORT IDLE
 *                        |   NAK FIRE BUSY | VOLT | FAULT | PARAM | CAL
 *   (fire button)        ->  ACK FIRE BTN ... exactly as FIRE, or NAK FIRE <why> BTN
 *   CAL D <0..1>         ->  ACK CAL D <duty>   loop frozen, PWM duty set directly
 *   CAL OFF              ->  ACK CAL OFF        loop restarts at the setpoint
 *   (unsolicited)            MV <volts> at 4 Hz, FAULT VOLT TRIP|RAIL|NOCONV
 *
 * -------------------------------------------------------------------- wiring
 *
 *   GATE_PIN (D2) drives the relay driver transistor's base through a
 *   resistor. A 10k PULLDOWN FROM D2 TO GND IS MANDATORY: the pin floats
 *   from reset until setup() runs. Freewheel diode across the relay coil.
 *
 *   BTN_PIN (D4, GPIO7): momentary fire button between D4 and GND. The
 *   internal pull-up is enabled; on a long wire or near the relay add an
 *   external 10k pull-up to 3V3 and 100 nF from D4 to GND.
 */

#include <cmath>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <esp_timer.h>

// ============================================================ build options

// 0 = real hardware (Electroporator_V1 board): the loop reads the divider on A0.
//
// 1 = bare Nano ESP32 with nothing attached. readVolts() then returns a model
// of the V1 board driven by the real PWM duty, so the loop settles, FIRE is
// accepted, and the app can be exercised end to end.
// !!! Never 1 with the LM317 stage connected: the loop would be closed around
// the model, and the V_TRIP backstop would watch a number the hardware does
// not produce.
#ifndef SIMULATE_PLANT
#define SIMULATE_PLANT 0
#endif

// Mirror the gate on the board's orange LED (D13), so a train can be counted
// with no relay attached. Harmless to leave on.
#define MIRROR_GATE_ON_LED 1

#if SIMULATE_PLANT
#warning "SIMULATE_PLANT=1: voltage readings are modelled. Must be 0 on the real board."
#endif

#define SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHAR_UUID_RX "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHAR_UUID_TX "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"
#define DEVICE_NAME  "EPORATOR01"

// ================================================================== queues

// Fixed-size lines so a queue item is a plain copy - no heap from inside the
// BLE callback or the pulse task.
static const int LINE_LEN = 48;
struct Line { char s[LINE_LEN]; };

static const int TXQ_LEN = 24;   // a 7-pulse train + MV + ACKs fits with room
static const int RXQ_LEN = 8;

QueueHandle_t txQ = nullptr;     // any task -> loop() -> notify
QueueHandle_t rxQ = nullptr;     // BLE callback -> loop() -> handleLine
uint32_t      lastTx = 0;
static const uint32_t TX_PACE_MS = 25;

// ============================================================ pulse gate

// D2 is GPIO5 on the Nano ESP32 - not a strapping pin (GPIO0/3/45/46).
static const int GATE_PIN = D2;

// Snapshotted at FIRE, so nothing that happens during a train changes it.
struct Train { int n; int widthMs; int gapMs; };
Train train = {0, 0, 0};

// One writer per direction: loop() sets trainActive, pulseTask clears it.
// loop() sets abortReq, pulseTask only reads it.
volatile bool     trainActive = false;
volatile bool     abortReq    = false;
volatile uint32_t trainEndMs  = 0;

// ============================================================ fire button

// D4 is GPIO7 - not a strapping pin, and free on the Nano ESP32.
static const int      BTN_PIN         = D4;
// The pedal must read pressed for this long, continuously, before a train
// starts. Long on purpose: trains are minutes apart, so 150 ms of latency
// costs nothing, and it rejects the brief tip-to-sleeve short a 3.5 mm plug
// makes while it is being inserted. It does not reject a slow insertion -
// plug the pedal in with nothing on the electrodes.
static const uint32_t BTN_DEBOUNCE_MS = 150;

// Active low. Edge-triggered on a debounced press: holding the button fires
// once, and a second train needs a release first. A button held (or stuck, or
// shorted) at power-up does nothing until it has been seen released.
bool     btnReleased  = true;    // debounced level, true = HIGH = not pressed
bool     btnLastRaw   = true;
bool     btnArmed     = false;   // has seen a clean release since boot
uint32_t btnChangedAt = 0;

// Regulator stays paused this long after the last edge. The relay is still
// releasing and the RC filter is still recovering from the load step; letting
// the integrator see that is windup.
static const uint32_t POST_TRAIN_MS = 200;

// ======================================================= voltage sense

// ---- voltage sense: Vout --75k--75k--+--10k-- GND, tap -> follower -> 10k -> A0
// (R6 + R2 over R3, U3B, R1 on the V1 board.) The follower runs from 3V3, so
// the pin can never be driven above the ESP32's rating.
//
// Ratio 16: 45 V reads 2.81 V at the pin, 2 V reads 125 mV. The S3's
// calibrated range at 11/12 dB attenuation ends near 3.1 V (~49.6 V out).
// Above it the ADC saturates and keeps reporting ~ceiling - still above
// V_TRIP, so the trip fires - which is why V_TRIP must stay below
// ADC_CEIL_V * DIVIDER_GAIN (checked below).
//
// At the low end the ADC's own offset (some mV at the pin, x16 at the
// output) is a visible fraction of a 2 V setpoint: VSENSE_OFFSET matters there.
static const int       VSENSE_PIN   = A0;
static constexpr float DIVIDER_GAIN = (150.0f + 10.0f) / 10.0f;    // 16.0
static constexpr float ADC_CEIL_V   = 3.10f;   // S3, 12 dB, calibrated range
static const int       MV_PERIOD_MS = 250;                           // 4 Hz

// READ-path calibration. Two-point fit against a trusted meter:
//   GAIN   = (V_meter_hi - V_meter_lo) / (V_reported_hi - V_reported_lo)
//   OFFSET = V_meter_lo - GAIN * V_reported_lo
// This one moves what the loop converges TO. Measure it.
static const float  VSENSE_GAIN   = 1.000f;
static const float  VSENSE_OFFSET = 0.000f;   // volts

// ======================================================= voltage set

// PWM-as-DAC into the LM317 ADJ current sink. D3 = GPIO6.
static const int    VSET_PIN     = D3;
static const int    VSET_CH      = 0;
static const int    VSET_BITS    = 12;
static const int    VSET_MAX     = (1 << VSET_BITS) - 1;             // 4095
static const int    VSET_FREQ_HZ = 19531;    // 80 MHz / 4096, forced at 12 bit

// SET-path calibration: two points on V_OUT(D), measured open-loop with a
// DMM on the output. Pick duties well inside the range (0.10 and 0.60 work).
//
// The SIGN of the slope is taken from these points, not assumed: the ADJ
// current sink is inverting (more duty = lower voltage), but a non-inverting
// set stage works unchanged once its two points are entered here. Everything
// below - feed-forward, integrator direction, which end is "parked" - follows.
//
// These are the NOMINAL figures computed from the V1 schematic:
//   I_sink = 3.3 V * D * R13/(R8+R13) / R12 = 6.735 mA * D
//   V_OUT  = 1.25 + R9 * (1.25/R5 + I_adj - I_sink) = 49.1 - 61.3 * D
// Part tolerances and the op-amp offset move the real line by a few hundred
// mV. The loop absorbs that, but measure it anyway - "CAL D 0.10" and
// "CAL D 0.60" from a BLE terminal, DMM on the output - and enter the two
// readings here. The same two readings calibrate the read path (VSENSE_*).
static constexpr float CAL_D_A = 0.10f, CAL_V_A = 42.97f;
static constexpr float CAL_D_B = 0.60f, CAL_V_B = 12.32f;
static constexpr float CAL_SLOPE = (CAL_V_B - CAL_V_A) / (CAL_D_B - CAL_D_A); // V per unit duty
// The duty end that gives MINIMUM output. Boot, trip and NOCONV park here.
// The PWM pin's external pull resistor must hold this same end while the pin
// is high-Z before setup(): pull-UP for an inverting stage, pull-DOWN for a
// non-inverting one.
static constexpr float DUTY_PARK = (CAL_SLOPE < 0.0f) ? 1.0f : 0.0f;

// The feed-forward jump aims this far SHORT of the target, and the
// integrator closes the rest from below. A jump straight at a 45 V target
// with a set path that reads 4 % high would land above V_TRIP; aiming 5 %
// short tolerates ~9 %. Cost: ~100 ms more settling on a large step.
static constexpr float FF_AIM = 0.95f;

// ---- regulator tuning (bench sweep: Ki 0.25 damped, 0.5 rings, 1.5 unstable)
static const int    REG_PERIOD_MS = 20;
static const float  REG_KI        = 0.25f;
// The set path has three ~9 ms lags in a row on the V1 board (R8||R13 with
// C5, R10 with C2, R9 with C3). 100 ms is ~11 of them: 99.9 % settled.
static const int    REG_HOLD      = 5;       // x REG_PERIOD_MS = 100 ms
static const float  REG_TOL_FRAC  = 0.01f;
static const float  REG_TOL_ABS   = 0.15f;
static const int    REG_SETTLE_N  = 3;
// Inside the 1 % band the loop counts as settled but keeps trimming until
// within this much. Without it, a loop that always approaches from below
// (FF_AIM) stops at the band edge and holds ~0.8 % low. 50 mV is ~4 ADC
// counts at the pin - above the noise left after 16x averaging.
static const float  REG_DEADBAND  = 0.05f;
static const int    REG_MAX_STEPS = 150;

// Protocol limits. Firmware owns these; the app only mirrors them.
//
// V_MAX is 45 V because the board runs from a 48 V supply and the LM317HV
// needs ~2 V of headroom (more under pulse load). 48 V out needs a ~51 V
// supply; raise V_MAX and V_TRIP together if that is ever fitted.
//
// V_MIN: the sink transistor saturates at about 1.9 V out on this board, so
// 2.0 V is close to the floor. "CAL D 1.0" shows the real floor on a DMM.
static constexpr float V_MIN = 2.0f;
static constexpr float V_MAX = 45.0f;

// Hard overvoltage backstop. Checked every regulator tick INCLUDING during a
// train and in calibration mode - a trip parks the output and aborts a train.
// (From a 48 V supply the LM317 tops out near 46.3 V, so this only comes
// into play if the supply is raised.)
static constexpr float V_TRIP = 47.0f;

static_assert(CAL_SLOPE != 0.0f, "CAL points must differ in voltage");
static_assert(V_TRIP > V_MAX + 0.5f, "V_TRIP too close to the working maximum");
static_assert(V_TRIP / DIVIDER_GAIN < ADC_CEIL_V,
              "V_TRIP is beyond what the ADC can read through this divider - "
              "the trip would never fire. Lower V_TRIP or raise the divider ratio.");

float       vsetDuty      = DUTY_PARK;
bool        regSettled    = false;
bool        regFailed     = false;
const char *faultWhy      = nullptr;     // "VOLT TRIP" etc, for GET ALL resync
int         regSettleHits = 0;
int         regSteps      = 0;
int         regHold       = 0;
bool        regPaused     = false;
// Calibration mode: integrator frozen, duty set directly by "CAL D <x>".
// FIRE and the pedal are refused. Left by CAL OFF, by any SET PV, by a
// trip, and by a BLE disconnect - the output is never left open-loop with
// nobody connected.
bool        calMode       = false;
uint32_t    lastReg       = 0;

// ---- parameters, with authoritative limits ----
struct Params {
  int   nPulses = 5;     // 2..7
  int   widthMs = 30;    // 10..70
  int   gapMs   = 100;   // 25..200
  float volts   = 10.0f; // 2..45
} P;

BLEServer         *pServer = nullptr;
BLECharacteristic *pTxChar = nullptr;
volatile bool connectedNow  = false;
bool          connectedPrev = false;
uint32_t      lastMv        = 0;
bool          readvertisePending = false;
uint32_t      readvertiseAt = 0;
String        rxBuf;             // touched only by the BLE task

// ====================================================================== tx

// Safe from any task. Drops rather than blocks: a full queue must never stall
// the pulse task or the BLE stack.
void enqueue(const char *s) {
  if (!txQ) return;
  Line l;
  strlcpy(l.s, s, sizeof(l.s));
  xQueueSend(txQ, &l, 0);
}
void enqueue(const String &s) { enqueue(s.c_str()); }

// loop() only.
void txLine(const char *s) {
  if (!connectedNow || !pTxChar) return;
  char out[LINE_LEN + 1];
  const size_t n = strlcpy(out, s, sizeof(out) - 1);
  out[n] = '\n';
  pTxChar->setValue((uint8_t *)out, n + 1);
  pTxChar->notify();
  if (strncmp(s, "MV ", 3) != 0) Serial.printf("[tx] %s\n", s);
}

void setFault(const char *why) {
  regFailed = true;
  faultWhy  = why;
  enqueue(String("FAULT ") + why);
}

void sendAll() {
  enqueue("ACK NP " + String(P.nPulses));
  enqueue("ACK PW " + String(P.widthMs));
  enqueue("ACK PG " + String(P.gapMs));
  enqueue("ACK PV " + String(P.volts, 1));
  // A FAULT is sent once when it latches. A central that connects later -
  // or dropped that notification - would otherwise never hear of it.
  if (regFailed && faultWhy) enqueue(String("FAULT ") + faultWhy);
#if SIMULATE_PLANT
  enqueue("WARN SIMULATED PLANT - not for use");
#endif
}

// ============================================================= gate output

static inline void gateWrite(int level) {
  digitalWrite(GATE_PIN, level);
#if MIRROR_GATE_ON_LED
  digitalWrite(LED_BUILTIN, level);
#endif
}

// Sleep for the bulk, spin the final ~2 ms. vTaskDelay alone has 1 ms tick
// granularity, which is 10 % of a 10 ms pulse. Sleeps in 1-tick slices so
// ABORT is seen within ~1 ms; returns false if it was.
static bool waitUs(uint32_t us) {
  const int64_t target = esp_timer_get_time() + (int64_t)us;
  while (target - esp_timer_get_time() > 3000) {
    if (abortReq) return false;
    vTaskDelay(1);
  }
  while (esp_timer_get_time() < target) {
    if (abortReq) return false;
  }
  return true;
}

// Owns the gate for the life of one train. Timing is local; BLE latency
// (~100 ms round trip) never enters into it.
static void pulseTask(void *) {
  const Train t = train;
  int  delivered = 0;
  bool aborted   = false;

  for (int i = 1; i <= t.n; i++) {
    if (abortReq) { aborted = true; break; }

    gateWrite(HIGH);
    const bool full = waitUs((uint32_t)t.widthMs * 1000u);
    gateWrite(LOW);                       // ABORT mid-pulse cuts it short
    delivered = i;

    char msg[32];
    snprintf(msg, sizeof(msg), "PULSE %d/%d", i, t.n);
    enqueue(msg);

    if (!full) { aborted = true; break; }
    if (i < t.n && !waitUs((uint32_t)t.gapMs * 1000u)) { aborted = true; break; }
  }

  // Unconditional and outside the loop - whatever path got here, the gate
  // ends low. Design notes S7 item 3.
  gateWrite(LOW);

  char msg[32];
  if (aborted) snprintf(msg, sizeof(msg), "DONE ABORT %d/%d", delivered, t.n);
  else         snprintf(msg, sizeof(msg), "DONE %d", delivered);
  enqueue(msg);

  trainEndMs  = millis();
  trainActive = false;                    // last write: loop() may FIRE again
  vTaskDelete(nullptr);
}

// ============================================================ measurement

#if SIMULATE_PLANT
// Model of the V1 board, driven by the real duty: two RC lags on the PWM
// (R8||R13 with C5, R10 with C2), the sink's saturation floor, the ADJ lag
// (R9 with C3), and the LM317's dropout ceiling on a 48 V supply. The gain is
// deliberately 3 % HIGH against the calibration line - the direction that
// threatens V_TRIP - so every step exercises FF_AIM and the integrator.
static const float SIM_GAIN_ERR = 1.03f;
static const float SIM_RAIL     = 46.3f;   // 48 V supply minus LM317 dropout
static const float SIM_FLOOR    = 1.9f;    // sink transistor saturated
static const float SIM_TAU_S[3] = { 0.0080f, 0.0100f, 0.0091f };
float    simStage[3] = { SIM_FLOOR, SIM_FLOOR, SIM_FLOOR };
int64_t  simLastUs   = 0;

float readVolts() {
  const int64_t now = esp_timer_get_time();
  if (!simLastUs) simLastUs = now;
  int steps = (int)((now - simLastUs) / 1000);                   // 1 ms each
  simLastUs += (int64_t)steps * 1000;
  if (steps > 2000) steps = 2000;

  const float line = (CAL_V_A + CAL_SLOPE * (vsetDuty - CAL_D_A)) * SIM_GAIN_ERR;
  for (int i = 0; i < steps; i++) {
    simStage[0] += (line - simStage[0]) * (1.0f - expf(-0.001f / SIM_TAU_S[0]));
    simStage[1] += (simStage[0] - simStage[1]) * (1.0f - expf(-0.001f / SIM_TAU_S[1]));
    const float adjTarget = max(simStage[1], SIM_FLOOR);
    simStage[2] += (adjTarget - simStage[2]) * (1.0f - expf(-0.001f / SIM_TAU_S[2]));
  }
  const float out   = min(simStage[2], SIM_RAIL);
  const float noise = ((int)(esp_random() % 81) - 40) * 0.001f;   // +-40 mV
  return out + noise;
}
#else
// analogReadMilliVolts() applies this die's eFuse ADC calibration. Do NOT
// multiply by a separate V_REF on top - that double-corrects. VSENSE_GAIN
// trims the DIVIDER, not the reference.
float readVolts() {
  uint32_t acc = 0;
  for (int i = 0; i < 16; i++) acc += analogReadMilliVolts(VSENSE_PIN);
  const float raw = (acc / 16.0f) * DIVIDER_GAIN / 1000.0f;
  return raw * VSENSE_GAIN + VSENSE_OFFSET;
}
#endif

// ============================================================== regulator

static inline void vsetApply(int counts) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(VSET_PIN, counts);
#else
  ledcWrite(VSET_CH, counts);
#endif
}

void vsetWrite(float duty) {
  vsetDuty = constrain(duty, 0.0f, 1.0f);
  vsetApply((int)lrintf(vsetDuty * VSET_MAX));
}

float dutyForVolts(float v) {
  return constrain(CAL_D_A + (v - CAL_V_A) / CAL_SLOPE, 0.0f, 1.0f);
}

// New target: feed-forward jump, clear any latched fault, hold the integrator.
void regRestart() {
  calMode       = false;
  regSettled    = false;
  regFailed     = false;
  faultWhy      = nullptr;
  regSettleHits = 0;
  regSteps      = 0;
  regHold       = REG_HOLD;
  vsetWrite(dutyForVolts(P.volts * FF_AIM));
}

// Same target, coming back from a train. Keep the duty the loop had found -
// it was right before the load was applied - but re-prove settling before
// the next FIRE is accepted.
void regResume() {
  regSettled    = false;
  regSettleHits = 0;
  regSteps      = 0;
  regHold       = REG_HOLD;
}

// Runs every tick, train or not, fault or not. Nothing may gate this.
// Returns true if it tripped.
bool checkTrip(float measured) {
  if (measured <= V_TRIP) return false;
  calMode = false;                        // parked duty must not be overwritten
  vsetWrite(DUTY_PARK);
  if (trainActive) abortReq = true;       // drop the relay too, S7 item 8
  if (!(regFailed && faultWhy && strcmp(faultWhy, "VOLT TRIP") == 0)) {
    setFault("VOLT TRIP");
    Serial.printf("[reg] OVERVOLTAGE %.2f V > %.2f V trip - parked\n",
                  measured, V_TRIP);
  }
  return true;
}

void serviceRegulator(float measured) {
  if (regFailed) return;                  // latched; a new SET PV clears it
  if (regHold > 0) { regHold--; return; }

  const float err = P.volts - measured;
  const float tol = max(REG_TOL_ABS, REG_TOL_FRAC * P.volts);

  if (fabsf(err) <= tol) {
    regSteps = 0;
    if (!regSettled && ++regSettleHits >= REG_SETTLE_N) {
      regSettled = true;
      Serial.printf("[reg] settled %.2f V at D=%.3f\n", measured, vsetDuty);
    }
    if (fabsf(err) <= REG_DEADBAND) return;   // do not chase ADC noise
    // Settled for FIRE purposes, but still trim toward the setpoint. A trim
    // this small cannot rail or run away, so it skips the checks below.
    vsetWrite(vsetDuty + REG_KI * err / CAL_SLOPE);
    return;
  }

  regSettled    = false;
  regSettleHits = 0;

  // Dividing by the signed slope sets the direction: on an inverting stage
  // a reading that is too high (err < 0) increases duty.
  const float raw  = vsetDuty + REG_KI * err / CAL_SLOPE;
  const float next = constrain(raw, 0.0f, 1.0f);

  if ((raw <= 0.0f && vsetDuty <= 0.0f) || (raw >= 1.0f && vsetDuty >= 1.0f)) {
    setFault("VOLT RAIL");
    Serial.printf("[reg] unreachable: want %.2f V, railed at D=%.3f, reading %.2f V\n",
                  P.volts, vsetDuty, measured);
    return;
  }

  vsetWrite(next);

  if (++regSteps > REG_MAX_STEPS) {
    vsetWrite(DUTY_PARK);
    setFault("VOLT NOCONV");
    Serial.printf("[reg] no convergence after %d steps, reading %.2f V - parked\n",
                  regSteps, measured);
  }
}

// One tick: trip check always, integrator only when no train is on the load.
void regulatorTick() {
  const float measured = readVolts();
  if (checkTrip(measured)) return;
  if (calMode) return;                    // duty belongs to the operator

  const bool pause = trainActive || (millis() - trainEndMs < POST_TRAIN_MS);
  if (pause) { regPaused = true; return; }
  if (regPaused) { regPaused = false; regResume(); }

  serviceRegulator(measured);
}

// =============================================================== commands

template <typename T>
bool clampSet(T &dst, float v, T lo, T hi) {
  // toFloat() is atof(), which parses "nan". Every comparison with NaN is
  // false, so without this "SET PW nan" passed the range check and (int)NaN
  // became a pulse width of billions of microseconds.
  if (!std::isfinite(v)) return false;
  if (v < lo || v > hi) return false;      // reject rather than silently clamp
  dst = (T)v;
  return true;
}

// The app's FIRE and the physical button take exactly the same path and the
// same checks. A button train is tagged " BTN" on its ACK/NAK so the app can
// tell the operator where it came from; everything after the ACK is identical.
void handleFire(bool fromButton) {
  const char *tag = fromButton ? " BTN" : "";
  auto refuse = [&](const char *why) {
    enqueue(String("NAK FIRE ") + why + tag);
    Serial.printf("[fire] %s refused: %s\n", fromButton ? "button" : "app", why);
  };

  const bool postTrain = millis() - trainEndMs < POST_TRAIN_MS;
  if (trainActive)                           { refuse("BUSY");  return; }
  if (calMode)                               { refuse("CAL");   return; }
  if (regFailed)                             { refuse("FAULT"); return; }
  if (!regSettled || regPaused || postTrain) { refuse("VOLT");  return; }

  // Last line of defence on what the gate will be held for. clampSet already
  // enforces these; this catches anything that ever gets past it.
  if (P.nPulses < 2 || P.nPulses > 7 || P.widthMs < 10 || P.widthMs > 70 ||
      P.gapMs < 25 || P.gapMs > 200) {
    refuse("PARAM");
    return;
  }

  train    = { P.nPulses, P.widthMs, P.gapMs };
  abortReq = false;
  // Settling must be re-proven after every train. Cleared here rather than
  // left to a regulator tick during the train, which a stalled loop() could
  // miss - and then a second FIRE would be judged on pre-train settling.
  regSettled  = false;
  trainActive = true;

  // ACK before the task exists, so it is queued ahead of PULSE 1/n.
  enqueue(String("ACK FIRE") + tag);

  // Core 1, above loop(). The task sleeps through most of each interval, so
  // loop() keeps sampling and the trip check keeps running.
  if (xTaskCreatePinnedToCore(pulseTask, "pulse", 4096, nullptr, 10,
                              nullptr, 1) != pdPASS) {
    trainActive = false;
    enqueue("DONE ABORT 0/" + String(train.n));
    Serial.println("[fire] task create FAILED");
    return;
  }
  Serial.printf("[fire] %s: %d x %d ms, gap %d ms, at %.1f V\n",
                fromButton ? "button" : "app",
                train.n, train.widthMs, train.gapMs, P.volts);
}

// Polled from loop() every pass (~1 ms). Works with no app connected: the
// train is timed locally and its messages are simply dropped.
void serviceButton() {
  const bool     raw = digitalRead(BTN_PIN) == HIGH;
  const uint32_t now = millis();

  if (raw != btnLastRaw) { btnLastRaw = raw; btnChangedAt = now; return; }
  if (raw == btnReleased || now - btnChangedAt < BTN_DEBOUNCE_MS) return;

  btnReleased = raw;
  if (btnReleased) { btnArmed = true; return; }   // clean release
  if (!btnArmed) {
    Serial.println("[btn] press ignored - not yet seen released since boot");
    return;
  }
  Serial.println("[btn] pressed");
  handleFire(true);
}

// atof() turns garbage into 0, and "CAL D 0" is full output on this board.
// So unlike SET, where 0 is out of range for every key, CAL parses strictly.
bool parseStrict(const String &text, float &out) {
  const char *begin = text.c_str();
  char *end = nullptr;
  const float v = strtof(begin, &end);
  if (end == begin || *end != '\0' || !std::isfinite(v)) return false;
  out = v;
  return true;
}

// CAL D <duty 0..1>   freeze the loop and set the PWM duty directly
// CAL OFF             back to closed loop at the current setpoint
//
// For bring-up: read the output on a DMM at two duties, compare with the MV
// the device reports, and both calibrations fall out of the same two
// readings. The trip check keeps running; FIRE and the pedal are refused.
void handleCal(const String &line) {
  if (trainActive) { enqueue("NAK BUSY"); return; }

  if (line == "CAL OFF") {
    if (calMode) regRestart();            // clears calMode
    enqueue("ACK CAL OFF");
    return;
  }

  float duty = 0.0f;
  String arg = line.startsWith("CAL D ") ? line.substring(6) : String("");
  arg.trim();
  if (arg.length() == 0 || !parseStrict(arg, duty) || duty < 0.0f || duty > 1.0f) {
    enqueue("NAK CAL");
    return;
  }

  calMode       = true;
  regSettled    = false;
  regSettleHits = 0;
  regFailed     = false;                  // an explicit operator action, like SET PV
  faultWhy      = nullptr;
  vsetWrite(duty);
  enqueue("ACK CAL D " + String(vsetDuty, 3));
  Serial.printf("[cal] duty %.3f (nominal %.2f V)\n", vsetDuty,
                CAL_V_A + CAL_SLOPE * (vsetDuty - CAL_D_A));
}

void handleLine(String line) {
  line.trim();
  if (line.length() == 0) return;
  Serial.println("[rx] " + line);

  if (line == "GET ALL") { sendAll(); return; }
  if (line == "FIRE")    { handleFire(false); return; }
  if (line == "ABORT") {
    if (trainActive) abortReq = true;     // the train itself reports DONE ABORT
    else             enqueue("NAK ABORT IDLE");
    return;
  }

  if (line.startsWith("CAL")) { handleCal(line); return; }

  if (!line.startsWith("SET ")) { enqueue("NAK ?"); return; }

  // Parameters are frozen while a train runs. The train has its own snapshot,
  // but a PV change would restart the regulator mid-train.
  if (trainActive) { enqueue("NAK BUSY"); return; }

  int s1 = line.indexOf(' ', 4);
  if (s1 < 0) { enqueue("NAK ?"); return; }

  String key = line.substring(4, s1);
  float  val = line.substring(s1 + 1).toFloat();

  bool ok = false;
  if      (key == "NP") ok = clampSet(P.nPulses, val, 2,   7);
  else if (key == "PW") ok = clampSet(P.widthMs, val, 10,  70);
  else if (key == "PG") ok = clampSet(P.gapMs,   val, 25,  200);
  else if (key == "PV") ok = clampSet(P.volts,   val, V_MIN, V_MAX);
  else { enqueue("NAK " + key); return; }

  if (!ok) { enqueue("NAK " + key); return; }

  if (key == "PV") regRestart();

  if      (key == "PV") enqueue("ACK PV " + String(P.volts, 1));
  else if (key == "NP") enqueue("ACK NP " + String(P.nPulses));
  else if (key == "PW") enqueue("ACK PW " + String(P.widthMs));
  else if (key == "PG") enqueue("ACK PG " + String(P.gapMs));
}

// ============================================================== callbacks

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *) override {
    connectedNow = true;
    rxBuf = "";
    Serial.println("[BLE] central connected");
  }
  // A train in flight is NOT aborted here (S7 item 6). It is timed locally,
  // and stopping it would leave a partial dose.
  void onDisconnect(BLEServer *) override {
    connectedNow = false;
    Serial.println("[BLE] central disconnected");
  }
};

// Frames only. Parsing here used to touch P and the regulator from core 0
// while loop() used them on core 1.
class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    auto v = c->getValue();
    rxBuf += String(v.c_str());

    int nl;
    while ((nl = rxBuf.indexOf('\n')) >= 0) {
      Line l;
      strlcpy(l.s, rxBuf.substring(0, nl).c_str(), sizeof(l.s));
      rxBuf = rxBuf.substring(nl + 1);
      if (xQueueSend(rxQ, &l, 0) != pdPASS)
        enqueue("NAK FULL");              // loop() is behind; tell the app
    }
    if (rxBuf.length() > 128) rxBuf = "";   // runaway guard
  }
};

class CccdCallbacks : public BLEDescriptorCallbacks {
  void onWrite(BLEDescriptor *d) override {
    uint8_t *v = d->getValue();
    Serial.printf("[BLE] cccd: %02X %02X\n", v[0], v[1]);
  }
};

// ================================================================== setup

void setup() {
  // Very first: gate low. The external 10k pulldown held it until now; this
  // takes over. Nothing above this line may run.
  pinMode(GATE_PIN, OUTPUT);
  digitalWrite(GATE_PIN, LOW);
#if MIRROR_GATE_ON_LED
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
#endif

  // Fire button. Armed only if it reads released right now, so a button held
  // through power-up cannot start a train.
  pinMode(BTN_PIN, INPUT_PULLUP);
  delayMicroseconds(50);                 // let the pull-up charge the line
  btnReleased = btnLastRaw = btnArmed = (digitalRead(BTN_PIN) == HIGH);

  // Then park the regulator at minimum output (~1.9 V on the V1 board).
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(VSET_PIN, VSET_FREQ_HZ, VSET_BITS);
#else
  ledcSetup(VSET_CH, VSET_FREQ_HZ, VSET_BITS);
  ledcAttachPin(VSET_PIN, VSET_CH);
#endif
  vsetWrite(DUTY_PARK);

  txQ = xQueueCreate(TXQ_LEN, sizeof(Line));
  rxQ = xQueueCreate(RXQ_LEN, sizeof(Line));

  Serial.begin(115200);
  // The Nano ESP32's Serial is USB CDC, whose writes block up to 250 ms when
  // a host has the port open but is not reading. loop() runs the trip check;
  // it must never wait on a log line. Drop the output instead.
  Serial.setTxTimeoutMs(0);
  delay(2000);
  Serial.println("\n[BLE] boot build=" __DATE__ " " __TIME__);
#if SIMULATE_PLANT
  Serial.println("!!! SIMULATE_PLANT=1 - voltage readings are MODELLED.");
  Serial.println("!!! Set it to 0 before connecting the LM317 stage.");
#endif

  analogReadResolution(12);
  analogSetPinAttenuation(VSENSE_PIN, ADC_11db);

  regRestart();
  Serial.printf("[reg] cal slope %.2f V/duty, park D=%.0f, divider %.2f, "
                "seed D=%.3f for %.1f V, trip %.1f V\n",
                CAL_SLOPE, DUTY_PARK, DIVIDER_GAIN, vsetDuty, P.volts, V_TRIP);

  BLEDevice::init(DEVICE_NAME);
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  BLEService *pService = pServer->createService(SERVICE_UUID);

  pTxChar = pService->createCharacteristic(
      CHAR_UUID_TX, BLECharacteristic::PROPERTY_NOTIFY);
  BLE2902 *p2902 = new BLE2902();
  p2902->setCallbacks(new CccdCallbacks());
  // Required on core 2.x (Bluedroid). Core 3.3+ uses NimBLE, which creates
  // the CCCD itself and skips this - the deprecation warning is expected.
  pTxChar->addDescriptor(p2902);

  BLECharacteristic *pRxChar = pService->createCharacteristic(
      CHAR_UUID_RX,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  pRxChar->setCallbacks(new RxCallbacks());

  pService->start();

  BLEAdvertising *pAdv = BLEDevice::getAdvertising();
  pAdv->addServiceUUID(SERVICE_UUID);
  pAdv->setScanResponse(true);
  BLEDevice::startAdvertising();

  Serial.println("[BLE] advertising as " DEVICE_NAME);
}

// =================================================================== loop

void loop() {
  // Commands first, so a FIRE is judged against the freshest regulator state.
  Line in;
  while (xQueueReceive(rxQ, &in, 0) == pdPASS) handleLine(String(in.s));
  serviceButton();

  if (millis() - lastReg >= REG_PERIOD_MS) {
    lastReg = millis();
    regulatorTick();
  }

  if (millis() - lastMv >= MV_PERIOD_MS) {
    lastMv = millis();
    const float v = readVolts();
    if (connectedNow) enqueue("MV " + String(v, 2));
  }

  // Drain one line per pace interval. Disconnected: discard, so a reconnect
  // does not get a burst of stale telemetry ahead of its GET ALL replies.
  if (millis() - lastTx >= TX_PACE_MS) {
    Line out;
    if (xQueueReceive(txQ, &out, 0) == pdPASS) {
      lastTx = millis();
      if (connectedNow) txLine(out.s);
      else if (strncmp(out.s, "MV ", 3) != 0) Serial.printf("[tx-drop] %s\n", out.s);
    }
  }

  // The stack does not resume advertising by itself. Non-blocking: the old
  // delay(500) here stalled the trip check, and a train may still be running.
  if (!connectedNow && connectedPrev) {
    readvertisePending = true;
    readvertiseAt      = millis();
    if (calMode) {                        // nobody left to watch an open loop
      regRestart();
      Serial.println("[cal] link lost - back to closed loop");
    }
  }
  if (readvertisePending && !connectedNow && millis() - readvertiseAt >= 500) {
    readvertisePending = false;
    pServer->startAdvertising();
    Serial.println("[BLE] re-advertising");
  }
  if (connectedNow) readvertisePending = false;
  connectedPrev = connectedNow;

  // 1 ms, not the 5 ms of ble_params: commands - ABORT in particular - now
  // wait in rxQ for the next pass, so this sleep is added to their latency.
  delay(1);
}
