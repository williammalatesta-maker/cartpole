// cartpole_fw.ino: cart-pole firmware (Arduino sketch).
//
// Arduino IDE setup (once):
//   * Boards Manager: install "esp32" by Espressif Systems (3.x).
//     Board: "ESP32 Dev Module" (works for ESP32 DevKit V1). Upload speed 921600.
//   * Library Manager: install
//       FastAccelStepper by gin66       (0.33.x)
//       TMCStepper by teemuatlut         (0.7.3)
//       ArduinoJson by Benoit Blanchon   (7.x)
//   * Serial Monitor: 921600 baud, line ending "Newline".
// All the .h files next to this sketch are part of it: edit config.h for pins
// and constants; balance_pid.h and swingup.h hold your controllers.
//
//
//   ESP32 DevKit V1 + TMC2209 driver + NEMA 17 stepper (cart position = counted steps)
//   + an AS5600 on the pendulum shaft (pendulum angle).
//
// Two things run at once:
//   * FastAccelStepper makes the step pulses in hardware, in the background.
//     Each new speed is reached on a ramp of at most STEP_ACCEL. This is what
//     cartpole.py's step generator copies.
//   * The 200 Hz control loop in loop(): read the step count and the pendulum
//     encoder, work out x, v, theta, omega, run the active mode, send telemetry.
//
// The TMC2209 is set up over its one-wire UART (current, microsteps, StallGuard).
// The PC talks to the ESP32 over the USB cable (921600 baud): one JSON command
// per line, JSON replies and telemetry back (real_cartpole.py). Short text
// commands also work, for bench testing in the Serial Monitor (type "help").
// Optional (USE_WIFI 1): the same JSON as UDP packets; replies go back the way
// the last command came in.
//
//   {"cmd":"ping"}
//   {"cmd":"status"}
//   {"cmd":"mode","mode":"idle"|"off"|"vel"|"pid"|"nn"|"swing"|"nnswing"}
//                                    nnswing: the swing-up NETWORK (nn_swing.h),
//                                    handing over to the PID when catchable
//   {"cmd":"mode","mode":"nnswing","catch":"nn"}   swing or nnswing: catch with the
//                                    balancing network instead of the PID
//                                    idle = stop and HOLD (motor on); off = driver
//                                    off, cart free, and NOT homed any more.
//                                    Every mode except idle and off needs the cart
//                                    zeroed since power-up: by "home" or by "zero_x"
//   {"cmd":"home"}                   StallGuard homing at the HOME_DIR end stop, then x = 0
//   {"cmd":"v","v":0.10}             cart speed, m/s        (mode "vel")
//   {"cmd":"v","v":0.10,"ms":100}    ...for exactly 100 ms, timed by the ESP32, then 0
//   {"cmd":"accel","a":15}           step ramp, m/s^2 (default STEP_ACCEL)
//   {"cmd":"kick","a":4,"ms":50}     while pid/nn balances: add 4 m/s^2 to the cart's
//                                    acceleration for 50 ms, a repeatable push for
//                                    comparing controllers (compare_controllers.py)
//   {"cmd":"zero_x"}                 this cart position is x = 0 (by hand, instead of home)
//   {"cmd":"zero_pend"}              pendulum is hanging still: this is theta = pi
//   {"cmd":"gains","kp":54,"kd":6.5,...}   any of kp ki kd kpx kix kdx
//   {"cmd":"sgthrs","v":80}          StallGuard threshold (tuning homing)
//   {"cmd":"stream","hz":100}        telemetry rate, 0 = off
//   {"cmd":"shadow","on":1}          also run the network and report its output
//                                    without using it (RL deployment guide)
//   {"cmd":"enc"}                    pendulum encoder diagnostics (AS5600)
//   {"cmd":"res_w","o":0,"u":[...]}  residual network weights (residual.h) as float32 bit
//                                    patterns, up to 12 per line from offset o; refused
//                                    while nn balances
//   {"cmd":"res","on":1,"noise":0.5} residual on/off, exploration noise in m/s^2 (std);
//                                    "clear":1 zeroes the weights. Replies with res_id
//
// Encoder checks: every read checks that the AS5600 answered; ENC_FAIL_COUNT
// failed reads in a row, or no magnet, is an encoder fault. pid, nn and swing
// (and zero_pend) are refused while the encoder is faulty, and a running
// controller stops with {"fault":"encoder"}.
// Firmware version: printed at startup, by "version", and in ping/status replies.
// Change it whenever the firmware changes, so you can tell which build is on the board.
#define FW_VERSION "1.4.1"

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <FastAccelStepper.h>
#include <TMCStepper.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include "config.h"
#ifndef THETA_TRIM                     // an older config.h without it
#define THETA_TRIM 0.0f
#endif
#ifndef STEP_PLANNING_MS               // older config.h: the library's own behavior
#define STEP_PLANNING_MS 20
#endif
#ifndef STEP_TASK_MS
#define STEP_TASK_MS 4
#endif
#ifndef ENC_SLOW_FILTER
#define ENC_SLOW_FILTER 0
#endif
#include "balance_pid.h"
#include "mlp.h"
#include "residual.h"
#include "swingup.h"

// ------------------------------------------------------------- hardware
FastAccelStepperEngine engine;
FastAccelStepper* stepper = nullptr;
TMC2209Stepper tmc(&Serial2, TMC_R_SENSE, TMC_ADDRESS);
volatile bool stallFlag = false;       // set by the DIAG interrupt
uint8_t sgThrs = STALL_THRESHOLD;      // StallGuard threshold in use
float homeSpeed = HOME_SPEED;          // m/s, can be changed with the home command
int homeCurrent = HOME_CURRENT_MA;     // mA
uint32_t sgLastMs = 0;                 // StallGuard readings while homing
uint16_t sgMin = 1023, sgLowCount = 0;
uint32_t sgSum = 0, sgN = 0;

WiFiUDP udp;
IPAddress pcAddr;
bool havePC = false;
Preferences prefs;                     // keeps the pendulum zero across resets

// ------------------------------------------------------------- state
enum Mode { IDLE, OFF, VEL, PID, NN, SWING, NNSWING, HOME, MOVE };
const char* MODE_NAMES[] = {"idle", "off", "vel", "pid", "nn", "swing", "nnswing", "home", "move"};
const int N_USER_MODES = 7;            // "home" and "move" have their own commands
bool replyToSerial = true;             // where replies and telemetry go
bool wifiOn = false;
Mode mode = OFF;                       // power-up: driver off until commanded
bool armed = false;                    // pid/nn: controller has taken over
bool homed = false;                    // x = 0 is known (home or zero_x since power-up)
enum HomePhase { SEEK, CENTER } homePhase = SEEK;
uint32_t homeStartMs = 0;
float homeErr = 0;                     // step count error found at the stop, m
const char* lastFault = "";

// Pendulum encoder (AS5600) health
uint16_t encRaw = 0;                   // last good RAW ANGLE, 0..4095
uint8_t encStatus = 0;                 // STATUS register: MD 0x20, ML 0x10, MH 0x08
uint8_t encAgc = 0;                    // automatic gain (0..128 at 3.3 V; mid-range is best)
uint16_t encMagnitude = 0;             // CORDIC magnitude
uint16_t encFailRun = 0;               // failed reads in a row
uint32_t encFailTotal = 0;             // failed reads since power-up
bool encFound = false;                 // the chip answered at least once in a row recently
bool encWatch = false;                 // "enc watch": print diagnostics 10 times a second
uint32_t encLastCheckMs = 0;

float x = 0, v = 0, theta = 0, omega = 0;
float thetaPrev = 0;
int32_t posZero = 0;                   // step count at x = 0
float pendDown = 0;                    // pendulum encoder reading when hanging (rad)
float vTarget = 0;                     // command for vel mode
float vCmd = 0;                        // speed handed to the step generator
float aCmd = 0;                        // controller acceleration (pid/nn/swing)
float stepAccel = STEP_ACCEL;
float nnAction = 0, aPrevNN = 0;
float intXNN = 0;                      // integral of x, the 6th network input (NN_OBS 6)
float nnObs[NN_OBS];                   // the inputs of the last runNetwork() (the residual uses them)
bool resOn = false;                    // residual.h: add the residual network's correction
float resNoise = 0;                    // m/s^2: exploration noise on the residual (std)
float resAction = 0;                   // the residual's output this step, noise included, -1..1
#ifndef NN_I_MAX
#define NN_I_MAX 0.5f                  // m*s, = I_MAX_X in nn_inputs.py (the PID's clamp)
#endif
#ifndef NN_ID
#define NN_ID "none"                   // export_policy.py writes the weights' fingerprint
#endif
float aPrevSW = 0;                     // the swing-up network's previous action
bool catchWithNN = false;              // swing/nnswing: the balancer that catches it
uint32_t nnMicros = 0;                 // how long the network took last time (us)
bool shadow = false;
uint32_t lastCmdMs = 0;
int vTicks = 0;                        // {"cmd":"v",...,"ms":..}: control periods left
float kickA = 0;                       // {"cmd":"kick"}: extra acceleration, m/s^2...
int kickTicks = 0;                     // ...for this many more control periods
uint32_t streamEvery = 0;              // send telemetry every this many control steps (0 = off)
uint32_t ctrlSeq = 0;                  // control steps since startup: telemetry "n". A missing
                                       // number = a step whose row was not sent
uint32_t lastCtrlUs = 0;

BalancePID pid;
SwingUp swing;

static float wrapAngle(float a) {
  a = fmodf(a + PI, TWO_PI);
  if (a < 0) a += TWO_PI;
  return a - PI;
}

void IRAM_ATTR onDiag() { stallFlag = true; }

// ------------------------------------------------------------- pendulum encoder
// AS5600 registers. A read that fails returns false and leaves *out alone.
const uint8_t AS5600_ADDR = 0x36;
const uint8_t AS5600_CONF = 0x07, AS5600_STATUS = 0x0B, AS5600_RAW_ANGLE = 0x0C,
              AS5600_AGC = 0x1A, AS5600_MAGNITUDE = 0x1B;
const uint8_t MAG_DETECTED = 0x20, MAG_WEAK = 0x10, MAG_STRONG = 0x08;

bool encRead(uint8_t reg, uint8_t n, uint16_t* out) {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;   // no ACK: not there
  if (Wire.requestFrom(AS5600_ADDR, n) != n) return false;
  uint16_t val = 0;
  for (uint8_t i = 0; i < n; i++) val = (val << 8) | (uint8_t)Wire.read();
  *out = val;
  return true;
}

bool encWrite16(uint8_t reg, uint16_t val) {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(reg);
  Wire.write((uint8_t)(val >> 8));
  Wire.write((uint8_t)(val & 0xFF));
  return Wire.endTransmission() == 0;
}

// The AS5600's smoothing (CONF bits 9:8, SF). CONF is lost when the chip loses
// power, so encCheck() reads it back and sets it again if needed. Only SF is
// changed; the other bits keep their values. Not burned into the chip.
bool encFilterOk() {
  uint16_t conf;
  if (!encRead(AS5600_CONF, 2, &conf)) return false;
  uint16_t want = (conf & ~0x0300) | ((uint16_t)(ENC_SLOW_FILTER & 3) << 8);
  return conf == want || encWrite16(AS5600_CONF, want);
}

void encNoteRead(bool ok) {
  if (ok) { encFailRun = 0; encFound = true; return; }
  encFailTotal++;
  if (encFailRun < 65535) encFailRun++;
  if (encFailRun >= ENC_FAIL_COUNT) encFound = false;
}

// Magnet status, gain and magnitude (ENC_CHECK_HZ, from loop()).
void encCheck() {
  uint16_t st, agc, mag;
  bool ok = encRead(AS5600_STATUS, 1, &st) && encRead(AS5600_AGC, 1, &agc) &&
            encRead(AS5600_MAGNITUDE, 2, &mag);
  encNoteRead(ok);
  if (ok) { encStatus = st; encAgc = agc; encMagnitude = mag & 0x0FFF; }
  if (ok && ENC_SLOW_FILTER != 0) encFilterOk();
}

// "ok", "not found" (no answer on I2C) or "no magnet"
const char* encState() {
  if (!encFound) return "not found";
  if (!(encStatus & MAG_DETECTED)) return "no magnet";
  return "ok";
}
bool encOk() { return !strcmp(encState(), "ok"); }

const char* magnetState() {
  if (!encFound) return "unknown";
  if (!(encStatus & MAG_DETECTED)) return "none";
  if (encStatus & MAG_WEAK) return "too weak (move it closer)";
  if (encStatus & MAG_STRONG) return "too strong (move it away)";
  return "ok";
}

// RAW ANGLE: 12 bits, 0..4095 for one turn. On a failed read the last good
// value is used (the failure is counted, and enough of them make a fault).
float readPendulum() {
  uint16_t raw;
  bool ok = encRead(AS5600_RAW_ANGLE, 2, &raw);
  encNoteRead(ok);
  if (ok) encRaw = raw & 0x0FFF;
  return encRaw * (TWO_PI / 4096.0f);
}

void printEncoder() {
  Serial.printf("enc %s  raw %4u  deg %6.1f  theta %+.4f  magnet %s  agc %u  "
                "magnitude %u  i2c errors %lu\n",
                encState(), encRaw, encRaw * 360.0f / 4096.0f, theta, magnetState(),
                encAgc, encMagnitude, (unsigned long)encFailTotal);
}

// ------------------------------------------------------------- stepper
void setCurrent(int mA) { tmc.rms_current(mA); }

void setStepAccel(float a) {
  stepAccel = a;
  stepper->setAcceleration((uint32_t)(a / STEP_M));
}

// Run at cart speed v (m/s). The step generator ramps there at stepAccel.
void driveSpeed(float vc) {
  float hz = fabsf(vc) / STEP_M;
  if (hz < 20.0f) {                    // slower than ~0.25 mm/s: just stop (ramped)
    stepper->stopMove();
    return;
  }
  stepper->setSpeedInHz((uint32_t)hz);
  if (vc * CART_DIR > 0) stepper->runForward();   // also applies the new speed
  else stepper->runBackward();
}

float stepX() { return CART_DIR * (stepper->getCurrentPosition() - posZero) * STEP_M; }
float stepV() { return CART_DIR * stepper->getCurrentSpeedInMilliHz() * 1e-3f * STEP_M; }

// ------------------------------------------------------------- outputs
void sendJson(JsonDocument& doc) {
  static char buf[1024];               // status is ~450 bytes; static: off the stack
  size_t n = serializeJson(doc, buf, sizeof(buf));
  if (n >= sizeof(buf) - 1) {          // cut off: say so rather than send broken JSON
    n = snprintf(buf, sizeof(buf), "{\"error\":\"reply too long (%u bytes)\"}",
                 (unsigned)measureJson(doc));
  }
  if (replyToSerial) { Serial.println(buf); return; }
  if (!havePC) return;
  udp.beginPacket(pcAddr, REPLY_PORT);
  udp.write((const uint8_t*)buf, n);
  udp.endPacket();
}

void reply(const char* key, const char* value) {
  JsonDocument d;
  d[key] = value;
  d["mode"] = MODE_NAMES[mode];
  sendJson(d);
}

void setMode(Mode m) {
  setCurrent(MOTOR_RMS_MA);            // homing lowers these; every mode change restores
  tmc.en_spreadCycle(true);            // SpreadCycle: full torque at speed
  mode = m;
  armed = false;
  vTarget = 0; vCmd = 0; aCmd = 0; vTicks = 0; kickTicks = 0;
  if (m == NN) { aPrevNN = 0; intXNN = 0; }
  if (m == NNSWING) aPrevSW = 0;
  if (m == OFF) {
    stepper->forceStop();
    stepper->disableOutputs();         // cart rolls freely...
    homed = false;                     // ...so the step count means nothing any more
    return;
  }
  stepper->enableOutputs();            // every other mode holds or drives
  stepper->stopMove();
  lastCmdMs = millis();
}

void fault(const char* why) {
  lastFault = why;
  setMode(IDLE);                       // ramp to a stop and hold
  JsonDocument d;
  d["fault"] = why;
  d["x"] = x; d["theta"] = theta;
  sendJson(d);
}

// ------------------------------------------------------------- commands
void handleCommand(const char* text) {
  JsonDocument d;
  if (deserializeJson(d, text)) { reply("error", "bad json"); return; }
  const char* cmd = d["cmd"] | "";

  if (!strcmp(cmd, "ping")) {
    reply("pong", "cartpole " FW_VERSION);
  } else if (!strcmp(cmd, "status")) {
    JsonDocument r;
    r["version"] = FW_VERSION;
    r["home_end_x"] = HOME_END_X;          // per-cart settings (config.h): check these
    r["x_soft_limit"] = X_SOFT_LIMIT;      // are yours after uploading a new config.h
    r["cart_dir"] = CART_DIR;
    r["pend_dir"] = PEND_DIR;
    r["theta_trim"] = THETA_TRIM;
    r["plan_ms"] = STEP_PLANNING_MS;       // delay settings (config.h)
    r["task_ms"] = STEP_TASK_MS;
    r["enc_filter"] = 16 >> (ENC_SLOW_FILTER & 3);
    r["mode"] = MODE_NAMES[mode]; r["armed"] = armed; r["fault"] = lastFault;
    r["homed"] = homed;
    r["x"] = x; r["theta"] = theta; r["accel"] = stepAccel;
    r["motor_ma"] = tmc.rms_current();   // run current set over the UART (mA RMS)
    r["vref_scaling"] = tmc.I_scale_analog() ? 1 : 0;   // read back: must be 0
    r["microsteps"] = tmc.microsteps();  // read back: must equal MICROSTEPS
    r["enc"] = encState();               // "ok", "not found" or "no magnet"
    r["magnet"] = magnetState();
    r["sg"] = tmc.SG_RESULT();           // StallGuard load reading (lower = more load)
    r["nn_trained"] = NN_TRAINED;
    r["nn_id"] = NN_ID;                  // which network: compare with export_policy.py
    r["sw_trained"] = SW_TRAINED;
    r["catch"] = catchWithNN ? "nn" : "pid";
    r["nn_us"] = nnMicros;               // 0 until the network has run once
    r["res_on"] = resOn; r["res_noise"] = resNoise;   // residual.h
    r["res_id"] = res_id();
    JsonObject g = r["gains"].to<JsonObject>();
    g["kp"] = pid.g.kp; g["ki"] = pid.g.ki; g["kd"] = pid.g.kd;
    g["kpx"] = pid.g.kpx; g["kix"] = pid.g.kix; g["kdx"] = pid.g.kdx;
    sendJson(r);
  } else if (!strcmp(cmd, "mode")) {
    const char* m = d["mode"] | "idle";
    Mode want = IDLE;
    for (int i = 0; i < N_USER_MODES; i++) if (!strcmp(m, MODE_NAMES[i])) want = (Mode)i;
    lastFault = "";
    if (want != IDLE && want != OFF && !homed) {  // soft limits mean nothing until x is known
      setMode(IDLE);
      reply("error", "not homed: send home or zero_x first");
      return;
    }
    catchWithNN = !strcmp(d["catch"] | "pid", "nn");
    if ((want == SWING || want == NNSWING) && catchWithNN && !NN_TRAINED) {
      setMode(IDLE);
      reply("error", "catch nn: nn_policy.h is the placeholder (run export_policy.py)");
      return;
    }
    if (want == NNSWING && !SW_TRAINED) {
      setMode(IDLE);
      reply("error", "nn_swing.h is the placeholder: run export_policy.py --swing and re-flash");
      return;
    }
    if ((want == PID || want == NN || want == SWING || want == NNSWING) && !encOk()) {
      setMode(IDLE);
      reply("error", encFound ? "encoder: no magnet (send enc)" : "encoder: AS5600 not found (send enc)");
      return;
    }
    setMode(want);
    if (want == SWING) swing.reset();
    reply("ok", "mode");
  } else if (!strcmp(cmd, "home")) {
    homeSpeed = d["speed"] | HOME_SPEED;
    homeCurrent = d["ma"] | HOME_CURRENT_MA;
    lastFault = "";
    bool wasHomed = homed;
    setMode(HOME);
    homed = wasHomed;                    // so the error at the stop can be reported
    setCurrent(homeCurrent);             // gentle: it is going to bump the end stop
    tmc.en_spreadCycle(false);           // StallGuard only works in StealthChop
    homePhase = SEEK;
    homeStartMs = millis();
    stallFlag = false;
    sgMin = 1023; sgLowCount = 0; sgSum = 0; sgN = 0;
    reply("ok", "home");
  } else if (!strcmp(cmd, "v")) {
    vTarget = constrain((float)(d["v"] | 0.0), -V_MAX, V_MAX);
    lastCmdMs = millis();
    // Optional "ms": hold this speed for exactly that long, timed here rather
    // than by the PC (whose timing jitters by several ms), then stop.
    int ms = d["ms"] | 0;
    // The count is checked at the start of each control period, before the speed
    // is used, so N periods at this speed need N + 1 (the last one stops it).
    int ticks = (int)lroundf(ms * CONTROL_HZ / 1000.0f);
    vTicks = ms > 0 ? (ticks < 1 ? 1 : ticks) + 1 : 0;
  } else if (!strcmp(cmd, "kick")) {
    // A push for comparing controllers: the same extra acceleration, added to
    // whatever the controller asks for, whichever controller is running.
    if (!((mode == PID || mode == NN) && armed)) { reply("error", "kick needs pid or nn, armed"); return; }
    kickA = constrain((float)(d["a"] | 0.0), -STEP_ACCEL, STEP_ACCEL);
    int ms = d["ms"] | 50;
    kickTicks = (int)lroundf(constrain(ms, 5, 500) * CONTROL_HZ / 1000.0f);
    reply("ok", "kick");
  } else if (!strcmp(cmd, "accel")) {
    setStepAccel(constrain((float)(d["a"] | STEP_ACCEL), 1.0f, 200.0f));
    reply("ok", "accel");
  } else if (!strcmp(cmd, "zero_x")) {
    posZero = stepper->getCurrentPosition();
    homed = true;
    reply("ok", "zero_x");
  } else if (!strcmp(cmd, "zero_pend")) {
    if (!encOk()) { reply("error", "encoder not ok: zero not saved (send enc)"); return; }
    pendDown = readPendulum();
    prefs.putFloat("pendDown", pendDown);
    thetaPrev = PI;
    reply("ok", "zero_pend");
  } else if (!strcmp(cmd, "gains")) {
    pid.g.kp = d["kp"] | pid.g.kp;   pid.g.ki = d["ki"] | pid.g.ki;
    pid.g.kd = d["kd"] | pid.g.kd;   pid.g.kpx = d["kpx"] | pid.g.kpx;
    pid.g.kix = d["kix"] | pid.g.kix; pid.g.kdx = d["kdx"] | pid.g.kdx;
    reply("ok", "gains");
  } else if (!strcmp(cmd, "sgthrs")) {
    sgThrs = (uint8_t)(d["v"] | STALL_THRESHOLD);
    tmc.SGTHRS(sgThrs);
    reply("ok", "sgthrs");
  } else if (!strcmp(cmd, "stream")) {
    int hz = d["hz"] | 0;
    if (replyToSerial && hz > SERIAL_STREAM_MAX_HZ) hz = SERIAL_STREAM_MAX_HZ;
    // Counted in control steps, not by the clock: at 200 Hz every step is sent, and
    // timing jitter can no longer skip a row (which check_shadow.py could not see).
    long every = hz > 0 ? lroundf((float)CONTROL_HZ / hz) : 0;
    streamEvery = hz > 0 ? (every < 1 ? 1 : every) : 0;
    reply("ok", "stream");
  } else if (!strcmp(cmd, "shadow")) {
    shadow = (d["on"] | 0) != 0;
    intXNN = 0;
    reply("ok", "shadow");
  } else if (!strcmp(cmd, "res_w")) {          // residual.h: weights, a slice at a time
    if (mode == NN && armed) { reply("error", "res_w while nn balances"); return; }
    // "u": each weight's float32 bit pattern as an integer. Exact, unlike parsing a
    // decimal, which ArduinoJson does not round the way the PC does (res_id then differs).
    int o = d["o"] | -1;
    JsonArray v = d["u"];
    if (o < 0 || v.isNull() || o + (int)v.size() > RES_N) { reply("error", "res_w range"); return; }
    for (JsonVariant e : v) { uint32_t b = e.as<uint32_t>(); memcpy(&resP[o++], &b, 4); }
    reply("ok", "res_w");
  } else if (!strcmp(cmd, "res")) {            // residual.h: on/off, noise, clear
    if (d["clear"] | 0) for (int i = 0; i < RES_N; i++) resP[i] = 0;
    if (!d["on"].isNull()) resOn = (d["on"] | 0) != 0;
    if (!d["noise"].isNull()) resNoise = constrain(d["noise"] | 0.0f, 0.0f, RES_A_MAX);
    JsonDocument r;
    r["res"] = resOn ? "on" : "off"; r["noise"] = resNoise;
    r["res_id"] = res_id(); r["count"] = RES_N; r["a_max"] = RES_A_MAX;
    sendJson(r);
  } else if (!strcmp(cmd, "enc")) {
    encCheck();
    JsonDocument r;
    r["enc"] = encState(); r["magnet"] = magnetState();
    r["raw"] = encRaw; r["theta"] = theta;
    r["agc"] = encAgc; r["magnitude"] = encMagnitude;
    r["i2c_errors"] = encFailTotal;
    sendJson(r);
  } else {
    reply("error", "unknown cmd");
  }
}

void pollNetwork() {
  int n = udp.parsePacket();
  if (n <= 0) return;
  char buf[256];
  int len = udp.read(buf, sizeof(buf) - 1);
  buf[len > 0 ? len : 0] = 0;
  pcAddr = udp.remoteIP();
  havePC = true;
  replyToSerial = false;
  handleCommand(buf);
}

// ------------------------------------------------------------- 200 Hz loop
// Build the network's observation EXACTLY as cartpole_env.py does.
float runNetwork() {
  uint32_t t0 = micros();
#if NN_OBS > 5
  // the integral of x, exactly as nn_inputs.py: add x*dt, then clamp
  intXNN = constrain(intXNN + x / CONTROL_HZ, -NN_I_MAX, NN_I_MAX);
  float obs[NN_OBS] = {x, v, theta, omega, aPrevNN, intXNN};
#else
  float obs[NN_OBS] = {x, v, theta, omega, aPrevNN};
#endif
  for (int i = 0; i < NN_OBS; i++) nnObs[i] = obs[i];
  float out = mlp_policy(obs);
  nnMicros = micros() - t0;
  return out;
}

float resUniform() { return (esp_random() >> 8) * (1.0f / 16777216.0f); }

// The swing-up network's observation, EXACTLY as cartpole_swing_env.py builds it.
float runSwingNetwork() {
  uint32_t t0 = micros();
  float obs[SW_OBS] = {x, v, sinf(theta), cosf(theta), omega, aPrevSW};
  float out = mlp_swing(obs);
  nnMicros = micros() - t0;
  return out;
}

// A swing-up hands the pendulum to a balancer, already armed, keeping the
// cart's current speed command: the PID, or with "catch":"nn" the network.
void handOver() {
  mode = catchWithNN ? NN : PID;
  armed = true;
  pid.reset(vCmd);
  aPrevNN = 0; intXNN = 0;
}

// Can the PID take over from the swing-up network? (catchable() in cartpole_swing_env.py)
bool catchable() {
  return fabsf(theta) < CATCH_ANGLE && fabsf(omega) < SW_CATCH_OMEGA &&
         fabsf(x) < SW_CATCH_X && fabsf(v) < SW_CATCH_V;
}

// Homing: creep toward the HOME_DIR end with a low current until StallGuard
// fires, call that x = HOME_DIR * HOME_END_X, then drive to x = 0.
void homeStep() {
  uint32_t now = millis();
  if (now - homeStartMs > HOME_TIMEOUT_MS) {
    // Report what StallGuard saw, so the threshold can be set from it
    JsonDocument d;
    d["fault"] = "home timeout"; d["sgthrs"] = sgThrs;
    d["sg_moving_avg"] = sgN ? sgSum / sgN : 0; d["sg_min"] = sgMin;
    d["hint"] = "stall needs SG_RESULT <= 2*sgthrs: try sgthrs a bit above sg_min/2";
    sendJson(d);
    lastFault = "home timeout";
    setMode(OFF);                        // stop humming against the stop
    return;
  }
  if (homePhase == SEEK) {
    vCmd = HOME_DIR * homeSpeed;
    // Read StallGuard over UART every SG_POLL_MS. A stall counts only when the
    // reading stays at or below 2 x sgthrs for STALL_CONFIRM readings in a row,
    // so a brief dip while moving does not end homing early. A DIAG pulse on
    // its own is only reported (DIAG_STOPS_HOMING 0), not trusted.
    bool polledStall = false;
    if (now - sgLastMs >= SG_POLL_MS) {
      sgLastMs = now;
      uint16_t sg = tmc.SG_RESULT();
      if (now - homeStartMs >= HOME_GRACE_MS) {
        if (sg < sgMin) sgMin = sg;
        if (now - homeStartMs < HOME_GRACE_MS + 1000) { sgSum += sg; sgN++; }
        sgLowCount = (sg <= 2 * sgThrs) ? sgLowCount + 1 : 0;
        polledStall = sgLowCount >= STALL_CONFIRM;
      }
      static uint8_t printDiv = 0;
      if (replyToSerial && (++printDiv % (60 / SG_POLL_MS) == 0 || sg <= 2 * sgThrs)) {
        Serial.printf("sg %u%s\n", sg, sg <= 2 * sgThrs ? "  low" : "");
      }
    }
    if (now - homeStartMs < HOME_GRACE_MS) { stallFlag = false; return; }
    if (stallFlag && !DIAG_STOPS_HOMING) {
      if (replyToSerial) Serial.println("DIAG pulse (ignored, waiting for SG_RESULT to confirm)");
      stallFlag = false;
    }
    if (!stallFlag && !polledStall) return;
    // At the stop. If we were homed before, how far off was the step count?
    stepper->forceStop();
    homeErr = homed ? stepX() - HOME_DIR * HOME_END_X : 0.0f;
    // Choose posZero so that x = HOME_DIR * HOME_END_X right here.
    posZero = stepper->getCurrentPosition() - CART_DIR * HOME_DIR * (int32_t)lroundf(HOME_END_X / STEP_M);
    homed = true;
    if (replyToSerial) Serial.printf("stall detected by %s\n", stallFlag ? "DIAG" : "SG_RESULT");
    setCurrent(MOTOR_RMS_MA);            // full current for the trip to the center, but
                                         // stay in StealthChop: quiet at the low speeds of
                                         // that gentle move (SpreadCycle rattles there).
                                         // setMode(IDLE) at the center switches back.
    homePhase = CENTER;
    homeStartMs = now;                   // fresh timeout for the trip to the center
  } else {                               // CENTER: P-controller move to x = 0
    vCmd = constrain(4.0f * (0.0f - x), -0.1f, 0.1f);
    if (fabsf(x) < 0.0002f && fabsf(v) < 0.005f) {
      setMode(IDLE);
      JsonDocument d;
      d["homed"] = true; d["x"] = x; d["err"] = homeErr;
      sendJson(d);
    }
  }
}

void controlStep(float dt) {
  // ---- state: same arithmetic as CartPole.read() in cartpole.py.
  //      x and v come from the step generator, not from a sensor.
  x = stepX();
  v = stepV();
  theta = wrapAngle(PEND_DIR * (readPendulum() - pendDown) + PI - THETA_TRIM);
  float wRaw = wrapAngle(theta - thetaPrev) / dt;
  thetaPrev = theta;
  omega = SPEED_FILTER * wRaw + (1 - SPEED_FILTER) * omega;

  // Shadow: the network runs on the real sensors but does not drive. Its
  // "previous action" input is its own previous output, exactly as if it
  // were driving, so check_shadow.py can reproduce every number.
  if (shadow && mode != NN) { nnAction = runNetwork(); aPrevNN = nnAction; }

  if (mode == OFF) return;
  // A controller that needs the pendulum angle stops if the encoder fails.
  if ((mode == PID || mode == NN || mode == SWING || mode == NNSWING) && !encOk()) {
    fault("encoder"); return;
  }
  if (mode == MOVE) {                  // a "move" from the serial port: the step
    if (!stepper->isRunning() && !stepper->isRampGeneratorActive()) {  // wait for the end
      setMode(IDLE);
      JsonDocument d;
      d["done"] = "move"; d["x"] = x; d["homed"] = homed;
      sendJson(d);
    }
    return;
  }

  // ---- safety that applies in every driven mode (not while homing: x is
  //      unknown during the search, and outside the soft limit at the stop)
  if (mode != IDLE && mode != HOME && fabsf(x) > X_SOFT_LIMIT) { fault("rail"); return; }
  if (mode == VEL && millis() - lastCmdMs > CMD_TIMEOUT_MS) vTarget = 0;  // no command: stop
  if (mode == VEL && vTicks > 0 && --vTicks == 0) vTarget = 0;           // timed speed: done

  switch (mode) {
    case IDLE:
      vCmd = 0;
      break;
    case VEL:
      vCmd = vTarget;
      break;
    case HOME:
      homeStep();
      if (mode != HOME) return;          // finished or faulted
      break;
    case SWING:
      if (fabsf(theta) < CATCH_ANGLE) {  // close to upright: hand over
        handOver();
        break;
      }
      aCmd = swing.step(x, v, theta, omega, dt);
      vCmd = constrain(vCmd + aCmd * dt, -V_MAX, V_MAX);
      break;
    case NNSWING:
      if (catchable()) {                 // near the top, slow, centered: hand over
        handOver();
        break;
      }
      nnAction = runSwingNetwork();
      aCmd = nnAction * SW_A_MAX;
      aPrevSW = nnAction;
      vCmd = constrain(vCmd + aCmd * dt, -V_MAX, V_MAX);
      break;
    case PID:
    case NN:
      if (!armed) {
        vCmd = 0;                      // hold the cart still...
        if (fabsf(theta) < ARM_ANGLE) {   // ...until you lift it to upright
          armed = true;
          pid.reset(0);
          if (mode == NN) aPrevNN = 0;
          intXNN = 0;                  // the integral starts at arming (also for shadow)
        }
        break;
      }
      if (fabsf(theta) > FALL_ANGLE) { fault("fell"); return; }
      if (mode == PID) {
        vCmd = pid.step(x, v, theta, omega, dt);
        aCmd = pid.a;
      } else {
        nnAction = runNetwork();
        aCmd = nnAction * NN_A_MAX;
        if (resOn) {                   // residual.h: a correction, plus exploration noise
          resAction = res_run(nnObs);
          if (resNoise > 0) resAction += res_gauss(resUniform) * resNoise / RES_A_MAX;
          resAction = constrain(resAction, -1.0f, 1.0f);
          aCmd = constrain(aCmd + resAction * RES_A_MAX, -NN_A_MAX, NN_A_MAX);
        }
        aPrevNN = aCmd / NN_A_MAX;     // the action actually applied (= nnAction without a residual)
        vCmd = constrain(vCmd + aCmd * dt, -V_MAX, V_MAX);
      }
      if (kickTicks > 0) {             // a kick: push the speed command a bit further
        kickTicks--;
        vCmd = constrain(vCmd + kickA * dt, -V_MAX, V_MAX);
        if (mode == PID) pid.v_cmd = vCmd;   // the PID integrates from the pushed speed
      }
      break;
    default:
      break;
  }
  driveSpeed(vCmd);
}

void sendTelemetry() {
  JsonDocument d;
  d["n"] = ctrlSeq;                    // the control step this row belongs to
  d["t"] = micros() * 1e-6;
  d["x"] = x; d["v"] = v; d["th"] = theta; d["w"] = omega;
  d["vc"] = vCmd; d["a"] = aCmd;
  if (kickTicks > 0) d["k"] = kickA;   // a kick is acting this period
  if (shadow || mode == NN || mode == NNSWING) d["nn"] = nnAction;
  if (mode == NN && resOn) d["r"] = resAction;   // residual.h: the residual's action
#if NN_OBS > 5
  if (shadow || mode == NN) d["ix"] = intXNN;   // check_shadow.py rebuilds the input from it
#endif
  d["m"] = MODE_NAMES[mode]; d["arm"] = armed;
  sendJson(d);
}

// ------------------------------------------------------------- serial port
// Bench testing over USB: type short commands in the Serial Monitor ("Newline"),
// or paste the same JSON lines the PC scripts send.
const char* HELP =
  "Commands (Serial Monitor, 921600 baud, line ending \"Newline\"):\n"
  "  help                 this list\n"
  "  version              firmware version and build time\n"
  "  status               mode, homed, x, theta, StallGuard reading, ...\n"
  "  move <mm> [mm/s]     relative move, e.g. move 10 or move -5 15 (works before\n"
  "                       homing; max 60 mm; default 20 mm/s)\n"
  "  stop                 ramp to a stop and hold (idle)\n"
  "  off                  driver off, cart free (then home or zero again)\n"
  "  zero                 this cart position is x = 0\n"
  "  zero_pend            pendulum is hanging still: this is theta = pi\n"
  "  enc                  pendulum encoder check: found? magnet? raw angle, gain\n"
  "  enc watch            the same, 10 times a second (any new command stops it)\n"
  "  home [mm/s] [mA]     StallGuard homing at the end stop (HOME_DIR), then x = 0\n"
  "                       (defaults from config.h; prints SG_RESULT while seeking)\n"
  "  sg                   one StallGuard reading (SG_RESULT)\n"
  "  sgthrs <0-255>       StallGuard threshold (higher = trips more easily)\n"
  "  accel <m/s^2>        step ramp\n"
  "  kick <m/s^2> [ms]    while pid/nn balances: a push, e.g. kick 4 50\n"
  "  v <m/s>              run at this speed for 2 s (needs a zero), e.g. v 0.05\n"
  "  stream <hz>          print telemetry (up to 200 Hz), stream 0 = off\n"
  "  pid | nn | swing     controller modes (need a zero)\n"
  "  nnswing              swing up with the network, then the PID catches\n"
  "  swing nn | nnswing nn   ...and the balancing network catches instead\n"
  "  {\"cmd\":\"res\",...}    residual network (residual.h): on/off, noise, weights\n"
  "  {\"cmd\":...}          any JSON command, as real_cartpole.py sends\n";

void serialMove(float mm, float mms) {
  if (fabsf(mm) > MOVE_MAX_MM) { reply("error", "move too big (MOVE_MAX_MM)"); return; }
  if (homed && fabsf(x + mm / 1000.0f) > X_SOFT_LIMIT) {
    reply("error", "move would pass the soft limit"); return;
  }
  if (stepper->isRunning()) { reply("error", "still moving: send stop first"); return; }
  if (mms <= 0) mms = MOVE_SPEED_MMS;
  setMode(MOVE);
  stepper->setSpeedInHz((uint32_t)(mms / 1000.0f / STEP_M));
  stepper->move(CART_DIR * (int32_t)lroundf(mm / 1000.0f / STEP_M));
  reply("ok", "move");
}

void handleTextCommand(char* line) {
  char* cmd = strtok(line, " \t");
  if (!cmd) return;
  char* a1 = strtok(nullptr, " \t");
  char* a2 = strtok(nullptr, " \t");
  char json[96];
  if (!strcmp(cmd, "help")) { Serial.print(HELP); return; }
  if (!strcmp(cmd, "version")) {
    Serial.printf("cartpole_fw %s (built %s %s)\n", FW_VERSION, __DATE__, __TIME__); return;
  }
  if (!strcmp(cmd, "move")) {
    if (!a1) { reply("error", "move <mm> [mm/s]"); return; }
    serialMove(atof(a1), a2 ? atof(a2) : 0); return;
  }
  if (!strcmp(cmd, "home") && a1) {
    snprintf(json, sizeof(json), "{\"cmd\":\"home\",\"speed\":%g,\"ma\":%d}",
             atof(a1) / 1000.0, a2 ? atoi(a2) : HOME_CURRENT_MA);
    handleCommand(json); return;
  }
  if (!strcmp(cmd, "enc")) {
    encCheck();
    printEncoder();
    encWatch = a1 && !strcmp(a1, "watch");
    return;
  }
  if (!strcmp(cmd, "sg")) {
    Serial.printf("SG_RESULT %u  (stall when <= %u, sgthrs %u)\n", tmc.SG_RESULT(), 2 * sgThrs, sgThrs);
    return;
  }
  if (!strcmp(cmd, "v")) {
    if (mode != VEL) {
      snprintf(json, sizeof(json), "{\"cmd\":\"mode\",\"mode\":\"vel\"}");
      handleCommand(json);
      if (mode != VEL) return;         // refused (not homed)
    }
    snprintf(json, sizeof(json), "{\"cmd\":\"v\",\"v\":%g}", a1 ? atof(a1) : 0.0);
  } else if (!strcmp(cmd, "stop") || !strcmp(cmd, "idle") || !strcmp(cmd, "off") ||
             !strcmp(cmd, "pid") || !strcmp(cmd, "nn") || !strcmp(cmd, "swing") ||
             !strcmp(cmd, "nnswing")) {
    snprintf(json, sizeof(json), "{\"cmd\":\"mode\",\"mode\":\"%s\",\"catch\":\"%s\"}",
             strcmp(cmd, "stop") ? cmd : "idle", (a1 && !strcmp(a1, "nn")) ? "nn" : "pid");
  } else if (!strcmp(cmd, "zero")) {
    snprintf(json, sizeof(json), "{\"cmd\":\"zero_x\"}");
  } else if (!strcmp(cmd, "accel")) {
    snprintf(json, sizeof(json), "{\"cmd\":\"accel\",\"a\":%g}", a1 ? atof(a1) : 15.0);
  } else if (!strcmp(cmd, "kick")) {
    snprintf(json, sizeof(json), "{\"cmd\":\"kick\",\"a\":%g,\"ms\":%d}",
             a1 ? atof(a1) : 0.0, a2 ? atoi(a2) : 50);
  } else if (!strcmp(cmd, "sgthrs")) {
    snprintf(json, sizeof(json), "{\"cmd\":\"sgthrs\",\"v\":%d}", a1 ? atoi(a1) : STALL_THRESHOLD);
  } else if (!strcmp(cmd, "stream")) {
    snprintf(json, sizeof(json), "{\"cmd\":\"stream\",\"hz\":%d}", a1 ? atoi(a1) : 0);
  } else {                             // status, ping, home, zero_pend, ...
    snprintf(json, sizeof(json), "{\"cmd\":\"%s\"}", cmd);
  }
  handleCommand(json);
}

void pollSerial() {
  static char buf[256];
  static size_t len = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c != '\n' && len < sizeof(buf) - 1) { buf[len++] = c; continue; }
    buf[len] = 0;
    len = 0;
    if (!buf[0]) continue;
    replyToSerial = true;
    encWatch = false;                  // any command stops "enc watch"
    if (buf[0] == '{') handleCommand(buf);
    else handleTextCommand(buf);
  }
}

// ------------------------------------------------------------- setup / loop
void setup() {
  // Driver off and STEP/DIR quiet before anything else (as in the wiring test sketch)
  pinMode(PIN_EN, OUTPUT);   digitalWrite(PIN_EN, HIGH);
  pinMode(PIN_STEP, OUTPUT); digitalWrite(PIN_STEP, LOW);
  pinMode(PIN_DIR, OUTPUT);  digitalWrite(PIN_DIR, LOW);
  Serial.setTxBufferSize(2048);         // telemetry is sent without waiting
  Serial.begin(SERIAL_BAUD);
  delay(300);                           // let the boot ROM's 115200-baud messages finish first
  Serial.printf("\ncartpole_fw %s (built %s %s), %d baud. Type help for commands.\n",
                FW_VERSION, __DATE__, __TIME__, SERIAL_BAUD);
  Wire.begin(PIN_SDA, PIN_SCL, 400000UL);
  Wire.setTimeOut(ENC_I2C_TIMEOUT_MS);  // a missing encoder must not stall the loop

  // TMC2209 over UART
  Serial2.begin(115200, SERIAL_8N1, PIN_TMC_RX, PIN_TMC_TX);
  tmc.begin();                         // UART control of current and microsteps
  tmc.I_scale_analog(false);           // current from MOTOR_RMS_MA alone: without this the
                                       // board's VREF potentiometer scales it down
  tmc.toff(4);                         // driver on (chopper off-time)
  tmc.blank_time(24);
  tmc.microsteps(MICROSTEPS);
  tmc.rms_current(MOTOR_RMS_MA);
  tmc.pwm_autoscale(true);
  tmc.en_spreadCycle(true);
  tmc.TCOOLTHRS(0xFFFFF);              // StallGuard active at every speed
  tmc.SGTHRS(sgThrs);
  if (tmc.test_connection() == 0)
    Serial.printf("TMC2209 found: run current %u mA RMS, %s, VREF potentiometer %s\n",
                  tmc.rms_current(), tmc.en_spreadCycle() ? "SpreadCycle" : "StealthChop",
                  tmc.I_scale_analog() ? "SCALING THE CURRENT (UART write failed?)" : "ignored");
  if (tmc.test_connection() == 0)
    Serial.printf("TMC2209 microsteps: 1/%u (firmware expects 1/%d)%s, set by %s\n",
                  tmc.microsteps(), MICROSTEPS, tmc.intpol() ? ", smoothed to 1/256" : "",
                  tmc.mstep_reg_select() ? "UART" : "the MS1/MS2 pins (UART write failed?)");
  else
    Serial.println("TMC2209 NOT FOUND: check UART wiring. The motor current is then set "
                   "only by the VREF potentiometer on the driver board.");
  pinMode(PIN_DIAG, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_DIAG), onDiag, RISING);

  // Step generator
  engine.init();
#if STEP_TASK_MS != 4                  // only compiled when changed: older libraries lack it
  engine.task_rate(STEP_TASK_MS);      // ESP32: refill the plan sooner
#endif
  stepper = engine.stepperConnectToPin(PIN_STEP);
  stepper->setDirectionPin(PIN_DIR);
  stepper->setEnablePin(PIN_EN, true); // LOW = enabled
  stepper->setAutoEnable(false);
  setStepAccel(STEP_ACCEL);
#if STEP_PLANNING_MS != 20
  stepper->setForwardPlanningTimeInMs(STEP_PLANNING_MS);   // plan less far ahead
#endif
  stepper->disableOutputs();           // driver stays OFF until a command turns it on

  // Pendulum encoder
  encCheck();
  if (encFound) readPendulum();
  if (!encFound)
    Serial.println("AS5600 NOT FOUND: check SDA/SCL, 3V3, GND (type enc to recheck)");
  else
    Serial.printf("AS5600 found, magnet %s, agc %u, smoothing %d samples%s\n", magnetState(),
                  encAgc, 16 >> (ENC_SLOW_FILTER & 3),
                  ENC_SLOW_FILTER == 0 || encFilterOk() ? "" : " (SETTING IT FAILED)");
  Serial.printf("step generator plans %d ms ahead, refilled every %d ms\n",
                STEP_PLANNING_MS, STEP_TASK_MS);
  Serial.printf("cart settings: HOME_END_X %.1f mm, X_SOFT_LIMIT %.1f mm, CART_DIR %+d, "
                "PEND_DIR %+d, THETA_TRIM %.4f rad (are these yours?)\n",
                HOME_END_X * 1000, X_SOFT_LIMIT * 1000, CART_DIR, PEND_DIR, THETA_TRIM);
  Serial.printf("balancing network: %s, %d inputs (NN_ID; \"none\" = not trained)\n",
                NN_ID, NN_OBS);

  prefs.begin("cartpole", false);
  pendDown = prefs.getFloat("pendDown", 0.0f);
  posZero = stepper->getCurrentPosition();

  if (USE_WIFI) {
    WiFi.mode(WIFI_STA);
    WiFi.config(IPAddress(STATIC_IP), IPAddress(GATEWAY_IP), IPAddress(SUBNET_MASK));
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    WiFi.setSleep(false);              // no power-save naps: steadier latency
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < WIFI_WAIT_MS) {
      delay(200); Serial.print(".");
    }
    wifiOn = WiFi.status() == WL_CONNECTED;
    if (wifiOn) {
      Serial.printf("\nIP %s\n", WiFi.localIP().toString().c_str());
      udp.begin(CMD_PORT);
    } else {
      Serial.println("\nWiFi not connected: serial commands only");
    }
  }
  Serial.printf("cart-pole ready, firmware %s. Type help.\n", FW_VERSION);
  lastCtrlUs = micros();
}

void loop() {
  uint32_t now = micros();
  const uint32_t period = 1000000UL / CONTROL_HZ;
  if (now - lastCtrlUs >= period) {
    lastCtrlUs += period;
    ctrlSeq++;
    controlStep(1.0f / CONTROL_HZ);
    if (streamEvery && ctrlSeq % streamEvery == 0) sendTelemetry();
    pollSerial();
    if (wifiOn) pollNetwork();
    uint32_t ms = millis();
    if (ms - encLastCheckMs >= 1000 / ENC_CHECK_HZ) {
      encLastCheckMs = ms;
      encCheck();
      if (encWatch) printEncoder();
    }
  }
}
