// main.cpp: cart-pole firmware.
//
//   ESP32 + SimpleFOC driver + 2804 motor with AS5600 (cart position)
//   + a second AS5600 on the pendulum shaft (pendulum angle).
//
// Two loops run inside Arduino's loop():
//   * SimpleFOC's loopFOC()/move() as fast as possible (a few kHz). In
//     velocity mode this is the PI speed loop cartpole.py copies.
//   * The 200 Hz control loop: read both encoders, work out x, v, theta,
//     omega, run the active mode, send telemetry.
//
// The PC talks to it with JSON over UDP:
// commands to port 9000, replies and telemetry back to port 9001.
//
//   {"cmd":"ping"}
//   {"cmd":"status"}
//   {"cmd":"mode","mode":"idle"|"vel"|"volt"|"pid"|"nn"|"swing"}
//                                    every mode except idle needs the cart zeroed
//                                    since power-up: by "home" or by "zero_x"
//   {"cmd":"home"}                   find the motor-end stop, then go to x = 0
//   {"cmd":"v","v":0.10}             cart speed, m/s       (mode "vel")
//   {"cmd":"u","u":2.0}              motor voltage Uq, V    (mode "volt")
//   {"cmd":"zero_x"}                 this cart position is x = 0 (by hand, instead of home)
//   {"cmd":"zero_pend"}              pendulum is hanging still: this is theta = pi
//   {"cmd":"gains","kp":54,"kd":6.5,...}   any of kp ki kd kpx kix kdx
//   {"cmd":"vel_gains","p":0.1,"i":1.0,"tf":0.005}
//   {"cmd":"stream","hz":100}        telemetry rate, 0 = off
//   {"cmd":"shadow","on":1}          also run the network and report its output
//                                    without using it (for checking, see the
//                                    RL deployment guide)
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <SimpleFOC.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include "config.h"
#include "balance_pid.h"
#include "mlp.h"
#include "swingup.h"

// ------------------------------------------------------------- hardware
BLDCMotor motor(POLE_PAIRS);
BLDCDriver3PWM driver(PIN_IN1, PIN_IN2, PIN_IN3, PIN_EN);
MagneticSensorI2C motorEnc(AS5600_I2C);
MagneticSensorI2C pendEnc(AS5600_I2C);

WiFiUDP udp;
IPAddress pcAddr;
bool havePC = false;
Preferences prefs;                     // keeps the pendulum zero across resets

// ------------------------------------------------------------- state
enum Mode { IDLE, VEL, VOLT, PID, NN, SWING, HOME };
const char* MODE_NAMES[] = {"idle", "vel", "volt", "pid", "nn", "swing", "home"};
const int N_USER_MODES = 6;            // "home" is started with {"cmd":"home"} only
Mode mode = IDLE;
bool armed = false;                    // pid/nn: controller has taken over
bool homed = false;                    // x = 0 is known (home or zero_x since power-up)
enum HomePhase { SEEK, CENTER } homePhase = SEEK;
uint32_t homeStartMs = 0, stallSinceMs = 0;
const char* lastFault = "";

float x = 0, v = 0, theta = 0, omega = 0;
float xPrev = 0, thetaPrev = 0;
float motorZero = 0;                   // motor shaft angle at x = 0
float pendDown = 0;                    // pendulum encoder reading when hanging
float vTarget = 0, uTarget = 0;        // commands for vel / volt modes
float vCmd = 0;                        // speed actually sent to SimpleFOC
float aCmd = 0;                        // controller acceleration (pid/nn)
float nnAction = 0, aPrevNN = 0;
uint32_t nnMicros = 0;                 // how long the network took last time (us)
bool shadow = false;
uint32_t lastCmdMs = 0;
uint32_t streamPeriodUs = 0, lastStreamUs = 0, seq = 0;
uint32_t lastCtrlUs = 0, focCount = 0, focRate = 0, lastRateMs = 0;

BalancePID pid;
SwingUp swing;

static float wrapAngle(float a) {
  a = fmodf(a + PI, TWO_PI);
  if (a < 0) a += TWO_PI;
  return a - PI;
}

// ------------------------------------------------------------- outputs
void sendJson(JsonDocument& doc) {
  if (!havePC) return;
  char buf[384];
  size_t n = serializeJson(doc, buf, sizeof(buf));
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
  motor.voltage_limit = VOLTAGE_LIMIT;  // homing lowers these; every mode change restores
  motor.PID_velocity.limit = VOLTAGE_LIMIT;
  mode = m;
  armed = false;
  vTarget = 0; uTarget = 0; vCmd = 0; aCmd = 0;
  if (m == NN) aPrevNN = 0;
  if (m == IDLE) {
    motor.disable();                   // cart rolls freely
    return;
  }
  motor.PID_velocity.reset();          // forget the old integral
  motor.enable();
  if (m == VOLT) {
    motor.controller = MotionControlType::torque;     // voltage torque mode
  } else {
    motor.controller = MotionControlType::velocity;   // SimpleFOC PI speed loop
  }
  lastCmdMs = millis();
}

void fault(const char* why) {
  lastFault = why;
  setMode(IDLE);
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
    reply("pong", "cartpole");
  } else if (!strcmp(cmd, "status")) {
    JsonDocument r;
    r["mode"] = MODE_NAMES[mode]; r["armed"] = armed; r["fault"] = lastFault;
    r["homed"] = homed;
    r["x"] = x; r["theta"] = theta; r["foc_hz"] = focRate;
    r["nn_trained"] = NN_TRAINED;
    r["nn_us"] = nnMicros;               // 0 until the network has run once
    JsonObject g = r["gains"].to<JsonObject>();
    g["kp"] = pid.g.kp; g["ki"] = pid.g.ki; g["kd"] = pid.g.kd;
    g["kpx"] = pid.g.kpx; g["kix"] = pid.g.kix; g["kdx"] = pid.g.kdx;
    sendJson(r);
  } else if (!strcmp(cmd, "mode")) {
    const char* m = d["mode"] | "idle";
    Mode want = IDLE;
    for (int i = 0; i < N_USER_MODES; i++) if (!strcmp(m, MODE_NAMES[i])) want = (Mode)i;
    lastFault = "";
    if (want != IDLE && !homed) {        // the soft limits mean nothing until x is known
      setMode(IDLE);
      reply("error", "not homed: send home or zero_x first");
      return;
    }
    setMode(want);
    if (want == SWING) swing.reset();
    reply("ok", "mode");
  } else if (!strcmp(cmd, "home")) {
    lastFault = "";
    setMode(HOME);
    motor.voltage_limit = HOME_VOLT;     // gentle: it is going to bump the end stop
    motor.PID_velocity.limit = HOME_VOLT;
    homePhase = SEEK;
    homeStartMs = millis();
    stallSinceMs = 0;
    reply("ok", "home");
  } else if (!strcmp(cmd, "v")) {
    vTarget = constrain((float)(d["v"] | 0.0), -V_MAX, V_MAX);
    lastCmdMs = millis();
  } else if (!strcmp(cmd, "u")) {
    uTarget = constrain((float)(d["u"] | 0.0), -VOLTAGE_LIMIT, VOLTAGE_LIMIT);
    lastCmdMs = millis();
  } else if (!strcmp(cmd, "zero_x")) {
    motorZero = motor.shaft_angle;
    xPrev = 0;
    homed = true;
    reply("ok", "zero_x");
  } else if (!strcmp(cmd, "zero_pend")) {
    pendEnc.update();
    pendDown = pendEnc.getMechanicalAngle();
    prefs.putFloat("pendDown", pendDown);
    thetaPrev = PI;
    reply("ok", "zero_pend");
  } else if (!strcmp(cmd, "gains")) {
    pid.g.kp = d["kp"] | pid.g.kp;   pid.g.ki = d["ki"] | pid.g.ki;
    pid.g.kd = d["kd"] | pid.g.kd;   pid.g.kpx = d["kpx"] | pid.g.kpx;
    pid.g.kix = d["kix"] | pid.g.kix; pid.g.kdx = d["kdx"] | pid.g.kdx;
    reply("ok", "gains");
  } else if (!strcmp(cmd, "vel_gains")) {
    motor.PID_velocity.P = d["p"] | motor.PID_velocity.P;
    motor.PID_velocity.I = d["i"] | motor.PID_velocity.I;
    motor.LPF_velocity.Tf = d["tf"] | motor.LPF_velocity.Tf;
    reply("ok", "vel_gains");
  } else if (!strcmp(cmd, "stream")) {
    int hz = d["hz"] | 0;
    streamPeriodUs = hz > 0 ? 1000000UL / hz : 0;
    reply("ok", "stream");
  } else if (!strcmp(cmd, "shadow")) {
    shadow = (d["on"] | 0) != 0;
    reply("ok", "shadow");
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
  handleCommand(buf);
}

// ------------------------------------------------------------- 200 Hz loop
// Build the network's observation EXACTLY as cartpole_env.py does.
float runNetwork() {
  uint32_t t0 = micros();
  float obs[NN_OBS] = {x, v, theta, omega, aPrevNN};
  float out = mlp_policy(obs);
  nnMicros = micros() - t0;
  return out;
}

// Homing: creep toward the motor end with a low voltage limit until the cart
// stalls against the end stop, call that x = -HOME_END_X, then drive to x = 0.
void homeStep() {
  uint32_t now = millis();
  if (now - homeStartMs > HOME_TIMEOUT_MS) { fault("home timeout"); return; }
  if (homePhase == SEEK) {
    vCmd = -HOME_SPEED;
    bool stopped = (now - homeStartMs > HOME_GRACE_MS) && fabsf(v) < HOME_STALL_SPEED;
    if (!stopped) { stallSinceMs = 0; return; }
    if (stallSinceMs == 0) { stallSinceMs = now; return; }
    if (now - stallSinceMs < HOME_STALL_MS) return;
    // At the stop. Choose motorZero so that x = -HOME_END_X right here.
    motorZero = motor.shaft_angle + HOME_END_X / (CART_DIR * PULLEY_RADIUS);
    x = xPrev = -HOME_END_X;
    v = 0;
    homed = true;
    motor.voltage_limit = VOLTAGE_LIMIT;
    motor.PID_velocity.limit = VOLTAGE_LIMIT;
    motor.PID_velocity.reset();
    homePhase = CENTER;
    homeStartMs = now;                   // fresh timeout for the trip to the center
  } else {                               // CENTER: P-controller move to x = 0
    vCmd = constrain(4.0f * (0.0f - x), -0.1f, 0.1f);
    if (fabsf(x) < 0.002f && fabsf(v) < 0.01f) {
      setMode(IDLE);
      JsonDocument d;
      d["homed"] = true; d["x"] = x;
      sendJson(d);
    }
  }
}

void controlStep(float dt) {
  // ---- sensors: same arithmetic as CartPole.read() in cartpole.py
  x = CART_DIR * (motor.shaft_angle - motorZero) * PULLEY_RADIUS;
  pendEnc.update();
  theta = wrapAngle(PEND_DIR * (pendEnc.getMechanicalAngle() - pendDown) + PI);
  float vRaw = (x - xPrev) / dt;
  float wRaw = wrapAngle(theta - thetaPrev) / dt;
  xPrev = x; thetaPrev = theta;
  v = SPEED_FILTER * vRaw + (1 - SPEED_FILTER) * v;
  omega = SPEED_FILTER * wRaw + (1 - SPEED_FILTER) * omega;

  // Shadow: the network runs on the real sensors but does not drive. Its
  // "previous action" input is its own previous output, exactly as if it
  // were driving, so check_shadow.py can reproduce every number.
  if (shadow && mode != NN) { nnAction = runNetwork(); aPrevNN = nnAction; }

  // ---- safety that applies in every driven mode (not while homing: x is
  //      unknown during the search, and outside the soft limit at the stop)
  if (mode != IDLE && mode != HOME && fabsf(x) > X_SOFT_LIMIT) { fault("rail"); return; }
  if ((mode == VEL || mode == VOLT) && millis() - lastCmdMs > CMD_TIMEOUT_MS) {
    vTarget = 0; uTarget = 0;          // no command for 2 s: stop
  }

  switch (mode) {
    case IDLE:
      break;
    case VEL:
      vCmd = vTarget;
      break;
    case VOLT:
      break;
    case HOME:
      homeStep();
      break;
    case SWING:
      if (fabsf(theta) < CATCH_ANGLE) {  // close to upright: hand over to the PID
        mode = PID;
        armed = true;
        pid.reset(vCmd);                  // keep the cart's current speed command
        break;
      }
      aCmd = swing.step(x, v, theta, omega, dt);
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
        aPrevNN = nnAction;
        vCmd = constrain(vCmd + aCmd * dt, -V_MAX, V_MAX);
      }
      break;
  }
}

void sendTelemetry() {
  JsonDocument d;
  d["n"] = seq++;
  d["t"] = micros() * 1e-6;
  d["x"] = x; d["v"] = v; d["th"] = theta; d["w"] = omega;
  d["vc"] = vCmd; d["a"] = aCmd; d["u"] = motor.voltage.q;
  if (shadow || mode == NN) d["nn"] = nnAction;
  d["m"] = MODE_NAMES[mode]; d["arm"] = armed;
  sendJson(d);
}

// ------------------------------------------------------------- setup / loop
void setup() {
  Serial.begin(115200);

  // Start both I2C buses with their pins BEFORE SimpleFOC touches them.
  // (SimpleFOC calls begin() again; on the ESP32 that keeps these settings.)
  Wire.begin(PIN_SDA0, PIN_SCL0, 400000UL);
  Wire1.begin(PIN_SDA1, PIN_SCL1, 400000UL);
  motorEnc.init(&Wire);
  pendEnc.init(&Wire1);

  driver.voltage_power_supply = SUPPLY_VOLTS;
  driver.init();
  motor.linkSensor(&motorEnc);
  motor.linkDriver(&driver);
  motor.torque_controller = TorqueControlType::voltage;
  motor.controller = MotionControlType::velocity;
  motor.voltage_limit = VOLTAGE_LIMIT;
  motor.PID_velocity.P = VEL_P;
  motor.PID_velocity.I = VEL_I;
  motor.PID_velocity.D = 0;
  motor.PID_velocity.output_ramp = VEL_RAMP;
  motor.LPF_velocity.Tf = VEL_TF;
  motor.velocity_limit = V_MAX / PULLEY_RADIUS;
  motor.init();
  motor.initFOC();       // the motor twitches here to find its electrical zero
  motor.disable();

  prefs.begin("cartpole", false);
  pendDown = prefs.getFloat("pendDown", 0.0f);
  motorZero = motor.shaft_angle;

  WiFi.mode(WIFI_STA);
  WiFi.config(IPAddress(STATIC_IP), IPAddress(GATEWAY_IP), IPAddress(SUBNET_MASK));
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  WiFi.setSleep(false);                // no power-save naps: steadier latency
  while (WiFi.status() != WL_CONNECTED) { delay(200); Serial.print("."); }
  Serial.printf("\nIP %s\n", WiFi.localIP().toString().c_str());
  udp.begin(CMD_PORT);
  lastCtrlUs = micros();
}

void loop() {
  // fast: field-oriented control
  // move() must run in every mode: it is also what updates motor.shaft_angle
  // (it does nothing else while the motor is disabled).
  motor.loopFOC();
  motor.move(mode == VOLT ? CART_DIR * uTarget : CART_DIR * vCmd / PULLEY_RADIUS);
  focCount++;

  // 200 Hz: control loop
  uint32_t now = micros();
  const uint32_t period = 1000000UL / CONTROL_HZ;
  if (now - lastCtrlUs >= period) {
    lastCtrlUs += period;
    controlStep(1.0f / CONTROL_HZ);
    if (streamPeriodUs && now - lastStreamUs >= streamPeriodUs) {
      lastStreamUs = now;
      sendTelemetry();
    }
    pollNetwork();
  }

  if (millis() - lastRateMs >= 1000) {
    focRate = focCount; focCount = 0; lastRateMs = millis();
  }
}
