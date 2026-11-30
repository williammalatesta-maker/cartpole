// config.h: every number the cart-pole firmware needs, in one place.
// Values marked "= cartpole.py" must match the simulation, or the
// simulation stops predicting what the real cart-pole will do.
#pragma once

// ---------------- WiFi ----------------
#define WIFI_SSID      "your-ssid"
#define WIFI_PASSWORD  "your-password"
#define STATIC_IP      192, 168, 50, 180
#define GATEWAY_IP     192, 168, 50, 1
#define SUBNET_MASK    255, 255, 255, 0
#define CMD_PORT       9000          // PC -> cart-pole commands
#define REPLY_PORT     9001          // cart-pole -> PC replies and telemetry

// ---------------- Pins: set these to YOUR wiring ----------------
// SimpleFOC Mini (or any 3-PWM driver)
#define PIN_IN1        25
#define PIN_IN2        26
#define PIN_IN3        27
#define PIN_EN         14
// AS5600 on the MOTOR (I2C bus 0)
#define PIN_SDA0       21
#define PIN_SCL0       22
// AS5600 on the PENDULUM shaft (I2C bus 1). Both AS5600s have the fixed
// address 0x36, so they cannot share a bus.
#define PIN_SDA1       33
#define PIN_SCL1       32

// ---------------- Motor and driver ----------------
#define POLE_PAIRS     7             // 2804: 14 magnets / 2
#define SUPPLY_VOLTS   12.0f
#define VOLTAGE_LIMIT  6.0f          // = ctrlrange in cartpole.xml

// SimpleFOC velocity loop (motor units: rad/s in, volts out)  = cartpole.py
#define VEL_P          0.10f
#define VEL_I          3.0f
#define VEL_RAMP       1000.0f       // V/s
#define VEL_TF         0.005f        // s

// ---------------- Mechanics ----------------
#define PULLEY_RADIUS  0.00637f      // m        = cartpole.py PULLEY_RADIUS
#define CART_DIR       (+1)          // flip to -1 if +v moves the cart toward the MOTOR
#define PEND_DIR       (+1)          // flip to -1 if tipping toward +x reads negative
#define X_SOFT_LIMIT   0.10f         // m        = cartpole.py X_SOFT_LIMIT

// ---------------- Outer control loop ----------------
#define CONTROL_HZ     200           //          = cartpole.py CONTROL_HZ
#define SPEED_FILTER   0.3f          //          = cartpole.py SPEED_FILTER
#define V_MAX          0.8f          // m/s, largest speed command
#define CMD_TIMEOUT_MS 2000          // stop if no "v" or "u" command for this long

// Homing ({"cmd":"home"}): find the motor-end stop by stalling gently against it
#define HOME_SPEED       0.03f       // m/s toward the motor end
#define HOME_VOLT        1.5f        // V: voltage limit while homing (about 2 N of force)
#define HOME_STALL_SPEED 0.005f      // m/s: slower than this counts as stopped...
#define HOME_STALL_MS    200         // ...for this long: the cart is at the end stop
#define HOME_GRACE_MS    400         // ignore the first moments while it starts moving
#define HOME_TIMEOUT_MS  12000       // give up (fault) if no stop is found
#define HOME_END_X       0.12f       // m from rail center to the motor-end stop. PLACEHOLDER:
                                     // model verification guide 1.2 (= minus the x reading there)

// Swing-up challenge (mode "swing")
#define CATCH_ANGLE    0.15f         // rad: swing-up hands over to the PID inside this

// Balance safety
#define ARM_ANGLE      0.05f         // rad (~3 deg): controller takes over inside this
#define FALL_ANGLE     0.50f         // rad (~29 deg): give up and stop beyond this
