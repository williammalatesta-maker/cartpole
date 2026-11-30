# Archived: BLDC (SimpleFOC) version

The cart-pole first used a 2804 gimbal BLDC motor with an AS5600 on its shaft,
driven by SimpleFOC in voltage-torque mode with SimpleFOC's PI speed loop. The
course now uses a NEMA 17 stepper with a TMC2209 driver, so these files are kept
only as a starting point for a future BLDC version:

- `cartpole.xml`: motor modeled as force = G (Uq - Ke v) (a MuJoCo `<general>`
  actuator with an affine bias), armature for the rotor.
- `cartpole.py`: emulates SimpleFOC's velocity loop (PI + low-pass filter) at 1 kHz
  with the firmware's gains, and both 12-bit encoders.
- `test_motor.py`, `fit_motor.py`: stall force, coast-down and voltage-step tests,
  fitted by replaying the logs in the simulation.
- `fake_cartpole.py`, `real_cartpole.py`: the matching PC-side scripts (with the
  "volt" mode).
- `firmware/`: the SimpleFOC firmware (ESP32, two I2C buses for two AS5600s).

These files predate the side-by-side rail geometry and the current guides, and are
not maintained. Copy them into a separate folder to use them; they will not run
from here.
