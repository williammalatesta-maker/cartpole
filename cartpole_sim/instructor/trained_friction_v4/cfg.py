"""Apply experiment variants (env var VARIANT, '+'-joined) on top of v3's settings in cartpole_env."""
import os, cartpole_env as ce, cartpole
V = os.environ.get("VARIANT", "base")
W_OMEGA = 0.0
for p in V.split("+"):
    if p.startswith("omega"):  W_OMEGA = float(p[5:])                     # W*(omega/1 rad/s)^2
    elif p.startswith("jerk"): ce.W_JERK = float(p[4:])
    elif p.startswith("delay"): ce.SENSOR_DELAY_SPREAD = (-0.4, float(p[5:]))
    elif p.startswith("speed"): ce.W_SPEED = float(p[5:])
    elif p.startswith("filt"): cartpole.SPEED_FILTER = float(p[4:])        # firmware SPEED_FILTER
_r = ce.CartPoleBalanceEnv._reward
def _reward(self, s, a):
    return _r(self, s, a) - W_OMEGA * s["omega"] ** 2
ce.CartPoleBalanceEnv._reward = _reward
