"""
test_motor.py: model verification guide, Part 2, Tests 2-4. Measure the motor and the rail friction.

    python test_motor.py stall --ip 192.168.50.180    Test 2 (real only, needs a scale)
    python test_motor.py coast --sim | --ip ...        Test 3: coast-down
    python test_motor.py steps --sim | --ip ...        Test 4: voltage steps

stall  Holds the cart against a luggage or kitchen scale at 1, 2 and 3 V
       and asks you for each reading. Writes logs/stall.csv and prints G,
       the force per volt.
coast  Gets the cart moving, then switches the motor OFF and logs how it
       slows down. Only the rail friction is acting. Both directions.
steps  Applies fixed voltages (no speed loop) in both directions and logs
       how the cart speeds up and slows down.
Then run fit_motor.py on the coast and steps logs.
"""
import argparse
import csv
import math
import numpy as np
from bench import add_args, make_bench, save_csv, go_to

p = argparse.ArgumentParser()
p.add_argument("test", choices=["stall", "coast", "steps"])
args = add_args(p).parse_args()
bench = make_bench(args)
bench.start(theta=math.pi)          # pendulum hanging still

if args.test == "stall":
    if bench.name == "sim":
        raise SystemExit("stall needs the real cart-pole and a scale")
    go_to(bench, 0.0)
    print("Hook the scale to the cart so it pulls toward +x (the idler end),\n"
          "anchor the scale, and keep the pendulum hanging still.")
    rows = []
    for u in (1.0, 2.0, 3.0):
        input(f"Press Enter to apply {u:.0f} V for 4 s...")
        bench.mode("volt")
        bench.run(4.0, every=lambda t: bench.set_voltage(u))
        bench.mode("idle")
        grams = float(input(f"  scale reading at {u:.0f} V (grams): "))
        rows.append((u, grams * 9.81 / 1000))
    U, F = np.array(rows).T
    G = float(np.sum(U * F) / np.sum(U * U))          # best line through zero
    with open("logs/stall.csv", "w", newline="") as f:
        csv.writer(f).writerows([("u", "force_N")] + rows)
    print(f"G = {G:.3f} N/V   (cartpole.xml: gainprm)")

elif args.test == "coast":
    rows = []
    for sign in (+1, -1):
        go_to(bench, -0.08 * sign)
        bench.mode("vel")
        phase = {"idle": False}

        def coast(t, sign=sign, phase=phase):
            if t < 0.4:
                bench.set_velocity(0.25 * sign)          # get it moving...
            elif not phase["idle"]:
                bench.mode("idle")                       # ...then motor off: coast
                phase["idle"] = True
        # one continuous recording, so there is no gap where the mode changes
        rows += bench.run(1.4, every=coast)
    bench.mode("idle")
    save_csv(rows, f"logs/coast_{bench.name}.csv")

else:  # steps
    rows = []
    for u in (1.0, 2.0, 3.0):
        for sign in (+1, -1):
            go_to(bench, -0.06 * sign)
            # about 90 mm of travel at most, then 0 V (motor on, so it brakes)
            on_time = min(0.3, 0.09 / (0.13 * u))
            phase = {"volt": False}

            def step(t, u=u, sign=sign, on_time=on_time, phase=phase):
                if t < 0.5:
                    bench.set_velocity(0.0)              # settle, held by the speed loop
                    return
                if not phase["volt"]:
                    bench.mode("volt")                   # speed loop off
                    phase["volt"] = True
                bench.set_voltage(sign * u if t < 0.5 + on_time else 0.0)
            # one continuous recording: the fit starts each run from the last
            # row before the voltage, so that row must be in the log
            rows += bench.run(0.5 + on_time + 0.3, every=step)
    bench.mode("idle")
    save_csv(rows, f"logs/motor_steps_{bench.name}.csv")
