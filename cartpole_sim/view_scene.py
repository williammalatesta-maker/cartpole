"""
view_scene.py: open the cart-pole scene in the MuJoCo viewer.

Nothing is driving the cart, so the pendulum starts upright and falls over.
Run with:   python view_scene.py                 (pendulum starts upright)
            python view_scene.py hanging         (pendulum starts hanging down)
            python view_scene.py --model cartpole_template.xml
                                                 (view YOUR model instead of cartpole.xml)

In the viewer:
  * Double-click the pendulum rod, then Ctrl + right-drag to push it.
  * Space pauses, Backspace resets. Tab / Shift+Tab hide the side panels.
  * Right panel, "Joint": watch cart_slide and pend_hinge change.
    "Control": drag the cart_motor slider to move the stepper's target position.
"""
import os
import sys
import time
import mujoco
import mujoco.viewer

args = sys.argv[1:]
model_file = "cartpole.xml"
if "--model" in args:
    model_file = args[args.index("--model") + 1]
    args = [a for a in args if a not in ("--model", model_file)]

# scene.xml includes cartpole.xml; to view another model, swap the include
if model_file == "cartpole.xml":
    model = mujoco.MjModel.from_xml_path("scene.xml")
else:
    scene = open("scene.xml").read().replace('file="cartpole.xml"', f'file="{model_file}"')
    tmp = "_scene_view.xml"                    # written next to scene.xml so paths work
    open(tmp, "w").write(scene)
    try:
        model = mujoco.MjModel.from_xml_path(tmp)
    finally:
        os.remove(tmp)
data = mujoco.MjData(model)

start = args[0] if args else "upright"
if model.nkey > 0 and start in [model.key(i).name for i in range(model.nkey)]:
    mujoco.mj_resetDataKeyframe(model, data, model.key(start).id)
if model.nq >= 2:
    data.qpos[1] += 0.02      # a small nudge so it does not balance forever

with mujoco.viewer.launch_passive(model, data) as viewer:
    # launch_passive ignores the camera settings in the XML, so set them here
    viewer.cam.azimuth = 105
    viewer.cam.elevation = -18
    viewer.cam.distance = 1.1
    viewer.cam.lookat[:] = [0, 0, 0.38]

    # Keep the simulation in step with the wall clock. Physics runs at
    # 1000 steps per second; the screen only needs about 60 updates.
    t0 = time.time()
    while viewer.is_running():
        while data.time < time.time() - t0:
            mujoco.mj_step(model, data)
        viewer.sync()
        time.sleep(1 / 60)
