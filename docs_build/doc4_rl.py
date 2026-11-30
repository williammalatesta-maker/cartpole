"""Build cartpole_rl_guide.pdf"""
import sys
sys.path.insert(0, "/home/claude/docs_build")
from hs import *
from hs import _eqimg

FG = "/home/claude/docs_build/figs/"
sb = ParagraphStyle("sb", parent=boxtext, leftIndent=12, bulletIndent=1)
s = []
s += [P("Teaching a Network to Balance", title),
      P("A first look at reinforcement learning", subtitle)]
s += [P("Your PID controller balances the pendulum because you worked out the physics "
        "and chose the gains. This guide does it another way: a neural network starts "
        "out knowing nothing, tries thousands of times in simulation, and learns from "
        "every failure. The goal is not just a second cart-pole controller, but a method "
        "you can apply to other control problems."),
      you_need([
          "The student guide (the simulated cart-pole). The PID guide's simulation "
          "sections help for comparison.",
          "Files: " + m("cartpole_env.py") + " (you finish it), " + m("train_policy.py")
          + ", " + m("evaluate_policy.py") + ", " + m("nn_balance.py") + ".",
          "A normal laptop CPU and 10-20 minutes per training run."])]

# ------------------------------------------------------------------ 1
s += [P("1. What is reinforcement learning?", h1),
      P("Think about learning to ride a bike. Nobody hands you the equations; you try, "
        "wobble, fall, and slowly keep more of what kept you up. <b>Reinforcement "
        "learning (RL)</b> works the same way. An <b>agent</b> acts in an "
        "<b>environment</b>, sees what happens, and gets a <b>reward</b> that says how "
        "well it did. Over many attempts it learns which actions lead to more reward."),
      fig(FG + "r_loop_simple.png", W * 0.62,
          "Figure 1. The RL loop. The agent sees the state, picks an action, and the "
          "environment responds with a new state and a reward. Repeat."),
      table([["Term", "Definition"],
             ["Agent", "The learner and decision maker"],
             ["Environment", "Everything the agent acts on and gets feedback from"],
             ["State", "A complete description of the environment at one moment"],
             ["Observation", "The part of the state the agent actually gets to see"],
             ["Action", "What the agent does at each step"],
             ["Reward", "A number after each step: how good that step was"],
             ["Episode", "One attempt, from a start until it ends"],
             ["Return", "The total reward of an episode; the agent tries to maximize it"],
             ["Policy", "The agent's rule for choosing an action from an observation"]],
            [1.3 * inch, W - 1.3 * inch]),
      P("For the cart-pole, the environment is the simulated cart-pole, one step is one "
        "5 ms control period, and an episode lasts until the pendulum falls, the cart "
        "reaches the end of the rail, or time runs out. The next sections work out the "
        "rest: what the agent sees, what it does, how it is rewarded, and what the "
        "policy is.")]

# ------------------------------------------------------------------ 2
s += [P("2. Observations: what the agent sees", h1),
      P("In the student guide (Step 1) you defined four quantities that describe the "
        "cart-pole's motion:"),
      table([["Quantity", "Meaning", "Units"],
             ["<i>x</i>", "Cart position along the rail", "m"],
             ["<i>v</i>", "Cart velocity", "m/s"],
             ["θ", "Pendulum angle from upright", "rad"],
             ["ω", "Pendulum angular velocity", "rad/s"]],
            [0.9 * inch, W - 1.8 * inch, 0.9 * inch]),
      P("These are the core of the observation. It helps to separate two ideas:"),
      *B(["The <b>state space</b> is everything that describes the system: the four "
          "quantities above, but also gravity, every mass and friction, and hidden "
          "things like the motor current and the speed loop's memory.",
          "The <b>observation space</b> is what we choose to hand the agent, picked from "
          "what the real cart-pole can measure."]),
      P("Gravity is a good example of what we leave out. It matters enormously, yet we "
        "never tell the agent about it. We don't need to: its effect shows up in how fast "
        "θ and ω change, and the agent learns that implicitly. The same goes for the "
        "masses and friction. Rules for choosing observations:"),
      *N(["<b>Only what the ESP32 can measure, the way it measures it</b> (encoder steps, "
          "speeds from differences). A network that relies on perfect simulated numbers "
          "fails on real ones.",
          "<b>Enough to decide.</b> The network has no memory, so the observation must "
          "hold everything that matters now. The speed loop takes about 15 ms to catch "
          "up, so the cart is still reacting to earlier commands; we add the agent's "
          "<b>previous action</b> as a fifth observation.",
          "<b>Scaled to about −1..1</b>, so no input drowns out another.",
          "<b>Built identically in the firmware</b>: same order, same scaling."]),
      table([["#", "Observation", "Typical range", "Scale", "Scaled range"],
             ["0", "<i>x</i>", "±0.1 m", "10", "±1"],
             ["1", "<i>v</i>", "±0.5 m/s", "2", "±1"],
             ["2", "θ", "±0.2 rad", "5", "±1"],
             ["3", "ω", "±5 rad/s", "0.2", "±1"],
             ["4", "previous action", "±1", "1", "±1"]],
            [0.35 * inch, 1.6 * inch, 1.3 * inch, 1.0 * inch, W - 4.25 * inch])]

# ------------------------------------------------------------------ 3
s += [P("3. Actions: what the agent does", h1),
      P("The real cart-pole has one thing to control: move the cart left or right, and "
        "how hard. That could be expressed as a motor voltage, a cart speed or a cart "
        "acceleration. We use <b>acceleration</b>, the same output as your PID, so the "
        "firmware treats both controllers the same way and the speed command changes "
        "smoothly. (Voltage would force the network to learn the motor too; a speed "
        "command that jumps would jerk the cart.)"),
      P("The network outputs one number between −1 and 1. Times " + m("A_MAX") + " = "
        "15 m/s² it is the acceleration, which is added up into the speed command each "
        "step:"),
      EQ(r"$v_{\mathrm{cmd}} \leftarrow v_{\mathrm{cmd}} + a\,A_{\mathrm{max}}\,\Delta t"
         r"\qquad(\Delta t = 5\,\mathrm{ms})$")]

# ------------------------------------------------------------------ 4
s += [P("4. Reward: what counts as doing well", h1),
      P("The reward is the only way to tell the agent what you want. The main goal is to "
        "stay up as long as possible, so every step upright earns the most: +1. Below "
        "that come sub-goals, each with a penalty weighted by how much it matters, and "
        "a fall costs a lot and ends the episode:"),
      eqbox([r"$r = 1 - 0.5\left(\dfrac{\theta}{0.2}\right)^2 - 0.3\left(\dfrac{x}{0.1}\right)^2"
             r" - 0.05\,a^2 - 0.5\,(a - a_{\mathrm{prev}})^2$",
             r"$r = -10\quad\mathrm{on\ a\ fall}$"]),
      table([["Term", "Goal", "Weight"],
             ["+1 per step", "Stay up (the main goal)", "1"],
             ["(θ / 0.2 rad)²", "Stay upright, not leaning", "0.5"],
             ["(<i>x</i> / 0.1 m)²", "Stay near the center of the rail", "0.3"],
             ["<i>a</i>²", "Don't use more acceleration than needed", "0.05"],
             ["(<i>a</i> − <i>a</i><sub>prev</sub>)²", "Don't jump around from step to "
              "step (no buzzing)", "0.5"],
             ["fall", "Falling is far worse than any lean", "−10"]],
            [1.6 * inch, W - 2.4 * inch, 0.8 * inch]),
      P("Dividing by 0.2 rad and 0.1 m makes each penalty 1 at the edge of what is "
        "acceptable, so the weights alone say how important each sub-goal is. A balanced "
        "step should still score close to +1, so staying alive always pays."),
      P("<b>The agent will find any shortcut you leave open:</b>"),
      *B(["No position term: it balances while drifting into the end of the rail.",
          "Penalties bigger than +1: every step loses reward, so it learns to fall at once.",
          "No smoothness term: the action flips every 5 ms (Figure 2). Harmless in "
          "simulation; a buzzing motor and a hot driver on the real one."]),
      fig(FG + "r_jerk.png", W,
          "Figure 2. Without the (<i>a</i> − <i>a</i><sub>prev</sub>)² term the network "
          "chattered (orange). With it (blue) it balances just as well, smoothly. The "
          "spike at 2 s is a flick.")]

# ------------------------------------------------------------------ 5
s += [P("5. The policy: a neural network as the controller", h1),
      P("The policy maps an observation to an action. Your PID is a policy too: it takes "
        "the state and returns an acceleration. Here the policy is a small <b>neural "
        "network</b> with exactly the same inputs and output, so it is a drop-in swap "
        "for the PID. That modularity is the point: the cart-pole, the firmware and the "
        "test scripts stay the same, and only the controller changes."),
      fig(FG + "r_net.png", W * 0.62,
          "Figure 3. The policy network: 5 observations in, two hidden layers of 32 "
          "neurons, 1 action out."),
      P("Each neuron multiplies its inputs by weights, adds them up and passes the sum "
        "through a smooth squashing function (tanh). The roughly 1,300 weights start out "
        "random; training adjusts them. Small enough to run on the ESP32 in well under "
        "a millisecond.")]

# ------------------------------------------------------------------ 6
s += [P("6. The training environment", h1),
      P("Formally, the cart-pole is a <b>Markov decision process</b> (MDP): states, "
        "actions, rewards, and a rule for the next state that depends only on the current "
        "state and action, not on the history. That \"only the present\" property is why "
        "the observation must hold everything that matters now (Section 2)."),
      P(m("cartpole_env.py") + " turns the simulated cart-pole into an MDP using "
        "<b>Gymnasium</b>, the standard interface for RL environments. It wraps the same "
        + m("CartPole") + " class as the student guide, so the agent meets the simulated "
        "speed loop, encoder steps and 200 Hz rate. Four functions do the work:"),
      table([["Function", "What it does"],
             [m("reset()"), "Starts an episode: new random physics (Section 7), pendulum "
              "within 3° of upright, cart within 20 mm of center. Returns the first "
              "observation."],
             [m("step(action)"), "Applies the action, runs one 5 ms period, and returns "
              "the observation, the reward, and whether the episode ended."],
             [m("_get_obs()"), "Builds the observation (Section 2). <b>You write it.</b>"],
             [m("_reward()"), "Computes the reward (Section 4). <b>You write it.</b>"]],
            [1.3 * inch, W - 1.3 * inch]),
      P("Episodes start where the real one starts (the firmware arms within 3° of "
        "upright) and stop where it stops: a lean past 0.5 rad or the soft rail limit "
        "ends it as a failure (" + m("terminated") + "); 5 s ends it on time (" +
        m("truncated") + "). The difference matters: after a fall no more reward is "
        "coming, while running out of time is not the agent's fault."),
      exercise("write _get_obs()", [
          "Fill in " + m("_get_obs()") + " using the table in Section 2. Read from the "
          "state dictionary " + m("CartPole.read()") + " returns, never from " +
          m("self.cp.data") + ". Add " + m("self.theta_offset") + " to θ: it is a random "
          "error in the pendulum zero (Section 7), and it belongs in the observation only, "
          "because the error is in the sensor, not in the physics."]),
      exercise("write _reward()", [
          "Fill in " + m("_reward()") + " from Section 4. Then check: with your weights, "
          "what is the reward per step at 0.05 rad lean, 30 mm off center and a steady "
          "action of 0.1? Is it comfortably above 0?"])]

# ------------------------------------------------------------------ 7
s += [P("7. Domain randomization", h1),
      P("The model is close to the real cart-pole, not equal to it. A network trained on "
        "one exact simulation can exploit its quirks. So every " + m("reset()") +
        " changes the physics a little, and the only strategy that works is one that "
        "works for all of them:"),
      table([["Randomized", "Range", "Why"],
             ["Cart mass", "±20%", "Belt, cable and bearings are hard to weigh exactly"],
             ["Pendulum mass and inertia", "±15%", "Test 1 is good but not perfect"],
             ["Rotor inertia (armature)", "±30%", "Least certain number from Test 4"],
             ["Rail friction", "×0.5-1.5", "Temperature, belt tension, dirt"],
             ["Motor strength (<i>G</i>, <i>K</i><sub>e</sub>)", "±15%",
              "Supply sag, motor heating"],
             ["Pivot damping", "×0.5-2", "Tiny and hard to measure"],
             ["Extra delay", "0 or 5 ms", "Timing on the ESP32 is not perfect"],
             ["Pendulum zero error", "±0.3°", "Every zero is slightly different"]],
            [2.0 * inch, 1.0 * inch, W - 3.0 * inch]),
      P("Make the ranges about as wide as you are unsure. Too narrow and the real "
        "cart-pole surprises the network; too wide and no single strategy works."),
      callout([P("<b>Training before the hardware is measured.</b> On the PLACEHOLDER "
                 "model, set " + m("WIDE_RANDOMIZATION = True") + " at the top of " +
                 m("cartpole_env.py") + ": the ranges roughly double and the pendulum's "
                 "inertia varies on its own. In a test run it still passed every check "
                 "(0.54° RMS lean against 0.30°). Use that network to learn; once the "
                 "model is verified, set it back to " + m("False") + " and retrain before "
                 "deploying.", boxtext)], bg=BLUESOFT, edge=BLUE)]

# ------------------------------------------------------------------ 8
s += [P("8. The learning algorithm: PPO", h1),
      P("Now the part that does the learning. During training, the network's output is "
        "the center of a bell curve and the actual action is drawn at random around it, "
        "so the agent tries slightly different things (exploration). The algorithm, "
        "<b>PPO</b> (Proximal Policy Optimization), runs eight cart-poles side by side "
        "for 1024 steps each, finds which variations earned more reward than expected, "
        "and nudges the weights toward them. \"Proximal\" means each nudge is small, so "
        "one bad batch cannot wreck what was learned. A second network, the "
        "<b>critic</b>, learns to predict the coming reward, which is what \"more than "
        "expected\" is measured against. As training goes on the bell curve narrows."),
      P("PPO comes from <b>Stable-Baselines3</b> (SB3), a library of tested RL "
        "algorithms. It grew out of OpenAI's Baselines project, via Stable Baselines. You "
        "don't write PPO yourself; " + m("train_policy.py") + " sets it up:"),
      table([["Setting", "Value", "Meaning"],
             [m("net_arch pi"), "[32, 32]", "The policy network (Figure 3)"],
             [m("net_arch vf"), "[64, 64]", "The critic; only used in training"],
             [m("n_envs") + " × " + m("n_steps"), "8 × 1024", "Steps collected per update"],
             [m("gamma"), "0.99", "How far ahead it cares: about 0.5 s"],
             [m("learning_rate"), "3e-4", "Size of each nudge"],
             [m("TOTAL_STEPS"), "600,000", "About 50 minutes of simulated balancing"]],
            [1.6 * inch, 0.9 * inch, W - 2.5 * inch]),
      code('''python train_policy.py
tensorboard --logdir runs        # second terminal; open http://localhost:6006'''),
      P("Every 20,000 steps it runs 20 test episodes without the randomness and saves the "
        "best network so far as " + m("models/best_model.zip") + "."),
      P("Watching it learn", h2),
      code('''python train_policy.py --watch      # train, and show one of the eight cart-poles
python watch_best.py                # second terminal: the best network so far
python watch_best.py --push         #   ...flicked every 3 s'''),
      P("The training window shows exploration noise, every fall and every reset; the "
        "best-so-far window shows exactly what would go on the ESP32. Leave " +
        m("--watch") + " off for real runs. In one run we measured:"),
      table([["Training steps", "The best-so-far network"],
             ["about 30,000", "Slows the fall, but drives into the end of the rail"],
             ["up to 120,000", "Rarely drops the pendulum; still ends at the rail"],
             ["200,000-250,000", "Lasts the full 5 s near the center, but twitches hard"],
             ["the rest", "Calms down: acceleration commands shrink about 20-fold"]],
            [1.6 * inch, W - 1.6 * inch]),
      fig(FG + "r_curves.png", W,
          "Figure 4. The four TensorBoard curves to watch (5.5 minutes on two CPU cores). "
          "Episode length climbs to its 1000-step maximum; test return flattens near "
          "1000; exploration noise (std) falls steadily; the critic's explained variance "
          "climbs toward 1.")]

# ------------------------------------------------------------------ 9
s += [P("9. How do you know it is done?", h1),
      P("A flat curve says it stopped learning, not that it is good enough. It is done "
        "when the episode length has sat at 1000 for the last 100,000 steps, the test "
        "return has stopped improving near 1000, and " + m("evaluate_policy.py") +
        " passes. That script tries harder conditions than training did:"),
      code('''python evaluate_policy.py

1. survival: 100/100 episodes of 10 s   PASS (target 98+)
2. quality:  RMS lean 0.30 deg   max |x| 22 mm (worst 44)   RMS accel 0.32 m/s^2   PASS
3. pushes:   recovered in 20/20 episodes   PASS (target 18+)
4. export:   largest difference 1.19e-07   PASS'''),
      table([["Check", "What it tests"],
             ["1. Survival", "100 episodes of 10 s (twice training), each with new "
              "random physics"],
             ["2. Quality", "Lean, wander and motor effort; compare with your PID"],
             ["3. Pushes", "A flick every 2 s, which training never did"],
             ["4. Export", "The exported weights match the trained network (deploy guide)"]],
            [1.2 * inch, W - 1.2 * inch]),
      fig(FG + "r_eval.png", W * 0.8,
          "Figure 5. The trained network (blue) and your PID (orange) from the same "
          "start, flicked every 2 s."),
      P("Then watch it and push it, exactly as with " + m("pid_balance.py") + ":"),
      code('''python nn_balance.py                # arrow keys flick the pendulum
python nn_balance.py --push --live  # automatic flicks, with a live plot'''),
      P("Run " + m("pid_balance.py") + " and " + m("nn_balance.py") + " side by side and "
        "flick both the same way: which recovers more calmly?")]

s += [P("10. When training goes wrong", h1),
      table([["Symptom", "Likely cause", "Try"],
             ["Episode length stuck below 100", "Wrong sign or scale in an observation; "
              "or the reward pays for falling", "Print a few observations; check a "
              "balanced step scores above 0"],
             ["Learns, then gets worse", "Updates too big", "Halve the learning rate"],
             ["Never reaches the maximum length", "Randomization too wide",
              "Narrow it, then widen again once it works"],
             ["Passes training, fails check 1", "Too little randomization", "Widen toward "
              "your measurement uncertainty"],
             ["Chattering actions", "No smoothness penalty", "Raise the (<i>a</i> − "
              "<i>a</i><sub>prev</sub>)² weight"],
             ["Drifts to one side", "Position penalty too weak", "Raise its weight"]],
            [1.9 * inch, 2.4 * inch, W - 4.3 * inch]),
      exercise("experiments", [
          "1. Train without ω (replace it with 0). Does it still learn? Why might it?",
          "2. Train with " + m("CartPoleBalanceEnv(randomize=False)") + ", then run " +
          m("evaluate_policy.py") + ". What fails?",
          "3. What is the smallest network that still passes?"])]

s += [P("Further reading", h2),
      *B(["Hugging Face Deep RL Course: a free, hands-on course from the basics up "
          "(huggingface.co/learn/deep-rl-course).",
          "Gymnasium's CartPole environment: the classic version of this problem "
          "(gymnasium.farama.org/environments/classic_control/cart_pole).",
          "Stable-Baselines3 documentation (stable-baselines3.readthedocs.io).",
          "OpenAI Spinning Up: how PPO and other algorithms work inside, with code "
          "(spinningup.openai.com)."]),
      callout([P("<b>Summary</b>", boxtext)] + B([
          "RL learns by trial and error: agent, environment, observation, action, "
          "reward.",
          "Observations: the four motion quantities plus the last action, from what the "
          "ESP32 measures. Gravity and masses are learned implicitly.",
          "Action: one acceleration, the same interface as the PID, so the network is a "
          "drop-in controller.",
          "Reward: staying up earns the most; weighted penalties shape how; a fall costs "
          "the most.",
          "PPO (from Stable-Baselines3) adjusts the network. It is done when the curves "
          "are flat at the top and " + m("evaluate_policy.py") + " passes."], sb))]

build("/home/claude/docs_build/cartpole_rl_guide.pdf", "Teaching a Network to Balance", s)
print("built")
