"""Score networks: slow sway and 5-20 Hz jitter at stiff friction 3e-4, and the push test."""
import sys, re, numpy as np
models = sys.argv[1:]
x0 = open('cartpole.xml').read()
open('cartpole.xml','w').write(re.sub(r'frictionloss="[0-9.e-]+"', 'frictionloss="3e-04"', x0, count=0) if 'solreffriction' in x0
                               else x0.replace('frictionloss="7.23e-05"', 'frictionloss="3e-04" solreffriction="0.002 1"'))
try:
    from stable_baselines3 import PPO
    from cartpole_env import CartPoleBalanceEnv, ARM_ANGLE, A_MAX
    from evaluate_policy import run_episode
    for path in models:
        m = PPO.load(path, device='cpu'); act = lambda o: float(m.predict(o, deterministic=True)[0][0])
        sw, hf = [], []
        for seed in range(2):
            env = CartPoleBalanceEnv(randomize=False, pushes=False, start_angle=ARM_ANGLE)
            o,_ = env.reset(seed=seed); env.max_steps = 4000; xs=[]; acc=[]; fell=False
            for k in range(4000):
                a = act(o); o,r,fell,tr,_ = env.step(np.array([a],dtype=np.float32))
                xs.append(env.cp.state['x']*1000); acc.append(a*A_MAX)
                if fell or tr: break
            if fell: sw.append(99); hf.append(99); continue
            x=np.array(xs[1200:]); sw.append(x.std())
            A=np.fft.rfft(np.array(acc[1200:])-np.mean(acc[1200:])); f=np.fft.rfftfreq(len(x),0.005)
            hf.append(np.sqrt(2*np.sum(np.abs(A[(f>=5)&(f<20)])**2))/len(x))
        env = CartPoleBalanceEnv(randomize=True, pushes=False, start_angle=ARM_ANGLE)
        rec = sum(run_episode(env, act, seed=2000+i, push_every=2.0)[1] for i in range(10))
        import network_gains as ng, export_policy as ep, io, contextlib
        with contextlib.redirect_stdout(io.StringIO()):
            ep.main(path)
        g = ng.network_gains("policy_weights.npz")
        print(f"{path:30s} kp {g['kp']:5.1f} kd {g['kd']:5.2f} kpx {g['kpx']:.2f} kdx {g['kdx']:.2f} |", end=" ")
        print(f"sway {np.mean(sw):5.1f} mm   jitter 5-20 Hz {np.mean(hf):.2f} m/s^2   pushes {rec}/10", flush=True)
finally:
    open('cartpole.xml','w').write(x0)
