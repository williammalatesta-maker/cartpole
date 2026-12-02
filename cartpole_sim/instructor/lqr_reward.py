"""lqr_reward.py (instructor): the gains an ideal controller would get from the balancing reward
(discounted LQR, no delays or noise). Use it to see what a weight does before training:
    python lqr_reward.py
State [x, v, theta, omega, a_prev], input a (network action, -1..1; accel = A_MAX a).
State [x, v, theta, omega, a_prev], input a (network action, -1..1; accel = A_MAX a)."""
import numpy as np
from scipy.linalg import solve_discrete_are
G, LE, DT, AMAX = 9.81, 0.263, 0.005, 15.0
def gains(w_th=0.5, w_x=0.3, w_v=0.0, w_a=0.05, w_j=0.5, gamma=0.99):
    # continuous: x'=v, v'=AMAX a, th'=w, w'=(G th - AMAX a)/LE   (Euler, 5 ms)
    A = np.eye(5); A[0,1]=DT; A[2,3]=DT; A[3,2]=G/LE*DT; A[4,4]=0
    B = np.zeros((5,1)); B[1,0]=AMAX*DT; B[3,0]=-AMAX/LE*DT; B[4,0]=1
    # cost per step: w_th (th/.2)^2 + w_x (x/.1)^2 + w_v (v/.2)^2 + w_a a^2 + w_j (a - a_prev)^2
    Q = np.diag([w_x/0.01, w_v/0.04, w_th/0.04, 0, w_j]); R = np.array([[w_a + w_j]])
    N = np.zeros((5,1)); N[4,0] = -w_j
    s = np.sqrt(gamma); P = solve_discrete_are(s*A, s*B, Q, R, s=N)
    K = np.linalg.solve(R + gamma*B.T@P@B, gamma*B.T@P@A + N.T)[0]     # a = -K state
    k = -K*AMAX; g = 1/(1 - (-K[4]))                                 # accel per unit; a_prev loop
    kp = -k[2]*g; kd = -k[3]*g                                       # angle loop (sign: lean -> accel)
    return dict(kp=kp, kd=kd, kpx=-k[0]*g/kp, kdx=-k[1]*g/kp)
def show(tag, **kw):
    r = gains(**kw); print(f"{tag:44s} kp {r['kp']:6.1f}  kd {r['kd']:5.2f}  kpx {r['kpx']:+.3f}  kdx {r['kdx']:+.3f}")
if __name__ == "__main__":
    show("current reward, gamma 0.99")
    print(f"{'(network measured)':44s} kp 77-83   kd 10.4-10.6  kpx 0.48-0.58  kdx 0.15-0.17")
    print(f"{'(working PID)':44s} kp 54      kd 6.5   kpx 0.22   kdx 0.22")
