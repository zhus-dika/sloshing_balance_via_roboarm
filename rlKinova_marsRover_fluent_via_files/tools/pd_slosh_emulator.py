"""Fast emulator of the arm + slosh surrogate v2 for tuning T / TS without Simulink (22.12.2026).

What it is
  Linear arm dynamics (J2, J3, J6, J7) identified from differences between Simulink runs on the same route
  (22 runs of 21.12.2026: S, H, T, TS, M29-S agents 70/100/150 on surrogate v2). Rover motion comes from one
  recorded run (the reference), so any controller can be replayed on that route in about 0.1 s.
  Slosh: the equation of sloshEMMStep.m, answer to the pose of tick k at k+2, loads off (as in the runs).
Checked against Simulink (reference T run -> other run): H and S on 3560, TS on 984, 3443, 3023, 3560:
  RMS(A) over 3-10 s within 5 %, last crossing of 0.19 mm within 0.3 s, mean tilt within 0.01 deg.
Limits: surrogate v2 only, one start protocol (S1), gains far outside the checked range need a Simulink run.
Use
  O, u = load_eval('case_01_984_T/eval.mat')          # reference run: observations 1001 x 35, actions 1000 x 4
  o = emulate(O, u, TS(kv=(-4, -2), kx=(0, -30), ff=(2.5, 1)))
  print(score(o))
Control law (rebuilt from the recorded commands, error < 0.05 % of the limit):
  s = second-order filter (2 x tau) of  dq - sin(tilt error),  r = s - clip(Kv*v_COM + Kx*(COM - COM_eq), +-lim)
  tau = Kp*(r - dq) - Kd*qd + FF*s   for J6 (x axis) and J7 (y axis);  J2, J3: tau = -Kp*dq - Kd*qd
"""
import numpy as np
L, W, h, H, g0, Ts = 0.1, 0.07, 0.068, 0.1, 3.71, 0.01
MAXT = np.array([0.5, 0.1, 0.45, 0.25]); Q0 = np.array([0.34906585, 0.0, -1.13446401, -1.57079633])
KP = np.array([50, 10, 5, 1.0]); KD = np.array([0.5, 2, 0.25, 0.05])
P_V2 = np.array([1.681, 2.010, 0.014, 0.020, 0.0185, 0.0265, 0.369, 0.2644])   # f, zeta, lever, mass share (x, y)
BETA = 1 - np.exp(-1/3)          # 30-ms smoothing of a_eff
# z = [dq; dqd] relative to the reference run, dtau in N m:  z(k+1) = A z(k) + B0 dtau(k) + B1 dtau(k-1)
A = np.array([
    [0.99808856, -0.00010923162, 0.00038883833, 2.900345e-05, 0.009274683, -1.5210825e-05, 0.00016164984, 4.8196632e-06],
    [-8.488743e-05, 0.99856083, 3.7181897e-07, -0.0002016322, -2.19195e-05, 0.0096555962, -1.612804e-07, -3.6565919e-05],
    [0.0029917523, 0.000358384, 0.9984199, -7.7233704e-05, 0.0011008997, 9.6887794e-05, 0.0093334545, -1.3723725e-05],
    [0.00013441545, -0.0052263535, -0.00015104123, 0.99183068, 6.0356164e-05, -0.0012202809, -2.4909336e-05, 0.0085941059],
    [-0.35098171, -0.01622684, 0.072633538, 0.0034135419, 0.86476089, -0.0016278108, 0.030217861, 0.00056504838],
    [-0.014603317, -0.26233612, 0.00010897228, -0.038797288, -0.0035598615, 0.93659377, -4.4346993e-06, -0.0069792583],
    [0.58757493, 0.054769785, -0.29938032, -0.009735124, 0.22110452, 0.012032359, 0.8753458, -0.0018269402],
    [0.028507855, -0.80131109, -0.018701535, -1.5695026, 0.012058464, -0.20111183, -0.0021243984, 0.72804829]])
B0 = np.array([
    [2.8516418e-05, 1.7570494e-05, -5.6787086e-05, -1.6827052e-05],
    [-6.2703859e-06, 5.0468749e-05, -8.3063508e-06, 8.4121646e-05],
    [-7.3839676e-05, -3.3443672e-05, 0.00020724311, 7.3885794e-05],
    [-6.9748018e-05, 0.00077383675, -0.00018604776, 0.0028553995],
    [0.0069571587, 0.0036608052, -0.014830132, -0.0024855989],
    [-0.0013492876, 0.01274826, -0.0018697406, 0.021957118],
    [-0.015711482, -0.0060226121, 0.055309823, 0.010301199],
    [-0.011620192, 0.15587007, -0.034703088, 0.7883829]])
B1 = np.array([
    [6.3996311e-05, -1.0768953e-05, -0.00010018848, -1.4133908e-05],
    [8.5409254e-06, 7.5738585e-05, 7.5177308e-06, 0.00013569907],
    [-6.9665124e-05, 7.3116937e-06, 0.00043734762, 9.8549157e-06],
    [5.3849209e-05, -0.0002945164, 0.00022781356, 0.0060453909],
    [0.010021823, -0.0027684223, -0.014660009, -0.0012824953],
    [0.0017378251, 0.010296021, 0.0017735924, 0.02045224],
    [-0.012451598, 0.0023471964, 0.067388228, 0.00083458066],
    [0.0089882721, -0.081221789, 0.04015986, 0.92532706]])
JW = np.array([
    [-0.02045301, -0.35430761, -0.00068866465, -1.0016794],
    [0.98988567, 0.051918734, 0.99004161, -0.0019077203],
    [0.054255001, -0.92537037, 0.016178049, -0.00012319262]])    # rotation of the tank, vessel axes, rad per rad
JV = np.array([
    [0.12662987, -0.020433457, 0.0045638803, 0.00046921163],
    [0.033700761, -0.56073246, 0.006555676, 0.003984476],
    [-0.64665944, 0.0015373292, -0.37693119, -0.0016557625]])    # velocity of the tank bottom, m/s per rad/s
JVQ = np.array([
    [0.0032706433, 0.0042957428, -0.0016191978, 0.00088160648],
    [0.0044144572, -0.0035313714, 0.0021143056, 6.6217275e-05],
    [-0.0024478914, -0.0043366221, -0.0011034875, -0.00098159232]])


def load_eval(path):
    import scipy.io as sio
    m = sio.loadmat(path, squeeze_me=True)
    return m['O'], (m['u'] if 'u' in m else m['O'][1:, 31:35])


def split(O):
    q = np.column_stack([np.arctan2(O[:, 3*j], O[:, 3*j+1]) for j in range(4)])
    qd = 10*np.column_stack([O[:, 3*j+2] for j in range(4)])
    return dict(q=q, qd=qd, com=O[:, 12:14]*[L/2, W/2], dcom=O[:, 15:17]*0.2, w=O[:, 18:21]*2, v=O[:, 21:24]*0.6, ae=O[:, 24:27]*10, g=O[:, 28:31])


def rot(v):
    t = np.linalg.norm(v)
    if t < 1e-12: return np.eye(3)
    k = v/t; K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(t)*K + (1 - np.cos(t))*K@K


def slosh(s, gA, al, P, n=2):
    wx, wy = 2*np.pi*P[0], 2*np.pi*P[1]; gz = max(abs(gA[2]), 0.1*g0); sc = gz/g0
    xe, ye = L**2/(12*h)*gA[0]/gz, W**2/(12*h)*gA[1]/gz; fx, fy = -P[6]*P[4]*al[1], P[7]*P[5]*al[0]
    f = lambda q: np.array([q[1], -2*P[2]*wx*q[1] - wx**2*sc*(q[0]-xe) + fx, q[3], -2*P[3]*wy*q[3] - wy**2*sc*(q[2]-ye) + fy])
    dt = Ts/n
    for _ in range(n):
        a = f(s); b = f(s + dt/2*a); c = f(s + dt/2*b); d = f(s + dt*c); s = s + dt/6*(a + 2*b + 2*c + d)
    return s


class TS:
    """T with kv = kx = 0; H with tilt = 0. kv: rad per m/s, kx: rad per m, lim: deg, ff: N m/rad (spring stiffness 2.5 and 1)."""
    def __init__(self, kv=(0, 0), kx=(0, 0), ff=(0, 1), lim=1.0, tilt=1, tau=0.5):
        self.kv, self.kx, self.ff, self.lim, self.tilt, self.b, self.s = np.array(kv), np.array(kx), ff, np.radians(lim), tilt, Ts/(tau + Ts), np.zeros((2, 2))
    def __call__(self, k, q, qd, ae, com, dcom):
        dq = q - Q0; e = ae[:2]/np.linalg.norm(ae); az = abs(ae[2]); dev = com - np.array([L**2, W**2])/(12*h)*ae[:2]/az
        t = self.tilt*(dq[2:] - e); self.s[0] += self.b*(t - self.s[0]); self.s[1] += self.b*(self.s[0] - self.s[1])
        r = self.s[1] - np.clip(self.kv*dcom + self.kx*dev, -self.lim, self.lim)
        tq = -KP*dq - KD*qd; tq[2:] = KP[2:]*(r - dq[2:]) - KD[2:]*qd[2:] + np.array(self.ff)*self.s[1]
        return np.clip(tq/MAXT, -1, 1)


def springs(k, *a): return np.zeros(4)


def emulate(O, u, ctrl, P=P_V2):
    r = split(O); N = len(O); z = np.zeros(8); dp = np.zeros(4); ae = r['ae'][0].copy()
    com = np.zeros((N+3, 2)); dcom = np.zeros((N+3, 2)); com[:3], dcom[:3] = r['com'][:3], r['dcom'][:3]
    s = np.array([com[2, 0], dcom[2, 0], com[2, 1], dcom[2, 1]]); AE = np.zeros((N, 3)); U = np.zeros((N-1, 4))
    for k in range(N):
        R = rot(JW@z[:4]).T; g = R@r['g'][k]; w = R@r['w'][k] + JW@z[4:]; v = R@r['v'][k] + JV@z[4:] + JVQ@z[:4]
        if k:
            wb = (w + wp)/2; gA = g0*g - ((v - vp)/Ts + np.cross(wb, vp)); al = (w - wp)/Ts + np.cross(wb, wp)
            ae = ae + BETA*(gA - ae); s = slosh(s, gA, al, P); com[k+2] = s[0], s[2]; dcom[k+2] = s[1], s[3]
        AE[k] = ae; wp, vp = w, v
        if k < N-1:
            U[k] = ctrl(k, r['q'][k] + z[:4], r['qd'][k] + z[4:], ae, com[k], dcom[k])
            d = (U[k] - u[k])*MAXT; z = A@z + B0@d + B1@dp; dp = d
    com, dcom, az = com[:N], dcom[:N], np.abs(AE[:, 2])
    dev = com - np.array([L**2, W**2])/(12*h)*AE[:, :2]/az[:, None]; rate = dcom/(2*np.pi*np.array([1.69, 2.05]))
    return dict(A=1e3*np.sqrt((dev**2 + rate**2).sum(1)), tilt=np.degrees(np.arctan(np.hypot(AE[:, 0], AE[:, 1])/az)), u=U, com=com, dcom=dcom, ae=AE)


def score(o):
    A = o['A'][1:]; i = np.where(A >= 0.19)[0]
    return dict(rms_mm=float(np.sqrt(np.mean(A[300:]**2))), below019_s=0.01 if len(i) == 0 else (float('nan') if i[-1] == len(A)-1 else (i[-1]+2)*0.01),
                tilt_deg=float(o['tilt'][301:].mean()), J6_peak_pct=float(100*np.abs(o['u'][:, 2]).max()), J7_peak_pct=float(100*np.abs(o['u'][:, 3]).max()))


if __name__ == '__main__':
    import sys
    O, u = load_eval(sys.argv[1])
    for name, c in (('springs', springs), ('H', TS(tilt=0, ff=(0, 0))), ('T, FF on J7', TS()), ('T, FF on J6 and J7', TS(ff=(2.5, 1))),
                    ('TS Kv -0.5, FF on J7', TS(kv=(-.5, -.5))), ('TS Kv -4/-2, Kx 0/-30, FF on J6 and J7', TS(kv=(-4, -2), kx=(0, -30), ff=(2.5, 1)))):
        print(f'{name:42s}', {k: round(v, 4) for k, v in score(emulate(O, u, c)).items()})
