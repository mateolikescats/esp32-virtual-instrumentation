"""Simulacion de los dos lazos PID con plantas de primer orden con retardo.
Los parametros de planta son SUPUESTOS de diseno: se reemplazan con el ensayo escalon."""
import numpy as np

def pid_loop(plant, y0, ref, Ts, T, Kp, Ki, Kd, umin, umax, meas=lambda y, k: y, Nf=5.0, delay=0):
    """PID paralelo discreto: derivada sobre la medicion con filtro y anti-windup por integracion condicional."""
    n = int(T/Ts); t = np.arange(n)*Ts
    y = y0; I = 0.0; D = 0.0; ym_prev = meas(y0, -1)
    ybuf = [y0]*(delay+1)
    out = dict(t=t, y=np.zeros(n), ym=np.zeros(n), u=np.zeros(n), r=np.zeros(n), e=np.zeros(n))
    Tf = (Kd/Kp/Nf) if Kd > 0 else 0.0
    for k in range(n):
        ybuf.append(y); ybuf.pop(0)
        ym = meas(ybuf[0], k); r = ref(t[k]); e = r-ym
        dy = (ym-ym_prev)/Ts; ym_prev = ym
        D = (Tf*D + Kd*Ts*(-dy))/(Tf+Ts) if Kd > 0 else 0.0
        un = Kp*e + I + D
        u = np.clip(un, umin, umax)
        if un == u or e*(un-u) < 0: I += Ki*e*Ts
        out['y'][k], out['ym'][k], out['u'][k], out['r'][k], out['e'][k] = y, ym, u, r, e
        y = plant(y, u, Ts)
    return out

def metrics(o, t0, t1, y0, r, band):
    m = (o['t'] >= t0) & (o['t'] < t1); t = o['t'][m]-t0; y = o['y'][m]
    Mp = max(0.0, (y.max()-r)/abs(r-y0)*100) if r > y0 else max(0.0, (r-y.min())/abs(r-y0)*100)
    out = np.where(np.abs(y-r) > band)[0]
    ts = t[out[-1]+1] if len(out) and out[-1]+1 < len(t) else (0.0 if not len(out) else float('nan'))
    ess = np.abs(r-o['y'][m][-len(y)//5:].mean())
    return dict(Mp=Mp, ts=ts, ess=ess)

# --- Planta termica (supuesta) ---
Tamb, Rth, Cth, PR100 = 22.0, 50.0, 3.0, 2.40   # C, K/W, J/K, W (PR100 simulado en LTspice)
tauT = Rth*Cth; KT = Rth*PR100/100; thT = 10.0; TsT = 1.0; DmaxT = 40.0
def plantT(T, u, Ts):
    return T + Ts*((Tamb-T)/tauT + (u/100*PR100)/Cth)
rT = lambda t: 33.0 if t < 900 else 35.0

# --- Planta del motor N20 de 3 V y 750 RPM con VM = 3 V (supuesta) ---
KM, D0, tauM, thM, TsM = 750/90, 10.0, 0.02, 0.075, 0.05   # RPM/%, %, s, s, s
Ncuentas = 280                                              # 4*7*10, se confirma midiendo
class Motor:
    def __init__(s): s.w = 0.0; s.rem = 0.0
    def __call__(s, w, u, Ts):
        target = KM*max(0.0, u-D0)
        for _ in range(50): s.w += (Ts/50)*(target-s.w)/tauM
        return s.w
def measM(rng):
    def f(y, k):
        c = y/60*Ncuentas*TsM + rng.uniform(-0.5, 0.5)     # cuentas en la ventana
        return np.round(c)*60/(Ncuentas*TsM)
    return f
rM = lambda t: 400.0 if t < 2.5 else 200.0

def simc(K, tau, th, tc):
    Kc = tau/(K*(tc+th)); Ti = min(tau, 4*(tc+th)); return Kc, Kc/Ti, Kc*th/2

gT = simc(KT, tauT, thT, 20.0); gM = simc(KM, tauM, thM, 0.15)

def rise(o, t0, t1, y0, r):
    m = (o['t'] >= t0) & (o['t'] < t1); t = o['t'][m]-t0; y = o['y'][m]
    return t[np.argmax(y >= y0+.9*(r-y0))]-t[np.argmax(y >= y0+.1*(r-y0))]

def run_all(seed=1):
    rng = np.random.default_rng(seed)
    mT = lambda y, k: y + rng.normal(0, 0.03)
    res = {}
    for nm, (kp, ki, kd) in dict(P=(gT[0], 0, 0), PI=(gT[0], gT[1], 0), PID=(gT[0], gT[1], gT[2])).items():
        res['T', nm] = pid_loop(plantT, Tamb, rT, TsT, 1800, kp, ki, kd, 0, DmaxT, mT, delay=int(thT/TsT))
    for nm, (kp, ki, kd) in dict(P=(gM[0], 0, 0), PI=(gM[0], gM[1], 0), PID=(gM[0], gM[1], gM[2])).items():
        res['M', nm] = pid_loop(Motor(), 0.0, rM, TsM, 5.0, kp, ki, kd, 0, 100, measM(rng), delay=1)
    return res

if __name__ == '__main__':
    print('KT', KT, 'tauT', tauT, 'gT', gT); print('gM', gM, 'dRPM', 60/(Ncuentas*TsM))
    R = run_all()
    for nm in 'P PI PID'.split():
        print('T', nm, metrics(R['T', nm], 0, 900, Tamb, 33.0, 0.5), 'u_ss', R['T', nm]['u'][800:890].mean())
        print('M', nm, metrics(R['M', nm], 0, 2.5, 0.0, 400.0, 10.0), 'u_ss', R['M', nm]['u'][30:50].mean())
        print('M2', nm, metrics(R['M', nm], 2.5, 5, 400.0, 200.0, 10.0))
