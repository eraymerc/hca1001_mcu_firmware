# Static pull-out torque of the firmware V/f law (V = 0.0955·ωe + 0.5) vs speed, without and
# with the fundamental dead-time model. Below ~500 rpm the dead-time model (constant 11.84 V
# against the current) is too crude: no torque at all. python3 pullout.py
import numpy as np
from scipy.optimize import fsolve
Rs,Ld,Lq,psi,p,J,B=3.1,15.7e-3,19.7e-3,0.099,4,1.4e-3,5e-5
KVF,VB=0.0955,0.5
def currents(we,V,d,Vdt):
    def g(i):
        id_,iq=i; I=np.hypot(id_,iq)+1e-9
        vd=-V*np.sin(d)-Vdt*id_/I; vq=V*np.cos(d)-Vdt*iq/I
        return [vd-Rs*id_+we*Lq*iq, vq-Rs*iq-we*Ld*id_-we*psi]
    A=np.array([[Rs,-we*Lq],[we*Ld,Rs]])
    i0=np.linalg.solve(A,[-V*np.sin(d),V*np.cos(d)-we*psi])
    s,info,ier,m=fsolve(g,i0,full_output=1)
    return s,ier
for rpm in (50,100,200,300,500,1000,1500,2000,3000):
  wm=rpm*np.pi/30; we=p*wm; V=KVF*we+VB
  for Vdt in (0,4/np.pi*9.3):
    best=(-1e9,0,0)
    for d in np.radians(np.arange(0,180,0.25)):
      (id_,iq),ier=currents(we,V,d,Vdt)
      if ier!=1: continue
      Te=1.5*p*(psi*iq+(Ld-Lq)*id_*iq)
      if Te>best[0]: best=(Te,np.degrees(d),np.hypot(id_,iq))
    print(f"{rpm} rpm V={V:.1f} Vdt={Vdt:.2f}: Tmax={best[0]:.3f} N.m at delta={best[1]:.1f} deg |I|={best[2]:.2f} A  (load at speed incl B: 3+{B*wm:.4f})")

# Phase-voltage amplitude V (at 1500 rpm) at which the static pull-out torque reaches 3 N·m + B·ω
wm = 1500 * np.pi / 30; we = p * wm; need = 3.0 + B * wm
for Vdt in (0, 4 / np.pi * 9.3):
    for V in np.arange(60.0, 140.0, 0.5):
        best = -1e9
        for d in np.radians(np.arange(0, 180, 0.5)):
            (id_, iq), ier = currents(we, V, d, Vdt)
            if ier == 1:
                best = max(best, 1.5 * p * (psi * iq + (Ld - Lq) * id_ * iq))
        if best >= need:
            print(f"1500 rpm, 3 N.m: static pull-out reached at V = {V:.1f} V (Vdt = {Vdt:.2f} V); firmware V = {KVF * we + VB:.1f} V")
            break
