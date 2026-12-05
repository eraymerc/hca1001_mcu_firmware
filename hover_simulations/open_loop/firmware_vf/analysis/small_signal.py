# Averaged dq model of the firmware V/f at 1500 rpm: steady state and eigenvalues of the
# linearised drive (id, iq, ωm, δ), without and with a fundamental dead-time model
# v_dt = −(4/π)·9.3 V·i/|i|. "ok 4" rows did not converge (no equilibrium found). python3 small_signal.py
import numpy as np
from scipy.optimize import fsolve
Rs,Ld,Lq,psi,p,J,B=3.1,15.7e-3,19.7e-3,0.099,4,1.4e-3,5e-5
KVF,VB=0.0955,0.5
def f(x,we,V,TL,Vdt):
    id_,iq,wm,d=x
    vd=-V*np.sin(d); vq=V*np.cos(d)
    I=np.hypot(id_,iq)+1e-9
    vd-=Vdt*id_/I; vq-=Vdt*iq/I
    did=(vd-Rs*id_+p*wm*Lq*iq)/Ld
    diq=(vq-Rs*iq-p*wm*Ld*id_-p*wm*psi)/Lq
    Te=1.5*p*(psi*iq+(Ld-Lq)*id_*iq)
    dwm=(Te-TL-B*wm)/J
    dd=we-p*wm
    return np.array([did,diq,dwm,dd])
for rpm in (1500,):
  wm=rpm*np.pi/30; we=p*wm; V=KVF*we+VB
  for TL in (0,1,2,3,3.5):
    for Vdt in (0,4/np.pi*9.3):
      g=[-1,TL/0.594+0.1,wm,0.5]
      sol,info,ier,msg=fsolve(lambda x:f(x,we,V,TL,Vdt)[:3].tolist()+[0] if False else [*f(x,we,V,TL,Vdt)[:3], x[2]-wm],g,full_output=1)
      x=sol
      # Jacobian
      Jm=np.zeros((4,4)); h=1e-6
      for k in range(4):
        e=np.zeros(4); e[k]=h
        Jm[:,k]=(f(x+e,we,V,TL,Vdt)-f(x-e,we,V,TL,Vdt))/(2*h)
      ev=np.linalg.eigvals(Jm)
      I=np.hypot(x[0],x[1])
      print(f"rpm {rpm} TL {TL} Vdt {Vdt:5.2f} V {V:.2f} ok {ier} id {x[0]:.3f} iq {x[1]:.3f} |I| {I:.3f} delta {np.degrees(x[3]):.1f}  Pcu {1.5*Rs*I*I:.1f} W")
      print("   eig:", np.round(ev,2), " osc Hz:", np.round(np.abs(ev.imag)/2/np.pi,2))
