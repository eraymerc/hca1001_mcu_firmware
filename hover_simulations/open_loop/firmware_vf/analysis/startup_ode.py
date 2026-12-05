# Averaged dq model of the firmware start-up (two-step alignment + linear ramp), optional
# smoothed per-phase dead time (9.3 V·tanh(i/0.1 A)). Used to choose the deck-A ramp rate:
#   python3 startup_ode.py 400 1500   (ramp rates in rpm/s; prints end speed and first slip)
import numpy as np, sys
from scipy.integrate import solve_ivp
Rs,Ld,Lq,psi,p,J,B=3.1,15.7e-3,19.7e-3,0.099,4,1.4e-3,5e-5
KVF,VB,VAL=0.0955,0.5,10.0
VLEG=9.3; I0=0.1
def run(T1,T2,R,rpm_ref,TL,t_load,t_rise,t_end,vdt=True,theta0=0.0):
    TA=T1+T2
    def cmd(t):
        if t<T1: return np.array([VAL,0.0]),-np.pi/2,0
        if t<TA: return np.array([VAL,0.0]),0.0,0
        tr=t-TA; s=min(R*tr,rpm_ref)
        # theta = integral of p*s*pi/30
        if R*tr<rpm_ref: th=p*np.pi/30*R*tr**2/2
        else:
            tr1=rpm_ref/R; th=p*np.pi/30*(R*tr1**2/2+rpm_ref*(tr-tr1))
        we=p*s*np.pi/30; V=min(KVF*we+VB,300)
        return np.array([0.0,V]),th,s
    def load(t):
        if t<t_load: return 0.0
        x=(t-t_load)/t_rise
        return TL if x>=1 else TL*0.5*(1-np.cos(np.pi*x))
    def f(t,y):
        id_,iq,wm,th=y
        vdq,thc,_=cmd(t)
        c,s=np.cos(thc),np.sin(thc)
        va=vdq[0]*c-vdq[1]*s; vb=vdq[0]*s+vdq[1]*c   # alpha beta
        # rotor frame
        cr,sr=np.cos(th),np.sin(th)
        vd= va*cr+vb*sr; vq=-va*sr+vb*cr
        if vdt:
            ial=id_*cr-iq*sr; ibe=id_*sr+iq*cr
            ia=ial; ib=-0.5*ial+np.sqrt(3)/2*ibe; ic=-0.5*ial-np.sqrt(3)/2*ibe
            e=-VLEG*np.tanh(np.array([ia,ib,ic])/I0); e-=e.mean()
            eal=e[0]; ebe=(e[1]-e[2])/np.sqrt(3)
            vd+=eal*cr+ebe*sr; vq+=-eal*sr+ebe*cr
        we=p*wm
        did=(vd-Rs*id_+we*Lq*iq)/Ld
        diq=(vq-Rs*iq-we*Ld*id_-we*psi)/Lq
        Te=1.5*p*(psi*iq+(Ld-Lq)*id_*iq)
        return [did,diq,(Te-load(t)-B*wm)/J,we]
    sol=solve_ivp(f,(0,t_end),[0,0,0,theta0],max_step=5e-5,rtol=1e-6,atol=1e-8)
    t=sol.t; id_,iq,wm,th=sol.y
    thc=np.array([cmd(x)[1] for x in t]); sref=np.array([cmd(x)[2] for x in t])
    return t,id_,iq,wm*30/np.pi,np.degrees(thc-th),sref
if __name__=="__main__":
    for R in [float(a) for a in sys.argv[1:]]:
        for vdt in (False,True):
            t,id_,iq,rpm,dl,sref=run(0.1,0.2,R,1500,0,99,0.05,0.3+1500/R+0.3,vdt)
            slip=np.abs(rpm-sref)>200
            ts=t[slip][0] if slip.any() else None
            m=t>t[-1]-0.1
            print(f"R={R:6.0f} rpm/s vdt={vdt}: end rpm {rpm[-1]:.1f} (ref {sref[-1]:.0f}), first |err|>200rpm at {ts}, delta end range {dl[m].min():.1f}..{dl[m].max():.1f} deg, |i| max end {np.hypot(id_,iq)[m].max():.2f}")
