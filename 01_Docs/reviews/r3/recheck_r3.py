# Python 3 + NumPy. Rebuild the sampled linear model from the parameters at c87a7cc.
import math, numpy as np
T=.002
kt=60/(2*math.pi*100)
a=kt/8.25
for D in (85,100):
    scale=D/120
    iw=2.013e-4*scale**4+.015*.013**2
    mt=.0739*scale**2+.0476
    ml=mt*.12+.02806*.064-.0013*.014+.004*.060
    mgl=ml*9.81
    J=mt*.12**2+8.193e-5+.02806*.064**2+.0013*.014**2+.004*.060**2
    print('D, mgl, J, Iw, ml:',D,mgl,J,iw,ml)
    B=[-44.64,-4.686,-37.18,-17.29] if D==85 else [-41.8,-4.3,-39.5,-16.6]
    C=[[-34.93,-5.547,29.48,-24.3,-.1608],[-84.35,-8.762,-160.9,-56.01,-.2007]] if D==85 else [[-38.84,-4.613,24.31,-16.62,-.1791],[-77.54,-8.119,-204.,-57.78,-.2533]]
    for mode in (['B','C','B_report'] if D==85 else ['B','C']):
        n=5 if mode=='C' else 4
        kk=np.array(C if n==5 else [B if mode=='B' else [-44.6,-4.7,-37.2,-17.3]])
        rs=[]
        M=np.zeros((n+len(kk),)*2)
        M[0,1]=M[2,3]=M[3,n]=1
        M[1,0]=mgl/J
        M[1,n]=-ml/J
        if n==5:
            M[1,4]=a*kt/J
            M[1,6]=-a/J
            M[4]=-M[1]
            M[4,4]-=a*kt/iw
            M[4,6]+=a/iw
        Q=E=np.eye(len(M))
        for j in range(1,31):
            Q=Q@M*(T/j)
            E=E+Q
        for N in range(16):
            def step(x):
                z=x[:n].copy()
                z[1]=.7*x[n+1]+.3*(z[0]-x[n])/T
                if n==5: z[4]=5*x[n+2]/6+z[4]/6
                u=-kk@z
                queue=list(x[n+2+int(n==5):])+[u[0]]
                u[0]=queue.pop(0)
                return np.r_[E[:n]@np.r_[x[:n],u],z[0],z[1],z[4:],queue]
            F=np.array([step(e) for e in np.eye(n+2+N+int(n==5))]).T
            r=max(abs(np.linalg.eigvals(F)))
            rs.append(r)
        print(mode,'worst 0-24 ms',round(max(rs[:13]),7),'at',np.argmax(rs[:13])*2,'ms, 24/30 ms',round(rs[12],7),round(rs[15],7))
print('Worst switch gap',12.9+.3+.49/.9,'OP lower limit',14.5-.8)
print('Bus energy room 24 to 27 V (mJ)',.5*200e-6*(27**2-24**2)*1000)
# First 200 ms of the direction test in the nominal nonlinear model.
# x acceleration opposite to command. No torque from the wheel.
D=85
J=.00143089
mgl=.119476
ml=.012179
Q=math.pi/2048
for a0 in (0,2,3,4,5,10):
    for direction in [-1,1]:
        d0=math.radians(a0)
        d,w=d0,0.
        obs=[]
        dt=.00001
        for i in range(20001):
            t=i*dt
            if i%200==0:
                obs.append(math.degrees((round(d/Q)-round(d0/Q))*Q))
            acc=direction*(3 if t<.1/3 else 0 if t<.04 else -3 if t<.04+.1/3 else 0)
            w+=dt*(-mgl*math.sin(d)+ml*acc*math.cos(d)-.0015*math.tanh(w/.01))/J
            d+=dt*w
        lo,hi=min(obs),max(obs)
        print('initial deg',a0,'actual dir',direction,'min max deg',round(lo,4),round(hi,4),'accepted',lo<=-math.degrees(.0105) and -lo>2*hi)
# Example of queued motion, ms to s, mm for display
for q in [[-15]*5,[15]*4+[-15]]:
    x,v=.128,.55
    for ai in q:
        x+=v*T+.5*ai*T*T
        v+=ai*T
    print('brake endpoint, mm',q,round(1000*(x+v*v/30),4))
