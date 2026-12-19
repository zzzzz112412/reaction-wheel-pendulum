import numpy as np,cart_sim as cs
for d in (85,100):
    obj=cs.use_flywheel(d)
    print(d,obj.m_rot)
    B=[-44.64,-4.686,-37.18,-17.29] if d==85 else [-41.8,-4.3,-39.5,-16.6]
    C=[[-34.93,-5.547,29.48,-24.3,-.1608],[-84.35,-8.762,-160.9,-56.01,-.2007]] if d==85 else [[-38.84,-4.613,24.31,-16.62,-.1791],[-77.54,-8.119,-204.,-57.78,-.2533]]
    for mode in ('B','C'):
        for ms in (6,10,20,24):
            print(d,mode,ms,cs.simulate(mode,latency=ms*.001,K=np.array([B] if mode=='B' else C)))
