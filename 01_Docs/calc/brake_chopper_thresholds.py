"""母线泄放板阈值（第 4 轮 Codex 复审后重算）：节点方程含 4.7k 上拉、100.1k 栅极负载（100 Ω + 100 kΩ 下拉）、2 MΩ 滞回。
公差角：分压 0.1%、Rh/Rp/Rg 1%、稳压管 ±5%、TL431B ±0.5%（直插 A 档 TL431ACLP 按 ±1% 另算一遍）、LM393 低电平 0–0.4 V。运行：python3 brake_chopper_thresholds.py"""
import itertools, numpy as np
def th(R1,R2,Rh,Rp,Rg,Vz,Vr,Vol,high):
    # unknowns: Vbus, Vout (if high). IN+ = Vr.
    if high:
        # OUT node: (Vz-Vo)/Rp = Vo/Rg + (Vo-Vr)/Rh
        Vo = (Vz/Rp + Vr/Rh)/(1/Rp+1/Rg+1/Rh)
    else:
        Vo = Vol
    # IN+ node: (Vb-Vr)/R1 = Vr/R2 + (Vr-Vo)/Rh
    Vb = Vr + R1*(Vr/R2 + (Vr-Vo)/Rh)
    return Vb, Vo
R1,R2,Rh,Rp,Rg,Vz,Vr=100e3,10.5e3,2.0e6,4.7e3,100.1e3,12.0,2.495
print("nominal on", th(R1,R2,Rh,Rp,Rg,Vz,Vr,0.2,False)[0], "off/gate", th(R1,R2,Rh,Rp,Rg,Vz,Vr,0,True))
for grade, tv in (("TL431B ±0.5%", .005), ("TL431A ±1%", .01)):
    ons=[];offs=[];gates=[]
    for f in itertools.product((-1,1),repeat=8):
        r1=R1*(1+.001*f[0]); r2=R2*(1+.001*f[1]); rh=Rh*(1+.01*f[2]); rp=Rp*(1+.01*f[3]); rg=Rg*(1+.01*f[4]); vz=Vz*(1+.05*f[5]); vr=Vr*(1+tv*f[6]); vol=0.2+0.2*f[7]
        ons.append(th(r1,r2,rh,rp,rg,vz,vr,vol,False)[0]); b,g=th(r1,r2,rh,rp,rg,vz,vr,0,True); offs.append(b); gates.append(g*rg/(rg) )
    print(grade, "on %.3f..%.3f off %.3f..%.3f gate(OUT) %.2f..%.2f"%(min(ons),max(ons),min(offs),max(offs),min(gates),max(gates)))
