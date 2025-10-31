import Main_rotor as mr
import Tail_rotor as tr
import HorotzintalStabilizer as hs
import VerticalStabilizer as vs
import isa 

Xmr = 0
Xtr = 3
Zmr = 0.5
Ztr = 0.5
Xhs = 2.5
Zhs = 0.15
Xvs = 3
Zvs = 0.5

f = 0.5
W = 1000
alt = 2000
V = 13.89

def vd(th_1s, th_1c, th_0r, th_0t, aoa_hs, aoa_vs):
    temp, press, rho, a_s = isa.atmosphere_conditions(alt)
    T_tr, Q_tr = tr.params(th_0t, rho, a_s)
    Tx, Ty, Tz, Q_mr = mr.params(th_1c,th_1s,th_0r,th_0t,rho,a_s,V,f,aoa_hs,aoa_vs,W, 0)
    lvs, dvs = vs.Coeff(aoa_vs)
    lhs, dhs = hs.Coeff(aoa_hs)
    lvs = lvs*0.5*rho*V*V
    dvs = dvs*0.5*rho*V*V
    lhs = lhs*0.5*rho*V*V
    dhs = dhs*0.5*rho*V*V
    Fx = Tx - (0.5*(V**2)*rho*f) - dvs - dhs
    Fy = -T_tr + Ty - lvs
    Fz = -Tz + W - lhs
    Qx = -Ztr*T_tr + Ty*Zmr - lvs*Zvs
    Qy = Q_tr - Xmr*Tz - Zmr*Tx + dhs*Zhs + dvs*Zvs - lhs*Xhs
    Qz = -Q_mr + Xtr*T_tr - Xmr*Ty + lvs*Xvs
    return Fx,Fy,Fz,Qx,Qy,Qz

print(vd(2,2,4.33,1.7,-4,-4)) #Trim settings!!