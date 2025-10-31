import sys
import numpy as np
import matplotlib.pyplot as plt
import Main_rotor as mr
import Tail_rotor as tr
import isa
import TurboTech as trb
import dynamics as dyn
import HorotzintalStabilizer as hs
import VerticalStabilizer as vs

#vehicle dynamic constants
Xmr = dyn.Xmr
Xtr = dyn.Xtr
Zmr = dyn.Zmr
Ztr = dyn.Ztr
Xvs = dyn.Xvs

ipl = 10 #%installed power loss

f = dyn.f

tt = np.zeros(1000)
ci = 0

ar1 = np.zeros(1000)
ar2 = np.zeros(1000)
ar3 = np.zeros(1000)
ar4 = np.zeros(1000)
ar5 = np.zeros(1000)
ar61 = np.zeros(1000)
ar62 = np.zeros(1000)
ar7 = np.zeros(1000)
ar8 = np.zeros(1000)

def p_trim_fwd(V,W,rho,a_s,incl):
    # initializing values of pilot inputs, th_1s, th_1c are bein fixed, as multiple trim settings are possible #

    th_1s = 2
    th_1c = 2
    th_0 = 6
    th_0t = 3
    aoa_hs = -7
    aoa_vs = -4
    incl = incl*np.pi/180
    
    # calculating main rotor and tail rotor forces and moments
    Tx, Ty, Tz, Q = mr.params(th_1c,th_1s,th_0,th_0t,rho,a_s,V,f,aoa_hs,aoa_vs,W,incl)
    T_tr, Q_tr = tr.params(th_0t, rho, a_s)
    lvs, dvs = vs.Coeff(aoa_vs)
    lhs, dhs = hs.Coeff(aoa_hs)
    lvs = lvs*0.5*rho*V*V
    dvs = dvs*0.5*rho*V*V
    lhs = lhs*0.5*rho*V*V
    dhs = dhs*0.5*rho*V*V

    # iteratively solving for tail rotor torque by changing th_o_t, th_o, coming to a trim value
    T_req = (Q + Xmr*Ty - lvs*Xvs)/Xtr
    err = W*np.cos(incl) - lhs - Tz
    er = T_req - T_tr
    while (np.abs(err)>1 or np.abs(er)>0.3):
        T_req = (Q + Xmr*Ty - lvs*Xvs)/Xtr
        kp = 0.02
        T_tr, Q_tr = tr.params(th_0t, rho, a_s)
        er = T_req - T_tr 
        while (np.abs(er)>0.1):
            th_0t = th_0t + kp*er
            T_tr, Q_tr = tr.params(th_0t, rho, a_s)
            er = T_req - T_tr
        kp = 0.005
        Tx, Ty, Tz, Q = mr.params(th_1c,th_1s,th_0,th_0t,rho,a_s,V,f,aoa_hs,aoa_vs,W,incl)
        err = W*np.cos(incl) - lhs - Tz
        while (np.abs(err)>1):
            th_0 = th_0 + err*kp
            Tx, Ty, Tz, Q = mr.params(th_1c,th_1s,th_0,th_0t,rho,a_s,V,f,aoa_hs,aoa_vs,W,incl)
            err = W*np.cos(incl) - lhs - Tz  
        T_req = (Q + Xmr*Ty - lvs*Xvs)/Xtr
        er = T_req - T_tr
        #print(er,err)
    # general power equation
    p = (1+(ipl/100))*((Q*mr.rpm + Q_tr*tr.rpm)*np.pi/30)
    if(th_0>16) :
        print('!!!Blade Stall!!!')
        plottt()
        SystemExit()
    return p

def hover(m_dry, m_fuel, alt, del_t, t_i, d_i):
    global ci
    dt = 10 # time interval in sec
    mf = m_fuel
    m = m_dry + m_fuel
    time = t_i
    
    while time < t_i + del_t :
        #plot
        tt[ci] = time
        ar1[ci] = m
        ar2[ci] = mf
        ar3[ci] = alt
        ar4[ci] = 0

        #getting the maximum available power and specific fuel consumption at the current altitude
        max_pow, sfchr = trb.params(alt)

        temp, press, rho, a_s = isa.atmosphere_conditions(alt)

        # finding trim state of the rotor
        th_0, p_tot_m, q = mr.mr_req(m*9.81, 0, rho, a_s)

        T_t = q/Xtr
        #print(th_0, p_tot_m, q, m*9.81)
        #print(alt, a_s, rho)

        th_0_t, p_tot_t = tr.tr_req(T_t, rho, a_s)

        #print(th_0_t,p_tot_t,T_t)
        #print('---')

        p_tot = (1 + ipl/100)*(p_tot_m+p_tot_t)/1000 # converting to kilowatts
        

        p_tot = - 0 * 9.81 * alt / 1000 + p_tot

        # Check for ensuring that the available power is sufficient
        # Terminating the program if power is insufficient
        if max_pow < p_tot:
            print('Not enough power')
            print('------Terminated_verticle_ascent-------')
            print('Altitude = ', alt, 'm')
            print('Time = ', time, 's')
            plottt()
            sys.exit()  
        fc = sfchr * p_tot / 3600    # calculating fuel consumption rate
        mf = mf - (fc * dt)          # Updating fuel mass
        m = m - (fc * dt)            # Updating aircraft mass
        #plot 
        ar5[ci] = fc
        ar61[ci] = max_pow
        ar62[ci] = p_tot
        ar7[ci] = 0
        ar8[ci] = d_i
        ci += 1
        time = time + dt           # Updating time
        # Checking for when the fuel runs out
        # Terminating the program if fuel runs out
        if mf <= 0:
            print('Not enough fuel')
            print('------Terminated_hover-------')
            print('Altitude = ', alt, 'm')
            print('Time = ', time, 's')
            plottt()
            sys.exit() 
    
    print('---Hover_succesful---')
    print('Altitude = ', alt, 'm')
    print('Time = ', time, 's')
    print('Aircraft mass = ', m, 'kg')
    print('Fuel left = ', mf, 'kg')
    return time, alt, mf, d_i

def vert_asc(m_dry, m_fuel, V, vw, alt, spec_alt, t_i, d_i):
    global ci
    dt = ((spec_alt - alt)/V)/np.ceil((spec_alt - alt)/(V*5)) # time interval in sec
    mf = m_fuel
    m = m_dry + m_fuel
    time = t_i

    while alt < spec_alt - 0.1:
        #plot
        tt[ci] = time
        ar1[ci] = m
        ar2[ci] = mf
        ar3[ci] = alt
        ar4[ci] = V

        #getting the maximum available power and specific fuel consumption at the current altitude
        max_pow, sfchr = trb.params(alt)

        temp, press, rho, a_s = isa.atmosphere_conditions(alt)

        # finding trim state of the rotor
        th_0, p_tot_m, q = mr.mr_req(m*9.81, V+vw, rho, a_s)

        T_t = q/Xtr
        #print(th_0, p_tot_m, q, m*9.81)
        #print(alt, a_s, rho)

        th_0_t, p_tot_t = tr.tr_req(T_t, rho, a_s)

        #print(th_0_t,p_tot_t,T_t)
        #print('---')

        p_tot = (1 + ipl/100)*(p_tot_m+p_tot_t)/1000 # converting to kilowatts

        p_tot = p_tot - 0 * 9.81 * alt / 1000 + m * 9.81 * V /1000

        # Check for ensuring that the available power is sufficient
        # Terminating the program if power is insufficient
        if max_pow < p_tot:
            print('Not enough power')
            print('------Terminated_verticle_ascent-------')
            print('Altitude = ', alt, 'm')
            print('Time = ', time, 's')
            plottt()
            sys.exit()  

            
        fc = sfchr * p_tot / 3600    # calculating fuel consumption rate
        mf = mf - (fc * dt)          # Updating fuel mass
        m = m - (fc * dt)            # Updating aircraft mass
        alt = alt + (V * dt)         # Updating altitude
        #plot 
        ar5[ci] = fc
        ar61[ci] = max_pow
        ar62[ci] = p_tot
        ar7[ci] = 0
        ar8[ci] = d_i
        ci += 1
        time = time + dt           # Updating time
        # Checking for when the fuel runs out
        # Terminating the program if fuel runs out
        if mf <= 0:
            print('Not enough fuel')
            print('------Terminated_verticle_ascent-------')
            print('Altitude = ', alt, 'm')
            print('Time = ', time, 's')
            plottt()
            sys.exit() 
    
    print('---Vertical_ascent_succesful---')
    print('Altitude = ', alt, 'm')
    print('Time = ', time, 's')
    print('Aircraft mass = ', m, 'kg')
    print('Fuel left = ', mf, 'kg')
    return time, alt, mf, d_i

def vert_des(m_dry, m_fuel, V, vw, alt, spec_alt, t_i, d_i):
    global ci
    dt = ((alt - spec_alt)/V)/np.ceil((alt - spec_alt)/(V*5)) # time interval in sec
    mf = m_fuel
    m = m_dry + m_fuel
    time = t_i

    while alt > spec_alt + 0.1:
        #plot
        tt[ci] = time
        ar1[ci] = m
        ar2[ci] = mf
        ar3[ci] = alt
        ar4[ci] = -V

        #getting the maximum available power and specific fuel consumption at the current altitude
        max_pow, sfchr = trb.params(alt)

        temp, press, rho, a_s = isa.atmosphere_conditions(alt)

        # finding trim state of the rotor
        th_0, p_tot_m, q = mr.mr_req(m*9.81, -V-vw, rho, a_s)

        T_t = q/Xtr
        #print(th_0, p_tot_m, q, m*9.81)
        #print(alt, a_s, rho)

        th_0_t, p_tot_t = tr.tr_req(T_t, rho, a_s)

        #print(th_0_t,p_tot_t,T_t)
        #print('---')

        p_tot = (1 + ipl/100)*(p_tot_m+p_tot_t)/1000 # converting to kilowatts

        p_tot = p_tot - 0 * 9.81 * alt /1000 - m * 9.81 * V/1000

        # Check for ensuring that the available power is sufficient
        # Terminating the program if power is insufficient
        if max_pow < p_tot:
            print('Not enough power')
            print('------Terminated_verticle_ascent-------')
            print('Altitude = ', alt, 'm')
            print('Time = ', time, 's')
            plottt()
            sys.exit()  

        fc = sfchr * p_tot / 3600    # calculating fuel consumption rate
        mf = mf - (fc * dt)          # Updating fuel mass
        m = m - (fc * dt)            # Updating aircraft mass
        alt = alt - (V * dt)         # Updating altitude
        #plot 
        ar5[ci] = fc
        ar61[ci] = max_pow
        ar62[ci] = p_tot
        ar7[ci] = 0
        ar8[ci] = d_i
        ci += 1
        time = time + dt           # Updating time 
        # Checking for when the fuel runs out
        # Terminating the program if fuel runs out
        if mf <= 0:
            print('Not enough fuel')
            print('------Terminated_vertical_descent-------')
            print('Altitude = ', alt, 'm')
            print('Time = ', time, 's')
            plottt()
            sys.exit() 
    
    print('---Vertical_descent_succesful---')
    print('Altitude = ', alt, 'm')
    print('Time = ', time, 's')
    print('Aircraft mass = ', m, 'kg')
    print('Fuel left = ', mf, 'kg')
    return time, alt, mf, d_i

def fwd_flight(m_dry, m_fuel, V, vw, rng, alt, t_i, d_i):
    global ci
    temp, press, rho, a_s = isa.atmosphere_conditions(alt)
    m = m_dry + m_fuel
    t_f = t_i + rng/V
    step = int(np.ceil((t_f - t_i)/1800))
    dt = (t_f - t_i)/step
    for t in np.linspace(t_i,t_f - dt,step) :
        #plot
        tt[ci] = t
        ar1[ci] = m
        ar2[ci] = m_fuel
        ar3[ci] = alt
        ar4[ci] = 0
        p_req = p_trim_fwd(V+vw,9.81*m,rho,a_s,0)/1000

        p_req = p_req - 0 * 9.81 * alt/1000
        max_pow, sfc = trb.params(alt)
        if(p_req>max_pow):
            print('---Not Enough Power---')
            print('Excess power req = ', p_req-max_pow,' kW')
            print('Altitude = ', alt, 'm')
            print('Disnatce = ', (t - t_i)*V, 'm')
            print('Time = ', t, 's')
            plottt()
            sys.exit()
        fc = p_req*sfc/3600
        m_fuel = m_fuel - (fc * dt)
        m = m - (fc * dt)
        #plot 
        ar5[ci] = fc
        ar61[ci] = max_pow
        ar62[ci] = p_req
        ar7[ci] = V
        ar8[ci] = d_i + V*(t - t_i)
        ci += 1
        if m_fuel <= 0:
            print('Not enough fuel')
            print('------Terminated-------')
            print('Altitude = ', alt, 'm')
            print('Disnatce = ', (t - t_i)*V, 'm')
            print('Time = ', t, 's')
            plottt()
            sys.exit()   
    print('---Foroward_flight_succesful---')
    print('Altitude = ', alt, 'm')
    print('Distance Covered = ', rng, 'm')
    print('Time = ', t_f, 's')
    print('Aircraft mass = ', m, 'kg')
    print('Fuel left = ', m_fuel, 'kg')
    return t_f, alt, m_fuel, d_i + rng

def steady_asc(m_dry, m_fuel, vh, vc, vw, alt, spec_alt, t_i, d_i):
    global ci
    temp, press, rho, a_s = isa.atmosphere_conditions(alt)
    m = m_dry + m_fuel
    dt = ((spec_alt - alt)/vc)/np.ceil((spec_alt - alt)/(vc*900)) # time interval in sec
    t = t_i
    d = d_i
    while (((alt < spec_alt - 0.1) and (vc > 0)) or ((alt > spec_alt + 0.1) and (vc < 0)))  :
        #plot
        tt[ci] = t
        ar1[ci] = m
        ar2[ci] = m_fuel
        ar3[ci] = alt
        ar4[ci] = vc
        ar7[ci] = vh
        ar8[ci] = d 
        p_req = p_trim_fwd(np.sqrt((vh+vw)**2 + vc**2),9.81*m,rho,a_s,np.arctan(vc/(vh+ vw))*180/np.pi)/1000

        p_req = p_req - 0 * 9.81 * alt/1000 + m * 9.81 * vw /1000

        max_pow, sfc = trb.params(alt)
        if(p_req>max_pow):
            print('---Not Enough Power---')
            print('Excess power req = ', p_req-max_pow,' kW')
            print('Altitude = ', alt, 'm')
            print('Disnatce = ', (t - t_i)*vh, 'm')
            print('Time = ', t, 's')
            plottt()
            sys.exit()
        fc = p_req*sfc/3600
        m_fuel = m_fuel - (fc * dt)
        m = m - (fc * dt)
        d = d + vh*dt
        alt = alt + vc*dt
        #plot 
        ar5[ci] = fc
        ar61[ci] = max_pow
        ar62[ci] = p_req
        ci += 1
        t = t + dt
        if m_fuel <= 0:
            print('Not enough fuel')
            print('------Terminated-------')
            print('Altitude = ', alt, 'm')
            print('Disnatce = ', (t - t_i)*vh, 'm')
            print('Time = ', t, 's')
            plottt()
            sys.exit()   
    print('---succesful---')
    print('Altitude = ', alt, 'm')
    print('Distance Covered = ', d - d_i, 'm')
    print('Time = ', t, 's')
    print('Aircraft mass = ', m, 'kg')
    print('Fuel left = ', m_fuel, 'kg')
    return t, alt, m_fuel, d

def payload_pickup(m_dry, payload_mass):
    """Pick up payload - increases dry mass"""
    print(f'\n--- Payload Pickup: {payload_mass} kg ---')
    m_dry_new = m_dry + payload_mass
    print(f'New dry mass: {m_dry_new} kg\n')
    return m_dry_new

def payload_drop(m_dry, payload_mass):
    """Drop payload - decreases dry mass"""
    print(f'\n--- Payload Drop: {payload_mass} kg ---')
    m_dry_new = m_dry - payload_mass
    print(f'New dry mass: {m_dry_new} kg\n')
    return m_dry_new

def mission() :
    alt = 2000
    m_dry = 50
    m_fuel = 50
    asc_rate = 3
    des_rate = 0.2

    #stead_asc/des
    va = 2
    vd = 1
    vh = 20

    fwd_spd1 = 35
    fwd_spd2 = 20
    dist = 100000 
    t = 0
    d = 0
    t,alt,m_fuel,d = vert_asc(m_dry, m_fuel, asc_rate, 0, alt, 2020, t, d)
    t,alt,m_fuel,d = steady_asc(m_dry, m_fuel, vh, va, -20*5/18, alt, 2500, t, d)
    t,alt,m_fuel,d = fwd_flight(m_dry, m_fuel, fwd_spd1, -20*5/18, dist, alt, t, d)
    t,alt,m_fuel,d = steady_asc(m_dry, m_fuel, vh, -vd, -20*5/18, alt, 2300, t, d)
    t,alt,m_fuel,d = hover(m_dry, m_fuel, alt, 60, t, d)
    t,alt,m_fuel,d = vert_des(m_dry, m_fuel, des_rate, 0, alt, 2290, t, d)
    # Payload pickup
    m_dry = payload_pickup(m_dry, 50)
    t,alt,m_fuel,d = vert_asc(m_dry, m_fuel, asc_rate, 0, alt, 2300, t, d)
    t,alt,m_fuel,d = steady_asc(m_dry, m_fuel, vh, va, 20*5/18, alt, 2500, t, d)
    t,alt,m_fuel,d = fwd_flight(m_dry, m_fuel, fwd_spd2, 20*5/18, dist, alt, t, d)
    t,alt,m_fuel,d = steady_asc(m_dry, m_fuel, vh, -vd, 20*5/18, alt, 2020, t, d)
    t,alt,m_fuel,d = vert_des(m_dry, m_fuel, des_rate, 0, alt, 2000, t, d)

def plottt() :
    plt.figure(1)
    plt.xlabel('time (in s)')
    plt.ylabel('Gross mass (kg)')
    plt.plot(tt[0:ci],ar1[0:ci])
    plt.figure(2)
    plt.xlabel('time (in s)')
    plt.ylabel('Fuel mass (kg)')
    plt.plot(tt[0:ci],ar2[0:ci])
    plt.figure(3)
    plt.xlabel('time (in s)')
    plt.ylabel('Altitude (m)')
    plt.plot(tt[0:ci],ar3[0:ci])
    plt.figure(4)
    plt.xlabel('time (in s)')
    plt.ylabel('Climb Rate (m/s)')
    plt.plot(tt[0:ci],ar4[0:ci])
    plt.figure(5)
    plt.xlabel('time (in s)')
    plt.ylabel('Fuel consumption (kg/s)')
    plt.plot(tt[0:ci],ar5[0:ci])
    plt.figure(6)
    plt.xlabel('time (in s)')
    plt.ylabel('Power (kW)')
    plt.plot(tt[0:ci],ar61[0:ci])
    plt.plot(tt[0:ci],ar62[0:ci])
    plt.legend(['Available Power','Required Power'])
    plt.figure(7)
    plt.xlabel('time (in s)')
    plt.ylabel('Speed (m/s)')
    plt.plot(tt[0:ci],ar7[0:ci])
    plt.figure(8)
    plt.xlabel('time (in s)')
    plt.ylabel('Distance (m)')
    plt.plot(tt[0:ci],ar8[0:ci])
    plt.show()

mission()
plottt()