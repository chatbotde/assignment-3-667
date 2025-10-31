import numpy as np
import math as sx
import Tail_rotor as tr
import HorotzintalStabilizer as hs
import VerticalStabilizer as vs

def force_and_moment_fwd(azi, w, rho, a_s, n, N, v_inf, R, Rcut, rc, tc, ra, ta, k, m, a, b, f, th_0, th_1c, th_1s, th_0_t, aoa_hs, aoa_vs, W, mass, incl):


    # converts the user information to usable data of rotor 

    th_0 = th_0*np.pi/180
    th_1c = th_1c*np.pi/180
    th_1s = th_1s*np.pi/180
    
    def rotor(n, N, R, Rcut, rc, tc, ra, ta):

        # defining all the variables based on 'r'

        r = np.linspace(Rcut,R,n)
        r[n-1] = R - 0.0001  # ensuring analytical efficiency, and excluding NAN value

        dr=(R-Rcut)/n

        #  chord length at each instance 
        c = ((tc-rc)/(R-Rcut))*(r-Rcut) + rc # chord array at each point

        # converting into radians
        ra = ra*np.pi/180
        ta = ta*np.pi/180

        # twist at each instance
        theta = ((ta-ra)/(R-Rcut))*(r-Rcut) + ra + th_0 + th_1c*np.cos(azi) + th_1s*np.sin(azi)

        # solidity ratio
        sldty = (N*c)/(np.pi*R)

        return r, dr, c, theta, sldty


    # converts the user information to usable data of airfoil

    r, dr, c, theta, sldty = rotor(n, N, R, Rcut, rc, tc, ra, ta)

    def airfoil(k, m, a, b, theta):
        # removing values which create more than plausible -ve thrust, max aoa is -20deg
        theta = [x if x >= -0.34 else 0 for x in theta]

        theta = np.array(theta)

        c_d = a + b*(theta**2)
        c_l = m*(theta) + k

        return c_d, c_l
    
        # finds the trim angles at a particular forward velocity and azimuthal angle

    def trim_state(w, v_inf, f, th_1c, th_1s, theta, aoa_hs, aoa_vs):

        # calculating draf, considering a flat plalte area of 'f'
        D = 0.5*rho*v_inf**2*f
        
        lvs, dvs = vs.Coeff(aoa_vs)
        lhs, dhs = hs.Coeff(aoa_hs)
        lvs = lvs*0.5*rho*v_inf*v_inf
        dvs = dvs*0.5*rho*v_inf*v_inf
        lhs = lhs*0.5*rho*v_inf*v_inf
        dhs = dhs*0.5*rho*v_inf*v_inf
        
        Tx = D + dvs + dhs + W*np.sin(incl*np.pi/180)
        Tz = W*np.cos(incl*np.pi/180) - lhs  
        
        # alpha_tpp
        a_tpp = Tx/Tz
        w = (np.pi*w)/30

        # lock number
        Y = rho * m * (rc ** 2) *( R ** 4) / (mass/3 * (R**2 + Rcut**2 + R * Rcut))

        n80 = sx.floor((0.8*R-Rcut)*n/(R-Rcut))

        # calculating inflow velocity
        V = v_inf * np.sin(a_tpp)

        lmdatpp = V / (w*R)

        # advanced ratio
        u = v_inf * np.cos(a_tpp)/(w * R)

        ## calculating the angles of interest

        b_1c = a_tpp # assuming no tilt of fuselage

        b0 = Y * (theta[n80]/8 * (1+u**2)-u**2/60 * ((ra-ta)*np.pi/180) -lmdatpp/6 + u * (b_1c + th_1s)/6)

        T_t, Q_t = tr.params(th_0_t, rho, a_s)
        
        Ty = T_t + lvs
        
        b_1s = Ty/np.sqrt((W**2)+(D**2))
        b02 = 0

        # iterations for b0
        while np.abs((b02-b0)/b0)>0.005:
            b02 = b0
            b_f = b0 + b_1c*np.cos(azi) + b_1s*np.sin(azi)

            Up = v_inf + v_inf*np.sin(b_f)*np.cos(azi) # perpendicular velocity
            Ut = w*r + v_inf*np.cos(a_tpp)*np.sin(azi)  # tangential velocity

            zz = (r/R)**3*(theta-Up/Ut)*(R-Rcut)/n

            b0 = Y*(np.sum(zz))


        return b0, b_1c, b_1s, lmdatpp, u, a_tpp, w


    ### calulating the forces and coeffs

    b0, b_1c, b_1s, lmdatpp, u, a_tpp, w = trim_state(w, v_inf, f, th_1c, th_1s, theta, aoa_hs, aoa_vs)

    b_f = b0 + b_1c*np.cos(azi) + b_1s*np.sin(azi)

    ## calculating induced velocity through glaurets model
    lmdac = lmdatpp

    # initializing through hover mode
    lmbda_k = np.sqrt(((sldty*m/16)-(lmdac/2))**2 + sldty*r*(m*theta+k)/(8*R)) - sldty*m/16 + lmdac/2
    lmbda = lmbda_k
    lmbda_j = [0]*n

    # iterating for glaurets model
    while np.abs((lmbda_j[sx.floor(3*n/4)]-lmbda_k[sx.floor(3*n/4)])/lmbda_k[sx.floor(3*n/4)]) > 0.005 :
        lmbda_j = lmbda_k
        # induced velocity ( note its V + v , This includes tip losses ) 
        v_in = w*R*lmbda_j

        ## calculating thrust and torque
        
        Up = v_in # perpendicular velocity
        Ut = w*r  # tangential velocity

        # adjusting c_l, c_d with the downwash angles
        phi = np.arctan(Up/Ut)  # downwash angle
        c_d, c_l = airfoil(k, m, a, b, theta-phi)

        # calculating sectional thrust
        dT_brute = 0.5 * rho * (Ut**2 + Up**2) * c * (c_l * np.cos(phi) - c_d * np.sin(phi)) * dr
        
        # calculating net thrust ( cyclic integration )
        T_brute = N*(np.sum(dT_brute)) 

        c_t = T_brute/(rho*np.pi*(w**2)*(R**4))

        lmbda_k = u*np.tan(a_tpp) + (c_t/(2*np.sqrt((u**2)+(lmbda_j*lmbda_j))))

    lmbda = lmbda_k

    # implementing forward flight non uniform rotor inflow
    lmbda_i = lmbda-lmdatpp

    lmbda_i = lmbda_i*(1 + ((4/3)/((1.2*lmbda/u) + 1))*np.cos(azi)*r/R)

    lmbda = lmbda + lmdatpp   

    # induced velocity ( note its V + v , This includes tip losses ) 
    v_in = w*R*lmbda 

    ## calculating thrust and torque
    
    Up = v_in + v_inf*np.sin(b_f)*np.cos(azi) # perpendicular velocity
    Ut = w*r + v_inf*np.cos(a_tpp)*np.sin(azi)  # tangential velocity

    # removing -ve values of Ut, and substituting with o.ooo1
    Ut = [x if x >= 0 else 0.0001 for x in Ut]
    Ut = np.array(Ut)

    # adjusting c_l, c_d with the downwash angles
    phi = np.arctan(Up/Ut)  # downwash angle
    c_d, c_l = airfoil(k, m, a, b, theta-phi)

    # calculating sectional thrust
    dT_brute = 0.5 * rho * (Ut**2 + Up**2) * c * (c_l * np.cos(phi) - c_d * np.sin(phi)) * dr
    
    # calculating net thrust
    T_brute = (np.sum(dT_brute)) 

    # calculating sectional torque
    dQ_brute=r*0.5*rho*(Ut**2+Up**2)*c*(c_d*np.cos(phi)+c_l*np.sin(phi))*dr

    # calculating net torque
    Q_brute = (np.sum(dQ_brute))

    return T_brute, Q_brute, a_tpp, b_1s 


### cyclic integration ###
def net_f_q(azi, w, rho, a_s, n, N, v_inf, R, Rcut, rc, tc, ra, ta, k, m, a, b, f, th_0, th_1c, th_1s, th_0_t, aoa_hs, aoa_vs, W, mass, incl):

    # defining azimuthal loactions of all the blades

    azi_t = np.linspace(0,360,(N+1))
    azi_t = azi_t.tolist()
    azi_t.pop(N)
    azi_t = np.array(azi_t)
    azi = azi_t + azi
    
    # converting azimuthal to radians
    azi = azi*np.pi/180
    
    a_tpp = 0
    b_1s = 0
    
    T = [0]*N
    Q = [0]*N
    for i in range(N):
        T[i], Q[i], a_tpp, b_1s = force_and_moment_fwd(azi[i], w, rho, a_s, n, N, v_inf, R, Rcut, rc, tc, ra, ta, k, m, a, b, f, th_0, th_1c, th_1s, th_0_t, aoa_hs, aoa_vs, W, mass, incl)

    net_T = np.sum(T)
    net_Q = np.sum(Q)

    return net_T, net_Q, a_tpp, b_1s 


## averaging it out for 1 rotation ##
def avg_f_q(w, rho, a_s, n, N, v_inf, R, Rcut, rc, tc, ra, ta, k, m, a, b, f, th_0, th_1c, th_1s, th_0_t, aoa_hs, aoa_vs, W, mass, incl):

    azi_i = np.linspace(0, 360, 72)

    l = len(azi_i)
    a_tpp = 0
    b_1s = 0
    T = [0]*(l-1)
    Q = [0]*(l-1)
    for i in range(l-1):
        T[i], Q[i], a_tpp, b_1s = net_f_q(azi_i[i], w, rho, a_s, n, N, v_inf, R, Rcut, rc, tc, ra, ta, k, m, a, b, f, th_0, th_1c, th_1s, th_0_t, aoa_hs, aoa_vs, W, mass, incl)

    T_net = np.sum(T)/(l-1)
    Q_net = np.sum(Q)/(l-1)

    return T_net, Q_net, a_tpp, b_1s
