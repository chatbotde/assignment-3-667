import fli_sim_fwd as calc_fwd
import numpy as np
import fli_sim as calc_vert
import sys

n = 2000    # Sections divided blade into

N = 3     # number of blades

mass = 0.8  #mass of a single blade

R = 2.5  # Enter Blades legnth from centre
Rcut = 0.125 # Enter Root chord cut from centre

# Taper angle (linear only)
rc = 0.07   # Enter root chord for rotor (m)
tc = 0.07    # Enter tip chord for rotor (m)

# Twist angle (linear only)
ra = 0         # Enter root angle for rotor (degrees)
ta = 0         # Enter tip angle for rotor (degrees)

## Defining airfoil parameters

#### Airfoil Cd and Cl are of the form
#### Cd = a + b(theta)^2 and Cl = m(theta) + K
k = 0
m = 5.75
a = 0.0113
b = 1.25

rpm = (0.6*330/R)*30/np.pi #rpm fixed at Mtip = 0.6 


def params(th_1c,th_1s,th_0,th_0_t,rho,a_s,V,f,aoa_hs,aoa_vs,W,incl):
    T, Q, a_tpp, b_1s = calc_fwd.avg_f_q(rpm, rho, a_s, n, N, V, R, Rcut, rc, tc, ra, ta, k, m, a, b, f, th_0, th_1c, th_1s, th_0_t, aoa_hs, aoa_vs, W, mass, incl)
    Tx = T*np.cos(b_1s)*np.sin(a_tpp)
    Tz = T*np.cos(b_1s)*np.cos(a_tpp)
    Ty = T*np.sin(b_1s) 
    return Tx, Ty, Tz, Q

def params_vert(th_0,rho,a_s,V):
    T, Q = calc_vert.force_and_moment(a_s, rho, n, N, V, rpm, R, Rcut, rc, tc, ra+th_0, ta+th_0, k, m, a, b)
    Tx = 0
    Tz = T
    Ty = 0 
    return Tz, Q

# Defining a function for calculating the motor requirements: main rotor collectiv pitch (w), torque (q), and power (p)
def mr_req(T, V, rho, a_s): 
    # proportional gain for adjusting the rotor speed
    kp = 0.005
    th_0 = 2
    t, q = params_vert(th_0,rho,a_s,V)
    #print(th_0,t)
    e = T-t
    # Error correction
    # Iteratively adjusting collective pitch until the error is within the acceptable range
    while (abs(e)>0.001):
        th_0 = th_0 + kp*e
        t, q = params_vert(th_0,rho,a_s,V)  # recalculating the thrust and torque 
        #print(th_0,t)

        # Checking whether the mach limit is reached and still the thrust requirement is not met
        # Aborting the program as required
        if(th_0 >= 16 and t<T):
            print('stall reached > ', 16)
            print('------Terminated_main_rotor-------')
            sys.exit()
        e = T - t

    # power calculations
    p = q*rpm*np.pi/30

    # returning the requirements
    return th_0, p, q
