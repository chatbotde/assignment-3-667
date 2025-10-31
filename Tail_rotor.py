import fli_sim as calc
import numpy as np
import sys

n = 200    # Sections divided blade into

N = 3     # number of blades

R = 0.75  # Enter Blades legnth from centre
Rcut = 0.125 # Enter Root chord cut from centre

# Taper angle (linear only)
rc = 0.2    # Enter root chord for rotor (m)
tc = 0.2    # Enter tip chord for rotor (m)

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

rpm = (0.6*330/R)*30/np.pi

def params(alpha, rho, a_s):
    T, Q = calc.force_and_moment(a_s, rho, n, N, 0, rpm, R, Rcut, rc, tc, ra + alpha, ta + alpha, k, m, a, b)
    return T, Q

# Defining a function for calculating the motor requirements: main rotor collectiv pitch (w), torque (q), and power (p)
def tr_req(T, rho, a_s): 

    # proportional gain for adjusting the rotor speed
    kp = 0.02
    th_0_t = 2
    t, q = params(th_0_t, rho, a_s)
    e = T-t
    # Error correction
    # Iteratively adjusting collective pitch until the error is within the acceptable range
    while (abs(e)>0.001):
        th_0_t = th_0_t + kp*e
        t, q = params(th_0_t, rho, a_s)  # recalculating the thrust and torque 


        # Checking whether the mach limit is reached and still the thrust requirement is not met
        # Aborting the program as required
        if(th_0_t >= 16 and t<T):
            print('stall reached > ', 16)
            print('------Terminated_tail_rotor-------')
            sys.exit()
        e = T - t

    # power calculations
    p = q*rpm*np.pi/30

    # returning the requirements
    return th_0_t, p