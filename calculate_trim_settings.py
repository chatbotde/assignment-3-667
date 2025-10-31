"""
TEAM REPORT - Section 3: Trim Settings Calculator
Calculates and displays trim settings for level flight at:
- Speed: 200 km/h (55.56 m/s)
- Altitude: 2000 m AMSL
- Level flight (no climb/descent)
"""

import numpy as np
import Main_rotor as mr
import Tail_rotor as tr
import isa
import HorotzintalStabilizer as hs
import VerticalStabilizer as vs
import dynamics as dyn

def calculate_trim_200kmh_2000m(weight_kg=1500):
    """
    Calculate trim settings for 200 km/h level flight at 2000m AMSL
    
    Parameters:
    -----------
    weight_kg : float
        Total helicopter weight in kg (default 1500 kg)
    
    Returns:
    --------
    dict : Dictionary containing all trim parameters
    """
    print("\n" + "="*70)
    print("TRIM SETTINGS CALCULATION")
    print("="*70)
    print(f"Flight Condition:")
    print(f"  - Speed: 200 km/h (55.56 m/s)")
    print(f"  - Altitude: 2000 m AMSL")
    print(f"  - Aircraft Weight: {weight_kg} kg")
    print(f"  - Flight Mode: Level forward flight")
    print("="*70 + "\n")
    
    # Flight conditions
    V_kmh = 200  # km/h
    V = V_kmh / 3.6  # Convert to m/s (55.56 m/s)
    altitude = 2000  # m AMSL
    W = weight_kg * 9.81  # Weight in Newtons
    incl = 0  # Level flight (no climb angle)
    
    # Get atmospheric conditions at 2000m
    temp, press, rho, a_s = isa.atmosphere_conditions(altitude)
    
    print(f"Atmospheric Conditions at {altitude}m:")
    print(f"  - Temperature: {temp:.2f} K ({temp-273.15:.2f} °C)")
    print(f"  - Pressure: {press:.2f} Pa")
    print(f"  - Density: {rho:.4f} kg/m³")
    print(f"  - Speed of Sound: {a_s:.2f} m/s")
    print()
    
    # Vehicle geometric parameters
    Xmr = dyn.Xmr
    Xtr = dyn.Xtr
    Zmr = dyn.Zmr
    Ztr = dyn.Ztr
    Xvs = dyn.Xvs
    f = dyn.f
    ipl = 10  # % installed power loss
    
    # Initial guesses for trim parameters
    th_1s = 2.0  # deg - longitudinal cyclic pitch
    th_1c = 2.0  # deg - lateral cyclic pitch
    th_0 = 6.0   # deg - main rotor collective pitch
    th_0t = 3.0  # deg - tail rotor collective pitch
    aoa_hs = -7.0  # deg - horizontal stabilizer angle of attack
    aoa_vs = -4.0  # deg - vertical stabilizer angle of attack
    
    incl_rad = incl * np.pi / 180
    
    print("Iterating to find trim conditions...")
    print("-" * 70)
    
    # Iterative trim calculation
    max_iterations = 100
    tolerance_force = 1.0  # N
    tolerance_torque = 0.3  # Nm
    
    # Initialize variables
    Tx, Ty, Tz, Q = 0.0, 0.0, 0.0, 0.0
    T_tr, Q_tr = 0.0, 0.0
    lvs, dvs, lhs, dhs = 0.0, 0.0, 0.0, 0.0
    
    for iteration in range(max_iterations):
        # Calculate main rotor and tail rotor forces and moments
        Tx, Ty, Tz, Q = mr.params(th_1c, th_1s, th_0, th_0t, rho, a_s, V, f, aoa_hs, aoa_vs, W, incl_rad)
        T_tr, Q_tr = tr.params(th_0t, rho, a_s)
        
        # Calculate stabilizer forces
        lvs, dvs = vs.Coeff(aoa_vs)
        lhs, dhs = hs.Coeff(aoa_hs)
        lvs = lvs * 0.5 * rho * V * V
        dvs = dvs * 0.5 * rho * V * V
        lhs = lhs * 0.5 * rho * V * V
        dhs = dhs * 0.5 * rho * V * V
        
        # Calculate required tail rotor thrust for torque balance
        T_req = (Q + Xmr * Ty - lvs * Xvs) / Xtr
        
        # Calculate errors
        err_vertical = W * np.cos(incl_rad) - lhs - Tz  # Vertical force balance
        err_torque = T_req - T_tr  # Torque balance
        
        # Print iteration progress
        print(f"Iteration {iteration+1}: θ₀={th_0:.3f}° θ₀ₜ={th_0t:.3f}° | Err_vert={err_vertical:.2f}N Err_torq={err_torque:.3f}Nm")
        
        # Check for convergence
        if (np.abs(err_vertical) < tolerance_force and np.abs(err_torque) < tolerance_torque):
            print(f"\n✅ Converged after {iteration+1} iterations!")
            print(f"  - Vertical force error: {err_vertical:.3f} N")
            print(f"  - Torque error: {err_torque:.3f} Nm")
            break
        
        # Adjust tail rotor collective pitch for torque balance
        kp_torque = 0.02
        while (np.abs(err_torque) > 0.1):
            th_0t = th_0t + kp_torque * err_torque
            T_tr, Q_tr = tr.params(th_0t, rho, a_s)
            T_req = (Q + Xmr * Ty - lvs * Xvs) / Xtr
            err_torque = T_req - T_tr
        
        # Adjust main rotor collective pitch for vertical force balance
        kp_vertical = 0.005
        Tx, Ty, Tz, Q = mr.params(th_1c, th_1s, th_0, th_0t, rho, a_s, V, f, aoa_hs, aoa_vs, W, incl_rad)
        err_vertical = W * np.cos(incl_rad) - lhs - Tz
        
        while (np.abs(err_vertical) > 1):
            th_0 = th_0 + err_vertical * kp_vertical
            Tx, Ty, Tz, Q = mr.params(th_1c, th_1s, th_0, th_0t, rho, a_s, V, f, aoa_hs, aoa_vs, W, incl_rad)
            err_vertical = W * np.cos(incl_rad) - lhs - Tz
        
        # Recalculate errors
        T_req = (Q + Xmr * Ty - lvs * Xvs) / Xtr
        err_torque = T_req - T_tr
    
    # Calculate total power required
    p_main_rotor = Q * mr.rpm * np.pi / 30  # Watts
    p_tail_rotor = Q_tr * tr.rpm * np.pi / 30  # Watts
    p_total = (1 + (ipl / 100)) * (p_main_rotor + p_tail_rotor) / 1000  # kW
    
    # Get engine data
    try:
        import TurboTech as trb
        max_pow, sfc = trb.params(altitude)
    except Exception as e:
        print(f"Warning: Could not load engine data: {e}")
        max_pow = 100  # Default if engine data unavailable
        sfc = 0.365
    
    # Display results
    print("\n" + "="*70)
    print("TRIM SETTINGS RESULTS")
    print("="*70)
    
    print("\nMain Rotor Control Inputs:")
    print(f"  - Collective Pitch (θ₀):        {th_0:.3f}°")
    print(f"  - Longitudinal Cyclic (θ₁ₛ):    {th_1s:.3f}°")
    print(f"  - Lateral Cyclic (θ₁c):         {th_1c:.3f}°")
    
    print("\nTail Rotor Control:")
    print(f"  - Collective Pitch (θ₀ₜ):       {th_0t:.3f}°")
    
    print("\nStabilizer Settings:")
    print(f"  - Horizontal Stabilizer AoA:    {aoa_hs:.3f}°")
    print(f"  - Vertical Stabilizer AoA:      {aoa_vs:.3f}°")
    
    print("\nForces and Moments:")
    print(f"  - Main Rotor Thrust (X): {Tx:.2f} N")
    print(f"  - Main Rotor Thrust (Y): {Ty:.2f} N")
    print(f"  - Main Rotor Thrust (Z): {Tz:.2f} N")
    print(f"  - Main Rotor Torque:     {Q:.2f} Nm")
    print(f"  - Tail Rotor Thrust:     {T_tr:.2f} N")
    print(f"  - Tail Rotor Torque:     {Q_tr:.2f} Nm")
    
    print("\nStabilizer Forces:")
    print(f"  - Horizontal Stabilizer Lift:  {lhs:.2f} N")
    print(f"  - Horizontal Stabilizer Drag:  {dhs:.2f} N")
    print(f"  - Vertical Stabilizer Lift:    {lvs:.2f} N")
    print(f"  - Vertical Stabilizer Drag:    {dvs:.2f} N")
    
    print("\nPower Requirements:")
    print(f"  - Main Rotor Power:      {p_main_rotor/1000:.2f} kW")
    print(f"  - Tail Rotor Power:      {p_tail_rotor/1000:.2f} kW")
    print(f"  - Total Power Required:  {p_total:.2f} kW")
    print(f"  - Maximum Available:     {max_pow:.2f} kW")
    print(f"  - Power Margin:          {max_pow - p_total:.2f} kW ({(max_pow-p_total)/max_pow*100:.1f}%)")
    
    print("\nRotor Speeds:")
    print(f"  - Main Rotor RPM:        {mr.rpm:.1f}")
    print(f"  - Tail Rotor RPM:        {tr.rpm:.1f}")
    
    print("\n" + "="*70)
    
    # Return trim settings as dictionary
    trim_data = {
        'velocity_ms': V,
        'velocity_kmh': V_kmh,
        'altitude_m': altitude,
        'weight_kg': weight_kg,
        'theta_0': th_0,
        'theta_1s': th_1s,
        'theta_1c': th_1c,
        'theta_0t': th_0t,
        'aoa_hs': aoa_hs,
        'aoa_vs': aoa_vs,
        'main_rotor_thrust_x': Tx,
        'main_rotor_thrust_y': Ty,
        'main_rotor_thrust_z': Tz,
        'main_rotor_torque': Q,
        'tail_rotor_thrust': T_tr,
        'tail_rotor_torque': Q_tr,
        'power_total_kw': p_total,
        'power_available_kw': max_pow,
        'main_rotor_rpm': mr.rpm,
        'tail_rotor_rpm': tr.rpm
    }
    
    return trim_data

if __name__ == "__main__":
    # Calculate trim settings for different weights
    weights = [1200, 1500, 1800]  # kg
    
    print("\n\nCalculating trim settings for different helicopter weights...")
    print("(Choose the weight that matches your helicopter configuration)")
    print("="*70)
    
    all_results = {}
    
    for weight in weights:
        result = calculate_trim_200kmh_2000m(weight_kg=weight)
        all_results[weight] = result
        print("\n")
        input(f"Press Enter to calculate for next weight...")
    
    print("\n\nSUMMARY TABLE FOR TEAM REPORT")
    print("="*70)
    print(f"{'Parameter':<30} | {'1200 kg':>12} | {'1500 kg':>12} | {'1800 kg':>12}")
    print("-"*70)
    
    params_to_show = [
        ('theta_0', 'Main Rotor θ₀ (deg)', '.3f'),
        ('theta_1s', 'Longitudinal Cyclic θ₁ₛ (deg)', '.3f'),
        ('theta_1c', 'Lateral Cyclic θ₁c (deg)', '.3f'),
        ('theta_0t', 'Tail Rotor θ₀ₜ (deg)', '.3f'),
        ('power_total_kw', 'Total Power (kW)', '.2f'),
    ]
    
    for key, label, fmt in params_to_show:
        values = [all_results[w][key] for w in weights]
        print(f"{label:<30} | {values[0]:>12{fmt}} | {values[1]:>12{fmt}} | {values[2]:>12{fmt}}")
    
    print("="*70)
    print("\nUse these values for Section 3.1 of your Team Report!")
    print("Copy the trim settings table for 200 km/h level flight at 2000 m AMSL")
