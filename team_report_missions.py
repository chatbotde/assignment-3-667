"""
TEAM REPORT - Section 4: Mission Planner Test
This script runs the 4 required missions for the team report

Mission A: Successful troop drop
Mission B: Successful payload pickup
Mission C: Fuel-limited unsuccessful payload pickup
Mission D: Power-limited unsuccessful payload drop
"""

import sys
import numpy as np
import matplotlib.pyplot as plt

# Import all necessary modules
import Main_rotor as mr
import Tail_rotor as tr
import isa
import TurboTech as trb
import dynamics as dyn
import HorotzintalStabilizer as hs
import VerticalStabilizer as vs

# Vehicle dynamic constants
Xmr = dyn.Xmr
Xtr = dyn.Xtr
Zmr = dyn.Zmr
Ztr = dyn.Ztr
Xvs = dyn.Xvs
ipl = 10  # % installed power loss
f = dyn.f

# Global arrays for plotting - Initialize with default values
tt = np.zeros(2000)
ci = 0
ar1 = np.zeros(2000)  # Gross Weight
ar2 = np.zeros(2000)  # Fuel Weight
ar3 = np.zeros(2000)  # Altitude
ar4 = np.zeros(2000)  # Climb Rate
ar5 = np.zeros(2000)  # Fuel Burn Rate
ar61 = np.zeros(2000)  # Available Power
ar62 = np.zeros(2000)  # Required Power
ar7 = np.zeros(2000)  # Speed
ar8 = np.zeros(2000)  # Distance

def reset_mission():
    """Reset all global arrays for new mission"""
    global tt, ci, ar1, ar2, ar3, ar4, ar5, ar61, ar62, ar7, ar8
    tt = np.zeros(2000)
    ci = 0
    ar1 = np.zeros(2000)  # Gross Weight
    ar2 = np.zeros(2000)  # Fuel Weight
    ar3 = np.zeros(2000)  # Altitude
    ar4 = np.zeros(2000)  # Climb Rate
    ar5 = np.zeros(2000)  # Fuel Burn Rate
    ar61 = np.zeros(2000)  # Available Power
    ar62 = np.zeros(2000)  # Required Power
    ar7 = np.zeros(2000)  # Speed
    ar8 = np.zeros(2000)  # Distance

def p_trim_fwd(V, W, rho, a_s, incl):
    """Calculate power required for forward flight trim"""
    th_1s = 2
    th_1c = 2
    th_0 = 6
    th_0t = 3
    aoa_hs = -7
    aoa_vs = -4
    incl = incl * np.pi / 180
    
    Tx, Ty, Tz, Q = mr.params(th_1c, th_1s, th_0, th_0t, rho, a_s, V, f, aoa_hs, aoa_vs, W, incl)
    T_tr, Q_tr = tr.params(th_0t, rho, a_s)
    lvs, dvs = vs.Coeff(aoa_vs)
    lhs, dhs = hs.Coeff(aoa_hs)
    lvs = lvs * 0.5 * rho * V * V
    dvs = dvs * 0.5 * rho * V * V
    lhs = lhs * 0.5 * rho * V * V
    dhs = dhs * 0.5 * rho * V * V

    T_req = (Q + Xmr * Ty - lvs * Xvs) / Xtr
    err = W * np.cos(incl) - lhs - Tz
    er = T_req - T_tr
    
    while (np.abs(err) > 1 or np.abs(er) > 0.3):
        T_req = (Q + Xmr * Ty - lvs * Xvs) / Xtr
        kp = 0.02
        T_tr, Q_tr = tr.params(th_0t, rho, a_s)
        er = T_req - T_tr
        while (np.abs(er) > 0.1):
            th_0t = th_0t + kp * er
            T_tr, Q_tr = tr.params(th_0t, rho, a_s)
            er = T_req - T_tr
        kp = 0.005
        Tx, Ty, Tz, Q = mr.params(th_1c, th_1s, th_0, th_0t, rho, a_s, V, f, aoa_hs, aoa_vs, W, incl)
        err = W * np.cos(incl) - lhs - Tz
        while (np.abs(err) > 1):
            th_0 = th_0 + err * kp
            Tx, Ty, Tz, Q = mr.params(th_1c, th_1s, th_0, th_0t, rho, a_s, V, f, aoa_hs, aoa_vs, W, incl)
            err = W * np.cos(incl) - lhs - Tz
        T_req = (Q + Xmr * Ty - lvs * Xvs) / Xtr
        er = T_req - T_tr
    
    p = (1 + (ipl / 100)) * ((Q * mr.rpm + Q_tr * tr.rpm) * np.pi / 30)
    
    if (th_0 > 16):
        raise Exception("Blade Stall Reached!")
    
    return p

def hover(m_dry, m_fuel, alt, del_t, t_i, d_i):
    """Hover for specified time"""
    global ci
    dt = 10
    mf = m_fuel
    m = m_dry + m_fuel
    time = t_i
    
    while time < t_i + del_t:
        tt[ci] = time
        ar1[ci] = m
        ar2[ci] = mf
        ar3[ci] = alt
        ar4[ci] = 0

        max_pow, sfchr = trb.params(alt)
        temp, press, rho, a_s = isa.atmosphere_conditions(alt)
        
        th_0, p_tot_m, q = mr.mr_req(m * 9.81, 0, rho, a_s)
        T_t = q / Xtr
        th_0_t, p_tot_t = tr.tr_req(T_t, rho, a_s)
        p_tot = (1 + ipl / 100) * (p_tot_m + p_tot_t) / 1000
        
        if max_pow < p_tot:
            raise Exception(f"Insufficient Power at hover (need {p_tot:.1f} kW, have {max_pow:.1f} kW)")
        
        fc = sfchr * p_tot / 3600
        mf = mf - (fc * dt)
        m = m - (fc * dt)
        
        ar5[ci] = fc
        ar61[ci] = max_pow
        ar62[ci] = p_tot
        ar7[ci] = 0
        ar8[ci] = d_i
        ci += 1
        time = time + dt
        
        if mf <= 0:
            raise Exception(f"Fuel exhausted during hover at t={time:.1f}s")
    
    return time, alt, mf, d_i

def vert_asc(m_dry, m_fuel, V, vw, alt, spec_alt, t_i, d_i):
    """Vertical ascent"""
    global ci
    dt = ((spec_alt - alt) / V) / np.ceil((spec_alt - alt) / (V * 5))
    mf = m_fuel
    m = m_dry + m_fuel
    time = t_i

    while alt < spec_alt - 0.1:
        tt[ci] = time
        ar1[ci] = m
        ar2[ci] = mf
        ar3[ci] = alt
        ar4[ci] = V

        max_pow, sfchr = trb.params(alt)
        temp, press, rho, a_s = isa.atmosphere_conditions(alt)
        
        th_0, p_tot_m, q = mr.mr_req(m * 9.81, V + vw, rho, a_s)
        T_t = q / Xtr
        th_0_t, p_tot_t = tr.tr_req(T_t, rho, a_s)
        p_tot = (1 + ipl / 100) * (p_tot_m + p_tot_t) / 1000
        p_tot = p_tot + m * 9.81 * V / 1000

        if max_pow < p_tot:
            raise Exception(f"Insufficient Power during climb at {alt:.0f}m")
        
        fc = sfchr * p_tot / 3600
        mf = mf - (fc * dt)
        m = m - (fc * dt)
        alt = alt + (V * dt)
        
        ar5[ci] = fc
        ar61[ci] = max_pow
        ar62[ci] = p_tot
        ar7[ci] = 0
        ar8[ci] = d_i
        ci += 1
        time = time + dt
        
        if mf <= 0:
            raise Exception(f"Fuel exhausted during climb at {alt:.0f}m")
    
    return time, alt, mf, d_i

def vert_des(m_dry, m_fuel, V, vw, alt, spec_alt, t_i, d_i):
    """Vertical descent"""
    global ci
    dt = ((alt - spec_alt) / V) / np.ceil((alt - spec_alt) / (V * 5))
    mf = m_fuel
    m = m_dry + m_fuel
    time = t_i

    while alt > spec_alt + 0.1:
        tt[ci] = time
        ar1[ci] = m
        ar2[ci] = mf
        ar3[ci] = alt
        ar4[ci] = -V

        max_pow, sfchr = trb.params(alt)
        temp, press, rho, a_s = isa.atmosphere_conditions(alt)
        
        th_0, p_tot_m, q = mr.mr_req(m * 9.81, -V - vw, rho, a_s)
        T_t = q / Xtr
        th_0_t, p_tot_t = tr.tr_req(T_t, rho, a_s)
        p_tot = (1 + ipl / 100) * (p_tot_m + p_tot_t) / 1000
        p_tot = p_tot - m * 9.81 * V / 1000

        if max_pow < p_tot:
            raise Exception(f"Insufficient Power during descent at {alt:.0f}m")
        
        fc = sfchr * p_tot / 3600
        mf = mf - (fc * dt)
        m = m - (fc * dt)
        alt = alt - (V * dt)
        
        ar5[ci] = fc
        ar61[ci] = max_pow
        ar62[ci] = p_tot
        ar7[ci] = 0
        ar8[ci] = d_i
        ci += 1
        time = time + dt
        
        if mf <= 0:
            raise Exception(f"Fuel exhausted during descent at {alt:.0f}m")
    
    return time, alt, mf, d_i

def fwd_flight(m_dry, m_fuel, V, vw, rng, alt, t_i, d_i):
    """Forward flight"""
    global ci
    temp, press, rho, a_s = isa.atmosphere_conditions(alt)
    m = m_dry + m_fuel
    t_f = t_i + rng / V
    step = int(np.ceil((t_f - t_i) / 300))  # Update every 5 minutes
    step = max(step, 1)
    dt = (t_f - t_i) / step
    
    for t in np.linspace(t_i, t_f - dt, step):
        tt[ci] = t
        ar1[ci] = m
        ar2[ci] = m_fuel
        ar3[ci] = alt
        ar4[ci] = 0
        
        p_req = p_trim_fwd(V + vw, 9.81 * m, rho, a_s, 0) / 1000
        max_pow, sfc = trb.params(alt)
        
        if (p_req > max_pow):
            raise Exception(f"Insufficient Power for forward flight (need {p_req:.1f} kW, have {max_pow:.1f} kW)")
        
        fc = p_req * sfc / 3600
        m_fuel = m_fuel - (fc * dt)
        m = m - (fc * dt)
        
        ar5[ci] = fc
        ar61[ci] = max_pow
        ar62[ci] = p_req
        ar7[ci] = V
        ar8[ci] = d_i + V * (t - t_i)
        ci += 1
        
        if m_fuel <= 0:
            raise Exception(f"Fuel exhausted during forward flight after {(t-t_i)/60:.1f} minutes")
    
    return t_f, alt, m_fuel, d_i + rng

def plot_mission_results(mission_name, success=True):
    """Generate all 8 required plots for a mission"""
    fig, axes = plt.subplots(4, 2, figsize=(16, 12))
    status = "SUCCESSFUL" if success else "FAILED"
    fig.suptitle(f'Mission {mission_name} - {status}', fontsize=18, fontweight='bold')
    
    # Plot 1: Gross Weight
    axes[0, 0].plot(tt[0:ci], ar1[0:ci], 'b-', linewidth=2)
    axes[0, 0].set_xlabel('Time (s)', fontsize=12)
    axes[0, 0].set_ylabel('Gross Weight (kg)', fontsize=12)
    axes[0, 0].grid(True, alpha=0.3)
    axes[0, 0].set_title('Gross Weight vs Time')
    
    # Plot 2: Fuel Weight
    axes[0, 1].plot(tt[0:ci], ar2[0:ci], 'g-', linewidth=2)
    axes[0, 1].set_xlabel('Time (s)', fontsize=12)
    axes[0, 1].set_ylabel('Fuel Weight (kg)', fontsize=12)
    axes[0, 1].grid(True, alpha=0.3)
    axes[0, 1].set_title('Fuel Weight vs Time')
    
    # Plot 3: Fuel Burn Rate
    axes[1, 0].plot(tt[0:ci], ar5[0:ci], 'r-', linewidth=2)
    axes[1, 0].set_xlabel('Time (s)', fontsize=12)
    axes[1, 0].set_ylabel('Fuel Burn Rate (kg/s)', fontsize=12)
    axes[1, 0].grid(True, alpha=0.3)
    axes[1, 0].set_title('Fuel Burn Rate vs Time')
    
    # Plot 4: Altitude
    axes[1, 1].plot(tt[0:ci], ar3[0:ci], 'm-', linewidth=2)
    axes[1, 1].set_xlabel('Time (s)', fontsize=12)
    axes[1, 1].set_ylabel('Altitude AMSL (m)', fontsize=12)
    axes[1, 1].grid(True, alpha=0.3)
    axes[1, 1].set_title('Altitude vs Time')
    
    # Plot 5: Total Power Required vs Available Power
    axes[2, 0].plot(tt[0:ci], ar61[0:ci], 'g--', linewidth=2, label='Available Power')
    axes[2, 0].plot(tt[0:ci], ar62[0:ci], 'r-', linewidth=2, label='Required Power')
    axes[2, 0].set_xlabel('Time (s)', fontsize=12)
    axes[2, 0].set_ylabel('Power (kW)', fontsize=12)
    axes[2, 0].grid(True, alpha=0.3)
    axes[2, 0].legend(fontsize=10)
    axes[2, 0].set_title('Power vs Time')
    
    # Plot 6: Speed
    axes[2, 1].plot(tt[0:ci], ar7[0:ci], 'c-', linewidth=2)
    axes[2, 1].set_xlabel('Time (s)', fontsize=12)
    axes[2, 1].set_ylabel('Speed (m/s)', fontsize=12)
    axes[2, 1].grid(True, alpha=0.3)
    axes[2, 1].set_title('Speed vs Time')
    
    # Plot 7: Climb Rate
    axes[3, 0].plot(tt[0:ci], ar4[0:ci], 'orange', linewidth=2)
    axes[3, 0].set_xlabel('Time (s)', fontsize=12)
    axes[3, 0].set_ylabel('Climb Rate (m/s)', fontsize=12)
    axes[3, 0].grid(True, alpha=0.3)
    axes[3, 0].set_title('Climb Rate vs Time')
    
    # Plot 8: Distance Covered
    axes[3, 1].plot(tt[0:ci], ar8[0:ci]/1000, 'brown', linewidth=2)
    axes[3, 1].set_xlabel('Time (s)', fontsize=12)
    axes[3, 1].set_ylabel('Distance (km)', fontsize=12)
    axes[3, 1].grid(True, alpha=0.3)
    axes[3, 1].set_title('Distance Covered vs Time')
    
    plt.tight_layout()
    plt.savefig(f'Mission_{mission_name}_plots.png', dpi=300, bbox_inches='tight')
    print(f'Plots saved as: Mission_{mission_name}_plots.png')
    plt.show()

# ============================================================================
# MISSION A: Successful Troop Drop
# ============================================================================
def mission_A():
    """
    Mission A: Successful Troop Drop
    - Start at base (2000m) with 8 troops (560 kg)
    - Fly to destination 100 km away
    - Drop troops
    - Return to base
    """
    print('\n' + '='*70)
    print('MISSION A: SUCCESSFUL TROOP DROP')
    print('='*70)
    
    reset_mission()
    
    alt = 2000  # m AMSL
    m_dry = 1200  # kg (helicopter empty weight)
    troops_mass = 560  # kg (8 people × 70 kg)
    m_fuel = 250  # kg (sufficient fuel)
    
    cruise_speed = 55  # m/s (~200 km/h)
    cruise_alt = 2500  # m
    distance = 100000  # m (100 km)
    
    t = 0
    d = 0
    
    try:
        print('\nPhase 1: Climb to cruise altitude with troops...')
        t, alt, m_fuel, d = vert_asc(m_dry + troops_mass, m_fuel, 5, 0, alt, cruise_alt, t, d)
        
        print('Phase 2: Cruise to destination...')
        t, alt, m_fuel, d = fwd_flight(m_dry + troops_mass, m_fuel, cruise_speed, 0, distance, alt, t, d)
        
        print('Phase 3: Descend to drop zone...')
        t, alt, m_fuel, d = vert_des(m_dry + troops_mass, m_fuel, 3, 0, alt, 2000, t, d)
        
        print('Phase 4: Hover and drop troops...')
        t, alt, m_fuel, d = hover(m_dry + troops_mass, m_fuel, alt, 30, t, d)
        print(f'>>> DROPPING TROOPS: {troops_mass} kg')
        m_dry_new = m_dry  # Troops dropped
        
        print('\nPhase 5: Climb for return journey...')
        t, alt, m_fuel, d = vert_asc(m_dry_new, m_fuel, 5, 0, alt, cruise_alt, t, d)
        
        print('Phase 6: Cruise back to base...')
        t, alt, m_fuel, d = fwd_flight(m_dry_new, m_fuel, cruise_speed, 0, distance, alt, t, d)
        
        print('Phase 7: Descend to base...')
        t, alt, m_fuel, d = vert_des(m_dry_new, m_fuel, 3, 0, alt, 2000, t, d)
        
        print('\n' + '='*70)
        print('MISSION A: COMPLETED SUCCESSFULLY!')
        print(f'Total time: {t/60:.2f} minutes | Fuel remaining: {m_fuel:.2f} kg')
        print('='*70)
        
        plot_mission_results('A_Troop_Drop', success=True)
        return True
        
    except Exception as e:
        print(f'\nMISSION A FAILED: {str(e)}')
        print(f'Failed at t={tt[ci-1]/60:.2f} min, alt={ar3[ci-1]:.0f}m, fuel={ar2[ci-1]:.1f}kg')
        plot_mission_results('A_Troop_Drop', success=False)
        return False

# ============================================================================
# MISSION B: Successful Payload Pickup
# ============================================================================
def mission_B():
    """
    Mission B: Successful Payload Pickup
    - Start at base (2000m) without payload
    - Fly to pickup location 80 km away
    - Pick up payload (400 kg)
    - Return to base
    """
    print('\n' + '='*70)
    print('MISSION B: SUCCESSFUL PAYLOAD PICKUP')
    print('='*70)
    
    reset_mission()
    
    alt = 2000
    m_dry = 1200  # kg
    payload_mass = 400  # kg
    m_fuel = 220  # kg
    
    cruise_speed = 50  # m/s
    cruise_alt = 2300  # m
    distance = 80000  # m (80 km)
    
    t = 0
    d = 0
    
    try:
        print('\nPhase 1: Climb to cruise altitude...')
        t, alt, m_fuel, d = vert_asc(m_dry, m_fuel, 4, 0, alt, cruise_alt, t, d)
        
        print('Phase 2: Cruise to pickup location...')
        t, alt, m_fuel, d = fwd_flight(m_dry, m_fuel, cruise_speed, 0, distance, alt, t, d)
        
        print('Phase 3: Descend to pickup zone...')
        t, alt, m_fuel, d = vert_des(m_dry, m_fuel, 3, 0, alt, 2000, t, d)
        
        print('Phase 4: Hover and pick up payload...')
        t, alt, m_fuel, d = hover(m_dry, m_fuel, alt, 20, t, d)
        print(f'>>> PICKING UP PAYLOAD: {payload_mass} kg')
        m_dry_new = m_dry + payload_mass
        
        print('\nPhase 5: Climb for return journey...')
        t, alt, m_fuel, d = vert_asc(m_dry_new, m_fuel, 4, 0, alt, cruise_alt, t, d)
        
        print('Phase 6: Cruise back to base...')
        t, alt, m_fuel, d = fwd_flight(m_dry_new, m_fuel, cruise_speed, 0, distance, alt, t, d)
        
        print('Phase 7: Descend to base...')
        t, alt, m_fuel, d = vert_des(m_dry_new, m_fuel, 3, 0, alt, 2000, t, d)
        
        print('\n' + '='*70)
        print('MISSION B: COMPLETED SUCCESSFULLY!')
        print(f'Total time: {t/60:.2f} minutes | Fuel remaining: {m_fuel:.2f} kg')
        print('='*70)
        
        plot_mission_results('B_Payload_Pickup', success=True)
        return True
        
    except Exception as e:
        print(f'\nMISSION B FAILED: {str(e)}')
        print(f'Failed at t={tt[ci-1]/60:.2f} min, alt={ar3[ci-1]:.0f}m, fuel={ar2[ci-1]:.1f}kg')
        plot_mission_results('B_Payload_Pickup', success=False)
        return False

# ============================================================================
# MISSION C: Fuel-Limited Unsuccessful Payload Pickup
# ============================================================================
def mission_C():
    """
    Mission C: Fuel-Limited Unsuccessful Payload Pickup
    - Insufficient fuel scenario
    - Should fail due to fuel exhaustion
    """
    print('\n' + '='*70)
    print('MISSION C: FUEL-LIMITED UNSUCCESSFUL PAYLOAD PICKUP')
    print('='*70)
    
    reset_mission()
    
    alt = 2000
    m_dry = 1200
    payload_mass = 500  # kg
    m_fuel = 100  # kg (INSUFFICIENT FUEL - mission designed to fail)
    
    cruise_speed = 55
    cruise_alt = 2500
    distance = 120000  # m (120 km - far distance)
    
    t = 0
    d = 0
    
    try:
        print('\nPhase 1: Climb to cruise altitude...')
        t, alt, m_fuel, d = vert_asc(m_dry, m_fuel, 5, 0, alt, cruise_alt, t, d)
        
        print('Phase 2: Cruise to pickup location (WILL RUN OUT OF FUEL)...')
        t, alt, m_fuel, d = fwd_flight(m_dry, m_fuel, cruise_speed, 0, distance, alt, t, d)
        
        # Should not reach here
        print('Phase 3: Descend to pickup zone...')
        t, alt, m_fuel, d = vert_des(m_dry, m_fuel, 3, 0, alt, 2000, t, d)
        
        print('\n' + '='*70)
        print('MISSION C: UNEXPECTEDLY COMPLETED (Should have failed!)')
        print('='*70)
        
        plot_mission_results('C_Fuel_Limited', success=True)
        return True
        
    except Exception as e:
        print(f'\n{"="*70}')
        print(f'MISSION C FAILED AS EXPECTED: {str(e)}')
        print(f'Failed at t={tt[ci-1]/60:.2f} min, alt={ar3[ci-1]:.0f}m')
        print(f'Distance covered: {ar8[ci-1]/1000:.1f} km | Fuel left: {ar2[ci-1]:.1f} kg')
        print('='*70)
        
        plot_mission_results('C_Fuel_Limited', success=False)
        return False

# ============================================================================
# MISSION D: Power-Limited Unsuccessful Payload Drop
# ============================================================================
def mission_D():
    """
    Mission D: Power-Limited Unsuccessful Payload Drop
    - Heavy payload at high altitude
    - Should fail due to insufficient power
    """
    print('\n' + '='*70)
    print('MISSION D: POWER-LIMITED UNSUCCESSFUL PAYLOAD DROP')
    print('='*70)
    
    reset_mission()
    
    alt = 3500  # Starting at high altitude
    m_dry = 1400  # kg (heavier helicopter)
    payload_mass = 700  # kg (full load - HEAVY)
    m_fuel = 200  # kg
    
    cruise_speed = 65  # m/s (high speed)
    cruise_alt = 4900  # m (near service ceiling - WILL CAUSE POWER ISSUES)
    
    t = 0
    d = 0
    
    try:
        print('\nPhase 1: Attempting aggressive climb to high altitude (WILL FAIL)...')
        t, alt, m_fuel, d = vert_asc(m_dry + payload_mass, m_fuel, 8, 0, alt, cruise_alt, t, d)
        
        # Should not reach here
        print('Phase 2: Cruise at high altitude...')
        t, alt, m_fuel, d = fwd_flight(m_dry + payload_mass, m_fuel, cruise_speed, 0, 50000, alt, t, d)
        
        print('\n' + '='*70)
        print('MISSION D: UNEXPECTEDLY COMPLETED (Should have failed!)')
        print('='*70)
        
        plot_mission_results('D_Power_Limited', success=True)
        return True
        
    except Exception as e:
        print(f'\n{"="*70}')
        print(f'MISSION D FAILED AS EXPECTED: {str(e)}')
        print(f'Failed at t={tt[ci-1]/60:.2f} min, alt={ar3[ci-1]:.0f}m')
        print(f'Gross weight: {ar1[ci-1]:.0f} kg')
        print('='*70)
        
        plot_mission_results('D_Power_Limited', success=False)
        return False

# ============================================================================
# MAIN EXECUTION
# ============================================================================
if __name__ == "__main__":
    print("\n" + "="*70)
    print("TEAM REPORT - SECTION 4: MISSION PLANNER TEST")
    print("Running 4 Required Missions")
    print("="*70)
    
    missions = [
        ("A", "Successful Troop Drop", mission_A),
        ("B", "Successful Payload Pickup", mission_B),
        ("C", "Fuel-Limited (Designed to Fail)", mission_C),
        ("D", "Power-Limited (Designed to Fail)", mission_D)
    ]
    
    results = {}
    
    for mission_id, description, mission_func in missions:
        print(f"\n\n{'*'*70}")
        print(f"Starting Mission {mission_id}: {description}")
        print('*'*70)
        
        try:
            success = mission_func()
            results[mission_id] = "SUCCESS" if success else "FAILED (as designed)"
        except Exception as e:
            results[mission_id] = f"ERROR: {str(e)}"
        
        input("\nPress Enter to continue to next mission...")
    
    # Final Summary
    print("\n\n" + "="*70)
    print("MISSION SUMMARY - ALL 4 MISSIONS COMPLETED")
    print("="*70)
    for mission_id, result in results.items():
        print(f"Mission {mission_id}: {result}")
    print("="*70)
    print("\nAll plots have been saved as PNG files in the current directory.")
    print("Use these plots for Section 4 of your team report!")
