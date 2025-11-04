#!/usr/bin/env python3
"""
Individual Helicopter Mission Profiles
Generate Mission_Profile_A, B, C, D for individual compound helicopter design
"""

import sys
import os
import numpy as np
import matplotlib.pyplot as plt

# Add parent directory to path to import group modules
sys.path.append('..')

from utils import *
from lifting_surfaces import LiftingSurface
from forward_flight_sim import ForwardFlight
from mission_segments import *
from mission_planner import MissionPlanner


def create_individual_helicopter():
    """
    Create the individual compound helicopter design
    Based on compound_helicopter_design.json specifications
    """
    print("="*70)
    print("INDIVIDUAL COMPOUND HELICOPTER - MISSION ANALYSIS")
    print("="*70)
    
    # Airfoils
    naca0012 = Airfoil(C_l0=0, C_la=5.75, C_d0=0.0113, k=1.25, alpha_stall=16)
    naca23012 = Airfoil(C_l0=0.2, C_la=5.7, C_d0=0.007, k=1.1, alpha_stall=20)
    naca2412 = Airfoil(C_l0=0.22, C_la=5.5, C_d0=0.008, k=1.15, alpha_stall=18)
    
    # Main Rotor - 2 blades, larger radius
    blade_main = Blade(
        m=60,           # Mass per blade (kg)
        R=7.5,          # Radius (m) - from design
        Rcut=0.1,       # Root cutout
        c_root=0.50,    # Root chord (m)
        c_tip=0.28,     # Tip chord (m)
        theta_root=16,  # Root twist (deg)
        theta_tip=-2,   # Tip twist (deg)
        airfoil=naca23012
    )
    
    # Tail Rotor - 2 blades, smaller
    blade_tail = Blade(
        m=17.5,
        R=1.8,          # Smaller tail rotor
        Rcut=0.02,
        c_root=0.16,
        c_tip=0.10,
        theta_root=10,
        theta_tip=0,
        airfoil=naca0012
    )
    
    # Rotors - 2 blades each
    main_rotor = Rotor(b=2, omega=2*np.pi*320/60, blade=blade_main)  # 320 RPM
    tail_rotor = Rotor(b=2, omega=2*np.pi*1600/60, blade=blade_tail) # 1600 RPM
    
    # Fixed Wings - larger span for compound design
    wing = LiftingSurface(
        airfoil=naca23012,
        span=8.0,           # 8m span
        chord_root=1.2,     # Larger chord
        chord_tip=1.0,
        twist_root=5.0,
        twist_tip=-1.0,
        position=(-0.2, 0, -0.5),
        orientation='horizontal',
        name="Wing"
    )
    
    # Horizontal Stabilizer
    h_stab = LiftingSurface(
        airfoil=naca2412,
        span=2.2,
        chord_root=0.5,
        chord_tip=0.4,
        twist_root=-10.0,
        twist_tip=-10.0,
        position=(-8.6, 0, -0.35),
        orientation='horizontal',
        name="H-Stab"
    )
    
    # Vertical Stabilizer
    v_stab = LiftingSurface(
        airfoil=naca0012,
        span=2.0,
        chord_root=0.6,
        chord_tip=0.4,
        twist_root=0.0,
        twist_tip=0.0,
        position=(-8.5, 0, 0),
        orientation='vertical',
        name="V-Stab"
    )
    
    print(f"\nConfiguration:")
    print(f"  Main Rotor: R={blade_main.R}m, {main_rotor.b} blades, {main_rotor.omega*30/np.pi:.0f} RPM")
    print(f"  Tail Rotor: R={blade_tail.R}m, {tail_rotor.b} blades, {tail_rotor.omega*30/np.pi:.0f} RPM")
    print(f"  Wing Area: {wing.area():.2f} m²")
    print(f"  MTOW: 3800 kg (individual design)")
    
    # Tip Speed Check
    tip_speed = main_rotor.omega * blade_main.R
    a = (Atmosphere(3500).temperature()*1.4*287.05)**0.5
    Ma_max = tip_speed / a
    Ma_limit = 0.85
    print(f"  Main Rotor Tip Speed: {tip_speed:.1f} m/s (Ma={Ma_max:.3f}, Limit={Ma_limit})")
    
    if Ma_max >= Ma_limit:
        print("  WARNING: Main rotor tip speed exceeds limit!")
        main_rotor.omega = Ma_limit * a / blade_main.R
        print(f"  Adjusted Main Rotor Speed: {main_rotor.omega*30/np.pi:.1f} RPM")
    
    return main_rotor, tail_rotor, wing, h_stab, v_stab


def run_mission(name, mission_letter, segments, config, save_plot=True):
    """
    Run a mission and generate profile plot
    
    Args:
        name: Mission name/description
        mission_letter: Letter (A, B, C, D) for filename
        segments: List of mission segments
        config: Helicopter configuration dict
        save_plot: Whether to save the plot as PNG
    """
    print("\n" + "="*70)
    print(f"MISSION {name}")
    print("="*70)
    
    # Create helicopter
    h = Helicopter(
        mtow=config['mtow'],
        fuel=config['fuel'],
        sfc=config['sfc'],
        f=config['f'],
        lt=config['lt'],
        speed=0,
        altitude=config['altitude'],
        max_power=config['max_power'],
        rotor=config['rotor'],
        tail_rotor=config['tail_rotor'],
        payload=config['payload']
    )
    
    # Add lifting surfaces
    for s in config['surfaces']:
        h.add_lifting_surface(s)
    
    # Create mission planner
    p = MissionPlanner(h)
    for seg in segments:
        p.add_segment(seg)
    
    # Execute mission
    success = p.execute_mission()
    
    # Generate plot
    if success or len(p.time_history) > 0:
        if save_plot:
            # Save plot with custom filename
            save_mission_plot(p, mission_letter)
        else:
            p.plot_results()
    
    return success, p


def save_mission_plot(planner, mission_letter):
    """
    Save mission profile plot with custom formatting
    Similar to MissionPlanner.plot_results() but saves to file
    """
    if len(planner.time_history) == 0:
        return
    
    time_min = np.array(planner.time_history) / 60
    
    fig, axes = plt.subplots(4, 2, figsize=(14, 12))
    fig.suptitle(f'Individual Helicopter - Mission Profile {mission_letter}', 
                 fontsize=16, fontweight='bold')
    
    # Gross Weight vs Time
    axes[0, 0].plot(time_min, planner.weight_history, 'b-', linewidth=2)
    axes[0, 0].set_ylabel('Gross Weight (kg)', fontweight='bold')
    axes[0, 0].grid(True, alpha=0.3)
    axes[0, 0].set_title('Gross Weight vs Time')
    
    # Fuel vs Time
    axes[0, 1].plot(time_min, planner.fuel_history, 'r-', linewidth=2)
    axes[0, 1].set_ylabel('Fuel (kg)', fontweight='bold')
    axes[0, 1].grid(True, alpha=0.3)
    axes[0, 1].set_title('Fuel vs Time')
    
    # Fuel Burn Rate vs Time
    axes[1, 0].plot(time_min, planner.fuel_burn_rate_history, 'g-', linewidth=2)
    axes[1, 0].set_ylabel('Fuel Burn Rate (kg/h)', fontweight='bold')
    axes[1, 0].grid(True, alpha=0.3)
    axes[1, 0].set_title('Fuel Burn Rate vs Time')
    
    # Altitude vs Time
    axes[1, 1].plot(time_min, planner.altitude_history, 'm-', linewidth=2)
    axes[1, 1].set_ylabel('Altitude (m)', fontweight='bold')
    axes[1, 1].grid(True, alpha=0.3)
    axes[1, 1].set_title('Altitude vs Time')
    
    # Power vs Time
    axes[2, 0].plot(time_min, np.array(planner.power_history)/1000, 'b-', 
                    linewidth=2, label='Required')
    axes[2, 0].plot(time_min, np.array(planner.power_available_history)/1000, 'r--', 
                    linewidth=2, label='Available')
    axes[2, 0].set_ylabel('Power (kW)', fontweight='bold')
    axes[2, 0].grid(True, alpha=0.3)
    axes[2, 0].set_title('Power vs Time')
    axes[2, 0].legend()
    
    # Speed vs Time
    axes[2, 1].plot(time_min, np.array(planner.speed_history)*3.6, 'c-', linewidth=2)
    axes[2, 1].set_ylabel('Speed (km/h)', fontweight='bold')
    axes[2, 1].grid(True, alpha=0.3)
    axes[2, 1].set_title('Speed vs Time')
    
    # Climb Rate vs Time
    axes[3, 0].plot(time_min, planner.climb_rate_history, 'orange', linewidth=2)
    axes[3, 0].set_ylabel('Climb Rate (m/s)', fontweight='bold')
    axes[3, 0].set_xlabel('Time (min)', fontweight='bold')
    axes[3, 0].grid(True, alpha=0.3)
    axes[3, 0].set_title('Climb Rate vs Time')
    axes[3, 0].axhline(y=0, color='k', linestyle='--', alpha=0.5)
    
    # Distance vs Time
    axes[3, 1].plot(time_min, np.array(planner.distance_history)/1000, 'brown', linewidth=2)
    axes[3, 1].set_ylabel('Distance (km)', fontweight='bold')
    axes[3, 1].set_xlabel('Time (min)', fontweight='bold')
    axes[3, 1].grid(True, alpha=0.3)
    axes[3, 1].set_title('Distance vs Time')
    
    # Add segment boundaries
    for ax_row in axes:
        for ax in ax_row:
            for start, end, name in planner.segment_boundaries:
                ax.axvline(x=start/60, color='gray', linestyle='--', alpha=0.3, linewidth=0.8)
    
    plt.tight_layout()
    
    # Save to file
    filename = f'Mission_Profile_{mission_letter}.png'
    plt.savefig(filename, dpi=300, bbox_inches='tight')
    print(f"✓ Mission profile saved to {filename}")
    plt.close()


def main():
    """
    Main function to run all missions for individual helicopter
    """
    # Create individual helicopter
    main_rotor, tail_rotor, wing, h_stab, v_stab = create_individual_helicopter()
    
    # Base configuration for individual helicopter
    # MTOW: 3800 kg (vs 2800 kg group)
    # Fuel: 500 kg (vs 560 kg group)
    # Max Power: 2600 kW (vs 2400 kW group) - larger engines for heavier helicopter
    config = {
        'mtow': 3800,
        'fuel': 500,
        'sfc': 0.25,      # Same SFC
        'f': 6,
        'lt': 9,
        'altitude': 2000,
        'max_power': 2600,  # Increased power for heavier design
        'rotor': main_rotor,
        'tail_rotor': tail_rotor,
        'payload': 700,     # 10 passengers @ 70 kg each
        'surfaces': [wing, h_stab, v_stab]
    }
    
    # ========================================================================
    # MISSION A: Troop Drop
    # ========================================================================
    mission_a = [
        HoverSegment(60, 2000),
        VerticalClimbSegment(5, 2040),
        ClimbDescentSegment(150/3.6, 3, 2500, 50/3.6),
        LevelFlightSegment(200/3.6, 15000, 2500, 50/3.6),
        ClimbDescentSegment(150/3.6, -2, 2400, 50/3.6),
        HoverSegment(60, 2400),
        VerticalClimbSegment(-3, 2380),
        PayloadChangeSegment(-700),  # DROP payload (700 kg vs 560 kg)
        VerticalClimbSegment(5, 2400),
        ClimbDescentSegment(150/3.6, 3, 2600, -50/3.6),
        LevelFlightSegment(200/3.6, 15000, 2600, -50/3.6),
        ClimbDescentSegment(150/3.6, -3, 2020, -50/3.6),
        VerticalClimbSegment(-3, 2000),
    ]
    
    # ========================================================================
    # MISSION B: Troop Pickup
    # ========================================================================
    config_b = config.copy()
    config_b['payload'] = 0  # Start with NO payload
    mission_b = [
        HoverSegment(60, 2000),
        VerticalClimbSegment(5, 2040),
        ClimbDescentSegment(150/3.6, 3, 2500, 50/3.6),
        LevelFlightSegment(200/3.6, 15000, 2500, 50/3.6),
        ClimbDescentSegment(150/3.6, -2, 2400, 50/3.6),
        HoverSegment(60, 2400),
        VerticalClimbSegment(-3, 2380),
        PayloadChangeSegment(700),   # PICKUP payload (700 kg)
        VerticalClimbSegment(5, 2400),
        ClimbDescentSegment(150/3.6, 3, 2600, -50/3.6),
        LevelFlightSegment(200/3.6, 15000, 2600, -50/3.6),
        ClimbDescentSegment(150/3.6, -3, 2020, -50/3.6),
        VerticalClimbSegment(-3, 2000),
    ]
    
    # ========================================================================
    # MISSION C: Fuel Exhaustion Test
    # ========================================================================
    mission_c = [
        HoverSegment(60, 2000),
        VerticalClimbSegment(5, 2040),
        ClimbDescentSegment(150/3.6, 3, 2500, 50/3.6),
        LevelFlightSegment(200/3.6, 15000, 2500, 50/3.6),
        ClimbDescentSegment(150/3.6, -2, 2400, 50/3.6),
        HoverSegment(60, 2400),
        VerticalClimbSegment(-3, 2380),
        PayloadChangeSegment(700),   # PICKUP payload
        VerticalClimbSegment(5, 2400),
        ClimbDescentSegment(150/3.6, 3, 2600, -50/3.6),
        LevelFlightSegment(200/3.6, 300000, 2600, -50/3.6),  # VERY LONG - runs out of fuel
        ClimbDescentSegment(150/3.6, -3, 2020, -50/3.6),
        VerticalClimbSegment(-3, 2000),
    ]
    
    # ========================================================================
    # MISSION D: Power Limit Test
    # ========================================================================
    mission_d = [
        HoverSegment(60, 2000),
        VerticalClimbSegment(5, 2040),
        ClimbDescentSegment(150/3.6, 3, 2500, 50/3.6),
        LevelFlightSegment(150/3.6, 5000, 4600, 50/3.6),
        ClimbDescentSegment(150/3.6, -2, 4500, 50/3.6),
        HoverSegment(120, 4500),  # Hover at high altitude - tests power limits
    ]
    
    # Run all missions
    s_a, p_a = run_mission("A: Troop Drop", "A", mission_a, config)
    s_b, p_b = run_mission("B: Troop Pickup", "B", mission_b, config_b)
    s_c, p_c = run_mission("C: Fuel Exhaustion Test", "C", mission_c, config_b)
    s_d, p_d = run_mission("D: Power Limit Test", "D", mission_d, config)
    
    # Results Summary
    print("\n" + "="*70)
    print("INDIVIDUAL HELICOPTER - MISSION RESULTS SUMMARY")
    print("="*70)
    print(f"Mission A (Troop Drop):     {'✓ SUCCESS' if s_a else '✗ FAILED - ' + p_a.failure_reason}")
    print(f"Mission B (Troop Pickup):   {'✓ SUCCESS' if s_b else '✗ FAILED - ' + p_b.failure_reason}")
    print(f"Mission C (Fuel Test):      {'✗ FAILED - ' + p_c.failure_reason if not s_c else '⚠ Unexpected Success'}")
    print(f"Mission D (Power Test):     {'✗ FAILED - ' + p_d.failure_reason if not s_d else '⚠ Unexpected Success'}")
    print("="*70)
    
    print("\n✓ Mission profile plots generated:")
    print("  • Mission_Profile_A.png - Troop Drop")
    print("  • Mission_Profile_B.png - Troop Pickup")
    print("  • Mission_Profile_C.png - Fuel Exhaustion")
    print("  • Mission_Profile_D.png - Power Limit")
    print("\nFiles saved in: indivisual-design/")
    
    return {
        'mission_a': {'success': s_a, 'planner': p_a},
        'mission_b': {'success': s_b, 'planner': p_b},
        'mission_c': {'success': s_c, 'planner': p_c},
        'mission_d': {'success': s_d, 'planner': p_d}
    }


if __name__ == "__main__":
    results = main()
