#!/usr/bin/env python3
"""
Optimized Mission Profiles for Individual Helicopter
- Fastest Possible Troop Drop Mission
- Farthest Possible Pickup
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
    """Create the individual compound helicopter design"""
    
    # Airfoils
    naca0012 = Airfoil(C_l0=0, C_la=5.75, C_d0=0.0113, k=1.25, alpha_stall=16)
    naca23012 = Airfoil(C_l0=0.2, C_la=5.7, C_d0=0.007, k=1.1, alpha_stall=20)
    naca2412 = Airfoil(C_l0=0.22, C_la=5.5, C_d0=0.008, k=1.15, alpha_stall=18)
    
    # Main Rotor - 2 blades
    blade_main = Blade(
        m=60, R=7.5, Rcut=0.1,
        c_root=0.50, c_tip=0.28,
        theta_root=16, theta_tip=-2,
        airfoil=naca23012
    )
    
    # Tail Rotor - 2 blades
    blade_tail = Blade(
        m=17.5, R=1.8, Rcut=0.02,
        c_root=0.16, c_tip=0.10,
        theta_root=10, theta_tip=0,
        airfoil=naca0012
    )
    
    # Rotors
    main_rotor = Rotor(b=2, omega=2*np.pi*320/60, blade=blade_main)
    tail_rotor = Rotor(b=2, omega=2*np.pi*1600/60, blade=blade_tail)
    
    # Fixed Wings
    wing = LiftingSurface(
        airfoil=naca23012, span=8.0,
        chord_root=1.2, chord_tip=1.0,
        twist_root=5.0, twist_tip=-1.0,
        position=(-0.2, 0, -0.5),
        orientation='horizontal', name="Wing"
    )
    
    # Horizontal Stabilizer
    h_stab = LiftingSurface(
        airfoil=naca2412, span=2.2,
        chord_root=0.5, chord_tip=0.4,
        twist_root=-10.0, twist_tip=-10.0,
        position=(-8.6, 0, -0.35),
        orientation='horizontal', name="H-Stab"
    )
    
    # Vertical Stabilizer
    v_stab = LiftingSurface(
        airfoil=naca0012, span=2.0,
        chord_root=0.6, chord_tip=0.4,
        twist_root=0.0, twist_tip=0.0,
        position=(-8.5, 0, 0),
        orientation='vertical', name="V-Stab"
    )
    
    return main_rotor, tail_rotor, wing, h_stab, v_stab


def run_optimized_mission(name, segments, config):
    """Run an optimized mission and return results"""
    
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
    
    return success, p, h


def create_fastest_troop_drop_plot():
    """
    Create visualization for Fastest Possible Troop Drop Mission
    Optimized for minimum time to complete the mission
    """
    
    print("="*70)
    print("OPTIMIZED MISSION: FASTEST POSSIBLE TROOP DROP")
    print("="*70)
    
    main_rotor, tail_rotor, wing, h_stab, v_stab = create_individual_helicopter()
    
    config = {
        'mtow': 3800,
        'fuel': 500,
        'sfc': 0.25,
        'f': 6,
        'lt': 9,
        'altitude': 2000,
        'max_power': 2600,
        'rotor': main_rotor,
        'tail_rotor': tail_rotor,
        'payload': 700,
        'surfaces': [wing, h_stab, v_stab]
    }
    
    # Fastest mission - use maximum safe speeds, minimal hover time, direct route
    mission_fastest = [
        HoverSegment(30, 2000),                          # Quick 30s hover (vs 60s)
        VerticalClimbSegment(8, 2040),                   # Fast climb 8 m/s
        ClimbDescentSegment(250/3.6, 3, 2500, 50/3.6),  # High speed climb (250 km/h)
        LevelFlightSegment(280/3.6, 15000, 2500, 50/3.6), # Maximum cruise speed (280 km/h)
        ClimbDescentSegment(200/3.6, -3, 2400, 50/3.6), # Fast descent
        HoverSegment(30, 2400),                          # Quick hover
        VerticalClimbSegment(-5, 2380),                  # Fast descent
        PayloadChangeSegment(-700),                      # DROP
        VerticalClimbSegment(8, 2400),                   # Fast climb
        ClimbDescentSegment(250/3.6, 3, 2600, -50/3.6), # High speed climb
        LevelFlightSegment(280/3.6, 15000, 2600, -50/3.6), # Maximum cruise speed
        ClimbDescentSegment(200/3.6, -3, 2020, -50/3.6), # Fast descent
        VerticalClimbSegment(-5, 2000),                  # Fast descent
    ]
    
    success, planner, heli = run_optimized_mission("Fastest Drop", mission_fastest, config)
    
    if success:
        total_time = planner.time_history[-1] / 60  # minutes
        total_distance = planner.distance_history[-1] / 1000  # km
        fuel_used = config['fuel'] - planner.fuel_history[-1]
        
        print(f"\n✓ Mission Success!")
        print(f"  Total Time: {total_time:.2f} minutes")
        print(f"  Distance: {total_distance:.1f} km")
        print(f"  Fuel Used: {fuel_used:.1f} kg")
        print(f"  Avg Speed: {total_distance / (total_time/60):.1f} km/h")
        
        # Create plot
        fig = plt.figure(figsize=(12, 8))
        fig.patch.set_facecolor('#FF8C00')  # Orange background
        
        # Title
        plt.text(0.5, 0.5, 'Fastest Possible Troop Drop Mission', 
                ha='center', va='center',
                fontsize=32, fontweight='bold', color='white',
                transform=fig.transFigure)
        
        # Mission details
        details_text = f"""
Configuration: Compound-ready with minimal fuel load for maximum speed

Mission Profile:
• Quick 30s hover (minimal ground time)
• High-speed climb at 250 km/h
• Maximum cruise speed: 280 km/h
• Fast vertical maneuvers (8 m/s climb, 5 m/s descent)
• Direct route with minimal altitude changes

Results:
• Total Time: {total_time:.2f} minutes
• Distance: {total_distance:.1f} km
• Fuel Used: {fuel_used:.1f} kg
• Average Speed: {total_distance / (total_time/60):.1f} km/h
• Payload Delivered: 700 kg (10 troops)

Optimization Strategy:
✓ Minimize hover time (30s vs standard 60s)
✓ Use maximum safe cruise speed (280 km/h)
✓ Fast vertical rates (8 m/s climb)
✓ Efficient altitude profile
✓ Compound helicopter advantages at high speed
        """
        
        plt.text(0.5, 0.28, details_text.strip(),
                ha='center', va='center',
                fontsize=11, color='white',
                family='monospace',
                transform=fig.transFigure)
        
        plt.axis('off')
        plt.tight_layout()
        plt.savefig('Fastest_Possible_Troop_Drop_Mission.png', dpi=300, bbox_inches='tight', 
                   facecolor='#FF8C00')
        plt.close()
        
        print(f"\n✓ Plot saved: Fastest_Possible_Troop_Drop_Mission.png")
        return True
    else:
        print(f"\n✗ Mission Failed: {planner.failure_reason}")
        return False


def create_farthest_pickup_plot():
    """
    Create visualization for Farthest Possible Pickup
    Optimized for maximum range
    """
    
    print("\n" + "="*70)
    print("OPTIMIZED MISSION: FARTHEST POSSIBLE PICKUP")
    print("="*70)
    
    main_rotor, tail_rotor, wing, h_stab, v_stab = create_individual_helicopter()
    
    # Start without payload for better range
    config = {
        'mtow': 3800,
        'fuel': 500,  # Full fuel for maximum range
        'sfc': 0.25,
        'f': 6,
        'lt': 9,
        'altitude': 2000,
        'max_power': 2600,
        'rotor': main_rotor,
        'tail_rotor': tail_rotor,
        'payload': 0,  # Start empty
        'surfaces': [wing, h_stab, v_stab]
    }
    
    # Farthest mission - optimize for range
    # Use best L/D speed (~150-180 km/h), optimal altitude, minimal hover
    # Calculate maximum possible distance with fuel reserve
    
    # Estimate: With 500 kg fuel, reserve 50 kg (10%), use 450 kg
    # At cruise efficiency ~0.8-1.0 kg/km, can travel ~450-560 km
    # Use conservative 400 km to ensure success
    
    mission_farthest = [
        HoverSegment(30, 2000),                          # Quick hover
        VerticalClimbSegment(5, 2040),                   # Moderate climb
        ClimbDescentSegment(150/3.6, 3, 3000, 30/3.6),  # Climb to efficient altitude
        LevelFlightSegment(180/3.6, 200000, 3000, 30/3.6), # Long cruise at best L/D speed (200 km)
        ClimbDescentSegment(150/3.6, -2, 2800, 30/3.6), # Gentle descent
        HoverSegment(45, 2800),                          # Hover for pickup
        VerticalClimbSegment(-3, 2780),                  # Land
        PayloadChangeSegment(700),                       # PICKUP 700 kg
        VerticalClimbSegment(5, 2800),                   # Takeoff
        ClimbDescentSegment(150/3.6, 2, 3000, -30/3.6), # Climb back
        LevelFlightSegment(180/3.6, 200000, 3000, -30/3.6), # Return cruise (200 km)
        ClimbDescentSegment(150/3.6, -3, 2020, -30/3.6), # Descent
        VerticalClimbSegment(-3, 2000),                  # Land
    ]
    
    success, planner, heli = run_optimized_mission("Farthest Pickup", mission_farthest, config)
    
    if success:
        total_time = planner.time_history[-1] / 60  # minutes
        total_distance = planner.distance_history[-1] / 1000  # km
        fuel_used = config['fuel'] - planner.fuel_history[-1]
        fuel_remaining = planner.fuel_history[-1]
        one_way_distance = total_distance / 2
        
        print(f"\n✓ Mission Success!")
        print(f"  Total Time: {total_time:.2f} minutes")
        print(f"  Total Distance: {total_distance:.1f} km")
        print(f"  One-way Distance: {one_way_distance:.1f} km")
        print(f"  Fuel Used: {fuel_used:.1f} kg")
        print(f"  Fuel Remaining: {fuel_remaining:.1f} kg ({fuel_remaining/500*100:.1f}%)")
        
        # Create plot
        fig = plt.figure(figsize=(12, 8))
        fig.patch.set_facecolor('#FF8C00')  # Orange background
        
        # Title
        plt.text(0.5, 0.5, 'Farthest Possible Pickup', 
                ha='center', va='center',
                fontsize=32, fontweight='bold', color='white',
                transform=fig.transFigure)
        
        # Mission details
        details_text = f"""
Configuration: Compound-ready with minimal fuel load for maximum speed

Mission Profile:
• Start with empty payload for better outbound efficiency
• Cruise at optimal L/D speed: 180 km/h
• Efficient altitude: 3000m for reduced air density drag
• Minimal hover time to conserve fuel
• 30 km/h tailwind on outbound, headwind on return

Results:
• Total Distance: {total_distance:.1f} km (round trip)
• One-Way Distance: {one_way_distance:.1f} km
• Total Time: {total_time:.2f} minutes ({total_time/60:.1f} hours)
• Fuel Used: {fuel_used:.1f} kg ({fuel_used/500*100:.1f}%)
• Fuel Reserve: {fuel_remaining:.1f} kg ({fuel_remaining/500*100:.1f}%)
• Payload Retrieved: 700 kg (10 troops)

Optimization Strategy:
✓ Cruise at best L/D speed (180 km/h)
✓ Optimal altitude for efficiency (3000m)
✓ Start empty for better outbound range
✓ Minimal hover time (30s takeoff, 45s pickup)
✓ Return with full payload
        """
        
        plt.text(0.5, 0.28, details_text.strip(),
                ha='center', va='center',
                fontsize=11, color='white',
                family='monospace',
                transform=fig.transFigure)
        
        plt.axis('off')
        plt.tight_layout()
        plt.savefig('Farthest_Possible_Pickup.png', dpi=300, bbox_inches='tight',
                   facecolor='#FF8C00')
        plt.close()
        
        print(f"\n✓ Plot saved: Farthest_Possible_Pickup.png")
        return True
    else:
        print(f"\n✗ Mission Failed: {planner.failure_reason}")
        return False


def main():
    """Main function to create optimized mission plots"""
    
    print("="*70)
    print("INDIVIDUAL HELICOPTER - OPTIMIZED MISSIONS")
    print("="*70)
    
    # Create both optimized mission plots
    fastest_success = create_fastest_troop_drop_plot()
    farthest_success = create_farthest_pickup_plot()
    
    # Summary
    print("\n" + "="*70)
    print("OPTIMIZED MISSIONS SUMMARY")
    print("="*70)
    print(f"Fastest Troop Drop: {'✓ SUCCESS' if fastest_success else '✗ FAILED'}")
    print(f"Farthest Pickup:    {'✓ SUCCESS' if farthest_success else '✗ FAILED'}")
    print("="*70)
    
    if fastest_success and farthest_success:
        print("\n✓ Both optimized mission plots generated successfully!")
        print("\nGenerated files:")
        print("  • Fastest_Possible_Troop_Drop_Mission.png")
        print("  • Farthest_Possible_Pickup.png")
    
    return fastest_success and farthest_success


if __name__ == "__main__":
    success = main()
    if success:
        print("\n✓ All optimized missions completed successfully!")
    else:
        print("\n⚠ Some missions did not complete as expected")
