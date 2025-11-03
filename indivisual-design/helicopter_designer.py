#!/usr/bin/env python3
"""
Enhanced Helicopter Designer Module
Integrates group assignment proven components with individual design parameters
"""

import sys
import os
import json
import numpy as np
import math

# Import group assignment proven components
sys.path.append('..')
from utils import Airfoil, Blade, Rotor, Helicopter
from lifting_surfaces import LiftingSurface
from forward_flight_sim import ForwardFlight
from mission_segments import *
from mission_planner import MissionPlanner

class DesignRequirements:
    def __init__(self):
        """Initialize design requirements"""
        self.requirements = {
            "max_takeoff_altitude_m": 3500,
            "desired_top_speed_kmh": 400,  # Note: This seems very high for helicopters
            "service_ceiling_m": 5000,
            "range_km": 500,
            "payload_persons": 10,  # 2 pilots + 8 passengers
            "person_mass_kg": 70,
            "total_payload_kg": 10 * 70
        }
        
        print("Design Requirements:")
        for key, value in self.requirements.items():
            print(f"  {key}: {value}")
    
    def get_requirements(self):
        """Get the requirements dictionary"""
        return self.requirements
    
    def update_requirement(self, key, value):
        """Update a specific requirement"""
        if key in self.requirements:
            self.requirements[key] = value
            print(f"Updated {key}: {value}")
        else:
            print(f"Warning: {key} is not a valid requirement")
    
    def validate_requirements(self):
        """Validate that all requirements are reasonable"""
        warnings = []
        
        if self.requirements["desired_top_speed_kmh"] > 350:
            warnings.append("Top speed >350 km/h is very high for helicopters")
        
        if self.requirements["service_ceiling_m"] > 6000:
            warnings.append("Service ceiling >6000m requires special considerations")
        
        if self.requirements["total_payload_kg"] > 1000:
            warnings.append("Payload >1000kg requires large helicopter")
        
        return warnings


class EnhancedHelicopterDesigner:
    """Enhanced helicopter designer using group assignment proven components"""
    
    def __init__(self, design_file="compound_helicopter_design.json"):
        """Initialize with design parameters"""
        self.design_file = design_file
        self.design_params = self.load_design_parameters()
        
    def load_design_parameters(self):
        """Load design parameters from JSON file"""
        try:
            with open(self.design_file, 'r') as f:
                return json.load(f)
        except FileNotFoundError:
            print(f"Warning: {self.design_file} not found, using defaults")
            return self._get_default_design()
    
    def _get_default_design(self):
        """Get default design parameters"""
        return {
            "main_rotor": {
                "radius_m": 8.5,
                "rpm": 320,
                "num_blades": 4,
                "chord_root_m": 0.45,
                "chord_tip_m": 0.25,
                "twist_root_deg": 16,
                "twist_tip_deg": -2,
                "root_cutout_m": 1.0
            },
            "tail_rotor": {
                "radius_m": 1.8,
                "rpm": 1600,
                "num_blades": 4,
                "chord_root_m": 0.15,
                "chord_tip_m": 0.1,
                "twist_root_deg": 10,
                "twist_tip_deg": 0,
                "root_cutout_m": 0.2
            },
            "wings": {
                "span_m": 12.0,
                "chord_root_m": 1.8,
                "chord_tip_m": 1.5,
                "twist_root_deg": 5.0,
                "twist_tip_deg": -1.0
            },
            "mass_breakdown": {
                "mtow_kg": 7000,
                "fuel_kg": 800,
                "payload_kg": 700
            }
        }
    
    def create_airfoils(self):
        """Create airfoil objects using group's proven models"""
        naca0012 = Airfoil(C_l0=0, C_la=5.75, C_d0=0.0113, k=1.25, alpha_stall=16)
        naca23012 = Airfoil(C_l0=0.2, C_la=5.7, C_d0=0.007, k=1.1, alpha_stall=20)
        naca2412 = Airfoil(C_l0=0.22, C_la=5.5, C_d0=0.008, k=1.15, alpha_stall=18)
        
        return {
            'naca0012': naca0012,
            'naca23012': naca23012,
            'naca2412': naca2412
        }
    
    def create_main_rotor(self, airfoils):
        """Create main rotor using individual design parameters"""
        mr_params = self.design_params['main_rotor']
        
        blade_main = Blade(
            m=80,  # Increased mass for larger rotor
            R=mr_params['radius_m'],
            Rcut=mr_params['root_cutout_m'],
            c_root=mr_params['chord_root_m'],
            c_tip=mr_params['chord_tip_m'],
            theta_root=mr_params['twist_root_deg'],
            theta_tip=mr_params['twist_tip_deg'],
            airfoil=airfoils['naca23012']
        )
        
        main_rotor = Rotor(
            b=mr_params['num_blades'],
            omega=mr_params['rpm'],
            blade=blade_main
        )
        
        print(f"✓ Created main rotor: R={mr_params['radius_m']}m, {mr_params['num_blades']} blades, {mr_params['rpm']} RPM")
        return main_rotor
    
    def create_tail_rotor(self, airfoils):
        """Create tail rotor using individual design parameters"""
        tr_params = self.design_params['tail_rotor']
        
        blade_tail = Blade(
            m=25,
            R=tr_params['radius_m'],
            Rcut=tr_params['root_cutout_m'],
            c_root=tr_params['chord_root_m'],
            c_tip=tr_params['chord_tip_m'],
            theta_root=tr_params['twist_root_deg'],
            theta_tip=tr_params['twist_tip_deg'],
            airfoil=airfoils['naca0012']
        )
        
        tail_rotor = Rotor(
            b=tr_params['num_blades'],
            omega=tr_params['rpm'],
            blade=blade_tail
        )
        
        print(f"✓ Created tail rotor: R={tr_params['radius_m']}m, {tr_params['num_blades']} blades, {tr_params['rpm']} RPM")
        return tail_rotor
    
    def create_lifting_surfaces(self, airfoils):
        """Create lifting surfaces using individual design parameters"""
        wing_params = self.design_params['wings']
        
        # Main wing - larger than group design
        wing = LiftingSurface(
            airfoil=airfoils['naca2412'], 
            span=wing_params['span_m'], 
            chord_root=wing_params['chord_root_m'], 
            chord_tip=wing_params['chord_tip_m'],
            twist_root=wing_params['twist_root_deg'], 
            twist_tip=wing_params['twist_tip_deg'], 
            position=(-0.5, 0, -0.8),
            orientation='horizontal', 
            name="Main Wing"
        )
        
        # Horizontal stabilizer - scaled up
        h_stab = LiftingSurface(
            airfoil=airfoils['naca2412'], 
            span=3.0,  # Larger than group design
            chord_root=0.8, 
            chord_tip=0.6,
            twist_root=-8.0, 
            twist_tip=-8.0, 
            position=(-12.0, 0, -0.5),  # Further back
            orientation='horizontal', 
            name="H-Stab"
        )
        
        # Vertical stabilizer
        v_stab = LiftingSurface(
            airfoil=airfoils['naca0012'], 
            span=1.5,  # Taller
            chord_root=0.8, 
            chord_tip=0.5,
            twist_root=0.0, 
            twist_tip=0.0, 
            position=(-11.8, 0, 0),
            orientation='vertical', 
            name="V-Stab"
        )
        
        print(f"✓ Created lifting surfaces: Wing={wing.area():.1f}m², H-Stab={h_stab.area():.1f}m², V-Stab={v_stab.area():.1f}m²")
        return wing, h_stab, v_stab
    
    def create_helicopter(self, main_rotor, tail_rotor, lifting_surfaces):
        """Create complete helicopter using individual design parameters"""
        mass_params = self.design_params['mass_breakdown']
        
        helicopter = Helicopter(
            mtow=mass_params['mtow_kg'],
            fuel=mass_params['fuel_kg'],
            sfc=0.25,  # kg/kW/hr
            f=6,  # Reduced drag for smaller helicopter
            lt=10,  # Shorter tail
            speed=0,
            altitude=2000,
            max_power=6000,  # Increased power for 250 km/h capability
            rotor=main_rotor,
            tail_rotor=tail_rotor,
            payload=mass_params['payload_kg']
        )
        
        # Add lifting surfaces
        for surface in lifting_surfaces:
            helicopter.add_lifting_surface(surface)
        
        print(f"✓ Created helicopter: MTOW={mass_params['mtow_kg']}kg, Fuel={mass_params['fuel_kg']}kg, Payload={mass_params['payload_kg']}kg")
        return helicopter
    
    def perform_tip_speed_check(self, main_rotor):
        """Check main rotor tip speed limits"""
        from ISA import Atmosphere
        
        tip_speed = main_rotor.omega * main_rotor.blade.R
        a = (Atmosphere(3500).temperature() * 1.4 * 287.05)**0.5  # Speed of sound at service ceiling
        Ma_max = tip_speed / a
        Ma_limit = 0.85
        
        print(f"\n--- Tip Speed Analysis ---")
        print(f"Main Rotor Tip Speed: {tip_speed:.1f} m/s")
        print(f"Maximum Mach Number: {Ma_max:.3f}")
        print(f"Mach Limit: {Ma_limit}")
        
        if Ma_max >= Ma_limit:
            print("⚠ WARNING: Main rotor tip speed exceeds limit!")
            recommended_omega = Ma_limit * a / main_rotor.blade.R
            recommended_rpm = recommended_omega * 30 / np.pi
            print(f"Recommended Max RPM: {recommended_rpm:.0f}")
            return False
        else:
            print("✓ Tip speed within limits")
            return True
    
    def build_complete_helicopter(self):
        """Build complete helicopter with all components"""
        print("\n" + "="*60)
        print("BUILDING ENHANCED INDIVIDUAL HELICOPTER DESIGN")
        print("="*60)
        
        # Create components
        airfoils = self.create_airfoils()
        main_rotor = self.create_main_rotor(airfoils)
        tail_rotor = self.create_tail_rotor(airfoils)
        lifting_surfaces = self.create_lifting_surfaces(airfoils)
        
        # Perform safety checks
        tip_speed_ok = self.perform_tip_speed_check(main_rotor)
        
        # Create helicopter
        helicopter = self.create_helicopter(main_rotor, tail_rotor, lifting_surfaces)
        
        print(f"\n--- Helicopter Summary ---")
        print(f"Empty Weight: {helicopter.empty_weight} kg")
        print(f"Fuel: {helicopter.fuel} kg")
        print(f"Payload: {helicopter.payload} kg")
        print(f"Gross Weight: {helicopter.gross_weight()} kg")
        print(f"Main Rotor Disk Area: {main_rotor.area():.1f} m²")
        print(f"Wing Area: {lifting_surfaces[0].area():.1f} m²")
        
        return helicopter, main_rotor, tail_rotor, lifting_surfaces