#!/usr/bin/env python3
"""
Enhanced Performance Analyzer Module
Uses group assignment proven flight simulation components
"""

import numpy as np
import sys
import os
import json
import matplotlib.pyplot as plt

# Import group assignment proven components
sys.path.append('..')
from utils import Airfoil, Blade, Rotor, Helicopter
from forward_flight_sim import ForwardFlight
from ISA import Atmosphere
from helicopter_designer import EnhancedHelicopterDesigner


class EnhancedPerformanceAnalyzer:
    """Enhanced performance analyzer using group's proven flight simulation"""
    
    def __init__(self):
        """Initialize performance analyzer"""
        self.designer = EnhancedHelicopterDesigner()
        
    def analyze_helicopter_performance(self, helicopter, main_rotor, tail_rotor):
        """Comprehensive helicopter performance analysis"""
        print("\n" + "="*50)
        print("ENHANCED HELICOPTER PERFORMANCE ANALYSIS")
        print("="*50)
        
        results = {}
        
        # 1. Hover Performance Analysis
        results['hover'] = self._analyze_hover_performance(helicopter)
        
        # 2. Forward Flight Performance
        results['forward_flight'] = self._analyze_forward_flight(helicopter)
        
        # 3. Trim Analysis
        results['trim'] = self._analyze_trim_conditions(helicopter)
        
        # 4. Power Analysis
        results['power'] = self._analyze_power_requirements(helicopter)
        
        # 5. Weight and Balance
        results['weight_balance'] = self._analyze_weight_balance(helicopter)
        
        return results
    
    def _analyze_hover_performance(self, helicopter):
        """Analyze hover performance at different altitudes and weights"""
        print("\n--- Hover Performance Analysis ---")
        
        altitudes = [0, 1000, 2000, 3000, 3500]  # meters
        weights = [0.7, 0.8, 0.9, 1.0]  # fraction of MTOW
        
        hover_results = {
            'altitudes': altitudes,
            'weight_fractions': weights,
            'performance_matrix': []
        }
        
        base_weight = helicopter.gross_weight()
        
        for alt in altitudes:
            alt_results = []
            atm = Atmosphere(alt)
            rho = atm.density()
            
            for w_frac in weights:
                # Set helicopter weight
                test_weight = base_weight * w_frac
                helicopter.fuel = test_weight - helicopter.empty_weight - helicopter.payload
                
                # Calculate hover performance using momentum theory (simplified)
                disk_loading = (test_weight * 9.81) / helicopter.rotor.area()
                ideal_power = (test_weight * 9.81) * np.sqrt((test_weight * 9.81) / (2 * rho * helicopter.rotor.area()))
                
                # Include losses (profile, induced, tail rotor, transmission)
                total_power = ideal_power * 1.4  # 40% losses
                
                alt_results.append({
                    'weight_kg': test_weight,
                    'disk_loading_N_m2': disk_loading,
                    'power_kW': total_power / 1000,
                    'power_available_kW': helicopter.power_available() / 1000
                })
            
            hover_results['performance_matrix'].append(alt_results)
        
        # Restore original weight
        helicopter.fuel = base_weight - helicopter.empty_weight - helicopter.payload
        
        print(f"✓ Hover analysis completed for {len(altitudes)} altitudes and {len(weights)} weight conditions")
        return hover_results
    
    def _analyze_forward_flight(self, helicopter):
        """Analyze forward flight performance"""
        print("\n--- Forward Flight Performance Analysis ---")
        
        speeds = [50, 100, 150, 200, 250]  # km/h
        altitude = 2000  # meters
        
        ff_results = {
            'speeds_kmh': speeds,
            'altitude_m': altitude,
            'performance': []
        }
        
        helicopter.altitude = altitude
        
        for speed_kmh in speeds:
            speed_ms = speed_kmh / 3.6
            helicopter.speed = speed_ms
            
            # Calculate drag and required thrust
            drag = helicopter.drag()
            wing_lift = helicopter.lifting_surface_lift()
            weight = helicopter.gross_weight() * 9.81
            
            # Required rotor thrust (vector sum of vertical and horizontal components)
            vertical_component = max(weight - wing_lift, weight * 0.3)  # Min 30% rotor loading
            thrust_required = np.sqrt(drag**2 + vertical_component**2)
            
            # Estimate power using simple momentum theory + profile drag
            rho = Atmosphere(altitude).density()
            disk_area = helicopter.rotor.area()
            
            # Induced power
            P_induced = thrust_required * np.sqrt(thrust_required / (2 * rho * disk_area))
            # Profile power (simplified)
            P_profile = 0.125 * rho * disk_area * (helicopter.rotor.omega * helicopter.rotor.blade.R)**3 * helicopter.rotor.blade.c_root * 0.01
            # Parasitic power
            P_parasitic = drag * speed_ms
            
            total_power = (P_induced + P_profile + P_parasitic) * 1.15  # 15% losses
            
            ff_results['performance'].append({
                'speed_kmh': speed_kmh,
                'drag_N': drag,
                'wing_lift_N': wing_lift,
                'rotor_thrust_N': thrust_required,
                'power_kW': total_power / 1000,
                'power_available_kW': helicopter.power_available() / 1000
            })
        
        print(f"✓ Forward flight analysis completed for {len(speeds)} speed points")
        return ff_results
    
    def _analyze_trim_conditions(self, helicopter):
        """Analyze trim conditions using group's ForwardFlight class"""
        print("\n--- Trim Analysis ---")
        
        trim_results = {}
        
        # Set trim condition: 200 km/h at 2000m
        helicopter.speed = 200 / 3.6
        helicopter.altitude = 2000
        
        try:
            ff = ForwardFlight(helicopter, n_sections=15)
            theta, beta_0 = ff.trim()
            
            if theta is not None:
                trim_results = {
                    'speed_ms': helicopter.speed,
                    'altitude_m': helicopter.altitude,
                    'theta_0_deg': np.rad2deg(theta[0]),
                    'theta_1c_deg': np.rad2deg(theta[1]),
                    'theta_1s_deg': np.rad2deg(theta[2]),
                    'beta_0_deg': np.rad2deg(beta_0),
                    'alpha_tpp_deg': np.rad2deg(helicopter.alpha_tpp()),
                    'trimmed': True
                }
                print(f"✓ Trim successful: θ₀={trim_results['theta_0_deg']:.2f}°, α_TPP={trim_results['alpha_tpp_deg']:.2f}°")
            else:
                trim_results = {'trimmed': False, 'error': 'Trim solution not found'}
                print("✗ Trim failed - no solution found")
        
        except Exception as e:
            trim_results = {'trimmed': False, 'error': str(e)}
            print(f"✗ Trim failed - {e}")
        
        return trim_results
    
    def _analyze_power_requirements(self, helicopter):
        """Analyze power requirements across flight envelope"""
        print("\n--- Power Requirements Analysis ---")
        
        conditions = [
            {'name': 'Hover SL', 'speed': 0, 'altitude': 0},
            {'name': 'Hover 2000m', 'speed': 0, 'altitude': 2000},
            {'name': 'Hover Ceiling', 'speed': 0, 'altitude': 3500},
            {'name': 'Cruise 150km/h', 'speed': 150/3.6, 'altitude': 2000},
            {'name': 'Max Speed 250km/h', 'speed': 250/3.6, 'altitude': 2000}
        ]
        
        power_results = []
        
        for condition in conditions:
            helicopter.speed = condition['speed']
            helicopter.altitude = condition['altitude']
            
            # Calculate power requirements
            if condition['speed'] == 0:  # Hover
                weight = helicopter.gross_weight() * 9.81
                rho = Atmosphere(condition['altitude']).density()
                disk_area = helicopter.rotor.area()
                
                # Ideal hover power
                P_ideal = weight * np.sqrt(weight / (2 * rho * disk_area))
                # Include losses
                P_total = P_ideal * 1.4
            else:  # Forward flight
                drag = helicopter.drag()
                wing_lift = helicopter.lifting_surface_lift()
                weight = helicopter.gross_weight() * 9.81
                vertical = max(weight - wing_lift, weight * 0.3)
                thrust = np.sqrt(drag**2 + vertical**2)
                
                rho = Atmosphere(condition['altitude']).density()
                disk_area = helicopter.rotor.area()
                
                P_induced = thrust * np.sqrt(thrust / (2 * rho * disk_area))
                P_profile = 0.125 * rho * disk_area * (helicopter.rotor.omega * helicopter.rotor.blade.R)**3 * helicopter.rotor.blade.c_root * 0.01
                P_parasitic = drag * condition['speed']
                P_total = (P_induced + P_profile + P_parasitic) * 1.15
            
            power_available = helicopter.power_available()
            
            power_results.append({
                'condition': condition['name'],
                'power_required_kW': P_total / 1000,
                'power_available_kW': power_available / 1000,
                'margin_percent': ((power_available - P_total) / power_available) * 100 if power_available > 0 else -100
            })
        
        print(f"✓ Power analysis completed for {len(conditions)} flight conditions")
        return power_results
    
    def _analyze_weight_balance(self, helicopter):
        """Analyze weight and balance"""
        print("\n--- Weight and Balance Analysis ---")
        
        wb_results = {
            'empty_weight_kg': helicopter.empty_weight,
            'fuel_kg': helicopter.fuel,
            'payload_kg': helicopter.payload,
            'gross_weight_kg': helicopter.gross_weight(),
            'disk_loading_N_m2': (helicopter.gross_weight() * 9.81) / helicopter.rotor.area(),
            'power_loading_kg_kW': helicopter.gross_weight() / (helicopter.max_power / 1000),
            'wing_loading_N_m2': 0
        }
        
        # Calculate wing loading if wings present
        total_wing_area = sum(surf.area() for surf in helicopter.lifting_surfaces 
                             if surf.orientation == 'horizontal')
        if total_wing_area > 0:
            wb_results['wing_loading_N_m2'] = (helicopter.gross_weight() * 9.81) / total_wing_area
        
        print(f"✓ Gross Weight: {wb_results['gross_weight_kg']:.0f} kg")
        print(f"✓ Disk Loading: {wb_results['disk_loading_N_m2']:.1f} N/m²")
        print(f"✓ Power Loading: {wb_results['power_loading_kg_kW']:.2f} kg/kW")
        
        return wb_results
    
    def generate_performance_report(self, results):
        """Generate comprehensive performance report"""
        print("\n" + "="*60)
        print("PERFORMANCE ANALYSIS SUMMARY REPORT")
        print("="*60)
        
        # Weight and Balance Summary
        wb = results['weight_balance']
        print(f"\n--- Weight and Balance ---")
        print(f"Gross Weight: {wb['gross_weight_kg']:.0f} kg")
        print(f"Empty Weight: {wb['empty_weight_kg']:.0f} kg")
        print(f"Fuel: {wb['fuel_kg']:.0f} kg")
        print(f"Payload: {wb['payload_kg']:.0f} kg")
        print(f"Disk Loading: {wb['disk_loading_N_m2']:.1f} N/m²")
        print(f"Power Loading: {wb['power_loading_kg_kW']:.2f} kg/kW")
        
        # Trim Summary
        trim = results['trim']
        print(f"\n--- Trim Analysis (200 km/h, 2000m) ---")
        if trim['trimmed']:
            print(f"✓ Trim Successful")
            print(f"Collective: {trim['theta_0_deg']:.2f}°")
            print(f"Longitudinal Cyclic: {trim['theta_1c_deg']:.2f}°")
            print(f"Lateral Cyclic: {trim['theta_1s_deg']:.2f}°")
            print(f"TPP Angle: {trim['alpha_tpp_deg']:.2f}°")
        else:
            print(f"✗ Trim Failed: {trim.get('error', 'Unknown error')}")
        
        # Power Summary
        power = results['power']
        print(f"\n--- Power Requirements ---")
        for condition in power:
            margin = condition['margin_percent']
            status = "✓" if margin > 10 else "⚠" if margin > 0 else "✗"
            print(f"{status} {condition['condition']}: {condition['power_required_kW']:.0f} kW "
                  f"({margin:+.1f}% margin)")
        
        # Forward Flight Performance
        ff = results['forward_flight']
        print(f"\n--- Forward Flight Envelope ---")
        max_feasible_speed = 0
        for perf in ff['performance']:
            if perf['power_kW'] <= perf['power_available_kW']:
                max_feasible_speed = perf['speed_kmh']
        print(f"Maximum Feasible Speed: {max_feasible_speed} km/h")
        
        return results
    
    def create_performance_plots(self, results):
        """Create comprehensive performance plots"""
        print("\n--- Generating Performance Plots ---")
        
        fig, ((ax1, ax2), (ax3, ax4)) = plt.subplots(2, 2, figsize=(16, 12))
        
        # Plot 1: Hover Performance vs Altitude
        hover_data = results['hover']
        altitudes = hover_data['altitudes']
        # Use MTOW performance (last weight fraction = 1.0)
        mtow_perf = [alt_data[-1] for alt_data in hover_data['performance_matrix']]
        
        powers_req = [perf['power_kW'] for perf in mtow_perf]
        powers_avail = [perf['power_available_kW'] for perf in mtow_perf]
        
        ax1.plot(altitudes, powers_req, 'r-o', label='Power Required', linewidth=2)
        ax1.plot(altitudes, powers_avail, 'b-s', label='Power Available', linewidth=2)
        ax1.set_xlabel('Altitude (m)')
        ax1.set_ylabel('Power (kW)')
        ax1.set_title('Hover Performance vs Altitude (MTOW)')
        ax1.grid(True, alpha=0.3)
        ax1.legend()
        
        # Plot 2: Forward Flight Performance
        ff_data = results['forward_flight']
        speeds = [perf['speed_kmh'] for perf in ff_data['performance']]
        ff_powers = [perf['power_kW'] for perf in ff_data['performance']]
        ff_avail = [perf['power_available_kW'] for perf in ff_data['performance']]
        
        ax2.plot(speeds, ff_powers, 'r-o', label='Power Required', linewidth=2)
        ax2.plot(speeds, ff_avail, 'b-s', label='Power Available', linewidth=2)
        ax2.set_xlabel('Speed (km/h)')
        ax2.set_ylabel('Power (kW)')
        ax2.set_title('Forward Flight Power Requirements')
        ax2.grid(True, alpha=0.3)
        ax2.legend()
        
        # Plot 3: Power Breakdown by Flight Condition
        power_data = results['power']
        conditions = [p['condition'] for p in power_data]
        req_powers = [p['power_required_kW'] for p in power_data]
        margins = [p['margin_percent'] for p in power_data]
        
        bars = ax3.bar(conditions, req_powers, color=['green' if m > 10 else 'orange' if m > 0 else 'red' for m in margins])
        ax3.set_ylabel('Power Required (kW)')
        ax3.set_title('Power Requirements by Flight Condition')
        ax3.tick_params(axis='x', rotation=45)
        ax3.grid(True, alpha=0.3)
        
        # Plot 4: Weight Breakdown
        wb_data = results['weight_balance']
        weights = [wb_data['empty_weight_kg'], wb_data['fuel_kg'], wb_data['payload_kg']]
        labels = ['Empty Weight', 'Fuel', 'Payload']
        colors = ['skyblue', 'orange', 'lightgreen']
        
        ax4.pie(weights, labels=labels, colors=colors, autopct='%1.1f%%', startangle=90)
        ax4.set_title(f"Weight Breakdown\nTotal: {wb_data['gross_weight_kg']:.0f} kg")
        
        plt.tight_layout()
        plt.savefig('individual_design/enhanced_performance_analysis.png', dpi=300, bbox_inches='tight')
        plt.close()
        
        print("✓ Performance plots saved to individual_design/enhanced_performance_analysis.png")
    
    def save_performance_data(self, results):
        """Save performance data to JSON file"""
        output_file = 'individual_design/enhanced_performance_data.json'
        
        with open(output_file, 'w') as f:
            json.dump(results, f, indent=2, default=str)
        
        print(f"✓ Performance data saved to {output_file}")
        
        return output_file