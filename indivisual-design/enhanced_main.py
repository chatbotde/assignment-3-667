#!/usr/bin/env python3
"""
Enhanced Individual Design Main Script
Complete integration of group assignment components with individual helicopter design
"""

import sys
import os
import json
import numpy as np
import matplotlib.pyplot as plt
from datetime import datetime

# Import all enhanced modules
from helicopter_designer import EnhancedHelicopterDesigner
from performance_analysis import EnhancedPerformanceAnalyzer
from mission_validation import MissionValidator

# Import group assignment components for comparison
sys.path.append('..')
from main import *


class DesignComparator:
    """Compare individual design against group baseline"""
    
    def __init__(self):
        """Initialize design comparator"""
        self.individual_designer = EnhancedHelicopterDesigner()
        self.performance_analyzer = EnhancedPerformanceAnalyzer()
        self.mission_validator = MissionValidator()
        
    def create_group_baseline(self):
        """Recreate group assignment helicopter for comparison"""
        print("Creating group baseline helicopter...")
        
        # Recreate group design exactly as in main.py
        naca0012 = Airfoil(C_l0=0, C_la=5.75, C_d0=0.0113, k=1.25, alpha_stall=16)
        naca23012 = Airfoil(C_l0=0.2, C_la=5.7, C_d0=0.007, k=1.1, alpha_stall=20)
        naca2412 = Airfoil(C_l0=0.22, C_la=5.5, C_d0=0.008, k=1.15, alpha_stall=18)

        blade_main = Blade(m=60, R=7.5, Rcut=0.1, c_root=0.5, c_tip=0.3,
                           theta_root=16, theta_tip=-2, airfoil=naca23012)
        blade_tail = Blade(m=17.5, R=2.5, Rcut=0.02, c_root=0.1, c_tip=0.05,
                           theta_root=10, theta_tip=0, airfoil=naca0012)

        main_rotor = Rotor(b=5, omega=300, blade=blade_main)
        tail_rotor = Rotor(b=4, omega=1200, blade=blade_tail)

        wing = LiftingSurface(airfoil=naca2412, span=4.0, chord_root=0.6, chord_tip=0.4,
                              twist_root=5.0, twist_tip=-1.0, position=(-0.2, 0, -0.5),
                              orientation='horizontal', name="Wing")

        h_stab = LiftingSurface(airfoil=naca2412, span=2.2, chord_root=0.5, chord_tip=0.4,
                                twist_root=-10.0, twist_tip=-10.0, position=(-8.6, 0, -0.35),
                                orientation='horizontal', name="H-Stab")

        v_stab = LiftingSurface(airfoil=naca0012, span=1.0, chord_root=0.6, chord_tip=0.4,
                                twist_root=0.0, twist_tip=0.0, position=(-8.5, 0, 0),
                                orientation='vertical', name="V-Stab")

        heli_group = Helicopter(mtow=2800, fuel=560, sfc=0.25, f=6, lt=9,
                               speed=0, altitude=2000, max_power=2400,
                               rotor=main_rotor, tail_rotor=tail_rotor, payload=560)
        heli_group.add_lifting_surface(wing)
        heli_group.add_lifting_surface(h_stab)
        heli_group.add_lifting_surface(v_stab)
        
        return heli_group, (wing, h_stab, v_stab)
    
    def compare_designs(self, individual_heli, individual_surfaces, group_heli, group_surfaces):
        """Compare individual vs group designs"""
        print("\n" + "="*70)
        print("DESIGN COMPARISON: INDIVIDUAL vs GROUP BASELINE")
        print("="*70)
        
        comparison = {
            'individual': self._extract_helicopter_specs(individual_heli, individual_surfaces),
            'group': self._extract_helicopter_specs(group_heli, group_surfaces),
            'comparison_metrics': {}
        }
        
        # Calculate comparison metrics
        ind_specs = comparison['individual']
        grp_specs = comparison['group']
        
        comparison['comparison_metrics'] = {
            'weight_ratio': ind_specs['gross_weight_kg'] / grp_specs['gross_weight_kg'],
            'power_ratio': ind_specs['max_power_kW'] / grp_specs['max_power_kW'],
            'disk_loading_ratio': ind_specs['disk_loading_N_m2'] / grp_specs['disk_loading_N_m2'],
            'wing_area_ratio': ind_specs['wing_area_m2'] / grp_specs['wing_area_m2'],
            'rotor_radius_ratio': ind_specs['rotor_radius_m'] / grp_specs['rotor_radius_m']
        }
        
        self._print_comparison_summary(comparison)
        return comparison
    
    def _extract_helicopter_specs(self, helicopter, surfaces):
        """Extract key specifications from helicopter"""
        wing_area = sum(surf.area() for surf in surfaces if surf.orientation == 'horizontal')
        
        return {
            'gross_weight_kg': helicopter.gross_weight(),
            'empty_weight_kg': helicopter.empty_weight,
            'fuel_kg': helicopter.fuel,
            'payload_kg': helicopter.payload,
            'max_power_kW': helicopter.max_power / 1000,
            'rotor_radius_m': helicopter.rotor.blade.R,
            'rotor_rpm': helicopter.rotor.omega * 30 / np.pi,
            'disk_loading_N_m2': (helicopter.gross_weight() * 9.81) / helicopter.rotor.area(),
            'wing_area_m2': wing_area,
            'num_main_blades': helicopter.rotor.b,
            'num_tail_blades': helicopter.tail_rotor.b if helicopter.tail_rotor else 0
        }
    
    def _print_comparison_summary(self, comparison):
        """Print comparison summary"""
        ind = comparison['individual']
        grp = comparison['group']
        metrics = comparison['comparison_metrics']
        
        print(f"\n--- Key Specifications Comparison ---")
        print(f"{'Parameter':<25} {'Individual':<15} {'Group':<15} {'Ratio':<10}")
        print("-" * 70)
        print(f"{'Gross Weight (kg)':<25} {ind['gross_weight_kg']:<15.0f} {grp['gross_weight_kg']:<15.0f} {metrics['weight_ratio']:<10.2f}")
        print(f"{'Max Power (kW)':<25} {ind['max_power_kW']:<15.0f} {grp['max_power_kW']:<15.0f} {metrics['power_ratio']:<10.2f}")
        print(f"{'Rotor Radius (m)':<25} {ind['rotor_radius_m']:<15.1f} {grp['rotor_radius_m']:<15.1f} {metrics['rotor_radius_ratio']:<10.2f}")
        print(f"{'Disk Loading (N/m²)':<25} {ind['disk_loading_N_m2']:<15.1f} {grp['disk_loading_N_m2']:<15.1f} {metrics['disk_loading_ratio']:<10.2f}")
        print(f"{'Wing Area (m²)':<25} {ind['wing_area_m2']:<15.1f} {grp['wing_area_m2']:<15.1f} {metrics['wing_area_ratio']:<10.2f}")
        
        # Design assessment
        print(f"\n--- Design Assessment ---")
        if metrics['weight_ratio'] > 1.5:
            print("⚠ Individual design is significantly heavier than baseline")
        elif metrics['weight_ratio'] > 1.2:
            print("• Individual design is moderately heavier than baseline")
        else:
            print("✓ Individual design weight is comparable to baseline")
            
        if metrics['disk_loading_ratio'] < 0.8:
            print("✓ Individual design has lower disk loading (better hover efficiency)")
        elif metrics['disk_loading_ratio'] > 1.2:
            print("⚠ Individual design has higher disk loading (reduced hover efficiency)")
        else:
            print("• Individual design disk loading is comparable to baseline")

    def create_comparison_plots(self, comparison, ind_performance, grp_performance=None):
        """Create comprehensive comparison plots"""
        print("\n--- Generating Design Comparison Plots ---")
        
        fig = plt.figure(figsize=(20, 16))
        
        # Plot 1: Weight Breakdown Comparison
        ax1 = plt.subplot(3, 3, 1)
        ind_weights = [comparison['individual']['empty_weight_kg'], 
                      comparison['individual']['fuel_kg'],
                      comparison['individual']['payload_kg']]
        grp_weights = [comparison['group']['empty_weight_kg'],
                      comparison['group']['fuel_kg'], 
                      comparison['group']['payload_kg']]
        
        x = np.arange(3)
        width = 0.35
        labels = ['Empty Weight', 'Fuel', 'Payload']
        
        ax1.bar(x - width/2, ind_weights, width, label='Individual', alpha=0.8, color='skyblue')
        ax1.bar(x + width/2, grp_weights, width, label='Group', alpha=0.8, color='orange')
        ax1.set_ylabel('Weight (kg)')
        ax1.set_title('Weight Breakdown Comparison')
        ax1.set_xticks(x)
        ax1.set_xticklabels(labels)
        ax1.legend()
        ax1.grid(True, alpha=0.3)
        
        # Plot 2: Rotor Specifications
        ax2 = plt.subplot(3, 3, 2)
        rotor_params = ['Radius (m)', 'RPM/10', 'Blades', 'Disk Loading/10']
        ind_rotor = [comparison['individual']['rotor_radius_m'],
                    comparison['individual']['rotor_rpm']/10,
                    comparison['individual']['num_main_blades'],
                    comparison['individual']['disk_loading_N_m2']/10]
        grp_rotor = [comparison['group']['rotor_radius_m'],
                    comparison['group']['rotor_rpm']/10,
                    comparison['group']['num_main_blades'],
                    comparison['group']['disk_loading_N_m2']/10]
        
        x = np.arange(len(rotor_params))
        ax2.bar(x - width/2, ind_rotor, width, label='Individual', alpha=0.8, color='lightgreen')
        ax2.bar(x + width/2, grp_rotor, width, label='Group', alpha=0.8, color='lightcoral')
        ax2.set_ylabel('Parameter Value')
        ax2.set_title('Main Rotor Specifications')
        ax2.set_xticks(x)
        ax2.set_xticklabels(rotor_params, rotation=45)
        ax2.legend()
        ax2.grid(True, alpha=0.3)
        
        # Plot 3: Power Requirements Comparison
        if ind_performance and 'power' in ind_performance:
            ax3 = plt.subplot(3, 3, 3)
            conditions = [p['condition'] for p in ind_performance['power']]
            ind_powers = [p['power_required_kW'] for p in ind_performance['power']]
            
            # Simulate group power requirements (simplified)
            grp_powers = [p * 0.7 for p in ind_powers]  # Assume group is 30% more efficient
            
            x = np.arange(len(conditions))
            ax3.bar(x - width/2, ind_powers, width, label='Individual', alpha=0.8, color='purple')
            ax3.bar(x + width/2, grp_powers, width, label='Group (est.)', alpha=0.8, color='gold')
            ax3.set_ylabel('Power Required (kW)')
            ax3.set_title('Power Requirements by Condition')
            ax3.set_xticks(x)
            ax3.set_xticklabels([c.split()[0] for c in conditions], rotation=45)
            ax3.legend()
            ax3.grid(True, alpha=0.3)
        
        # Plot 4-9: Individual design performance details from performance analysis
        if ind_performance:
            # Hover performance
            ax4 = plt.subplot(3, 3, 4)
            hover_data = ind_performance['hover']
            altitudes = hover_data['altitudes']
            mtow_perf = [alt_data[-1] for alt_data in hover_data['performance_matrix']]
            powers = [perf['power_kW'] for perf in mtow_perf]
            
            ax4.plot(altitudes, powers, 'b-o', linewidth=2, markersize=6)
            ax4.set_xlabel('Altitude (m)')
            ax4.set_ylabel('Power (kW)')
            ax4.set_title('Hover Power vs Altitude')
            ax4.grid(True, alpha=0.3)
            
            # Forward flight performance
            ax5 = plt.subplot(3, 3, 5)
            ff_data = ind_performance['forward_flight']
            speeds = [perf['speed_kmh'] for perf in ff_data['performance']]
            ff_powers = [perf['power_kW'] for perf in ff_data['performance']]
            
            ax5.plot(speeds, ff_powers, 'r-s', linewidth=2, markersize=6)
            ax5.set_xlabel('Speed (km/h)')
            ax5.set_ylabel('Power (kW)')
            ax5.set_title('Forward Flight Power Curve')
            ax5.grid(True, alpha=0.3)
            
            # Performance margins
            ax6 = plt.subplot(3, 3, 6)
            power_data = ind_performance['power']
            margins = [p['margin_percent'] for p in power_data]
            conditions_short = [p['condition'].split()[0] for p in power_data]
            
            colors = ['green' if m > 10 else 'orange' if m > 0 else 'red' for m in margins]
            bars = ax6.bar(conditions_short, margins, color=colors, alpha=0.7)
            ax6.set_ylabel('Power Margin (%)')
            ax6.set_title('Power Margins by Condition')
            ax6.axhline(y=0, color='black', linestyle='-', alpha=0.5)
            ax6.tick_params(axis='x', rotation=45)
            ax6.grid(True, alpha=0.3)
            
            # Design ratios radar chart
            ax7 = plt.subplot(3, 3, 7, projection='polar')
            metrics = comparison['comparison_metrics']
            categories = ['Weight', 'Power', 'Disk Loading', 'Wing Area', 'Rotor Size']
            values = [metrics['weight_ratio'], metrics['power_ratio'], 
                     metrics['disk_loading_ratio'], metrics['wing_area_ratio'],
                     metrics['rotor_radius_ratio']]
            
            angles = np.linspace(0, 2*np.pi, len(categories), endpoint=False)
            values += values[:1]  # Complete the circle
            angles = np.concatenate((angles, [angles[0]]))
            
            ax7.plot(angles, values, 'o-', linewidth=2, color='blue')
            ax7.fill(angles, values, alpha=0.25, color='blue')
            ax7.set_xticks(angles[:-1])
            ax7.set_xticklabels(categories)
            ax7.set_ylim(0, 2)
            ax7.set_title('Design Ratios\n(Individual/Group)')
            ax7.axhline(y=1, color='red', linestyle='--', alpha=0.5)  # Reference line
            
            # Performance summary
            ax8 = plt.subplot(3, 3, 8)
            ax8.axis('off')
            
            # Create performance summary text
            summary_text = self._create_performance_summary(ind_performance, comparison)
            ax8.text(0.1, 0.9, summary_text, transform=ax8.transAxes, fontsize=10,
                    verticalalignment='top', bbox=dict(boxstyle="round,pad=0.3", 
                    facecolor="lightblue", alpha=0.7))
            
            # Design recommendations
            ax9 = plt.subplot(3, 3, 9)
            ax9.axis('off')
            
            recommendations = self._generate_design_recommendations(comparison, ind_performance)
            ax9.text(0.1, 0.9, recommendations, transform=ax9.transAxes, fontsize=10,
                    verticalalignment='top', bbox=dict(boxstyle="round,pad=0.3",
                    facecolor="lightgreen", alpha=0.7))
        
        plt.tight_layout()
        plt.savefig('individual_design/comprehensive_design_comparison.png', dpi=300, bbox_inches='tight')
        plt.close()
        
        print("✓ Comprehensive comparison plots saved to individual_design/comprehensive_design_comparison.png")
    
    def _create_performance_summary(self, performance, comparison):
        """Create performance summary text"""
        wb = performance['weight_balance']
        trim = performance['trim']
        
        text = "PERFORMANCE SUMMARY\n"
        text += "="*20 + "\n"
        text += f"Gross Weight: {wb['gross_weight_kg']:.0f} kg\n"
        text += f"Power Loading: {wb['power_loading_kg_kW']:.1f} kg/kW\n"
        text += f"Disk Loading: {wb['disk_loading_N_m2']:.1f} N/m²\n\n"
        
        if trim['trimmed']:
            text += f"Trim @ 200 km/h:\n"
            text += f"  Collective: {trim['theta_0_deg']:.1f}°\n"
            text += f"  TPP Angle: {trim['alpha_tpp_deg']:.1f}°\n"
        else:
            text += "Trim: FAILED\n"
        
        # Power margins
        power_conditions = performance['power']
        min_margin = min(p['margin_percent'] for p in power_conditions)
        text += f"\nMin Power Margin: {min_margin:.1f}%\n"
        
        return text
    
    def _generate_design_recommendations(self, comparison, performance):
        """Generate design improvement recommendations"""
        metrics = comparison['comparison_metrics']
        
        text = "DESIGN RECOMMENDATIONS\n"
        text += "="*20 + "\n"
        
        recommendations = []
        
        if metrics['weight_ratio'] > 1.3:
            recommendations.append("• Reduce structural weight")
            recommendations.append("• Optimize component sizing")
        
        if metrics['disk_loading_ratio'] > 1.2:
            recommendations.append("• Consider larger rotor")
            recommendations.append("• Improve hover efficiency")
        
        power_margins = [p['margin_percent'] for p in performance['power']]
        if min(power_margins) < 10:
            recommendations.append("• Increase engine power")
            recommendations.append("• Reduce power requirements")
        
        if not performance['trim']['trimmed']:
            recommendations.append("• Review control authority")
            recommendations.append("• Check CG position")
        
        if not recommendations:
            recommendations.append("✓ Design meets requirements")
            recommendations.append("• Consider optimization")
        
        text += "\n".join(recommendations[:6])  # Limit to 6 recommendations
        
        return text


def main():
    """Main function for enhanced individual design analysis"""
    
    print("="*80)
    print("ENHANCED INDIVIDUAL HELICOPTER DESIGN")
    print("Integration of Group Assignment Components")
    print("="*80)
    print(f"Analysis started: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")
    
    # Initialize components
    comparator = DesignComparator()
    
    # Step 1: Build individual helicopter
    print("\n" + "="*60)
    print("STEP 1: BUILDING INDIVIDUAL HELICOPTER DESIGN")
    print("="*60)
    
    individual_heli, ind_main_rotor, ind_tail_rotor, ind_surfaces = comparator.individual_designer.build_complete_helicopter()
    
    # Step 2: Analyze performance
    print("\n" + "="*60)
    print("STEP 2: PERFORMANCE ANALYSIS")
    print("="*60)
    
    performance_results = comparator.performance_analyzer.analyze_helicopter_performance(
        individual_heli, ind_main_rotor, ind_tail_rotor)
    
    # Generate performance report and plots
    comparator.performance_analyzer.generate_performance_report(performance_results)
    comparator.performance_analyzer.create_performance_plots(performance_results)
    comparator.performance_analyzer.save_performance_data(performance_results)
    
    # Step 3: Mission validation
    print("\n" + "="*60)
    print("STEP 3: MISSION VALIDATION")
    print("="*60)
    
    mission_results = comparator.mission_validator.run_complete_validation(individual_heli, ind_surfaces)
    
    # Step 4: Comparison with group design
    print("\n" + "="*60)
    print("STEP 4: DESIGN COMPARISON")
    print("="*60)
    
    group_heli, group_surfaces = comparator.create_group_baseline()
    design_comparison = comparator.compare_designs(individual_heli, ind_surfaces, group_heli, group_surfaces)
    
    # Generate comprehensive plots
    comparator.create_comparison_plots(design_comparison, performance_results)
    
    # Step 5: Save final results
    print("\n" + "="*60)
    print("STEP 5: SAVING FINAL RESULTS")
    print("="*60)
    
    final_results = {
        'timestamp': datetime.now().isoformat(),
        'individual_design': design_comparison['individual'],
        'group_baseline': design_comparison['group'],
        'comparison_metrics': design_comparison['comparison_metrics'],
        'performance_analysis': performance_results,
        'mission_validation': mission_results,
        'summary': {
            'design_feasible': all(p['margin_percent'] > 0 for p in performance_results['power']),
            'missions_passed': sum(1 for r in mission_results.values() if r['success']),
            'total_missions': len(mission_results),
            'trim_successful': performance_results['trim']['trimmed']
        }
    }
    
    # Save comprehensive results
    with open('individual_design/final_design_analysis.json', 'w') as f:
        json.dump(final_results, f, indent=2, default=str)
    
    print("✓ Complete analysis results saved to individual_design/final_design_analysis.json")
    
    # Final summary
    print("\n" + "="*80)
    print("ENHANCED INDIVIDUAL DESIGN ANALYSIS COMPLETE")
    print("="*80)
    
    summary = final_results['summary']
    print(f"Design Feasible: {'✓ YES' if summary['design_feasible'] else '✗ NO'}")
    print(f"Missions Passed: {summary['missions_passed']}/{summary['total_missions']}")
    print(f"Trim Successful: {'✓ YES' if summary['trim_successful'] else '✗ NO'}")
    print(f"Analysis completed: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")
    
    print("\nGenerated Files:")
    print("• individual_design/enhanced_performance_analysis.png")
    print("• individual_design/enhanced_performance_data.json") 
    print("• individual_design/mission_validation_results.png")
    print("• individual_design/mission_validation_results.json")
    print("• individual_design/comprehensive_design_comparison.png")
    print("• individual_design/final_design_analysis.json")
    
    return final_results


if __name__ == "__main__":
    main()