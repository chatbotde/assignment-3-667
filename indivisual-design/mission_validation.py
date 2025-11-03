#!/usr/bin/env python3
"""
Enhanced Mission Validation Module
Uses group assignment mission planner to validate individual helicopter design
"""

import sys
import os
import json
import numpy as np
import matplotlib.pyplot as plt

# Import group assignment proven components
sys.path.append('..')
from mission_segments import *
from mission_planner import MissionPlanner
from utils import Helicopter
from helicopter_designer import EnhancedHelicopterDesigner


class MissionValidator:
    """Mission validator using group's proven mission planner"""
    
    def __init__(self):
        """Initialize mission validator"""
        self.designer = EnhancedHelicopterDesigner()
        self.missions_completed = []
        
    def create_test_missions(self):
        """Create comprehensive test missions for validation"""
        
        missions = {
            'hover_endurance': {
                'name': 'Hover Endurance Test',
                'description': 'Extended hover to test fuel consumption',
                'segments': [
                    HoverSegment(60, 2000),      # 1 hour hover at 2000m
                    VerticalClimbSegment(-3, 2000)  # Land
                ]
            },
            
            'payload_transport': {
                'name': 'Payload Transport Mission',
                'description': 'Transport maximum payload over distance',
                'segments': [
                    HoverSegment(120, 2000),                          # Startup and loading
                    VerticalClimbSegment(5, 2040),                    # Takeoff
                    ClimbDescentSegment(150/3.6, 3, 2500, 50/3.6),   # Climb to cruise
                    LevelFlightSegment(200/3.6, 20000, 2500, 50/3.6), # 20km cruise
                    ClimbDescentSegment(150/3.6, -2, 2400, 50/3.6),  # Descent
                    HoverSegment(180, 2400),                          # Unloading
                    VerticalClimbSegment(5, 2440),                    # Departure
                    ClimbDescentSegment(150/3.6, 3, 2500, -50/3.6),  # Return climb
                    LevelFlightSegment(200/3.6, 20000, 2500, -50/3.6), # Return cruise
                    ClimbDescentSegment(150/3.6, -3, 2020, -50/3.6), # Final descent
                    VerticalClimbSegment(-3, 2000)                   # Landing
                ]
            },
            
            'high_altitude_test': {
                'name': 'High Altitude Performance Test',
                'description': 'Test performance at service ceiling',
                'segments': [
                    HoverSegment(60, 2000),                           # Startup
                    VerticalClimbSegment(5, 2040),                    # Takeoff
                    ClimbDescentSegment(120/3.6, 10, 5000, 30/3.6),  # Climb to ceiling
                    HoverSegment(300, 5000),                          # 5 min hover at ceiling
                    LevelFlightSegment(150/3.6, 5000, 5000, 0),      # Level flight test
                    ClimbDescentSegment(120/3.6, -10, 2020, -30/3.6), # Descent
                    VerticalClimbSegment(-3, 2000)                   # Landing
                ]
            },
            
            'maximum_range': {
                'name': 'Maximum Range Mission',
                'description': 'Test maximum range capability',
                'segments': [
                    HoverSegment(60, 2000),                           # Startup
                    VerticalClimbSegment(5, 2040),                    # Takeoff
                    ClimbDescentSegment(150/3.6, 3, 2500, 50/3.6),   # Climb
                    LevelFlightSegment(180/3.6, 200000, 2500, 0),    # Long range cruise
                    ClimbDescentSegment(150/3.6, -3, 2020, -50/3.6), # Descent
                    VerticalClimbSegment(-3, 2000)                   # Landing
                ]
            },
            
            'emergency_autorotation': {
                'name': 'Emergency Autorotation',
                'description': 'Simulate engine failure and autorotation',
                'segments': [
                    HoverSegment(30, 2000),                           # Normal hover
                    VerticalClimbSegment(10, 3000),                   # Climb to altitude
                    ClimbDescentSegment(100/3.6, -15, 500, 0),       # Emergency descent
                    HoverSegment(30, 500),                            # Emergency hover
                    VerticalClimbSegment(-8, 0)                      # Emergency landing
                ]
            }
        }
        
        return missions
    
    def validate_helicopter_missions(self, helicopter, lifting_surfaces):
        """Validate helicopter against all test missions"""
        print("\n" + "="*70)
        print("MISSION VALIDATION FOR INDIVIDUAL HELICOPTER DESIGN")
        print("="*70)
        
        missions = self.create_test_missions()
        results = {}
        
        for mission_id, mission_data in missions.items():
            print(f"\n--- {mission_data['name']} ---")
            print(f"Description: {mission_data['description']}")
            
            result = self._execute_mission(helicopter, lifting_surfaces, mission_data)
            results[mission_id] = result
            
            if result['success']:
                print(f"✓ Mission SUCCESS - Completed in {result['duration']:.1f} min")
                print(f"  Fuel used: {result['fuel_used']:.0f} kg ({result['fuel_remaining']:.0f} kg remaining)")
            else:
                print(f"✗ Mission FAILED - {result['failure_reason']}")
                if result['duration'] > 0:
                    print(f"  Failed after {result['duration']:.1f} min")
        
        return results
    
    def _execute_mission(self, helicopter, lifting_surfaces, mission_data):
        """Execute a single mission"""
        
        # Create mission planner
        mission_heli = self._prepare_helicopter_for_mission(helicopter, lifting_surfaces)
        planner = MissionPlanner(mission_heli)
        
        # Add mission segments
        for segment in mission_data['segments']:
            planner.add_segment(segment)
        
        # Execute mission
        try:
            success = planner.execute_mission()
            
            result = {
                'success': success,
                'duration': planner.time_history[-1] if planner.time_history else 0,
                'fuel_used': mission_heli.initial_fuel - mission_heli.fuel,
                'fuel_remaining': mission_heli.fuel,
                'failure_reason': planner.failure_reason if hasattr(planner, 'failure_reason') else None,
                'mission_data': mission_data,
                'performance_history': self._extract_performance_history(planner)
            }
            
            return result
            
        except Exception as e:
            return {
                'success': False,
                'duration': 0,
                'fuel_used': 0,
                'fuel_remaining': helicopter.fuel,
                'failure_reason': f"Execution error: {str(e)}",
                'mission_data': mission_data,
                'performance_history': None
            }
    
    def _prepare_helicopter_for_mission(self, base_helicopter, lifting_surfaces):
        """Prepare helicopter copy for mission"""
        
        # Create a copy of the helicopter for the mission
        mission_heli = Helicopter(
            mtow=base_helicopter.gross_weight(),  # Use gross weight as MTOW
            fuel=base_helicopter.fuel,
            sfc=base_helicopter.sfc * 3600000.0,  # Convert back to original units
            f=base_helicopter.f,
            lt=base_helicopter.lt,
            speed=0,
            altitude=2000,
            max_power=base_helicopter.max_power / 1000,  # Convert back to kW
            rotor=base_helicopter.rotor,
            tail_rotor=base_helicopter.tail_rotor,
            payload=base_helicopter.payload
        )
        
        # Add lifting surfaces
        for surface in lifting_surfaces:
            mission_heli.add_lifting_surface(surface)
        
        return mission_heli
    
    def _extract_performance_history(self, planner):
        """Extract performance data from mission planner"""
        if not hasattr(planner, 'altitude_history') or not planner.altitude_history:
            return None
        
        return {
            'time': planner.time_history,
            'altitude': planner.altitude_history,
            'fuel': planner.fuel_history,
            'speed': getattr(planner, 'speed_history', []),
            'power': getattr(planner, 'power_history', [])
        }
    
    def create_mission_plots(self, mission_results):
        """Create comprehensive mission validation plots"""
        print("\n--- Generating Mission Validation Plots ---")
        
        # Count successful vs failed missions
        successful = sum(1 for r in mission_results.values() if r['success'])
        total = len(mission_results)
        
        fig, ((ax1, ax2), (ax3, ax4)) = plt.subplots(2, 2, figsize=(16, 12))
        
        # Plot 1: Mission Success Rate
        success_data = [successful, total - successful]
        success_labels = ['Successful', 'Failed']
        colors = ['green', 'red']
        
        ax1.pie(success_data, labels=success_labels, colors=colors, autopct='%1.1f%%', startangle=90)
        ax1.set_title(f'Mission Success Rate\n{successful}/{total} missions passed')
        
        # Plot 2: Fuel Usage by Mission
        mission_names = []
        fuel_used = []
        fuel_colors = []
        
        for mission_id, result in mission_results.items():
            mission_names.append(mission_id.replace('_', '\n'))
            fuel_used.append(result['fuel_used'])
            fuel_colors.append('green' if result['success'] else 'red')
        
        bars = ax2.bar(mission_names, fuel_used, color=fuel_colors, alpha=0.7)
        ax2.set_ylabel('Fuel Used (kg)')
        ax2.set_title('Fuel Consumption by Mission')
        ax2.tick_params(axis='x', rotation=45)
        ax2.grid(True, alpha=0.3)
        
        # Plot 3: Mission Duration
        durations = [result['duration'] for result in mission_results.values()]
        mission_ids = list(mission_results.keys())
        
        ax3.barh(range(len(mission_ids)), durations, 
                color=['green' if mission_results[mid]['success'] else 'red' for mid in mission_ids],
                alpha=0.7)
        ax3.set_yticks(range(len(mission_ids)))
        ax3.set_yticklabels([mid.replace('_', ' ').title() for mid in mission_ids])
        ax3.set_xlabel('Duration (minutes)')
        ax3.set_title('Mission Duration')
        ax3.grid(True, alpha=0.3)
        
        # Plot 4: Performance Envelope Summary
        max_altitude = 0
        max_speed = 0
        max_endurance = 0
        
        for result in mission_results.values():
            if result['success'] and result['performance_history']:
                hist = result['performance_history']
                if 'altitude' in hist:
                    max_altitude = max(max_altitude, max(hist['altitude']))
                if 'speed' in hist and hist['speed']:
                    max_speed = max(max_speed, max(hist['speed']) * 3.6)  # Convert to km/h
                max_endurance = max(max_endurance, result['duration'])
        
        envelope_data = [max_altitude/1000, max_speed, max_endurance/60]  # km, km/h, hours
        envelope_labels = ['Max Altitude\n(km)', 'Max Speed\n(km/h)', 'Max Endurance\n(hours)']
        
        bars = ax4.bar(envelope_labels, envelope_data, color=['skyblue', 'lightgreen', 'orange'])
        ax4.set_title('Demonstrated Performance Envelope')
        ax4.grid(True, alpha=0.3)
        
        # Add value labels on bars
        for bar, value in zip(bars, envelope_data):
            ax4.text(bar.get_x() + bar.get_width()/2, bar.get_height() + max(envelope_data)*0.01,
                    f'{value:.1f}', ha='center', va='bottom', fontweight='bold')
        
        plt.tight_layout()
        plt.savefig('individual_design/mission_validation_results.png', dpi=300, bbox_inches='tight')
        plt.close()
        
        print("✓ Mission validation plots saved to individual_design/mission_validation_results.png")
    
    def generate_mission_report(self, mission_results):
        """Generate comprehensive mission validation report"""
        
        print("\n" + "="*70)
        print("MISSION VALIDATION SUMMARY REPORT")
        print("="*70)
        
        successful_missions = [name for name, result in mission_results.items() if result['success']]
        failed_missions = [name for name, result in mission_results.items() if not result['success']]
        
        print(f"\nOverall Mission Success Rate: {len(successful_missions)}/{len(mission_results)} ({len(successful_missions)/len(mission_results)*100:.1f}%)")
        
        if successful_missions:
            print(f"\n✓ SUCCESSFUL MISSIONS ({len(successful_missions)}):")
            for mission in successful_missions:
                result = mission_results[mission]
                print(f"  • {mission.replace('_', ' ').title()}: "
                      f"{result['duration']:.1f} min, {result['fuel_used']:.0f} kg fuel")
        
        if failed_missions:
            print(f"\n✗ FAILED MISSIONS ({len(failed_missions)}):")
            for mission in failed_missions:
                result = mission_results[mission]
                print(f"  • {mission.replace('_', ' ').title()}: {result['failure_reason']}")
        
        # Performance summary
        total_fuel_used = sum(r['fuel_used'] for r in mission_results.values())
        max_duration = max(r['duration'] for r in mission_results.values())
        
        print(f"\n--- Performance Summary ---")
        print(f"Total Fuel Consumed: {total_fuel_used:.0f} kg")
        print(f"Longest Mission Duration: {max_duration:.1f} minutes")
        
        # Save detailed results to JSON
        output_file = 'individual_design/mission_validation_results.json'
        with open(output_file, 'w') as f:
            json.dump(mission_results, f, indent=2, default=str)
        print(f"\n✓ Detailed results saved to {output_file}")
        
        return mission_results
    
    def run_complete_validation(self, helicopter, lifting_surfaces):
        """Run complete mission validation suite"""
        
        print("\n" + "="*70)
        print("STARTING COMPLETE MISSION VALIDATION SUITE")
        print("="*70)
        
        # Execute all missions
        mission_results = self.validate_helicopter_missions(helicopter, lifting_surfaces)
        
        # Generate plots
        self.create_mission_plots(mission_results)
        
        # Generate report
        final_results = self.generate_mission_report(mission_results)
        
        return final_results


def main():
    """Main function for standalone mission validation"""
    
    print("Enhanced Mission Validation for Individual Helicopter Design")
    print("=" * 60)
    
    # Create helicopter using enhanced designer
    designer = EnhancedHelicopterDesigner()
    helicopter, main_rotor, tail_rotor, lifting_surfaces = designer.build_complete_helicopter()
    
    # Run mission validation
    validator = MissionValidator()
    results = validator.run_complete_validation(helicopter, lifting_surfaces)
    
    print("\nMission validation completed!")
    return results


if __name__ == "__main__":
    main()