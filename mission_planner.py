import matplotlib.pyplot as plt
import numpy as np

class MissionPlanner:
    def __init__(self, helicopter):
        self.helicopter = helicopter
        self.segments = []
        self.time_history = []
        self.altitude_history = []
        self.fuel_history = []
        self.power_history = []
        self.speed_history = []
        self.distance_history = []
        self.weight_history = []
        self.climb_rate_history = []
        self.fuel_burn_rate_history = []
        self.power_available_history = []
        self.dt = 100
        self.mission_failed = False
        self.failure_reason = ""
        self.segment_boundaries = []
    
    def add_segment(self, segment):
        self.segments.append(segment)
    
    def execute_mission(self):
        current_time = 0
        current_distance = 0
        
        print("\n" + "="*60)
        print("EXECUTING MISSION")
        print("="*60)
        print(f"Initial: Fuel={self.helicopter.fuel:.0f} kg, Weight={self.helicopter.gross_weight():.0f} kg")
        print("="*60)
        
        for idx, segment in enumerate(self.segments):
            segment_start = current_time
            print(f"\nSegment {idx+1}/{len(self.segments)}: {segment.name}")
            
            success, reason = segment.execute(self.helicopter, self.dt, current_time, current_distance)
            
            if not success:
                self.mission_failed = True
                self.failure_reason = reason
                print(f"  ✗ FAILED: {reason}")
                self._collect_segment_data(segment, current_time, current_distance)
                return False
            
            current_time += segment.duration
            current_distance += segment.distance
            
            self._collect_segment_data(segment, segment_start, current_distance - segment.distance)
            self.segment_boundaries.append((segment_start, current_time, segment.name))
            
            print(f"  ✓ Complete (Fuel: {self.helicopter.fuel:.1f} kg)")
        
        print("\n" + "="*60)
        print("✓ MISSION SUCCESS")
        print(f"Time: {current_time/60:.1f} min, Distance: {current_distance/1000:.1f} km")
        print(f"Fuel remaining: {self.helicopter.fuel:.1f} kg")
        print("="*60)
        return True
    
    def _collect_segment_data(self, segment, time_offset, distance_offset):
        self.time_history.extend(segment.data['time'])
        self.altitude_history.extend(segment.data['altitude'])
        self.speed_history.extend(segment.data['speed'])
        self.climb_rate_history.extend(segment.data['climb_rate'])
        self.distance_history.extend(segment.data['distance'])
        self.fuel_history.extend(segment.data['fuel'])
        self.weight_history.extend(segment.data['weight'])
        self.power_history.extend(segment.data['power'])
        self.fuel_burn_rate_history.extend(segment.data['fuel_burn_rate'])
        
        for alt in segment.data['altitude']:
            prev_alt = self.helicopter.altitude
            self.helicopter.altitude = alt
            self.power_available_history.append(self.helicopter.power_available())
            self.helicopter.altitude = prev_alt
    
    def plot_results(self):
        if len(self.time_history) == 0:
            return
        
        time_min = np.array(self.time_history) / 60
        
        fig, axes = plt.subplots(4, 2, figsize=(14, 12))
        fig.suptitle('Mission Profile', fontsize=16, fontweight='bold')
        
        axes[0, 0].plot(time_min, self.weight_history, 'b-', linewidth=2)
        axes[0, 0].set_ylabel('Gross Weight (kg)', fontweight='bold')
        axes[0, 0].grid(True, alpha=0.3)
        axes[0, 0].set_title('Gross Weight vs Time')
        
        axes[0, 1].plot(time_min, self.fuel_history, 'r-', linewidth=2)
        axes[0, 1].set_ylabel('Fuel (kg)', fontweight='bold')
        axes[0, 1].grid(True, alpha=0.3)
        axes[0, 1].set_title('Fuel vs Time')
        
        axes[1, 0].plot(time_min, self.fuel_burn_rate_history, 'g-', linewidth=2)
        axes[1, 0].set_ylabel('Fuel Burn Rate (kg/h)', fontweight='bold')
        axes[1, 0].grid(True, alpha=0.3)
        axes[1, 0].set_title('Fuel Burn Rate vs Time')
        
        axes[1, 1].plot(time_min, self.altitude_history, 'm-', linewidth=2)
        axes[1, 1].set_ylabel('Altitude (m)', fontweight='bold')
        axes[1, 1].grid(True, alpha=0.3)
        axes[1, 1].set_title('Altitude vs Time')
        
        axes[2, 0].plot(time_min, np.array(self.power_history)/1000, 'b-', linewidth=2, label='Required')
        axes[2, 0].plot(time_min, np.array(self.power_available_history)/1000, 'r--', linewidth=2, label='Available')
        axes[2, 0].set_ylabel('Power (kW)', fontweight='bold')
        axes[2, 0].grid(True, alpha=0.3)
        axes[2, 0].set_title('Power vs Time')
        axes[2, 0].legend()
        
        axes[2, 1].plot(time_min, np.array(self.speed_history)*3.6, 'c-', linewidth=2)
        axes[2, 1].set_ylabel('Speed (km/h)', fontweight='bold')
        axes[2, 1].grid(True, alpha=0.3)
        axes[2, 1].set_title('Speed vs Time')
        
        axes[3, 0].plot(time_min, self.climb_rate_history, 'orange', linewidth=2)
        axes[3, 0].set_ylabel('Climb Rate (m/s)', fontweight='bold')
        axes[3, 0].set_xlabel('Time (min)', fontweight='bold')
        axes[3, 0].grid(True, alpha=0.3)
        axes[3, 0].set_title('Climb Rate vs Time')
        axes[3, 0].axhline(y=0, color='k', linestyle='--', alpha=0.5)
        
        axes[3, 1].plot(time_min, np.array(self.distance_history)/1000, 'brown', linewidth=2)
        axes[3, 1].set_ylabel('Distance (km)', fontweight='bold')
        axes[3, 1].set_xlabel('Time (min)', fontweight='bold')
        axes[3, 1].grid(True, alpha=0.3)
        axes[3, 1].set_title('Distance vs Time')
        
        for ax_row in axes:
            for ax in ax_row:
                for start, end, name in self.segment_boundaries:
                    ax.axvline(x=start/60, color='gray', linestyle='--', alpha=0.3, linewidth=0.8)
        
        plt.tight_layout()
        plt.show()