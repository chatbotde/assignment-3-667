import numpy as np
from ISA import Atmosphere

class MissionSegment:
    def __init__(self, name):
        self.name = name
        self.duration = 0
        self.fuel_used = 0
        self.distance = 0
        self.data = {
            'time': [], 'altitude': [], 'speed': [], 'climb_rate': [],
            'distance': [], 'fuel': [], 'weight': [], 'power': [], 'fuel_burn_rate': []
        }
    
    def execute(self, helicopter, dt=100, current_time=0, current_distance=0):
        raise NotImplementedError


class HoverSegment(MissionSegment):
    def __init__(self, duration, altitude):
        super().__init__("Hover")
        self.duration = duration
        self.altitude = altitude
    
    def execute(self, helicopter, dt=100, current_time=0, current_distance=0):
        segment_time = 0
        helicopter.altitude = self.altitude
        helicopter.speed = 0
        
        print(f"  Hovering at {self.altitude} m for {self.duration} s")
        
        while segment_time < self.duration:
            dt_actual = min(dt, self.duration - segment_time)
            
            rho = Atmosphere(helicopter.altitude).density()
            A = helicopter.rotor.area()
            W = helicopter.gross_weight() * 9.81
            
            v_i = np.sqrt(W / (2 * rho * A))
            P_induced = W * v_i
            
            omega = helicopter.rotor.omega
            R = helicopter.rotor.blade.R
            c_avg = (helicopter.rotor.blade.c_root + helicopter.rotor.blade.c_tip) / 2
            sigma = (helicopter.rotor.b * c_avg) / (np.pi * R)
            Cd0 = helicopter.rotor.blade.airfoil.C_d0
            P_profile = (sigma * Cd0 / 8) * rho * A * (omega * R)**3
            
            P_total = 1.15 * (P_induced + P_profile)
            
            if P_total > helicopter.power_available():
                return False, "Power limit exceeded in hover"
            
            fuel_burned = helicopter.sfc * P_total * dt_actual
            
            if fuel_burned > helicopter.fuel:
                return False, "Fuel exhausted in hover"
            
            helicopter.fuel -= fuel_burned
            
            self.data['time'].append(current_time + segment_time)
            self.data['altitude'].append(helicopter.altitude)
            self.data['speed'].append(0)
            self.data['climb_rate'].append(0)
            self.data['distance'].append(current_distance)
            self.data['fuel'].append(helicopter.fuel)
            self.data['weight'].append(helicopter.gross_weight())
            self.data['power'].append(P_total)
            self.data['fuel_burn_rate'].append(fuel_burned / (dt_actual / 3600))
            
            segment_time += dt_actual
        
        return True, ""


class VerticalClimbSegment(MissionSegment):
    def __init__(self, climb_rate, target_altitude):
        super().__init__("Vertical Climb/Descent")
        self.climb_rate = climb_rate
        self.target_altitude = target_altitude
    
    def execute(self, helicopter, dt=100, current_time=0, current_distance=0):
        initial_altitude = helicopter.altitude
        altitude_change = self.target_altitude - initial_altitude
        
        if abs(altitude_change) < 0.1:
            return True, ""
        
        self.duration = abs(altitude_change / self.climb_rate)
        segment_time = 0
        
        direction = "Climbing" if self.climb_rate > 0 else "Descending"
        print(f"  {direction} from {initial_altitude} m to {self.target_altitude} m at {abs(self.climb_rate)} m/s")
        
        while abs(helicopter.altitude - self.target_altitude) > 0.1:
            dt_actual = min(dt, self.duration - segment_time)
            
            altitude_step = self.climb_rate * dt_actual
            helicopter.altitude += altitude_step
            helicopter.altitude = np.clip(helicopter.altitude, 
                                        min(initial_altitude, self.target_altitude),
                                        max(initial_altitude, self.target_altitude))
            
            helicopter.speed = 0
            
            rho = Atmosphere(helicopter.altitude).density()
            A = helicopter.rotor.area()
            W = helicopter.gross_weight() * 9.81
            V_c = abs(self.climb_rate)
            
            v_i = np.sqrt(W / (2 * rho * A))
            if self.climb_rate > 0:
                P_induced = W * (v_i + V_c / 2)
            else:
                P_induced = W * max(v_i - V_c / 2, v_i * 0.5)
            
            omega = helicopter.rotor.omega
            R = helicopter.rotor.blade.R
            c_avg = (helicopter.rotor.blade.c_root + helicopter.rotor.blade.c_tip) / 2
            sigma = (helicopter.rotor.b * c_avg) / (np.pi * R)
            Cd0 = helicopter.rotor.blade.airfoil.C_d0
            P_profile = (sigma * Cd0 / 8) * rho * A * (omega * R)**3
            
            P_total = 1.15 * (P_induced + P_profile)
            
            if P_total > helicopter.power_available():
                return False, f"Power limit exceeded in vertical {direction.lower()}"
            
            fuel_burned = helicopter.sfc * P_total * dt_actual
            
            if fuel_burned > helicopter.fuel:
                return False, f"Fuel exhausted in vertical {direction.lower()}"
            
            helicopter.fuel -= fuel_burned
            
            self.data['time'].append(current_time + segment_time)
            self.data['altitude'].append(helicopter.altitude)
            self.data['speed'].append(0)
            self.data['climb_rate'].append(self.climb_rate)
            self.data['distance'].append(current_distance)
            self.data['fuel'].append(helicopter.fuel)
            self.data['weight'].append(helicopter.gross_weight())
            self.data['power'].append(P_total)
            self.data['fuel_burn_rate'].append(fuel_burned / (dt_actual / 3600))
            
            segment_time += dt_actual
            if segment_time >= self.duration:
                break
        
        helicopter.altitude = self.target_altitude
        return True, ""


class LevelFlightSegment(MissionSegment):
    def __init__(self, speed, distance, altitude, wind_speed=0):
        super().__init__("Level Flight")
        self.speed = speed
        self.distance = distance
        self.altitude = altitude
        self.wind_speed = wind_speed
    
    def execute(self, helicopter, dt=100, current_time=0, current_distance=0):
        helicopter.altitude = self.altitude
        helicopter.speed = self.speed
        
        ground_speed = self.speed + self.wind_speed
        if ground_speed <= 0:
            return False, "Ground speed zero or negative"
        
        self.duration = self.distance / ground_speed
        segment_time = 0
        distance_covered = 0
        
        wind_info = f"{abs(self.wind_speed):.1f} m/s {'tail' if self.wind_speed > 0 else 'head'} wind" if self.wind_speed != 0 else "no wind"
        print(f"  Level flight at {self.altitude} m, {self.speed*3.6:.0f} km/h, {self.distance/1000:.1f} km ({wind_info})")
        
        while distance_covered < self.distance:
            dt_actual = min(dt, self.duration - segment_time)
            
            rho = Atmosphere(helicopter.altitude).density()
            A = helicopter.rotor.area()
            
            W_total = helicopter.gross_weight() * 9.81
            wing_lift = helicopter.lifting_surface_lift()
            W_rotor = max(W_total - wing_lift, W_total * 0.4)
            
            V = self.speed
            omega = helicopter.rotor.omega
            R = helicopter.rotor.blade.R
            mu = V / (omega * R)
            
            drag = helicopter.drag()
            T = np.sqrt(drag**2 + W_rotor**2)
            
            v_h = np.sqrt(T / (2 * rho * A))
            kappa = 1.15
            P_induced = kappa * T * v_h
            
            c_avg = (helicopter.rotor.blade.c_root + helicopter.rotor.blade.c_tip) / 2
            sigma = (helicopter.rotor.b * c_avg) / (np.pi * R)
            Cd0 = helicopter.rotor.blade.airfoil.C_d0
            P_profile = (sigma * Cd0 / 8) * rho * A * (omega * R)**3 * (1 + 4.65 * mu**2)
            
            P_parasite = drag * V
            
            P_total = 1.15 * (P_induced + P_profile + P_parasite)
            
            if P_total > helicopter.power_available():
                return False, "Power limit exceeded in level flight"
            
            fuel_burned = helicopter.sfc * P_total * dt_actual
            
            if fuel_burned > helicopter.fuel:
                return False, "Fuel exhausted in level flight"
            
            helicopter.fuel -= fuel_burned
            
            distance_step = ground_speed * dt_actual
            distance_covered += distance_step
            distance_covered = min(distance_covered, self.distance)
            
            self.data['time'].append(current_time + segment_time)
            self.data['altitude'].append(helicopter.altitude)
            self.data['speed'].append(self.speed)
            self.data['climb_rate'].append(0)
            self.data['distance'].append(current_distance + distance_covered)
            self.data['fuel'].append(helicopter.fuel)
            self.data['weight'].append(helicopter.gross_weight())
            self.data['power'].append(P_total)
            self.data['fuel_burn_rate'].append(fuel_burned / (dt_actual / 3600))
            
            segment_time += dt_actual
            if segment_time >= self.duration:
                break
        
        return True, ""


class ClimbDescentSegment(MissionSegment):
    def __init__(self, h_speed, climb_rate, target_altitude, wind_speed=0):
        super().__init__("Climb/Descent")
        self.h_speed = h_speed
        self.climb_rate = climb_rate
        self.target_altitude = target_altitude
        self.wind_speed = wind_speed
    
    def execute(self, helicopter, dt=100, current_time=0, current_distance=0):
        initial_altitude = helicopter.altitude
        altitude_change = self.target_altitude - initial_altitude
        
        if abs(altitude_change) < 0.1:
            return True, ""
        
        self.duration = abs(altitude_change / self.climb_rate)
        segment_time = 0
        distance_covered = 0
        
        ground_speed = self.h_speed + self.wind_speed
        if ground_speed <= 0:
            return False, "Ground speed zero or negative"
        
        direction = "Climbing" if self.climb_rate > 0 else "Descending"
        wind_info = f"{abs(self.wind_speed):.1f} m/s {'tail' if self.wind_speed > 0 else 'head'} wind" if self.wind_speed != 0 else "no wind"
        print(f"  {direction} from {initial_altitude} m to {self.target_altitude} m at {self.h_speed*3.6:.0f} km/h ({wind_info})")
        
        while abs(helicopter.altitude - self.target_altitude) > 0.1:
            dt_actual = min(dt, self.duration - segment_time)
            
            altitude_step = self.climb_rate * dt_actual
            helicopter.altitude += altitude_step
            helicopter.altitude = np.clip(helicopter.altitude,
                                        min(initial_altitude, self.target_altitude),
                                        max(initial_altitude, self.target_altitude))
            
            helicopter.speed = self.h_speed
            
            rho = Atmosphere(helicopter.altitude).density()
            A = helicopter.rotor.area()
            
            W_total = helicopter.gross_weight() * 9.81
            wing_lift = helicopter.lifting_surface_lift()
            W_rotor = max(W_total - wing_lift, W_total * 0.4)
            
            V = self.h_speed
            V_c = abs(self.climb_rate)
            omega = helicopter.rotor.omega
            R = helicopter.rotor.blade.R
            mu = V / (omega * R)
            
            drag = helicopter.drag()
            T = np.sqrt(drag**2 + W_rotor**2)
            
            v_h = np.sqrt(T / (2 * rho * A))
            kappa = 1.15
            
            if self.climb_rate > 0:
                P_induced = kappa * T * (v_h + V_c / 2)
            else:
                P_induced = kappa * T * max(v_h - V_c / 2, v_h * 0.6)
            
            c_avg = (helicopter.rotor.blade.c_root + helicopter.rotor.blade.c_tip) / 2
            sigma = (helicopter.rotor.b * c_avg) / (np.pi * R)
            Cd0 = helicopter.rotor.blade.airfoil.C_d0
            P_profile = (sigma * Cd0 / 8) * rho * A * (omega * R)**3 * (1 + 4.65 * mu**2)
            
            P_parasite = drag * V
            
            P_total = 1.15 * (P_induced + P_profile + P_parasite)
            
            if P_total > helicopter.power_available():
                return False, f"Power limit exceeded in {direction.lower()}"
            
            fuel_burned = helicopter.sfc * P_total * dt_actual
            
            if fuel_burned > helicopter.fuel:
                return False, f"Fuel exhausted in {direction.lower()}"
            
            helicopter.fuel -= fuel_burned
            
            distance_step = ground_speed * dt_actual
            distance_covered += distance_step
            
            self.data['time'].append(current_time + segment_time)
            self.data['altitude'].append(helicopter.altitude)
            self.data['speed'].append(self.h_speed)
            self.data['climb_rate'].append(self.climb_rate)
            self.data['distance'].append(current_distance + distance_covered)
            self.data['fuel'].append(helicopter.fuel)
            self.data['weight'].append(helicopter.gross_weight())
            self.data['power'].append(P_total)
            self.data['fuel_burn_rate'].append(fuel_burned / (dt_actual / 3600))
            
            segment_time += dt_actual
            if segment_time >= self.duration:
                break
        
        helicopter.altitude = self.target_altitude
        self.distance = distance_covered
        return True, ""


class PayloadChangeSegment(MissionSegment):
    def __init__(self, payload_change, description=""):
        super().__init__("Payload Change")
        self.payload_change = payload_change
        self.description = description
        self.duration = 0
    
    def execute(self, helicopter, dt=100, current_time=0, current_distance=0):
        action = "Pickup" if self.payload_change > 0 else "Drop"
        print(f"  {action} {abs(self.payload_change)} kg payload")
        helicopter.payload += self.payload_change
        return True, ""