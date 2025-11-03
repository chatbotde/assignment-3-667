import math
from ISA import Atmosphere

class Airfoil:
    def __init__(self, C_l0, C_la, C_d0, k, alpha_stall):
        self.C_la = C_la
        self.C_l0 = C_l0
        self.C_d0 = C_d0
        self.k = k
        self.alpha_stall = math.radians(alpha_stall)

    def Cl(self, alpha):
        return self.C_l0 + self.C_la * (alpha if alpha < self.alpha_stall else self.alpha_stall)
        
    def Cd(self, alpha):
        return self.C_d0 + self.k * self.Cl(alpha)**2


class Blade:
    def __init__(self, m, R, Rcut, c_root, c_tip, theta_root, theta_tip, airfoil):
        self.R = R
        self.Rcut = Rcut
        self.c_root = c_root
        self.c_tip = c_tip
        self.theta_root = math.radians(theta_root)
        self.theta_tip = math.radians(theta_tip)
        self.airfoil = airfoil
        self.m = m

    def c(self, r):
        return (self.c_tip - self.c_root)*((r - self.Rcut)/(self.R - self.Rcut)) + self.c_root
    
    def theta(self, r):
        return (self.theta_tip - self.theta_root)*((r - self.Rcut)/(self.R - self.Rcut)) + self.theta_root
    
    def I(self):
        return (self.m/(self.R - self.Rcut)) * (self.R**3 - self.Rcut**3) / 3.0


class Rotor:
    def __init__(self, b, omega, blade):
        self.b = b
        self.omega = omega*(math.pi/30)
        self.blade = blade

    def area(self):
        return math.pi * self.blade.R**2


class Helicopter:
    def __init__(self, mtow, fuel, sfc, f, lt, speed, altitude, max_power, rotor, 
                 tail_rotor=None, lifting_surfaces=None, payload=0):
        self.empty_weight = mtow - fuel
        self.fuel = fuel
        self.initial_fuel = fuel
        self.payload = payload
        self.sfc = sfc / 3600000.0
        self.f = f
        self.lt = lt
        self.speed = speed
        self.altitude = altitude
        self.max_power = max_power * 1000
        self.rotor = rotor
        self.tail_rotor = tail_rotor
        self.lifting_surfaces = lifting_surfaces if lifting_surfaces else []

    def gross_weight(self):
        return self.empty_weight + self.fuel + self.payload

    def drag(self):
        rho = Atmosphere(self.altitude).density()
        drag_fuselage = 0.5 * rho * self.f * self.speed**2
        
        drag_surfaces = 0
        if self.speed > 1.0:
            alpha = 0.04
            for surface in self.lifting_surfaces:
                Fx, _, _, _, _, _ = surface.forces_moments(self.speed, alpha, rho)
                drag_surfaces += -Fx
        
        return drag_fuselage + drag_surfaces
    
    def lifting_surface_lift(self, alpha=None):
        if self.speed < 10.0:
            return 0.0
        
        rho = Atmosphere(self.altitude).density()
        alpha = alpha if alpha is not None else 0.04
        
        total_lift = 0
        for surface in self.lifting_surfaces:
            if surface.orientation == 'horizontal':
                _, _, Fz, _, _, _ = surface.forces_moments(self.speed, alpha, rho)
                total_lift += -Fz
        
        return total_lift
    
    def rotor_thrust_required(self):
        weight_force = self.gross_weight() * 9.81
        drag_total = self.drag()
        wing_lift = min(self.lifting_surface_lift(), weight_force * 0.35)
        vertical = max(weight_force - wing_lift, weight_force * 0.5)
        return math.sqrt(drag_total**2 + vertical**2)
    
    def alpha_tpp(self):
        if self.speed < 1.0:
            return 0.0
        weight = self.gross_weight() * 9.81
        drag = self.drag()
        wing_lift = min(self.lifting_surface_lift(), weight * 0.35)
        vertical = max(weight - wing_lift, weight * 0.5)
        return min(math.atan2(drag, vertical), math.radians(12))
    
    def power_available(self):
        rho = Atmosphere(self.altitude).density()
        rho0 = Atmosphere(0).density()
        return self.max_power * ((rho/rho0) ** 0.7)
    
    def add_lifting_surface(self, surface):
        self.lifting_surfaces.append(surface)