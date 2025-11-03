from utils import *
from lifting_surfaces import LiftingSurface
from forward_flight_sim import ForwardFlight
from mission_segments import *
from mission_planner import MissionPlanner

print("="*70)
print("ASSIGNMENT 3: CORRECTED COMPOUND HELICOPTER")
print("="*70)

# ============================================================================
# Configuration
# ============================================================================

naca0012 = Airfoil(C_l0=0, C_la=5.75, C_d0=0.0113, k=1.25, alpha_stall=16)
naca23012 = Airfoil(C_l0=0.2, C_la=5.7, C_d0=0.007, k=1.1, alpha_stall=20)
naca2412 = Airfoil(C_l0=0.22, C_la=5.5, C_d0=0.008, k=1.15, alpha_stall=18)

blade_main = Blade(m=60, R=9, Rcut=0.1, c_root=0.5, c_tip=0.3,
                   theta_root=16, theta_tip=-2, airfoil=naca23012)
blade_tail = Blade(m=17.5, R=2.5, Rcut=0.02, c_root=0.15, c_tip=0.12,
                   theta_root=10, theta_tip=0, airfoil=naca0012)

main_rotor = Rotor(b=4, omega=300, blade=blade_main)
tail_rotor = Rotor(b=4, omega=600, blade=blade_tail)

wing = LiftingSurface(airfoil=naca2412, span=8.0, chord_root=0.6, chord_tip=0.4,
                      twist_root=5.0, twist_tip=-1.0, position=(-0.2, 0, -0.5),
                      orientation='horizontal', name="Wing")

h_stab = LiftingSurface(airfoil=naca2412, span=2.2, chord_root=0.5, chord_tip=0.4,
                        twist_root=-10.0, twist_tip=-10.0, position=(-8.6, 0, -0.35),
                        orientation='horizontal', name="H-Stab")

v_stab = LiftingSurface(airfoil=naca0012, span=2.0, chord_root=0.6, chord_tip=0.4,
                        twist_root=0.0, twist_tip=0.0, position=(-8.5, 0, 0),
                        orientation='vertical', name="V-Stab")

print(f"\nConfiguration:")
print(f"  Main Rotor: R={blade_main.R}m, {main_rotor.b} blades, {main_rotor.omega*30/np.pi:.0f} RPM")
print(f"  Wing: {wing.area():.2f} m²")

#===========================================================================
# Main Rotor Tip Speed Check
#===========================================================================

tip_speed = main_rotor.omega * blade_main.R
a = (Atmosphere(2600).temperature()*1.4*287.05)**0.5 # Speed of sound at max altitude of mission
Ma_max = tip_speed / a
Ma_limit = 0.85
print(f"  Main Rotor Tip Speed: {tip_speed:.1f} m/s (Maximum Ma={Ma_max:.3f}, Limit Ma={Ma_limit})")
if Ma_max >= Ma_limit:
    print("  WARNING: Main rotor tip speed exceeds limit!")
    main_rotor.omega = Ma_limit * a / blade_main.R
    print(f"  Adjusted Main Rotor Speed: {main_rotor.omega*30/np.pi:.1f} RPM")

# ============================================================================
# TRIM CASE
# ============================================================================

print("\n" + "="*70)
print("TRIM AT 200 KM/H, 2000m AMSL")
print("="*70)

heli_trim = Helicopter(mtow=2800, fuel=560, sfc=0.25, f=6, lt=9,
                       speed=300/3.6, altitude=2000, max_power=2400,
                       rotor=main_rotor, tail_rotor=tail_rotor, payload=560)
heli_trim.add_lifting_surface(wing)
heli_trim.add_lifting_surface(h_stab)
heli_trim.add_lifting_surface(v_stab)

print(f"\nWeight Check:")
print(f"  Empty: {heli_trim.empty_weight} kg")
print(f"  Fuel: {heli_trim.fuel} kg")
print(f"  Payload: {heli_trim.payload} kg")
print(f"  Gross: {heli_trim.gross_weight()} kg")
print(f"  Wing lift: {heli_trim.lifting_surface_lift():.0f} N")

ff = ForwardFlight(heli_trim, n_sections=15)
theta, beta_0 = ff.trim()

if theta is not None:
    print(f"\nTrim Solution:")
    print(f"  θ₀  = {np.rad2deg(theta[0]):.2f}°")
    print(f"  θ₁c = {np.rad2deg(theta[1]):.2f}°")
    print(f"  θ₁s = {np.rad2deg(theta[2]):.2f}°")
    print(f"  β₀  = {np.rad2deg(beta_0):.2f}°")
    print(f"  α_TPP = {np.rad2deg(heli_trim.alpha_tpp()):.2f}°")
    T, Hx, Hy, Q, Mx, My = ff.compute_rotor_forces(theta[0], theta[1], theta[2], beta_0)
    theta_0t = ff.tail_rotor_trim(Q_main=Q)
    print(f"  Tail rotor collective = {np.rad2deg(theta_0t):.2f}°")
# ============================================================================
# MISSIONS
# ============================================================================

def run_mission(name, segments, config):
    print("\n" + "="*70)
    print(f"MISSION {name}")
    print("="*70)
    
    h = Helicopter(mtow=config['mtow'], fuel=config['fuel'], sfc=config['sfc'],
                   f=config['f'], lt=config['lt'], speed=0, altitude=config['altitude'],
                   max_power=config['max_power'], rotor=config['rotor'],
                   tail_rotor=config['tail_rotor'], payload=config['payload'])
    
    for s in config['surfaces']:
        h.add_lifting_surface(s)
    
    p = MissionPlanner(h)
    for seg in segments:
        p.add_segment(seg)
    
    success = p.execute_mission()
    if success or len(p.time_history) > 0:
        p.plot_results()
    return success, p

config = {'mtow': 2800, 'fuel': 560, 'sfc': 0.25, 'f': 6, 'lt': 9,
          'altitude': 2000, 'max_power': 2400, 'rotor': main_rotor,
          'tail_rotor': tail_rotor, 'payload': 560, 'surfaces': [wing, h_stab, v_stab]}

# Mission A: Troop Drop (CORRECT - reference)
mission_a = [
    HoverSegment(60, 2000),                           # 0
    VerticalClimbSegment(5, 2040),                    # 1  
    ClimbDescentSegment(150/3.6, 3, 2500, 50/3.6),   # 2
    LevelFlightSegment(200/3.6, 15000, 2500, 50/3.6), # 3
    ClimbDescentSegment(150/3.6, -2, 2400, 50/3.6),  # 4
    HoverSegment(60, 2400),                           # 5
    VerticalClimbSegment(-3, 2380),                   # 6
    PayloadChangeSegment(-560),                       # 7 - DROP payload
    VerticalClimbSegment(5, 2400),                    # 8
    ClimbDescentSegment(150/3.6, 3, 2600, -50/3.6),  # 9
    LevelFlightSegment(200/3.6, 15000, 2600, -50/3.6), # 10
    ClimbDescentSegment(150/3.6, -3, 2020, -50/3.6), # 11
    VerticalClimbSegment(-3, 2000),                   # 12
]

# Mission B: Pickup (FIXED)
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
    PayloadChangeSegment(560),  # PICKUP payload (+560 instead of -560)
    VerticalClimbSegment(5, 2400),
    ClimbDescentSegment(150/3.6, 3, 2600, -50/3.6),
    LevelFlightSegment(200/3.6, 15000, 2600, -50/3.6),
    ClimbDescentSegment(150/3.6, -3, 2020, -50/3.6),
    VerticalClimbSegment(-3, 2000),
]

# Mission C: Fuel exhaustion (FIXED)
mission_c = [
    HoverSegment(60, 2000),
    VerticalClimbSegment(5, 2040),
    ClimbDescentSegment(150/3.6, 3, 2500, 50/3.6),
    LevelFlightSegment(200/3.6, 15000, 2500, 50/3.6),
    ClimbDescentSegment(150/3.6, -2, 2400, 50/3.6),
    HoverSegment(60, 2400),
    VerticalClimbSegment(-3, 2380),
    PayloadChangeSegment(560),  # PICKUP
    VerticalClimbSegment(5, 2400),
    ClimbDescentSegment(150/3.6, 3, 2600, -50/3.6),
    LevelFlightSegment(200/3.6, 300000, 2600, -50/3.6),  # VERY LONG - should run out of fuel
    ClimbDescentSegment(150/3.6, -3, 2020, -50/3.6),
    VerticalClimbSegment(-3, 2000),
]

# Mission D: Power limit
mission_d = [
    HoverSegment(60, 2000),
    VerticalClimbSegment(5, 2040),
    ClimbDescentSegment(150/3.6, 3, 2500, 50/3.6),
    LevelFlightSegment(150/3.6, 5000, 4600, 50/3.6),
    ClimbDescentSegment(150/3.6, -2, 4500, 50/3.6),
    HoverSegment(120, 4500),
]

s_a, p_a = run_mission("A: Troop Drop", mission_a, config)
s_b, p_b = run_mission("B: Troop Pickup", mission_b, config_b)
s_c, p_c = run_mission("C: Fuel Test", mission_c, config_b)
s_d, p_d = run_mission("D: Power Test", mission_d, config)

print("\n" + "="*70)
print("RESULTS SUMMARY")
print("="*70)
print(f"Mission A: {'✓ SUCCESS' if s_a else '✗ FAILED - ' + p_a.failure_reason}")
print(f"Mission B: {'✓ SUCCESS' if s_b else '✗ FAILED - ' + p_b.failure_reason}")
print(f"Mission C: {'✗ FAILED - ' + p_c.failure_reason if not s_c else '⚠ Unexpected'}")
print(f"Mission D: {'✗ FAILED - ' + p_d.failure_reason if not s_d else '⚠ Unexpected'}")
print("="*70)