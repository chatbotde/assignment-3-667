"""
TEAM REPORT - Section 1: Extract and Document Assumptions
This script extracts all assumptions and data from your codebase
for easy documentation in the team report.
"""

import Main_rotor as mr
import Tail_rotor as tr
import HorotzintalStabilizer as hs
import VerticalStabilizer as vs
import dynamics as dyn
import isa

print("\n" + "="*70)
print("TEAM REPORT - SECTION 1: ASSUMPTIONS & DATA EXTRACTION")
print("="*70)

print("\n" + "="*70)
print("1.1 PHYSICS ASSUMPTIONS / DATA")
print("="*70)
print("\nAirfoil Characteristics (Common for all rotors):")
print(f"  - Lift curve slope (m):        {mr.m}")
print(f"  - Zero-lift offset (k):        {mr.k}")
print(f"  - Drag coefficient (a):        {mr.a}")
print(f"  - Drag coefficient (b):        {mr.b}")
print(f"  - Lift: Cl = m*θ + k")
print(f"  - Drag: Cd = a + b*θ²")
print(f"  - Stall angle limit:           16°")
print(f"  - Mach number limit:           0.8")

print("\nBlade Element Momentum Theory (BEMT):")
print(f"  - Number of blade sections:    {mr.n}")
print(f"  - Power correction factor (K): 1.15")
print(f"  - Prandtl tip loss:            Included")
print(f"  - Glauert's inflow model:      Used for forward flight")

print("\nRotor Dynamics:")
print(f"  - Lock number calculation:     Included")
print(f"  - Flapping dynamics:           Included (β₀, β₁c, β₁s)")
print(f"  - TPP (Tip Path Plane):        Calculated")

print("\n" + "="*70)
print("1.2 ENVIRONMENTAL ASSUMPTIONS / DATA")
print("="*70)
print("\nAtmosphere Model: ISA (International Standard Atmosphere)")

# Test at sea level and 2000m
temp0, press0, rho0, a_s0 = isa.atmosphere_conditions(0)
temp2000, press2000, rho2000, a_s2000 = isa.atmosphere_conditions(2000)

print(f"\nAt Sea Level (0 m):")
print(f"  - Temperature:                 {temp0:.2f} K ({temp0-273.15:.2f}°C)")
print(f"  - Pressure:                    {press0:.2f} Pa")
print(f"  - Density:                     {rho0:.4f} kg/m³")
print(f"  - Speed of sound:              {a_s0:.2f} m/s")

print(f"\nAt 2000 m AMSL:")
print(f"  - Temperature:                 {temp2000:.2f} K ({temp2000-273.15:.2f}°C)")
print(f"  - Pressure:                    {press2000:.2f} Pa")
print(f"  - Density:                     {rho2000:.4f} kg/m³")
print(f"  - Speed of sound:              {a_s2000:.2f} m/s")

print(f"\nAtmospheric Model Parameters:")
print(f"  - Sea level temperature:       288.15 K")
print(f"  - Sea level pressure:          101325 Pa")
print(f"  - Temperature lapse rate:      -0.0065 K/m (up to 11 km)")
print(f"  - Tropopause altitude:         11000 m")
print(f"  - Gas constant for air:        287.05 J/(kg·K)")
print(f"  - Gravity:                     9.80665 m/s²")
print(f"  - Specific heat ratio:         1.4")

print("\n" + "="*70)
print("1.3 VEHICLE ASSUMPTIONS / DATA (Group Design)")
print("="*70)

print("\nMAIN ROTOR:")
print(f"  - Number of blades (N):        {mr.N}")
print(f"  - Blade radius (R):            {mr.R} m")
print(f"  - Root cutout (Rcut):          {mr.Rcut} m")
print(f"  - Root chord (rc):             {mr.rc} m")
print(f"  - Tip chord (tc):              {mr.tc} m")
print(f"  - Root twist angle (ra):       {mr.ra}°")
print(f"  - Tip twist angle (ta):        {mr.ta}°")
print(f"  - RPM:                         {mr.rpm:.2f}")
print(f"  - Tip Mach number (design):    0.6")
print(f"  - Blade mass (each):           {mr.mass} kg")

print("\nTAIL ROTOR:")
print(f"  - Number of blades (N):        {tr.N}")
print(f"  - Blade radius (R):            {tr.R} m")
print(f"  - Root cutout (Rcut):          {tr.Rcut} m")
print(f"  - Root chord (rc):             {tr.rc} m")
print(f"  - Tip chord (tc):              {tr.tc} m")
print(f"  - Root twist angle (ra):       {tr.ra}°")
print(f"  - Tip twist angle (ta):        {tr.ta}°")
print(f"  - RPM:                         {tr.rpm:.2f}")
print(f"  - Tip Mach number (design):    0.6")

print("\nHORIZONTAL STABILIZER:")
print(f"  - Span (b):                    {hs.b} m")
print(f"  - Chord (c):                   {hs.c} m")
print(f"  - Wing area (S):               {hs.S} m²")
print(f"  - Aspect ratio (AR):           {hs.AR:.2f}")
print(f"  - Lift curve slope (a0):       {hs.a0}")
print(f"  - Zero-lift AoA (α0):          {hs.aoa0}°")
print(f"  - Drag: Cd = {hs.aa}*α² + {hs.cc}")

print("\nVERTICAL STABILIZER:")
print(f"  - Span (b):                    {vs.b} m")
print(f"  - Chord (c):                   {vs.c} m")
print(f"  - Wing area (S):               {vs.S} m²")
print(f"  - Aspect ratio (AR):           {vs.AR:.2f}")
print(f"  - Lift curve slope (a0):       {vs.a0}")
print(f"  - Zero-lift AoA (α0):          {vs.aoa0}°")
print(f"  - Drag: Cd = {vs.aa}*α² + {vs.cc}")

print("\nFUSELAGE & CONFIGURATION:")
print(f"  - Equivalent flat plate area:  {dyn.f} m²")
print(f"  - Main rotor X position:       {dyn.Xmr} m")
print(f"  - Main rotor Z position:       {dyn.Zmr} m")
print(f"  - Tail rotor X position:       {dyn.Xtr} m")
print(f"  - Tail rotor Z position:       {dyn.Ztr} m")
print(f"  - Horizontal stab X position:  {dyn.Xhs if hasattr(dyn, 'Xhs') else 'N/A'} m")
print(f"  - Horizontal stab Z position:  {dyn.Zhs if hasattr(dyn, 'Zhs') else 'N/A'} m")
print(f"  - Vertical stab X position:    {dyn.Xvs} m")
print(f"  - Vertical stab Z position:    {dyn.Zvs if hasattr(dyn, 'Zvs') else 'N/A'} m")

print("\nPOWER PLANT:")
print(f"  - Engine data source:          Turbotech.csv")
print(f"  - Installed power loss:        10%")
print(f"  - Altitude range:              0-10000 m")

print("\n" + "="*70)
print("1.4 FLIGHT CONDITION ASSUMPTIONS / DATA")
print("="*70)

print("\nTypical Mission Parameters:")
print(f"  - Base altitude:               2000 m AMSL")
print(f"  - Cruise speeds:               35-65 m/s (126-234 km/h)")
print(f"  - Climb rates:                 3-8 m/s")
print(f"  - Descent rates:               0.2-3 m/s")
print(f"  - Hover time:                  20-60 seconds")
print(f"  - Typical mission range:       80-200 km")

print("\nControl Input Ranges:")
print(f"  - Main rotor collective:       2-16° (stall limit)")
print(f"  - Longitudinal cyclic:         ±10°")
print(f"  - Lateral cyclic:              ±10°")
print(f"  - Tail rotor collective:       2-16° (stall limit)")
print(f"  - Horizontal stab AoA:         -10° to +5°")
print(f"  - Vertical stab AoA:           -10° to +5°")

print("\nPayload Scenarios:")
print(f"  - Troop transport:             560 kg (8 people × 70 kg)")
print(f"  - Cargo payload:               400-700 kg")
print(f"  - Empty helicopter:            800-1400 kg")
print(f"  - Typical fuel load:           100-250 kg")

print("\nWind Conditions (when applicable):")
print(f"  - Headwind/Tailwind:           0-20 m/s (0-72 km/h)")
print(f"  - Direction:                   Along flight path")

print("\nMission Segment Update Intervals:")
print(f"  - Hover:                       Every 10 seconds")
print(f"  - Vertical climb/descent:      Every 5 seconds or less")
print(f"  - Forward flight:              Every 5 minutes (300s)")
print(f"  - Steady climb:                Every 15 minutes or less")

print("\n" + "="*70)
print("ADDITIONAL NOTES")
print("="*70)
print("""
1. All calculations use SI units internally
2. Trim conditions are calculated iteratively until convergence
3. Mission termination occurs when:
   - Fuel exhausted (< 0 kg)
   - Power exceeded (Required > Available)
   - Blade stall reached (AoA > 16°)
   - Mach limit exceeded (M > 0.8)
4. Fuel consumption calculated using SFC from engine data
5. Lifting Line Theory used for stabilizer aerodynamics
6. Forward flight uses non-uniform inflow model
""")

print("\n" + "="*70)
print("Copy the above information to your Team Report Section 1!")
print("="*70)
