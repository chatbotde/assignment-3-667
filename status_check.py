"""
TEAM REPORT - Status Check & Testing Summary
Run this to verify all components are ready
"""

print("\n" + "="*70)
print("TEAM REPORT TOOLS - STATUS CHECK")
print("="*70)

# Test 1: Check if all modules can be imported
print("\n1. Testing module imports...")
try:
    import Main_rotor as mr
    import Tail_rotor as tr
    import isa
    import TurboTech as trb
    import dynamics as dyn
    import HorotzintalStabilizer as hs
    import VerticalStabilizer as vs
    print("   ✅ All core modules imported successfully")
except Exception as e:
    print(f"   ❌ Module import failed: {str(e)}")
    exit(1)

# Test 2: Check team report scripts exist
print("\n2. Checking team report scripts...")
import os
scripts = [
    'extract_assumptions.py',
    'calculate_trim_settings.py',
    'team_report_missions.py'
]

for script in scripts:
    if os.path.exists(script):
        print(f"   ✅ {script} exists")
    else:
        print(f"   ❌ {script} missing")

# Test 3: Check data files
print("\n3. Checking data files...")
data_files = ['Turbotech.csv']
for dfile in data_files:
    if os.path.exists(dfile):
        print(f"   ✅ {dfile} exists")
    else:
        print(f"   ❌ {dfile} missing")

# Test 4: Quick function test
print("\n4. Testing mission functions...")
try:
    from team_report_missions import reset_mission
    reset_mission()
    print("   ✅ Mission functions working")
except Exception as e:
    print(f"   ❌ Mission functions failed: {str(e)}")

# Test 5: Check vehicle parameters
print("\n5. Vehicle configuration check...")
print(f"   - Main rotor radius: {mr.R} m")
print(f"   - Main rotor RPM: {mr.rpm:.2f}")
print(f"   - Tail rotor radius: {tr.R} m")
print(f"   - Helicopter empty weight: ~1200-1400 kg (adjust as needed)")

# Test 6: ISA atmosphere check
print("\n6. Atmosphere model check...")
temp, press, rho, a_s = isa.atmosphere_conditions(2000)
print(f"   At 2000m: ρ={rho:.4f} kg/m³, T={temp-273.15:.1f}°C")

# Test 7: Engine data check
print("\n7. Engine data check...")
try:
    max_pow, sfc = trb.params(2000)
    print(f"   At 2000m: Max Power={max_pow:.2f} kW, SFC={sfc:.4f}")
except Exception as e:
    print(f"   ❌ Engine data error: {str(e)}")

print("\n" + "="*70)
print("STATUS CHECK COMPLETE")
print("="*70)

print("\n📋 NEXT STEPS:")
print("   1. Run: python extract_assumptions.py")
print("      → Get Section 1 data for team report")
print()
print("   2. Run: python calculate_trim_settings.py")
print("      → Get Section 3 trim settings (interactive)")
print()
print("   3. Run: python team_report_missions.py")
print("      → Run all 4 missions and get Section 4 plots")
print()
print("   4. After testing, adjust mission parameters as needed")
print()
print("="*70)
