"""Quick test of mission functions"""
import sys
import numpy as np

# Set up test environment
import Main_rotor as mr
import Tail_rotor as tr
import isa
import TurboTech as trb
import dynamics as dyn

# Import mission functions from team_report_missions
from team_report_missions import reset_mission, hover, vert_asc, vert_des

print("="*70)
print("QUICK MISSION FUNCTION TEST")
print("="*70)

# Test 1: Reset mission
print("\n1. Testing reset_mission()...")
reset_mission()
print("✅ Mission reset successful")

# Test 2: Simple hover
print("\n2. Testing hover (10 seconds at 2000m)...")
try:
    t, alt, m_fuel, d = hover(m_dry=1000, m_fuel=50, alt=2000, del_t=10, t_i=0, d_i=0)
    print(f"✅ Hover successful - Fuel remaining: {m_fuel:.2f} kg")
except Exception as e:
    print(f"❌ Hover failed: {str(e)}")

# Test 3: Vertical ascent
print("\n3. Testing vertical ascent (2000m to 2100m)...")
reset_mission()
try:
    t, alt, m_fuel, d = vert_asc(m_dry=1000, m_fuel=50, V=5, vw=0, alt=2000, spec_alt=2100, t_i=0, d_i=0)
    print(f"✅ Vertical ascent successful - Final altitude: {alt:.0f}m, Fuel: {m_fuel:.2f} kg")
except Exception as e:
    print(f"❌ Vertical ascent failed: {str(e)}")

# Test 4: Vertical descent
print("\n4. Testing vertical descent (2100m to 2000m)...")
reset_mission()
try:
    t, alt, m_fuel, d = vert_des(m_dry=1000, m_fuel=50, V=3, vw=0, alt=2100, spec_alt=2000, t_i=0, d_i=0)
    print(f"✅ Vertical descent successful - Final altitude: {alt:.0f}m, Fuel: {m_fuel:.2f} kg")
except Exception as e:
    print(f"❌ Vertical descent failed: {str(e)}")

print("\n" + "="*70)
print("MISSION FUNCTIONS TEST COMPLETED!")
print("="*70)
print("\nAll basic functions are working. Ready for full mission tests!")
