"""Test a single simple mission to verify everything works"""
from team_report_missions import *

print("Testing a simple mission...")
print("Mission: Hover at 2000m for 30 seconds\n")

reset_mission()

try:
    t, alt, mf, d = hover(m_dry=1200, m_fuel=50, alt=2000, del_t=30, t_i=0, d_i=0)
    print(f"\n✅ MISSION SUCCESSFUL!")
    print(f"Time: {t:.1f}s, Fuel remaining: {mf:.2f} kg")
    
    # Simple plot
    plot_mission_results('Test_Hover', success=True)
    
except Exception as e:
    print(f"\n❌ Mission failed: {str(e)}")
    plot_mission_results('Test_Hover', success=False)
