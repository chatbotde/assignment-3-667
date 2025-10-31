"""Quick test of trim calculation"""
import calculate_trim_settings as trim

# Test with one weight
print("Testing trim calculation for 1500 kg helicopter...")
result = trim.calculate_trim_200kmh_2000m(weight_kg=1500)

print("\n✅ TRIM CALCULATION TEST PASSED!")
print(f"Calculated θ₀ = {result['theta_0']:.3f}°")
print(f"Power required = {result['power_total_kw']:.2f} kW")
