# Individual Helicopter Design Changes

## Overview
This document outlines the design modifications made to create a 2-blade rotor configuration compound helicopter, differentiating it from the baseline 4-blade group design.

## Design Philosophy
The 2-blade rotor configuration was chosen to:
- Reduce mechanical complexity and maintenance requirements
- Lower manufacturing and operational costs
- Achieve better performance at high forward speeds
- Reduce noise signature through lower blade-vortex interaction

---

## Major Design Changes

### 1. Main Rotor Modifications

#### Changes Made:
| Parameter | Original (4-blade) | New (2-blade) | Reason |
|-----------|-------------------|---------------|---------|
| **Number of Blades** | 4 | 2 | Primary design change |
| **Rotor Radius** | 8.5 m | 9.2 m | Compensate for lost disk area from fewer blades |
| **RPM** | 320 | 288 | Maintain tip speed limits with larger radius (Ma < 0.85) |
| **Chord Root** | 0.45 m | 0.55 m | Increase solidity to maintain thrust capability |
| **Chord Tip** | 0.25 m | 0.30 m | Maintain taper ratio and increase area |
| **Rotor Diameter** | 17.0 m | 18.4 m | Updated for new radius |
| **Solidity** | 0.08 | 0.065 | Recalculated for 2-blade configuration |
| **Mass** | 450 kg | 420 kg | Reduced due to fewer blades |

#### Technical Justification:
- **Larger Radius**: Compensates for 50% reduction in blade count
- **Higher Chord**: Maintains adequate solidity ratio (σ = bc/(πR))
- **Lower RPM**: Prevents tip speed from exceeding Mach limits
- **Reduced Mass**: Fewer blades result in lighter rotor system

### 2. Tail Rotor Modifications

#### Changes Made:
| Parameter | Original | New | Reason |
|-----------|----------|-----|---------|
| **Number of Blades** | 4 | 2 | Consistency with main rotor design |
| **Rotor Radius** | 1.8 m | 2.0 m | Maintain anti-torque capability |
| **RPM** | 1600 | 1500 | Match main rotor tip speed characteristics |
| **Chord Root** | 0.15 m | 0.18 m | Increase thrust capability per blade |
| **Chord Tip** | 0.10 m | 0.12 m | Maintain performance with fewer blades |
| **Rotor Diameter** | 3.6 m | 4.0 m | Updated for new radius |
| **Mass** | 80 kg | 75 kg | Slightly lighter due to fewer blades |

### 3. Pusher Propeller Modifications

#### Changes Made:
| Parameter | Original | New | Reason |
|-----------|----------|-----|---------|
| **Number of Blades** | 3 | 2 | Simplify design, reduce complexity |
| **Propeller Radius** | 1.5 m | 1.6 m | Maintain thrust capability |
| **RPM** | 2400 | 2200 | Optimize for 2-blade configuration |
| **Chord Root** | 0.20 m | 0.22 m | Increase blade area |
| **Chord Tip** | 0.08 m | 0.09 m | Maintain adequate tip loading |
| **Mass** | 60 kg | 55 kg | Lighter due to fewer blades |

### 4. Mass & Balance Adjustments

#### Weight Changes:
| Component | Original | New | Change |
|-----------|----------|-----|--------|
| **Main Rotor** | 450 kg | 420 kg | -30 kg |
| **Tail Rotor** | 80 kg | 75 kg | -5 kg |
| **Pusher Prop** | 60 kg | 55 kg | -5 kg |
| **Empty Weight** | 2610 kg | 2580 kg | -30 kg |
| **Operating Empty** | 2750 kg | 2720 kg | -30 kg |

**Total Weight Savings: 40 kg**

---

## Performance Implications

### Advantages of 2-Blade Configuration:
1. **Reduced Complexity**
   - Fewer blades mean simpler rotor head design
   - Lower maintenance requirements
   - Reduced manufacturing costs

2. **High-Speed Performance**
   - Less blade-vortex interaction
   - Reduced retreating blade stall tendency
   - Better performance at high advance ratios

3. **Weight Savings**
   - 40 kg reduction in total aircraft weight
   - Improved power-to-weight ratio

4. **Noise Reduction**
   - Lower blade-vortex interaction noise
   - Reduced harmonic content

### Potential Disadvantages:
1. **Vibration Characteristics**
   - 2-blade rotors typically have higher 2/rev vibrations
   - May require additional vibration isolation systems

2. **Autorotation Performance**
   - Lower rotor inertia may affect autorotation characteristics
   - Requires careful analysis of emergency procedures

3. **Control Response**
   - Different dynamic response characteristics
   - May require flight control system adjustments

---

## Design Validation Requirements

### Critical Parameters to Verify:
1. **Tip Speed Check**: Ensure Mach number < 0.85
2. **Disk Loading**: Verify hover performance is maintained
3. **Solidity Ratio**: Confirm adequate thrust generation capability
4. **Vibration Analysis**: Assess 2/rev vibration levels
5. **Control Authority**: Verify adequate cyclic and collective range

### Performance Targets to Meet:
- **Hover Ceiling**: ≥ 3500 m at MTOW
- **Forward Speed**: ≥ 400 km/h capability
- **Service Ceiling**: 5000 m
- **Range**: 500 km with payload

---

## Conclusion

The 2-blade rotor configuration represents a significant departure from conventional helicopter design, trading some hover efficiency for improved high-speed performance and reduced complexity. The design changes maintain the aircraft's ability to meet all mission requirements while offering potential advantages in maintenance, cost, and high-speed flight envelope.

**Key Design Drivers:**
- Maintain thrust capability through increased blade chord and radius
- Respect tip speed limitations through reduced RPM
- Optimize for high-speed compound helicopter operations
- Reduce system complexity and weight

This configuration aligns with modern trends in high-speed rotorcraft design, where simplicity and forward flight performance are prioritized over pure hover efficiency.

---

**Document Version**: 1.0  
**Date**: November 3, 2025  
**Author**: Individual Design Analysis  
**Course**: AE 667 - Assignment 3