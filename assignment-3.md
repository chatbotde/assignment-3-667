# AE 667: Assignment 3 - Project Plan

## 1. Project Overview

This document outlines the plan for completing Assignment 3 for AE 667. The project involves the development of a futuristic compound helicopter and a corresponding mission planner. The work is divided into team-based coding and individual design and analysis.

*   **Course:** AE 667: Assignment 3
*   **Weightage:** 20% of the total course grade.
*   **Absolute Deadline:** 2nd November (Sunday) @ 11:59 PM.
*   **Late Submission Penalty:** 5% deduction for every 30 minutes of delay.

### Work Share Breakdown:
*   **Team Effort (70% of Assignment Grade):**
    *   Coding of the flight simulator (Performance Estimator Tool).
    *   Development of the mission planner.
    *   Team Report Slides.
*   **Individual Effort (30% of Assignment Grade):**
    *   Helicopter design (lifting surfaces, control surfaces, stabilizers).
    *   Performance analysis using the developed tools.
    *   Individual Report Slides.

---

## 2. Core Requirements & Specifications

### Compound Helicopter Performance Targets
*   **Max Takeoff Altitude:** 3500 m (with full payload and fuel).
*   **Desired Top Speed:** 400 km/h (*Note: Corrected from 400 km/s in the document*).
*   **Service Ceiling:** 5000 m.
*   **Range:** 500 km.
*   **Payload:** 2 pilots + 8 passengers (assuming 70kg/person).

---

## 3. Work Breakdown Structure & Task List

### Part A: Team Tasks (70%)

#### Task 1: Augment Performance Estimator Tool
- [ ] **Model Components:** Ensure the tool can model the main rotor, tail rotor, fuselage, skid, horizontal stabilizer, and vertical stabilizer.
- [ ] **Add Surfaces:** Enhance the tool to account for forces and moments (Fx, Fy, Fz, Mx, My, Mz) from all lifting surfaces, control surfaces, and stabilizers.
- [ ] **Flexibility:** Ensure the tool can easily accommodate changes in helicopter design parameters.
- [ ] **Account for:**
    - [ ] Pilot inputs (collective/cyclic pitch, etc.).
    - [ ] Diverse flight conditions (hover, climb, forward flight).
    - [ ] Atmospheric variations (temperature, pressure, density).
- [ ] **Find New Trim Conditions:** Use the augmented tool to find new trim conditions with the added surfaces.

#### Task 2: Augment Mission Planner Tool
- [ ] **Integrate Flight Segments:** The tool must allow input for a full mission profile comprising the following segments in any order:
    - [ ] Hover for a specified period.
    - [ ] Vertical climb/descent at a specified rate to a height.
    - [ ] Steady level forward flight at a specified speed for a distance.
    - [ ] Steady climb/descent at a specified horizontal speed and climb rate.
    - [ ] Payload pickup/drop-off.
- [ ] **Calculations & Logic:**
    - [ ] Calculate total fuel needed for a mission, including a preset reserve.
    - [ ] Account for head/tail winds during level, climb, and descent segments.
    - [ ] Continuously calculate power (~5-minute updates) and fuel burn rate.
    - [ ] Track fuel availability.
- [ ] **Mission Termination & Warnings:**
    - [ ] The tool must warn if a mission is impossible (insufficient fuel/power, blade stall).
    - [ ] Terminate the mission if peak power is exceeded or fuel is depleted.
    - [ ] Report final fuel remaining after a successful mission.

#### Task 3: Team Report Slides Preparation
- [ ] **Section 0: Team Member Contribution**
    - [ ] Fill out the mandatory contribution table for all members.
- [ ] **Section 1: Starting Assumptions & Data**
    - [ ] 1.1: Document all Physics Assumptions/Data.
    - [ ] 1.2: Document all Environmental Assumptions/Data.
    - [ ] 1.3: Document all Vehicle Assumptions/Data for the group's common design.
    - [ ] 1.4: Document all Flight Condition Assumptions/Data.
- [ ] **Section 2: Algorithm/Logic Flow Diagrams**
    - [ ] 2.1: Create a detailed flow diagram for the Performance Estimator code.
    - [ ] 2.2: Create a detailed flow diagram for the Mission Planner code.
- [ ] **Section 3: Trim Settings (Group Helicopter)**
    - [ ] 3.1: For the group's helicopter, calculate and fill the trim settings table for a 200 km/h level flight at 2000 m AMSL.
- [ ] **Section 4: Mission Planner Test**
    - [ ] **Run 4 specified missions:**
        - [ ] A: Successful troop drop.
        - [ ] B: Successful payload pickup.
        - [ ] C: Fuel-limited unsuccessful payload pickup.
        - [ ] D: Power-limited unsuccessful payload drop.
    - [ ] **Generate Plots:** For each of the 4 missions, plot the following vs. time:
        - [ ] Gross Weight
        - [ ] Fuel Weight
        - [ ] Fuel Burn Rate
        - [ ] Altitude (AMSL)
        - [ ] Total Power Required vs. Available Power
        - [ ] Speed
        - [ ] Climb Rate
        - [ ] Distance Covered
    - [ ] **Analysis:**
        - [ ] 4.9: Write comments and major observations from the plots.

---

### Part B: Individual Tasks (30%)

#### Task 5: Update Individual Helicopter Design
- [ ] Design lifting surfaces, control surfaces, and stabilizers for your personal helicopter variant.
- [ ] Integrate these new components into your helicopter model using the team's performance estimator tool.

#### Task 6: Individual Analysis & Report Preparation
- [ ] **Section 1: Additional Assumptions/Data**
    - [ ] Document any assumptions or data used for your individual design that differ from the team's assumptions.
- [ ] **Section 2: Updated Helicopter Design**
    - [ ] 2.1: Fill in the rotor design and placement table (updating from Assignment 2 if necessary).
    - [ ] 2.2: Fill in the design details for other surfaces (airfoil, chord, twist, location).
    - [ ] 2.3: Provide a rough sketch of your compound helicopter, labeling all components.
- [ ] **Section 3: Trim Settings (Individual Helicopter)**
    - [ ] 3.1: Using the new design, find the new trim conditions and fill the table for a 200 km/h level flight at 2000 m AMSL.
- [ ] **Section 4: Helicopter Mission Capability Tests**
    - [ ] **Define Two Missions:**
        - [ ] **Mission A:** Fastest possible troop drop from a base at 2000 m AMSL to a point 200 km away.
        - [ ] **Mission B:** Farthest possible troop pickup and return mission, starting from a base at 2000 m AMSL.
    - [ ] **4.1: Describe Mission Profiles:** Detail all segments, speeds, climb rates, etc., for both missions.
    - [ ] **4.2: Generate Plots:** For both missions, plot the following vs. time:
        - [ ] Gross Weight
        - [ ] Fuel Weight
        - [ ] Fuel Burn Rate
        - [ ] Altitude (AMSL)
        - [ ] Total Power Required vs. Available Power
        - [ ] Speed
        - [ ] Climb Rate
        - [ ] Distance Covered

---

### Part C: Bonus Task

#### Task 7: Mission Plan Optimizer
- [ ] Develop an optimizer code that uses the mission planner as a tool.
- [ ] **User Inputs:** The optimizer should accept inputs like payload weight, altitudes, distance, obstacle data, and wind conditions.
- [ ] **Code Outputs:**
    - [ ] Required fuel to carry (with 15% reserve).
    - [ ] Optimized mission segment parameter plots.
    - [ ] Warning if no feasible mission is found.
- [ ] **Reporting:**
    - [ ] 5.1: Create a flow diagram for the optimizer.
    - [ ] 5.2: Provide plots for the missions from the individual report (Section 4 A & B) as optimized by your code.
    - [ ] 5.3: Describe how the optimized missions compare against the manually created missions.

---

## 4. Final Deliverables Checklist

1.  [ ] **Team Report Slides (PDF):**
    *   [ ] Team Member Contribution Table.
    *   [ ] Assumptions & Data.
    *   [ ] Algorithm Flow Diagrams.
    *   [ ] Trim Settings Table (Group Design).
    *   [ ] Mission Planner Test Plots (4 missions).
    *   [ ] Observations from plots.

2.  [ ] **Individual Report Slides (PDF):**
    *   [ ] Additional Assumptions for your design.
    *   [ ] Updated Helicopter Design details and sketch.
    *   [ ] New Trim Settings Table (Your Design).
    *   [ ] Mission Capability Test descriptions and plots (2 missions).
    *   [ ] (If attempted) Bonus task flow diagram, plots, and comparison.

3.  [ ] **Code/Tool (ZIP File):**
    *   [ ] All source code for the Performance Estimator and Mission Planner.
    *   [ ] (If attempted) Source code for the Mission Plan Optimizer.
    *   [ ] A comprehensive user manual explaining how to run the code.

4.  [ ] **Acknowledgements & References:**
    *   [ ] Ensure acknowledgements are included in the report.
    *   [ ] Ensure all references (books, papers, websites) are listed.