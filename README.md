#### Last updated - 13/10/2024

# Instructions to Use the simulator for a traditional helicopter

- All the User specifications for tail rotor and main rotor, with desired program like climb, hover have to be included in the 'Main.ipynb' file
- For engine specificatoins, changes can be made in the excel sheet titled 'Turbotech.csv'
- All the major outputs and stuff required will be in the GUI file itself. 
- PLEASE DO RESTART THE KERNEL BEFORE CHANGING THE COLLECTIVE PITCH/ CYCLIC PITCH

# NOTE
- To run the mission planner only, run the 'Main.ipynb' file only
- To run the GUI, run the 'GUI.py' file to see the variations of forces and moments with cyclic and collective pitches of main and tail rotor.

# LIMITATIONS
- The flight model will not work for very less forward speed, like 7m/s, and limited upto 100m/s. The glauret model doesnt converge for the given rotor charecteristics.
- Stall angle is set at 16 deg, so please keep the inputs values in mind. Once the graph stops plotting, it means mission has failed. 

# Various Files & thier functions involved

## 'fli_sim.py'
- Mainly involves climb and hover conditions
- Calculates the thrust and moments of any kind of propeller with the given charecteristics and air velocity
- Accounts for almost all the losses, compressibiltiy effects, spits out quite a realistic value, verified experimentally with a paper.

## 'fli_sim_fwd.py'
- Involves stable forward flight conditions 
- Calculates the thrust and moments of the main rotor iteratively for the determined trim angles
- Accounts for almost all the losses
- Inflow ratio is estimated through glaurets modeled, initializing with the hover conditions, and then iteratively solving for glaurets inflow. Then we corrected it for uneven inflow due to azimuthal effects, finally correcting it for prandtl Glauret tip loss model. 

## 'mission_planner.py'
- For a specific mission calculates accordingly the mass, altitude and forces in real time with a dedicated time interval (mostly 10 seconds)
- Coordinated with the GUI to spit out useful results
- Heart of whole operation <3
- Iterates to calculate specific trim conditions for the desired charecteristics

## 'isa.py'
- Calculates the Tempreature, Pressure, air speed at a specified altitude, beause our helicopter can climb to heights!!

## 'dynaimcs.py'
- Calculates the instantaneous moments and forces about the 'CG' of the heli. 
- Takes into account of the expected oreintations and rotations of the main and tail rotor blades w.r.t. CG
- not yet incorporated stabilizers effects

## 'Main_rotor.py' & 'Tail_rotor.py'
- Takes in all the user specified variables and spits out appropriate Thrust and moments due to it, based on a given RPM.

## 'GUI.py'
- Makes the world a better plalce by allowing the user to simply toggle the pitch values and stuff.
- Gives out a real time value with history based upon changes of cyclic and collective pitches of main and tail rotors.

 