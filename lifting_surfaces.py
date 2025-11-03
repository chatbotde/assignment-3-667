# lifting_surfaces.py
import math
import numpy as np

class LiftingSurface:
    def __init__(self, airfoil, span, chord_root, chord_tip, twist_root, twist_tip, 
                 position, orientation='horizontal', name="Surface"):
        """
        LiftingSurface - corrected implementation.

        Notes / fixes:
        - Integrates across the full span from -span/2 to +span/2 (symmetric surfaces).
        - chord(y) and twist(y) now accept signed y; chord uses absolute spanwise coordinate.
        - Use n_sections points with dy = span/(n_sections-1) to cover endpoints.
        - Forces/moments computed about CG using strip positions (x_pos,y_pos,z_pos).
        - Vertical surfaces span in +z direction (still handled by signed y input).
        """
        self.airfoil = airfoil
        self.span = float(span)
        self.chord_root = float(chord_root)
        self.chord_tip = float(chord_tip)
        # store twist in radians
        self.twist_root = math.radians(twist_root)
        self.twist_tip = math.radians(twist_tip)
        self.position = tuple(position)  # (x, y, z) relative to CG
        self.orientation = orientation
        self.name = name

    def chord(self, y):
        """Chord at spanwise location y (y measured from root toward tip). 
        Accepts negative/positive y; returns linear interpolation based on absolute distance from root midpoint."""
        # treat spanwise coordinate as distance from half-span centerline
        half_span = self.span / 2.0
        if self.span == 0 or half_span == 0:
            return self.chord_root
        # map signed y in [-half_span, +half_span] to fraction [0..1] from root->tip
        frac = abs(y) / half_span
        frac = max(0.0, min(1.0, frac))
        return self.chord_root + (self.chord_tip - self.chord_root) * frac

    def twist(self, y):
        """Twist angle at spanwise location y (radians). Uses absolute spanwise distance."""
        half_span = self.span / 2.0
        if self.span == 0 or half_span == 0:
            return self.twist_root
        frac = abs(y) / half_span
        frac = max(0.0, min(1.0, frac))
        return self.twist_root + (self.twist_tip - self.twist_root) * frac

    def area(self):
        """Total planform area (trapezoid)"""
        return 0.5 * (self.chord_root + self.chord_tip) * self.span

    def forces_moments(self, V, alpha, rho, beta=0, n_sections=31):
        """
        Calculate forces and moments from the lifting surface.

        Parameters:
        - V : float - airspeed (m/s)
        - alpha : float - fuselage/reference AoA (radians)
        - rho : float - air density (kg/m^3)
        - beta : float - sideslip (radians), used for vertical surfaces
        - n_sections : int - number of spanwise points (odd preferred to include centerline)

        Returns:
        Fx, Fy, Fz, Mx, My, Mz  (forces in N, moments about CG in Nm)

        Conventions kept consistent with your project:
        - Fx: positive rearward (drag positive rearward)
        - Fy: positive right
        - Fz: positive down (so lift shows as negative)
        - Moments: Mx roll positive = right wing down, My pitch positive = nose up, Mz yaw positive = nose right
        """
        # Safety checks
        if self.span == 0 or V < 0.0001 or n_sections < 2:
            return 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

        # integrate across full span: [-span/2, +span/2]
        half_span = self.span / 2.0
        # create symmetric grid including endpoints
        y_array = np.linspace(-half_span, half_span, n_sections)
        dy = self.span / float(n_sections - 1)

        x_pos, y_pos, z_pos = self.position

        Fx_total = 0.0
        Fy_total = 0.0
        Fz_total = 0.0
        Mx_total = 0.0
        My_total = 0.0
        Mz_total = 0.0

        for y in y_array:
            c = self.chord(y)
            tw = self.twist(y)

            if self.orientation == 'horizontal':
                # effective AoA: fuselage AoA + local twist
                alpha_eff = alpha + tw

                # aerodynamic coefficients (airfoil expects radians)
                Cl = self.airfoil.Cl(alpha_eff)
                Cd = self.airfoil.Cd(alpha_eff)

                # strip forces (per unit span * dy)
                q = 0.5 * rho * V**2
                dL = q * c * Cl * dy  # lift (perp to free-stream, positive up -> we'll convert sign)
                dD = q * c * Cd * dy  # drag (parallel to free-stream, positive rearward)

                # body axes: drag -> +Fx (rearward), lift -> -Fz (since Fz positive down)
                dFx = dD      # rearward positive
                dFy = 0.0
                dFz = -dL     # lift is upward -> negative Fz

                # strip reference point (quarter-chord) position in body coords
                x_strip = x_pos + 0.25 * c
                y_strip = y_pos + y
                z_strip = z_pos

                # moments due to forces about CG
                # Roll (Mx): force in z (dFz) at spanwise offset y produces roll (right wing down positive)
                dMx = dFz * y_strip

                # Pitch (My): -Fz (up) at dist x produces nose-up positive. Using sign convention:
                dMy = -dFz * x_strip + dFx * z_strip

                # Yaw (Mz): drag acting at spanwise offset produces yawing moment (rearward force times y)
                # positive nose-right: using dFx (rearward) * y produces a yawing tendency; sign chosen consistent with previous code:
                dMz = dFx * y_strip * -1.0

            elif self.orientation == 'vertical':
                # vertical surface: sideslip (beta) produces effective AoA + local twist
                alpha_eff = beta + tw

                Cl = self.airfoil.Cl(alpha_eff)
                Cd = self.airfoil.Cd(alpha_eff)

                q = 0.5 * rho * V**2
                dL = q * c * Cl * dy   # side force (positive to one side of the fin)
                dD = q * c * Cd * dy   # drag (rearward)

                # choose sign: make positive Fy = right
                # if positive Cl produces side force to right at +y (user's convention earlier used negative sign),
                # we follow previous implementation but make it explicit: dFy = -dL  (consistent with earlier file)
                dFx = dD
                dFy = -dL
                dFz = 0.0

                # positions: vertical surface span runs along z in your original code, but we parameterize with y (signed)
                x_strip = x_pos + 0.25 * c
                y_strip = y_pos
                z_strip = z_pos + y  # use signed y to represent vertical coordinate along surface

                # moments:
                dMx = dFy * z_strip           # roll from side force at height z
                dMy = dFx * z_strip           # pitch from drag at height z
                # yaw: side force at x creates yaw; drag at spanwise offset y also affects yaw
                dMz = dFy * x_strip - dFx * y_strip

            else:
                raise ValueError(f"Unknown orientation: {self.orientation}")

            # accumulate
            Fx_total += dFx
            Fy_total += dFy
            Fz_total += dFz
            Mx_total += dMx
            My_total += dMy
            Mz_total += dMz

        return Fx_total, Fy_total, Fz_total, Mx_total, My_total, Mz_total

    def get_aerodynamic_center(self):
        """Return aerodynamic center (quarter-chord of MAC), consistent with planform."""
        # mean aerodynamic chord (trapezoid formula)
        c1 = self.chord_root
        c2 = self.chord_tip
        if (c1 + c2) == 0:
            c_mac = c1
        else:
            c_mac = (2.0/3.0) * (c1 + c2 - (c1 * c2) / (c1 + c2))

        # spanwise MAC location measured from root toward tip (positive)
        if (c1 + c2) == 0:
            y_mac_local = 0.0
        else:
            y_mac_local = (self.span / 3.0) * (c1 + 2.0 * c2) / (c1 + c2)

        # convert to global coords (quarter-chord)
        x_ac = self.position[0] + 0.25 * c_mac
        if self.orientation == 'horizontal':
            y_ac = self.position[1] + y_mac_local - self.span/2.0  # because MAC above used root->tip; align to centerline
            z_ac = self.position[2]
        else:  # vertical
            y_ac = self.position[1]
            z_ac = self.position[2] + y_mac_local - self.span/2.0

        return x_ac, y_ac, z_ac
