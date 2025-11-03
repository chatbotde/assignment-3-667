import numpy as np
import math
from ISA import Atmosphere

class ForwardFlight:
    def __init__(self, helicopter, n_sections=20):
        self.helicopter = helicopter
        self.n_sections = n_sections
        self.dr = (helicopter.rotor.blade.R - helicopter.rotor.blade.Rcut)/(n_sections - 1)
        self.dpsi = (2*np.pi)/n_sections
        self.r_array = np.linspace(helicopter.rotor.blade.Rcut, helicopter.rotor.blade.R, n_sections)
        self.psi_array = np.linspace(0, 2*np.pi, n_sections)

    def get_all_surface_forces(self, alpha_fus=None):
        """
        Calculate forces and moments from ALL lifting surfaces
        Returns: dict with forces (Fx, Fy, Fz) and moments (Mx, My, Mz) about CG
        """
        V = self.helicopter.speed
        if V < 5:
            return {'Fx': 0, 'Fy': 0, 'Fz': 0, 'Mx': 0, 'My': 0, 'Mz': 0,
                    'wing_lift': 0, 'h_stab_lift': 0, 'v_stab_side': 0}
        
        rho = Atmosphere(self.helicopter.altitude).density()
        
        # Fuselage angle of attack (could be different from rotor TPP)
        alpha = alpha_fus if alpha_fus is not None else 0.04  # ~2.3 degrees
        
        # Accumulators
        total_Fx = 0  # Drag (negative = forward drag)
        total_Fy = 0  # Side force
        total_Fz = 0  # Vertical (negative = up)
        total_Mx = 0  # Roll moment
        total_My = 0  # Pitch moment  
        total_Mz = 0  # Yaw moment
        
        wing_lift = 0
        h_stab_lift = 0
        v_stab_side = 0
        # per-surface breakdown for diagnostics
        per_surface = []
        
        for surface in self.helicopter.lifting_surfaces:
            # Get forces from surface
            Fx, Fy, Fz, Mx_surf, My_surf, Mz_surf = surface.forces_moments(V, alpha, rho)
            
            # Position relative to CG (assuming CG at origin)
            x_pos, y_pos, z_pos = surface.position
            
            if surface.orientation == 'horizontal':
                # Wing or horizontal stabilizer
                # These produce lift (vertical force) and drag
                total_Fx += Fx  # Drag
                total_Fz += Fz  # Lift (negative is up)
                
                # Pitching moment = surface moment + lift × moment arm
                # Positive nose-up
                total_My += My_surf + (-Fz) * x_pos + Fx * z_pos
                
                # Rolling moment from any asymmetry
                total_Mx += Mx_surf
                
                if 'Wing' in surface.name or 'wing' in surface.name:
                    wing_lift += -Fz
                else:
                    h_stab_lift += -Fz
                per_surface.append((surface.name, Fx, Fy, Fz))
                    
            elif surface.orientation == 'vertical':
                # Vertical stabilizer
                # Produces side force and yaw moment
                total_Fx += Fx  # Drag
                total_Fy += Fy  # Side force
                
                # Yaw moment = side force × moment arm
                # Positive nose-right
                total_Mz += Mz_surf + Fy * x_pos
                
                # Also creates rolling moment if mounted off-centerline
                total_Mx += Mx_surf + Fy * z_pos
                
                v_stab_side += Fy
                per_surface.append((surface.name, Fx, Fy, Fz))
        
        return {
            'Fx': total_Fx,
            'Fy': total_Fy, 
            'Fz': total_Fz,
            'Mx': total_Mx,
            'My': total_My,
            'Mz': total_Mz,
            'wing_lift': wing_lift,
            'h_stab_lift': h_stab_lift,
            'v_stab_side': v_stab_side,
            'per_surface': per_surface
        }

    def CT(self):
        """Thrust coefficient based on rotor thrust requirement"""
        T = self.helicopter.rotor_thrust_required()
        rho = Atmosphere(self.helicopter.altitude).density()
        A = self.helicopter.rotor.area()
        omega = self.helicopter.rotor.omega
        R = self.helicopter.rotor.blade.R
        return T / (rho * A * (omega * R)**2)

    def mu(self):
        V_inf = self.helicopter.speed
        omega = self.helicopter.rotor.omega
        R = self.helicopter.rotor.blade.R
        alpha_tpp = self.helicopter.alpha_tpp()
        return (V_inf * np.cos(alpha_tpp))/(omega * R)

    def lambda_i_uniform(self):
        """Uniform induced velocity ratio"""
        CT = self.CT()
        mu = self.mu()
        
        if mu < 0.01:
            return np.sqrt(max(CT/2, 0))
        else:
            lambda_i = CT / (2 * np.sqrt(mu**2 + max(CT/2, 0.001)**2))
            return max(lambda_i, 0.001)  # Prevent negative

    def compute_rotor_forces(self, theta_0, theta_1c, theta_1s, beta_0):
        """Compute rotor forces and moments"""
        V_inf = self.helicopter.speed
        omega = self.helicopter.rotor.omega
        alpha_tpp = self.helicopter.alpha_tpp()
        R = self.helicopter.rotor.blade.R
        rho = Atmosphere(self.helicopter.altitude).density()
        B = self.helicopter.rotor.b
        
        # Induced velocity
        lambda_i = self.lambda_i_uniform()
        
        # Accumulators
        T_total = 0
        Hx_total = 0  # H-force x-component (forward)
        Hy_total = 0  # H-force y-component (side)
        Q_total = 0
        Mx_total = 0  # Roll moment
        My_total = 0  # Pitch moment
        
        # Integrate over rotor disk
        for psi in self.psi_array:
            for r in self.r_array:
                r_R = r / R
                
                # Non-uniform inflow
                mu_val = self.mu()
                if mu_val > 0.05:
                    chi = np.arctan2(mu_val, lambda_i + 0.001)
                    K_x = (15*np.pi/23) * np.tan(chi/2)
                    v_i = lambda_i * omega * R * (1 + K_x * r_R * np.cos(psi))
                else:
                    v_i = lambda_i * omega * R
                
                # Flapping velocity
                beta_1c = 0
                beta_1s = alpha_tpp
                beta_dot = omega * (-beta_1c * np.sin(psi) + beta_1s * np.cos(psi))
                
                # Velocity components at blade element
                Up = v_i + V_inf * np.sin(alpha_tpp) + r * beta_dot
                Ut = omega * r + V_inf * np.cos(alpha_tpp) * np.sin(psi)
                
                # Resultant
                U_R = np.sqrt(Up**2 + Ut**2)
                phi = np.arctan2(Up, Ut)
                
                # Pitch angle
                theta_tw = self.helicopter.rotor.blade.theta(r)
                theta_total = theta_tw + theta_0 + theta_1c*np.cos(psi) + theta_1s*np.sin(psi)
                
                # AoA
                alpha = theta_total - phi
                
                # Aerodynamics
                Cl = self.helicopter.rotor.blade.airfoil.Cl(alpha)
                Cd = self.helicopter.rotor.blade.airfoil.Cd(alpha)
                
                chord = self.helicopter.rotor.blade.c(r)
                q = 0.5 * rho * U_R**2
                
                dL = q * chord * Cl
                dD = q * chord * Cd
                
                # Forces in rotor shaft axes
                dT = (dL * np.cos(phi) - dD * np.sin(phi))  # Thrust (up)
                dH = (dD * np.cos(phi) + dL * np.sin(phi))  # In-plane resultant magnitude
                # Resolve in-plane resultant into body axes (assuming psi measured from x-forward axis)
                dHx = dH * np.cos(psi)  # forward component
                dHy = dH * np.sin(psi)  # right-side component
                dQ = dH * r  # Torque (using magnitude)
                
                # Accumulate
                T_total += B * dT * self.dr
                Hx_total += B * dHx * self.dr
                Hy_total += B * dHy * self.dr
                Q_total += B * dQ * self.dr
                
                # Hub moments (first harmonic for flapping trim)
                Mx_total += B * dT * r * np.sin(psi) * self.dr
                My_total += B * dT * r * np.cos(psi) * self.dr
        
        # Average over azimuth
        T_avg = T_total / self.n_sections
        Hx_avg = Hx_total / self.n_sections
        Hy_avg = Hy_total / self.n_sections
        Q_avg = Q_total / self.n_sections
        Mx_avg = Mx_total / self.n_sections
        My_avg = My_total / self.n_sections
        
        return T_avg, Hx_avg, Hy_avg, Q_avg, Mx_avg, My_avg

    def coning_angle(self, theta_0):
        """Estimate coning angle"""
        omega = self.helicopter.rotor.omega
        I_b = self.helicopter.rotor.blade.I()
        T_rotor = self.helicopter.rotor_thrust_required()
        T_blade = T_rotor / self.helicopter.rotor.b
        R = self.helicopter.rotor.blade.R
        
        beta_0 = T_blade * R / (8 * I_b * omega**2)
        return np.clip(beta_0, 0.02, 0.20)

    def trim(self):
        """
        Robust trim routine with normalized residuals, adaptive LM damping and line search.
        Replace the previous trim() with this function (same signature/returns).
        """
        V = self.helicopter.speed
        
        print(f"\n{'='*70}")
        print(f"TRIMMING AT {V*3.6:.0f} km/h ({V:.1f} m/s)")
        print(f"{'='*70}")
        print(f"Gross weight: {self.helicopter.gross_weight():.0f} kg ({self.helicopter.gross_weight()*9.81:.0f} N)")
        
        # Surface forces are assumed not to change with rotor controls here (alpha_fus fixed)
        surf_forces = self.get_all_surface_forces(alpha_fus=0.04)
        
        print(f"\nLifting Surface Contributions:")
        print(f"  Wing lift:    {surf_forces['wing_lift']:6.0f} N ({100*surf_forces['wing_lift']/(self.helicopter.gross_weight()*9.81):.1f}% of weight)")
        print(f"  H-stab lift:  {surf_forces['h_stab_lift']:6.0f} N")
        print(f"  Total drag:   {-surf_forces['Fx']:6.0f} N")
        print(f"  Pitch moment: {surf_forces['My']:6.0f} Nm")
        print(f"  V-stab side:  {surf_forces['v_stab_side']:6.0f} N")
        Fx = surf_forces['Fx']; Fy = surf_forces['Fy']; Fz = surf_forces['Fz']
        print(f"\nSurface forces: Fx={Fx:8.1f} N, Fy={Fy:8.1f} N, Fz={Fz:8.1f} N")
        
        # Rotor requirements
        T_req = self.helicopter.rotor_thrust_required()
        total_weight = self.helicopter.gross_weight() * 9.81
        rotor_fraction = T_req / total_weight
        
        print(f"\nRotor Requirements:")
        print(f"  Thrust required: {T_req:.0f} N ({100*rotor_fraction:.1f}% of weight)")
        print(f"  mu = {self.mu():.4f}")
        print(f"  alpha_TPP = {np.rad2deg(self.helicopter.alpha_tpp()):.2f}°")
        print(f"  CT = {self.CT():.5f}")
        
        # initial guess
        if V > 50:
            theta = np.array([0.10, -0.010, -0.030])
        elif V > 30:
            theta = np.array([0.13, -0.006, -0.022])
        else:
            theta = np.array([0.16, -0.002, -0.015])
            
        beta_0 = self.coning_angle(theta[0])
            
        # tolerances (used for normalization)
        tol_T_calc = 3000                  # N
        tol_T = max(2000.0, 0.04 * T_req)  # N
        tol_M = 12000.0                    # Nm (scale for moments)
        print(f"\nTrim Iteration:")
        print(f"  Tolerances: ΔT < {tol_T:.0f}N, |Mx|,|My| < {tol_M:.0f}Nm")
        
        best_error = float('inf')
        best_theta = theta.copy()
        best_beta = beta_0
        no_improve = 0
        
        # LM / line-search params
        alpha_step = 0.18
        damping = 1e-6
        max_iters = 30
    
        
        def compute_res_and_error(theta_vec, beta):
            T, Hx, Hy, Q, Mx, My = self.compute_rotor_forces(theta_vec[0], theta_vec[1], theta_vec[2], beta)
            res_T = T - T_req
            res = np.array([res_T, Mx, My], dtype=float)
            # Scale residuals by tolerances so the solver treats them comparably
            weights = np.array([tol_T, tol_M, tol_M], dtype=float)
            scaled_res = res / weights
            error = np.linalg.norm(scaled_res)
            return res, scaled_res, error, (T, Hx, Hy, Q, Mx, My)
        
        # initial evaluation
        res, sres, error, rotor_out = compute_res_and_error(theta, beta_0)
        
        for iteration in range(max_iters):
            T, Hx, Hy, Q, Mx, My = rotor_out
            
            # track best
            if error < best_error:
                best_error = error
                best_theta = theta.copy()
                best_beta = beta_0
                no_improve = 0
            else:
                no_improve += 1

            if iteration % 10 == 0:
                print(f"  {iteration:3d}: ΔT={res[0]:7.0f}N, Mx={res[1]:8.0f}Nm, My={res[2]:8.0f}Nm, "
                      f"β₀={np.rad2deg(beta_0):4.2f}°, err={error:.0f}")
                
                # convergence check on true residuals (not scaled)
            if abs(res[0]) < tol_T_calc and abs(res[1]) < tol_M and abs(res[2]) < tol_M:
                print(f"\n✓ CONVERGED in {iteration} iterations!")
                theta_0t = self.tail_rotor_trim(Q)
                print(f"  Tail rotor collective for yaw trim: {np.rad2deg(theta_0t):.2f}°")
                return theta, beta_0

            if no_improve > 40:
                print(f"\n⚠ Solution stalled after {iteration} iterations")
                print(f"  Best error (scaled norm): {best_error:.6f}")
                theta = best_theta
                beta_0 = best_beta
                break

            # Build Jacobian numerically with adaptive eps (relative)
            n = 3
            J = np.zeros((3, n))
            base_theta = theta.copy()
            eps_rel = 1e-3
            for i in range(n):
                # adaptive eps: small absolute pert but scaled with param magnitude
                eps_i = max(eps_rel * max(abs(base_theta[i]), 1.0), 1e-5)
                theta_p = base_theta.copy()
                theta_p[i] += eps_i
                _, sres_p, _, rotor_p = compute_res_and_error(theta_p, beta_0)
                # J rows correspond to scaled residuals wrt parameter i
                J[:, i] = (sres_p - sres) / eps_i
                
            # Check conditioning and fallback
            cond = np.linalg.cond(J) if np.linalg.matrix_rank(J) == 3 else np.inf
            if cond > 1e9 or np.any(np.isnan(J)):
                # very ill-conditioned: do small gradient step in negative scaled residual direction
                grad = J.T @ sres if np.isfinite(cond) else sres.copy()
                grad_norm = np.linalg.norm(grad)
                if grad_norm > 1e-9:
                    theta -= 0.01 * grad / grad_norm
                    # keep bounds & recompute
                theta[0] = np.clip(theta[0], 0.06, 0.26)
                theta[1] = np.clip(theta[1], -0.35, 0.35)
                theta[2] = np.clip(theta[2], -0.12, 0.12)
                beta_0 = self.coning_angle(theta[0])
                res, sres, error, rotor_out = compute_res_and_error(theta, beta_0)
                continue

            # Levenberg-Marquardt step on scaled residuals:
            JTJ = J.T @ J
            # adaptive damping initial
            if iteration == 0:
                damping = 1e-4 * np.trace(JTJ) / 3.0 + 1e-8
            # solve (JTJ + lambda I) delta = -J^T sres
            rhs = -J.T @ sres
            # adaptive damping loop + simple backtracking line search:
            accepted = False
            trial_damping = damping
            for lm_try in range(12):
                try:
                    A = JTJ + trial_damping * np.eye(n)
                    delta = np.linalg.solve(A, rhs)
                except np.linalg.LinAlgError:
                    trial_damping *= 10
                    continue

                # limit absolute step (physical)
                max_step = 0.035
                dn = np.linalg.norm(delta)
                if dn > max_step:
                    delta = delta * (max_step / dn)

                # line search: try alpha in [alpha_step, alpha_step*0.5, ...]
                alpha_try = alpha_step
                for ls in range(8):
                    theta_trial = theta + alpha_try * delta
                    # enforce parameter bounds
                    theta_trial[0] = np.clip(theta_trial[0], 0.06, 0.26)
                    theta_trial[1] = np.clip(theta_trial[1], -0.35, 0.35)
                    theta_trial[2] = np.clip(theta_trial[2], -0.12, 0.12)
                    beta_trial = self.coning_angle(theta_trial[0])
                    
                    res_t, sres_t, err_t, rotor_t = compute_res_and_error(theta_trial, beta_trial)
                    # accept if scaled error decreases sufficiently
                    if err_t < error - 1e-8:
                        # accept
                        theta = theta_trial
                        beta_0 = beta_trial
                        res, sres, error, rotor_out = res_t, sres_t, err_t, rotor_t
                        # reduce damping for next iter (trust region larger)
                        damping = max(1e-12, trial_damping * 0.3)
                        alpha_step = min(0.6, alpha_step * 1.15)
                        accepted = True
                        break
                    else:
                        alpha_try *= 0.6  # reduce step and retry
                if accepted:
                    break
                trial_damping *= 6.0  # increase damping and try again

            if not accepted:
                # no acceptable LM step found -> small conservative gradient move
                grad_dir = J.T @ sres
                gn = np.linalg.norm(grad_dir)
                if gn > 1e-12:
                    theta -= 0.005 * grad_dir / gn
                # tighten alpha_step slightly
                alpha_step = max(0.03, 0.9 * alpha_step)
                # recompute residuals
                theta[0] = np.clip(theta[0], 0.06, 0.26)
                theta[1] = np.clip(theta[1], -0.35, 0.35)
                theta[2] = np.clip(theta[2], -0.12, 0.12)
                beta_0 = self.coning_angle(theta[0])
                res, sres, error, rotor_out = compute_res_and_error(theta, beta_0)
                # increase no_improve to eventually exit if hopeless
                no_improve += 1

        # Finished iterations: return best found
        theta = best_theta
        beta_0 = best_beta
        T, Hx, Hy, Q, Mx, My = self.compute_rotor_forces(theta[0], theta[1], theta[2], beta_0)
        
        print(f"\nFinal Trim Solution (best found):")
        print(f"  Collective (θ₀):       {np.rad2deg(theta[0]):6.2f}°")
        print(f"  Lateral cyclic (θ₁c):  {np.rad2deg(theta[1]):6.2f}°")
        print(f"  Long. cyclic (θ₁s):    {np.rad2deg(theta[2]):6.2f}°")
        print(f"  Coning angle (β₀):     {np.rad2deg(beta_0):6.2f}°")
        print(f"\nFinal Residuals:")
        print(f"  Thrust error:  {T-T_req:6.0f} N ({100*(T-T_req)/T_req:+.2f}%)")
        print(f"  Roll moment:   {Mx:6.0f} Nm")
        print(f"  Pitch moment:  {My:6.0f} Nm")
        print(f"  Yaw moment:    {Q:6.0f} Nm")
        print(f"{'='*70}\n")
        Fx = surf_forces['Fx']; Fy = surf_forces['Fy']; Fz = surf_forces['Fz']
        net_forward = Hx + (-Fx)
        net_side = Hy + (-Fy)
        net_up = T + (-Fz)
        print(f"\nFinal force balance:")
        print(f"  Fx = {net_forward:8.1f} N")
        print(f"  Fy = {net_side:8.1f} N")
        print(f"  Fz = {net_up:8.1f} N")
        
        theta_0t = self.tail_rotor_trim(Q)
        print(f"  Tail rotor collective = {np.rad2deg(theta_0t):.2f}°")
        
        return theta, beta_0

    
    def tail_rotor_trim(self, Q_main):
        """
        Compute tail rotor collective (radians) required to trim yaw.
        
        Inputs:
            - Q_main: main rotor torque (Nm) (positive is rotor torque that must be balanced by tail)
        Returns:
        - theta (radians) tail collective
        """
        # get surface contributions (including v-stab Mz)
        surf_forces = self.get_all_surface_forces()
        Mz_surfaces = surf_forces.get('Mz', 0.0)
        
        # Net yaw moment that tail must counter
        Mz_net = Q_main - Mz_surfaces
        
        # If lever arm is near zero, avoid division by zero
        lt = getattr(self.helicopter, 'lt', None)
        if lt is None or abs(lt) < 1e-6:
            raise ValueError("helicopter.lt (tail moment arm) must be defined and non-zero")

        # required tail thrust (positive = produces positive yaw moment when applied at lt)
        T_tail_req = Mz_net / lt

        # Atmospheric density
        rho = Atmosphere(self.helicopter.altitude).density()

        # tail rotor geometry and params
        R_t = self.helicopter.tail_rotor.blade.R
        omega_t = self.helicopter.tail_rotor.omega
        b_t = self.helicopter.tail_rotor.b
        A_t = self.helicopter.tail_rotor.area()
        c_root = self.helicopter.tail_rotor.blade.c_root
        c_tip = self.helicopter.tail_rotor.blade.c_tip
        c_mean = 0.5 * (c_root + c_tip)
        
        # solidity
        sigma_t = (b_t * c_mean) / (math.pi * R_t)

        # Lift-curve slope (per rad)
        a = self.helicopter.tail_rotor.blade.airfoil.C_la

        # avoid dividing by zero for omega*R
        if omega_t * R_t == 0:
            lambda_i = 0.0
        else:
            CT_t = T_tail_req / (rho * A_t * (omega_t * R_t)**2) if (rho*A_t*(omega_t*R_t)**2) != 0 else 0.0
            # induced velocity (momentum theory) - use absolute for sqrt, preserve sign in thrust
            v_i = math.sqrt(max(abs(T_tail_req), 0.0) / (2.0 * rho * A_t)) if A_t > 0 and rho > 0 else 0.0
            lambda_i = v_i / (omega_t * R_t) if omega_t * R_t != 0 else 0.0

        # simple inflow from forward speed (tail rotor in wake approximation)
        V = getattr(self.helicopter, 'speed', 0.0)
        V_tail = V * 0.85
        mu_t = V_tail / (omega_t * R_t) if (omega_t * R_t) != 0 else 0.0
        
        # fuselage small incidence contribution (approx)
        alpha_fus = 0.04
        lambda_total = lambda_i + mu_t * alpha_fus

    # Solve simplified blade-element / momentum relation for collective
    # CT_t = (sigma*a/2)*(theta0/3 - lambda_total/2)  ==> theta0 = (6*CT)/(sigma*a) + 1.5*lambda_total
    # compute CT safely
        CT_t = (T_tail_req / (rho * A_t * (omega_t * R_t)**2)) if (rho*A_t*(omega_t*R_t)**2) != 0 else 0.0
        theta_0t = (6.0 * CT_t) / (sigma_t * a + 1e-12) + 1.5 * lambda_total

        # small non-uniform inflow correction for higher CT
        if abs(CT_t) > 0.008:
            theta_0t *= 1.05

    # clip to physically reasonable limits (-5° .. +25°)
        theta_0t = float(np.clip(theta_0t, np.radians(-5.0), np.radians(12.4)))

        return theta_0t
