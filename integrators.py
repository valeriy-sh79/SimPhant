# -*- coding: utf-8 -*-
# =============================================================================
#  SimPhant® — Multibody Dynamics Simulation Software
#  Version: 2026.11.1
#  Module: integrators.py
#  Description:
#     Implements various numerical integration strategies for solving the equations of motion 
#     in multibody dynamics simulations.
#     Houses the numerical ODE integrators, including custom fixed-step solvers (RK4, Euler) 
#     and wrappers for SciPy's adaptive algorithms.  
#
#  Copyright (C) 2026  Valeriy Shapovalov
#  GitHub: https://github.com/valeriy-sh79
#   
#  This file is part of SimPhant.
#
#  SimPhant is free software: you can redistribute it and/or modify
#  it under the terms of the GNU General Public License as published by
#  the Free Software Foundation, either version 3 of the License, or
#  (at your option) any later version.
#
#  SimPhant is distributed in the hope that it will be useful,
#  but WITHOUT ANY WARRANTY; without even the implied warranty of
#  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#  GNU General Public License for more details.
#
#  You should have received a copy of the GNU General Public License
#  along with SimPhant.  If not, see <https://www.gnu.org/licenses/>.
# =============================================================================

import numpy as np
from scipy.integrate import solve_ivp, RK23, RK45, DOP853, Radau, BDF, LSODA
import logging
from math import isclose
from time import perf_counter
from unit_collision import ContactResolutionError

class IntegratorStrategy:
    """ Base class for all numerical integrators """
    def solve(self, dynamics_func, t_span, Y0, t_eval, progress_callback=None):
        raise NotImplementedError("Integrators must implement the solve method.")

class CustomRK4(IntegratorStrategy):
    """ The original rock-solid manual RK4 integrator with Crash Armor. """
    def solve(self, dynamics_func, t_span, Y0, t_eval, progress_callback=None):
        num_steps = len(t_eval)
        num_states = len(Y0)
        Y_history = np.zeros((num_steps, num_states))
        
        Y_history[0] = Y0
        Y_current = np.copy(Y0)
        
        dt = t_eval[1] - t_eval[0]
        
        for i in range(1, num_steps):
            t = t_eval[i-1]
            
            try:
                # Standard RK4 Sub-steps
                k1 = dynamics_func(t, Y_current)
                k2 = dynamics_func(t + dt/2.0, Y_current + (dt/2.0) * k1)
                k3 = dynamics_func(t + dt/2.0, Y_current + (dt/2.0) * k2)
                k4 = dynamics_func(t + dt, Y_current + dt * k3)
                
                Y_new = Y_current + (dt / 6.0) * (k1 + 2*k2 + 2*k3 + k4)
                
                # --- PROTECT AGAINST NUMERICAL EXPLOSIONS ---
                if np.any(np.isnan(Y_new)) or np.any(np.isinf(Y_new)):
                    raise ValueError("Numerical explosion (NaN/Infinity) generated.")
                    
                Y_current = Y_new
                Y_history[i] = Y_current
                
            except Exception as e:
                # --- THE FIX: Hard-Crash Armor and Data Rescue ---
                msg = (f"RK4 Crash at t={t:.5f}s!\n"
                       f"The physics are too stiff for this time step (dt={dt}s).\n"
                       f"Error: {e}")
                
                logging.error(msg)
                print(f"CRITICAL: {msg}")
                
                # Slices the array to keep exactly what we successfully calculated
                Y_history = Y_history[:i] 
                
                # Break cleanly and hand the rescued array to the post-processor!
                break 
            
            # Update UI progress bar
            if progress_callback and i % max(1, (num_steps // 100)) == 0:
                progress_callback(int((i / num_steps) * 100))
                
        # --- Statusbar: 100%
        if progress_callback:
            progress_callback(100)
                    
        return Y_history

class CustomEuler(IntegratorStrategy):
    """ Standard Explicit Euler. Fast, but accumulates energy/drift rapidly. """
    def solve(self, dynamics_func, t_span, Y0, t_eval, progress_callback=None):
        num_steps = len(t_eval)
        Y_history = np.zeros((num_steps, len(Y0)))
        
        Y_history[0] = Y0
        Y_current = np.copy(Y0)
        dt = t_eval[1] - t_eval[0]
        
        for i in range(1, num_steps):
            t = t_eval[i-1]
            
            # Simple Forward Step: Y_new = Y_old + dt * dY
            dY = dynamics_func(t, Y_current)
            Y_current = Y_current + dt * dY
            Y_history[i] = Y_current
            
            if progress_callback and i % max(1, (num_steps // 100)) == 0:
                progress_callback(int((i / num_steps) * 100))
                
        if progress_callback: progress_callback(100)
        return Y_history

class CustomSymplecticEuler(IntegratorStrategy):
    """ 
    Semi-Implicit Euler. Evaluates acceleration to step Velocity first, 
    then uses the NEW velocity to step Position. Excellent energy conservation.
    """
    def __init__(self, n_pos):
        # Y = [positions (7 per body) | velocities (6 per body)], so the split is not len(Y) // 2.
        self.n_pos = n_pos

    def solve(self, dynamics_func, t_span, Y0, t_eval, progress_callback=None):
        num_steps = len(t_eval)
        num_states = len(Y0)
        half_idx = self.n_pos  # Split states into [Positions, Velocities]
        
        Y_history = np.zeros((num_steps, num_states))
        Y_history[0] = Y0
        Y_current = np.copy(Y0)
        dt = t_eval[1] - t_eval[0]
        
        for i in range(1, num_steps):
            t = t_eval[i-1]
            
            # 1. Evaluate current state to get Accelerations
            dY_old = dynamics_func(t, Y_current)
            accelerations = dY_old[half_idx:]
            
            # 2. Step Velocities FIRST (Symplectic magic happens here)
            new_velocities = Y_current[half_idx:] + dt * accelerations
            
            # 3. Create a temporary state with the NEW velocities to calculate correct Position kinematics
            Y_temp = np.copy(Y_current)
            Y_temp[half_idx:] = new_velocities
            dY_temp = dynamics_func(t, Y_temp)
            position_derivatives = dY_temp[:half_idx]
            
            # 4. Step Positions using the NEW velocity derivatives
            new_positions = Y_current[:half_idx] + dt * position_derivatives
            
            # 5. Pack the final state
            Y_current[:half_idx] = new_positions
            Y_current[half_idx:] = new_velocities
            
            Y_history[i] = Y_current
            
            if progress_callback and i % max(1, (num_steps // 100)) == 0:
                progress_callback(int((i / num_steps) * 100))
                
        if progress_callback: progress_callback(100)
        return Y_history

class SciPyIntegrator(IntegratorStrategy):
    """ 
    A universal wrapper for SciPy's advanced integrators.
    Methods supported: 'RK45', 'RK23', 'DOP853', 'Radau', 'BDF', 'LSODA'
    """
    # --- THE UPGRADE: Accept the advanced tolerances ---
    def __init__(self, method='RK45', rtol=1e-3, atol=1e-6, max_step=np.inf):
        self.method = method
        self.rtol = rtol
        self.atol = atol
        self.max_step = max_step

    def _solve_contact_steps(self, dynamics_func, t_span, initial_state, sample_times, owner=None):
        methods = {'RK23': RK23, 'RK45': RK45, 'DOP853': DOP853,
                   'Radau': Radau, 'BDF': BDF, 'LSODA': LSODA}
        solver_type = methods[self.method]
        explicit_rk = self.method in ('RK23', 'RK45', 'DOP853')
        has_tunnel_guard = (
            owner is not None
            and callable(getattr(owner, 'evaluate_swept_tunnel_guard', None))
            and callable(getattr(owner, 'snapshot_contact_step_state', None))
        )
        profile = self.step_profile = {
            'accepted_steps': 0, 'rejected_steps': 0 if explicit_rk else None,
            'rejected_rhs_calls': 0 if explicit_rk else None,
            'geometry_retries': 0, 'geometry_failed_wall_time': 0.0,
            'tunnel_guard_checks': 0, 'tunnel_guard_retries': 0, 'tunnel_guard_time': 0.0,
            'rhs_calls': 0, 'rhs_time': 0.0, 'dense_output_time': 0.0,
            'dense_output_calls': 0, 'dense_output_unused': 0,
            'min_accepted_step': None, 'max_accepted_step': 0.0,
            'accepted_sim_time': 0.0, 'user_cap_limited_steps': 0,
            'recovery_cap_active_steps': 0, 'recovery_cap_active_sim_time': 0.0,
            'recovery_cap_active_wall_time': 0.0,
            'recovery_cap_limited_steps': 0, 'recovery_cap_limited_sim_time': 0.0,
            'recovery_cap_limited_wall_time': 0.0, 'recovery_cap_limited_rhs_calls': 0,
            'final_recovery_cap': None, 'recovery_events': [],
        }
        for phase in ('initialization', 'step', 'dense_output', 'rollback'):
            profile[f'{phase}_rhs_calls'] = 0
            profile[f'{phase}_rhs_time'] = 0.0
        if explicit_rk:
            class ProfiledStepper(solver_type):
                def _estimate_error_norm(self, *args, **kwargs):
                    error_norm = super()._estimate_error_norm(*args, **kwargs)
                    if not error_norm < 1:
                        profile['rejected_steps'] += 1
                        profile['rejected_rhs_calls'] += self.n_stages
                    return error_norm

            solver_type = ProfiledStepper
        start, end = t_span
        accepted_time = start
        accepted_state = np.asarray(initial_state).copy()
        step_limit = self.max_step
        tunnel_step_cap = None
        tunnel_retries = 0
        retries = 0
        self.contact_retries = 0
        last_rhs_time = start
        engine = None
        first_step = None
        history = np.empty((len(sample_times), len(initial_state)))
        sample_index = 0
        while sample_index < len(sample_times) and sample_times[sample_index] == start:
            history[sample_index] = accepted_state
            sample_index += 1

        def evaluate(time, state):
            nonlocal last_rhs_time
            last_rhs_time = time
            started = perf_counter()
            profile['rhs_calls'] += 1
            profile[f'{phase}_rhs_calls'] += 1
            try:
                return dynamics_func(time, state)
            finally:
                elapsed = perf_counter() - started
                profile['rhs_time'] += elapsed
                profile[f'{phase}_rhs_time'] += elapsed

        while accepted_time < end:
            step_started = perf_counter()
            rhs_before = profile['rhs_calls']
            cap_active = step_limit < self.max_step
            effective_max_step = step_limit if tunnel_step_cap is None else min(step_limit, tunnel_step_cap)
            regions_before, gear_lambdas_before = (
                owner.snapshot_contact_step_state() if has_tunnel_guard else (None, None)
            )
            try:
                if engine is None:
                    phase = 'initialization'
                    engine = solver_type(evaluate, accepted_time, accepted_state.copy(), end,
                                         rtol=self.rtol, atol=self.atol, max_step=effective_max_step,
                                         first_step=first_step)
                phase = 'step'
                message = engine.step()
                if engine.status == 'failed':
                    raise RuntimeError(f"Integration failed at {engine.t:.9g} s: {message}")
            except ContactResolutionError as exc:
                failed_time = last_rhs_time
                phase = 'rollback'
                evaluate(accepted_time, accepted_state.copy())
                retries += 1
                self.contact_retries += 1
                profile['geometry_retries'] += 1
                elapsed = perf_counter() - step_started
                profile['geometry_failed_wall_time'] += elapsed
                if cap_active:
                    profile['recovery_cap_active_wall_time'] += elapsed
                attempted_step = abs(failed_time - accepted_time)
                if engine is not None:
                    attempted_step = min(attempted_step, getattr(engine, 'h_abs', attempted_step))
                step_limit = min(step_limit, attempted_step) * 0.5
                profile['final_recovery_cap'] = float(step_limit)
                profile['recovery_events'].append({
                    'accepted_time': float(accepted_time), 'failed_time': float(failed_time),
                    'step_cap': float(step_limit), 'reason': str(exc),
                })
                minimum_step = 32 * abs(np.spacing(max(abs(accepted_time), abs(end))))
                if retries > 12 or step_limit <= minimum_step:
                    raise ContactResolutionError(
                        f"Contact remains unresolved near {accepted_time:.9g} s after "
                        f"{retries} step reductions: {exc}") from exc
                logging.warning("Contact trial rejected at %.9g s; retry from %.9g s with max_step %.6g s: %s",
                                failed_time, accepted_time, step_limit, exc)
                engine = None
                first_step = min(step_limit, end - accepted_time)
                continue

            keep_proximity_cap = False
            if has_tunnel_guard:
                guard_started = perf_counter()
                suggested_cap, keep_proximity_cap = owner.evaluate_swept_tunnel_guard(
                    accepted_time, accepted_state, engine.t, engine.y, regions_before
                )
                profile['tunnel_guard_time'] += perf_counter() - guard_started
                profile['tunnel_guard_checks'] += 1
                minimum_step = 32 * abs(np.spacing(max(abs(accepted_time), abs(end))))
                if suggested_cap is not None and suggested_cap > minimum_step and tunnel_retries < 16:
                    tunnel_retries += 1
                    profile['tunnel_guard_retries'] += 1
                    tunnel_step_cap = suggested_cap if tunnel_step_cap is None else min(tunnel_step_cap, suggested_cap)
                    owner.restore_contact_step_state(accepted_state, gear_lambdas_before)
                    engine = None
                    first_step = min(step_limit, tunnel_step_cap, end - accepted_time)
                    continue

            phase = 'dense_output'
            dense_started = perf_counter()
            interpolant = engine.dense_output()
            sample_end = np.searchsorted(sample_times, engine.t, side='right')
            if sample_end > sample_index:
                history[sample_index:sample_end] = interpolant(sample_times[sample_index:sample_end]).T
                sample_index = sample_end
            else:
                profile['dense_output_unused'] += 1
            profile['dense_output_time'] += perf_counter() - dense_started
            profile['dense_output_calls'] += 1
            step_size = float(engine.t - accepted_time)
            profile['accepted_steps'] += 1
            profile['accepted_sim_time'] += step_size
            smallest = profile['min_accepted_step']
            profile['min_accepted_step'] = step_size if smallest is None else min(smallest, step_size)
            profile['max_accepted_step'] = max(profile['max_accepted_step'], step_size)
            elapsed = perf_counter() - step_started
            if cap_active:
                profile['recovery_cap_active_steps'] += 1
                profile['recovery_cap_active_sim_time'] += step_size
                profile['recovery_cap_active_wall_time'] += elapsed
                if isclose(step_size, step_limit, rel_tol=1e-8):
                    profile['recovery_cap_limited_steps'] += 1
                    profile['recovery_cap_limited_sim_time'] += step_size
                    profile['recovery_cap_limited_wall_time'] += elapsed
                    profile['recovery_cap_limited_rhs_calls'] += profile['rhs_calls'] - rhs_before
            elif isclose(step_size, self.max_step, rel_tol=1e-8):
                profile['user_cap_limited_steps'] += 1
            accepted_time = engine.t
            accepted_state = engine.y.copy()
            retries = 0
            tunnel_retries = 0
            if tunnel_step_cap is not None and not keep_proximity_cap:
                tunnel_step_cap = None
                if self.method == 'LSODA':
                    engine = None
                    first_step = None
                elif engine is not None:
                    engine.max_step = step_limit
        return history

    def solve(self, dynamics_func, t_span, Y0, t_eval, progress_callback=None):
        import logging
        self.step_profile = None
        # Log the exact tolerances used for this run
        logging.info(f"Starting SciPy Integrator: {self.method} | rtol={self.rtol}, atol={self.atol}, max_step={self.max_step}")
        
        t_start, t_end = t_span
        total_time = t_end - t_start
        
        # We use a dictionary to store state inside the wrapper function
        # This tracks the highest percentage we have rendered so far.
        tracker = {'last_rendered_percent': 0}
        
        def tracked_dynamics(t, y):
            """ 
            This wrapper intercepts 't' before passing it to the heavy physics math.
            It throttles the UI updates so they ONLY fire every 2%.
            """
            if progress_callback:
                current_percent = int((t / total_time) * 100)
                
                # SciPy occasionally steps backwards if it rejects a stiff time-step.
                # We only update if we have crossed a new 2% threshold moving forward.
                if current_percent >= tracker['last_rendered_percent'] + 2:
                    progress_callback(current_percent)
                    tracker['last_rendered_percent'] = current_percent
                    
            # Call the actual heavy physics math!
            return dynamics_func(t, y)
        
        owner = getattr(dynamics_func, '__self__', None)
        if getattr(owner, 'contact_pairs', None):
            history = self._solve_contact_steps(tracked_dynamics, t_span, Y0, t_eval, owner=owner)
            if progress_callback:
                progress_callback(100)
            return history

        # Pass the 'tracked_dynamics' wrapper instead of the raw dynamics_func
        # This is for UI ProgressBar update every 2%, otherwise we can call fun=dynamics_func directly in 1 single step

        # --- THE UPGRADE: Inject the tolerances into the solver ---
        solution = solve_ivp(
            fun=tracked_dynamics,
            t_span=t_span,
            y0=Y0,
            method=self.method,
            t_eval=t_eval,
            vectorized=False,
            rtol=self.rtol,         # <--- Applied here!
            atol=self.atol,         # <--- Applied here!
            max_step=self.max_step  # <--- Applied here!
        )
        
        if not solution.success:
            logging.error(f"Integration failed: {solution.message}")
            print(f"Solver Error: {solution.message}")
            
        # Guarantee it hits 100% at the very end
        if progress_callback:
            progress_callback(100) 
            
        return solution.y.T