import numpy as np
import copy

from rocket_sim.sim_runner import run_sim


def sample_random_params(base_params, rng):
    """
    Return a deep-copied, randomly perturbed version of base_params.

    Uncertainties are CORRELATED via three latent factors:
      - z_motor  : motor / propellant variations
      - z_struct : structure / manufacturing / aero variations
      - z_atm    : atmospheric variations

    All z_* ~ N(0, 1) and are independent of each other.
    """
    p = copy.deepcopy(base_params)

    # latent factors
    z_motor  = rng.normal(0.0, 1.0)
    z_struct = rng.normal(0.0, 1.0)
    z_atm    = rng.normal(0.0, 1.0)

    # 1) Motor / propellant correlation:
    #    more propellant → more total impulse → slightly longer burn
    thrust_scale     = 1.0 + 0.05 * z_motor   # ±5% 1σ
    burn_scale       = 1.0 + 0.02 * z_motor   # ±2% 1σ, same sign as thrust
    mass_prop_scale  = 1.0 + 0.03 * z_motor   # ±3% 1σ

    p.thrust_peak *= thrust_scale
    p.burn_time   *= burn_scale
    p.mass_prop   *= mass_prop_scale

    # 2) Structure / aero correlation:
    #    heavier structure often comes with slightly higher Cd (rough finish, etc.)
    mass_empty_scale     = 1.0 + 0.05 * z_struct   # ±5% 1σ
    cd_scale             = 1.0 + 0.08 * z_struct   # ±8% 1σ
    cd_brake_delta_scale = 1.0 + 0.08 * z_struct   # brakes built the same way

    p.mass_empty      *= mass_empty_scale
    p.cd_base         *= cd_scale
    p.cd_brake_delta  *= cd_brake_delta_scale

    # update total mass after mass_prop & mass_empty changes
    p.mass = p.mass_empty + p.mass_prop

    # 3) Atmosphere:
    #    density variations from weather / site
    rho_scale = 1.0 + 0.10 * z_atm  # ±10% 1σ

    p.rho *= rho_scale  # density_model uses this as sea-level reference

    return p



def run_monte_carlo(base_params, policy_factory, n_runs=100,
                    t_final=100.0, dt=0.01, seed=0):
    """
    Run N randomized flights.
    policy_factory must be a callable that returns a fresh u_policy()
    for each run (so each run gets its own PI controller state).
    """
    rng = np.random.default_rng(seed)

    apogees = []
    sample_trajectories = []  # store a few (t, h) pairs for plotting

    for i in range(n_runs):
        print(f"beginning run {i}")

        p_i = sample_random_params(base_params, rng)
        u_policy = policy_factory()

        t, h, v, u, e = run_sim(p_i, u_policy, t_final=t_final, dt=dt)
        apogee = float(h.max())
        apogees.append(apogee)

        # Keep the first few trajectories for overlay plots
        if len(sample_trajectories) < 5:
            sample_trajectories.append((t, h))

    return np.array(apogees), sample_trajectories
