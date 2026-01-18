import numpy as np
from rocket_sim.dynamics import rocket_dynamics

def measure_state(h_true, v_true, noise_std_h=1.0, noise_std_v=1.0):
    """
    Simulate noisy sensor measurements of altitude and vertical velocity.

    h_true, v_true : true state from the dynamics
    noise_std_h    : altitude noise standard deviation (meters)
    noise_std_v    : velocity noise standard deviation (m/s)
    """
    if noise_std_h > 0.0:
        h_meas = h_true + np.random.normal(0.0, noise_std_h)
    else:
        h_meas = h_true

    if noise_std_v > 0.0:
        v_meas = v_true + np.random.normal(0.0, noise_std_v)
    else:
        v_meas = v_true

    return h_meas, v_meas


def rk4_step(f, t, x, dt):
    x = np.asarray(x, dtype=float)

    k1 = np.asarray(f(t, x))
    k2 = np.asarray(f(t + 0.5 * dt, x + 0.5 * dt * k1))
    k3 = np.asarray(f(t + 0.5 * dt, x + 0.5 * dt * k2))
    k4 = np.asarray(f(t + dt,        x + dt * k3))

    return x + (dt / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)


def run_sim(p, u_policy, t_final=100.0, dt=0.01, noise_std_h=0.0, noise_std_v=0.0):
    t_vals = []
    h_vals = []
    v_vals = []
    u_vals = []
    e_vals = []

    t = 0.0
    x = np.array([0.0, 0.0])  # [h, v]

    while t <= t_final:
        h, v = x
        
        if v < -10:
            break

        # compute control once per step
        if noise_std_h > 0.0 or noise_std_v > 0.0:
            h_meas, v_meas = measure_state(h, v, noise_std_h, noise_std_v)
        else:
            h_meas, v_meas = h, v

        # controller sees measured state
        u, e = u_policy(t, h_meas, v_meas, p)


        t_vals.append(t)
        h_vals.append(h)
        v_vals.append(v)
        u_vals.append(u)
        e_vals.append(e)

        # hold u constant over this step
        def f(t_local, x_local):
            return rocket_dynamics(t_local, x_local, u, p)

        x = rk4_step(f, t, x, dt)
        t += dt

        if h < 0 and t > 0.5:
            break
        

    return (
        np.array(t_vals),
        np.array(h_vals),
        np.array(v_vals),
        np.array(u_vals),
        np.array(e_vals)
    )
