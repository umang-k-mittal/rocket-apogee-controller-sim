import numpy as np
from rocket_sim.dynamics import rocket_dynamics



def rk4_step_predict(f, t, x, dt):
    x = np.asarray(x, dtype=float)

    k1 = np.asarray(f(t, x))
    k2 = np.asarray(f(t + 0.5 * dt, x + 0.5 * dt * k1))
    k3 = np.asarray(f(t + 0.5 * dt, x + 0.5 * dt * k2))
    k4 = np.asarray(f(t + dt,        x + dt * k3))

    return x + (dt / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)


def predict_apogee_rk(h0, v0, t0, p,
                      u_future=0.0,
                      dt_predict=0.05,
                      t_max_ahead=60.0):
    """
    Predict apogee by simulating forward from (t0, h0, v0) with RK4.

    Assumptions for now:
      - no future thrust beyond what thrust_curve(t, p) already encodes
      - drag & mass models from rocket_dynamics
      - brakes held at u_future for the prediction horizon
    """
    t = t0
    x = np.array([h0, v0], dtype=float)

    h_max = h0

    t_end = t0 + t_max_ahead

    def f(t_local, x_local):
        return rocket_dynamics(t_local, x_local, u_future, p)

    # run until we either pass apogee (v <= 0) or hit horizon
    while t < t_end:
        h, v = x
        h_max = max(h_max, h)

        if v <= 0.0 and t > t0:
            # we've gone over the top
            break

        x = rk4_step_predict(f, t, x, dt_predict)
        t += dt_predict

    return h_max

