from rocket_sim.params import RocketParams
from rocket_sim.sim_runner import run_sim
from rocket_sim.controller import make_pi_apogee_policy

import matplotlib.pyplot as plt
import numpy as np


def main_single_flight():
    p = RocketParams()

    target_apogee = 9144.0  
    bias_m = 0
    kp = 5e-4
    ki = 1e-4

    u_policy = make_pi_apogee_policy(target_apogee, kp, ki, bias_m)

    t, h, v, u, e = run_sim(
    p,
    u_policy,
    t_final=100.0,
    dt=0.01,
    noise_std_h=2.0,  
    noise_std_v=1.0,   
    )

    if True:
        v = [x for x in v if x > 0]
        i = len(v)-1
        t = t[:i]
        h = h[:i]
        v = v[:i]
        u = u[:i]
        e = e[:i]

    apogee_idx = h.argmax()
    apogee = h[apogee_idx]
    t_apogee = t[apogee_idx]
    error = apogee - target_apogee

    print(f"Target apogee: {target_apogee:.1f} m")
    print(f"Actual apogee: {apogee:.1f} m at t = {t_apogee:.2f} s")
    print(f"Apogee error: {error:.1f} m")

    fig, axs = plt.subplots(4, 1, sharex=True)
    axs[0].plot(t, h)
    axs[0].axhline(target_apogee, color="gray", linestyle="--")
    axs[0].set_ylabel("Altitude (m)")

    axs[1].plot(t, v)
    axs[1].set_ylabel("Velocity (m/s)")

    axs[2].plot(t, u)
    axs[2].set_ylabel("Brake u")
    axs[2].set_xlabel("Time (s)")

    axs[3].plot(t,e)
    axs[3].set_ylabel("Predicted Error")
    axs[3].set_xlabel("Time (s)")


    plt.tight_layout()
    plt.show()



if __name__ == "__main__":
    print("beginning simulation")
    main_single_flight()
    print("simulation complete")