from rocket_sim.params import RocketParams
from rocket_sim.controller import make_pi_apogee_policy
from rocket_sim.analysis import run_monte_carlo

import matplotlib.pyplot as plt
import numpy as np



def main_monte_carlo():
    p = RocketParams()

    target_apogee = 9144.0
    bias_m = 0
    kp = 7.5e-4
    ki = 7.5e-5



    def policy_factory():
        return make_pi_apogee_policy(target_apogee, kp, ki, bias_m)

    apogees, sample_trajs = run_monte_carlo(
        base_params=p,
        policy_factory=policy_factory,
        n_runs=1000,
        t_final=100.0,
        dt=0.01,
        seed=6,
    )

    print("\n[Monte Carlo]")
    print(f"Mean apogee:   {apogees.mean():.1f} m")
    print(f"Median apogee: {sorted(apogees)[len(apogees)//2]:.1f} m")
    print(f"Std dev:       {apogees.std():.1f} m")
    print(f"Min / Max:     {apogees.min():.1f} m  /  {apogees.max():.1f} m")

    # Histogram of apogees
    plt.figure()
    plt.hist(apogees, bins=30, edgecolor="black")
    plt.axvline(target_apogee, color="red", linestyle="--", label="Target")
    plt.axvline(apogees.mean(), color="green", linestyle = "--", label = "Mean")
    plt.axvline(sorted(apogees)[len(apogees)//2], color = "yellow", linestyle = "--", label = "Median")
    plt.xlabel("Apogee (m)")
    plt.ylabel("Count")
    plt.title("Apogee distribution under parameter uncertainty")
    plt.legend()
    plt.tight_layout()

    if False:
        plt.figure()
        for (t, h) in sample_trajs:
            plt.plot(t, h, alpha=0.6)
        plt.axhline(target_apogee, color="red", linestyle="--", label="Target")
        plt.axhline()
        plt.xlabel("Time (s)")
        plt.ylabel("Altitude (m)")
        plt.title("Sample altitude trajectories")
        plt.tight_layout()

    plt.show()


if __name__ == "__main__":
    print("beginning simulation")
    #main_single_flight()
    main_monte_carlo()
    print("simulation complete")