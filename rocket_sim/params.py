import math

class RocketParams:
    def __init__(self):
        # masses (rough but reasonable for now)
        self.mass_prop = 23.0      # kg, ~50 lb propellant
        self.mass_empty = 25.0     # kg, dry mass (structure + avionics + payload)
        self.mass = self.mass_empty + self.mass_prop

        # environment
        self.g = 9.81
        self.rho = 1.225  # only used at h=0; density_model overrides this with altitude

        # aero (from .ork geometry and Cd estimates)
        r = 0.078359                  # m, radius from OpenRocket
        self.area_ref = math.pi * r * r
        self.cd_base = 0.45
        self.n_brakes = 4
        self.brake_area_full = 0.01
        self.cd_brake_delta = 0.25

        # motor (O-class, ~30 kN·s total impulse)
        self.thrust_peak = 5500.0     # N, treat as flat average thrust for now
        self.burn_time = 6.0          # s
        

def thrust_curve(t, p):
    if 0 <= t <= p.burn_time:
        return p.thrust_peak
    return 0.0
