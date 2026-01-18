from rocket_sim.params import thrust_curve


def density_model(h, p):
    T0 = 288.15
    L = 0.0065
    R = 287.05
    g = p.g
    rho0 = 1.225

    if h < 0:
        return rho0

    T = T0 - L * h
    return rho0 * (T / T0) ** ((g / (R * L)) - 1.0)


def cd_model(u, p):
    u = max(0.0, min(1.0, u))
    cd_base = p.cd_base

    if u == 0.0:
        return cd_base

    # approximate C'_D between 0.75 (partial) and 1.0 (full)
    cprime = 0.75 + p.cd_brake_delta * u

    a_brakes_full = p.n_brakes * p.brake_area_full
    a_brakes = u * a_brakes_full

    cd_brakes = cprime * (a_brakes / p.area_ref)
    return cd_base + cd_brakes


def mass_model(t, p):
    if t <= 0.0:
        return p.mass
    if t < p.burn_time:
        frac = t / p.burn_time
        return p.mass - frac * p.mass_prop
    return p.mass_empty


def drag_force(v, u, h, p):
    rho = density_model(h, p)
    cd = cd_model(u, p)
    return 0.5 * rho * v * abs(v) * cd * p.area_ref


def rocket_dynamics(t, x, u, p):
    h, v = x

    T = thrust_curve(t, p)
    D = drag_force(v, u, h, p)
    g = p.g
    m = mass_model(t, p)

    dh = v
    dv = (T - D - m * g) / m

    return [dh, dv]
