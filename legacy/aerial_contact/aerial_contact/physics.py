# Copyright 2026 Ibraheem Saleem
# SPDX-License-Identifier: Apache-2.0

"""Explainable hinged-strip mechanics and uncalibrated rotor inflow model."""

import math

import numpy as np


GRAVITY = 9.81


def box_inertia(mass, length, width, thickness):
    """Return the uniform rectangular strip's principal COM moments [kg m²]."""
    return (mass * (width**2 + thickness**2) / 12,
            mass * (length**2 + thickness**2) / 12,
            mass * (length**2 + width**2) / 12)


def hinge_inertia(cfg):
    """Return y-axis inertia at the hinge using the parallel-axis theorem."""
    t = cfg['target']
    return t['mass'] * (t['length']**2 / 3 + t['thickness']**2 / 12)


def gravity_equilibrium(cfg):
    """Solve k theta = m g L cos(theta)/2 for uncompensated passive sag."""
    t = cfg['target']
    lower, upper = 0., math.pi / 2
    for _ in range(64):
        theta = (lower + upper) / 2
        if t['stiffness'] * theta < t['mass'] * GRAVITY * t['length'] / 2 * math.cos(theta):
            lower = theta
        else:
            upper = theta
    return (lower + upper) / 2


def induced_velocity(height, radius, thrust, rho):
    """Return upstream axial speed for one rotor, including its disc limit."""
    if not math.isfinite(height) or height < 0:
        raise ValueError('height must be finite and nonnegative above the rotor')
    if radius <= 0 or rho <= 0 or thrust < 0:
        raise ValueError('radius and rho must be positive; thrust nonnegative')
    vi = math.sqrt(thrust / (2 * rho * math.pi * radius**2))
    # Algebraically equivalent to 1-h/sqrt(h²+R²), without far-field cancellation.
    hyp = math.hypot(height, radius)
    decay = radius**2 / (hyp * (hyp + height))
    return vi * decay


def probe_clearance(theta, cfg):
    """
    Return conservative leaf-to-probe-top vertical clearance in metres.

    Intersect the finite strip's projected x interval with the cylinder's
    diameter, then evaluate the lowest tilted face over that interval. The
    face extends through the tiny end-cap region, making this a conservative
    approximation there. Both objects are centered on y=0. Return positive
    infinity if their x projections do not overlap. Positive clearance is safe;
    zero or negative clearance invalidates the contact-free analytical model.
    """
    if not math.isfinite(theta) or abs(theta) >= math.pi / 2:
        raise ValueError('probe clearance requires finite theta within +/-pi/2')
    t, d = cfg['target'], cfg['drone']
    cosine, sine = math.cos(theta), math.sin(theta)
    half_projection = t['thickness'] * abs(sine) / 2
    left = max(-half_projection, t['length'] / 2 - d['probe_radius'])
    right = min(t['length'] * cosine + half_projection,
                t['length'] / 2 + d['probe_radius'])
    if left > right:
        return math.inf
    lowest_x = right if theta >= 0 else left
    probe_gap = (cfg['experiment']['standoff'] + d['rotor_plane_offset']
                 - 0.03 - d['probe_length'])
    return probe_gap - lowest_x * math.tan(theta) - t['thickness'] / (2 * cosine)


def airflow_torque(theta, omega, cfg):
    """
    Integrate normal relative-air drag over midpoint strip panels.

    The four upstream centerline fields have an assumed Gaussian radial
    envelope, not a calibrated flow solution. Positive y torque bends down.
    Disabling airflow also disables drag from target motion through still air.
    """
    a, t, d = (cfg[key] for key in ('airflow', 'target', 'drone'))
    if not a['enabled']:
        return 0., 0.
    ds = t['length'] / a['panels']
    s = (np.arange(a['panels']) + 0.5) * ds
    x, z = s * math.cos(theta), -s * math.sin(theta)
    h = cfg['experiment']['standoff'] + z
    if np.any(h <= 0):
        raise ValueError('target panel crossed rotor plane; upstream model is invalid')
    thrust = (d['mass'] + d['probe_mass']) * GRAVITY * a['thrust_scale'] / 4
    radius = d['rotor_radius']
    vi = math.sqrt(thrust / (2 * a['rho'] * math.pi * radius**2))
    hyp = np.hypot(h, radius)
    axial = vi * radius**2 / (hyp * (hyp + h))
    speed = np.zeros_like(s)
    for dx in (-d['rotor_arm'], d['rotor_arm']):
        for dy in (-d['rotor_arm'], d['rotor_arm']):
            radial_squared = (x - t['length'] / 2 - dx)**2 + dy**2
            speed += axial * np.exp(
                -radial_squared / (2 * (a['radial_spread'] * radius)**2))
    # v_panel dot n = -omega*s; u_air dot n = -speed*cos(theta).
    normal_speed = -speed * math.cos(theta) + omega * s
    normal_force = 0.5 * a['rho'] * a['cd'] * t['width'] * ds * normal_speed * abs(normal_speed)
    return float(np.sum(-s * normal_force)), float(np.mean(speed))


def reference_trace(cfg, times):
    """
    Integrate release from horizontal using RK4 with pulse-edge splitting.

    Return theta and omega at requested nonnegative, strictly increasing times.
    The small-step analytical reference excludes collisions and joint stops;
    crossing a stop or reaching the probe raises an error rather than reporting
    an invalid reference.
    """
    times = np.asarray(times, dtype=float)
    if times.ndim != 1 or not np.all(np.isfinite(times)) or np.any(times < 0):
        raise ValueError('times must be a finite nonnegative one-dimensional array')
    if np.any(np.diff(times) <= 0):
        raise ValueError('times must be strictly increasing')
    t, e = cfg['target'], cfg['experiment']
    inertia = hinge_inertia(cfg)
    dt_max = min(cfg['world']['step_size'] / 4, 0.00025)
    pulse_edges = (e['pulse_start'], e['pulse_start'] + e['pulse_duration'])
    result = np.empty((len(times), 2))
    state, current = np.zeros(2), 0.
    if probe_clearance(state[0], cfg) <= 0:
        raise ValueError('reference starts in probe contact')

    def derivative(value, pulse):
        theta, omega = value
        aero, _ = airflow_torque(theta, omega, cfg)
        torque = (t['mass'] * GRAVITY * t['length'] / 2 * math.cos(theta)
                  - t['stiffness'] * theta - t['damping'] * omega + aero + pulse)
        return np.array([omega, torque / inertia])

    for index, requested in enumerate(times):
        while requested - current > 1e-12:
            end = min(current + dt_max, requested)
            for edge in pulse_edges:
                if current + 1e-12 < edge < end:
                    end = edge
            dt = end - current
            midpoint = (current + end) / 2
            pulse = e['pulse_torque'] if pulse_edges[0] <= midpoint < pulse_edges[1] else 0.
            k1 = derivative(state, pulse)
            k2 = derivative(state + dt * k1 / 2, pulse)
            k3 = derivative(state + dt * k2 / 2, pulse)
            k4 = derivative(state + dt * k3, pulse)
            state = state + dt * (k1 + 2*k2 + 2*k3 + k4) / 6
            current = end
            if not np.all(np.isfinite(state)) or abs(state[0]) >= 0.9:
                raise ValueError('reference exceeded a joint limit or became nonfinite')
            if probe_clearance(state[0], cfg) <= 0:
                raise ValueError('reference reached probe contact; collision model is absent')
        result[index] = state
    return result
