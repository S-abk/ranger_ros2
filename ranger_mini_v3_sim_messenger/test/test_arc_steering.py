"""Unit tests for the arc steering of the sim messenger.

The steering follows the real driver's parameter arc_steering_inner_angle:
off, the central angle atan((L / 2) / R), which the simulated wheels take
as the inner angle (turn centre at about R + T / 2, as on the real base);
on, the inner wheels' angle for a turn centre at R.
"""

import math

from ranger_mini_v3_sim_messenger.sim_messenger import (
    calculate_steering_angle,
    per_wheel_steering_dual_ackermann,
    TRACK,
    WHEELBASE,
)


def _centre_radius(inner_phi):
    """Turn centre from the base centre for the simulated wheels."""
    return (WHEELBASE / 2.0) / math.tan(abs(inner_phi)) + TRACK / 2.0


def test_one_metre_arc_numbers():
    """1 m arc: 0.2421 off, 0.2933 on (the real driver's values)."""
    off, r_off = calculate_steering_angle(0.05, 0.05)
    on, r_on = calculate_steering_angle(0.05, 0.05, True)
    assert abs(off - 0.24215) < 1e-5
    assert abs(on - 0.29325) < 1e-5
    assert r_off == r_on == 1.0
    assert abs(_centre_radius(off) - (1.0 + TRACK / 2.0)) < 1e-12
    assert abs(_centre_radius(on) - 1.0) < 1e-12


def test_default_argument_is_the_central_angle():
    for x, z in ((0.05, 0.05), (-0.3, 0.2), (0.5, -0.9)):
        assert (calculate_steering_angle(x, z)
                == calculate_steering_angle(x, z, False))


def test_signs_are_the_same_on_and_off():
    for x in (-0.05, 0.05):
        for z in (-0.05, 0.05):
            off, _ = calculate_steering_angle(x, z, False)
            on, _ = calculate_steering_angle(x, z, True)
            assert math.copysign(1.0, off) == math.copysign(1.0, on)
            assert math.copysign(1.0, on) == math.copysign(1.0, x * z)


def test_turn_centre_at_the_commanded_radius_when_on():
    """Where neither the bound nor the clamp acts, the wheels turn about R."""
    r = 0.6
    while r < 20.0:
        on, _ = calculate_steering_angle(1.0, 1.0 / r, True)
        assert abs(_centre_radius(on) - r) < 1e-9 * r
        fl, fr, rl, rr = per_wheel_steering_dual_ackermann(on)
        outer = math.atan((WHEELBASE / 2.0) / (r + TRACK / 2.0))
        assert abs(fl - on) < 1e-12 and abs(rl + on) < 1e-12
        assert abs(fr - outer) < 1e-9 and abs(rr + outer) < 1e-9
        r *= 1.05
