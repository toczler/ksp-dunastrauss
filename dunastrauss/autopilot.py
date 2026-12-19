#!/usr/bin/env python3
"""Dunastrauss autopilot: a Duna rover, lowered by a skycrane, then driven (kRPC 0.6).

The flight from the pad to the touchdown is the Dunabussard autopilot
(github.com/toczler/ksp-dunabussard), flown three times to Duna. New here:
the touchdown is on the rover's wheels, then the rover is released, the
crane flies off, and the rover drives to a waypoint.

Default invocation is read-only: it prints the vessel state, the detected phase
and the next transfer window. With --execute it flies:

  launch    wait on the pad for the transfer window, then launch to an 80 km orbit
  eject     drop the core stage, search and fly the ejection burn towards Duna
  depart    coast out of Kerbin's sphere of influence
  cruise    course corrections until the Duna periapsis is 60-150 km, coast to Duna
  capture   brake at the Duna periapsis into an 80 x 300 km orbit
  land      separate the transfer stage, deorbit, parachutes, engine touchdown

Every phase is detected from the real game state, so the autopilot can be
stopped and started again at any point. Checkpoints (KSP saves) are written
before and after each risky step. --goal stops earlier: orbit, eject, arrive.
"""
from __future__ import annotations

import argparse
from contextlib import contextmanager
from dataclasses import dataclass
from datetime import datetime, timezone
import importlib.metadata
import json
import math
import os
from pathlib import Path
import signal
import socket
import time

if __package__ in (None, ""):
    import sys
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import orbits as o
    import plan_transfer as planner
else:
    from . import orbits as o
    from . import plan_transfer as planner

ROOT = Path(__file__).resolve().parent
VESSEL = "Dunastrauss"
ROVER_NAME = "Dunastrauss Rover"
CRANE_NAME = "Dunastrauss Skycrane"
PART_COUNT = 56            # on the pad, with the two launch clamps (+4 cruise panels, 07.12.2026)
ENGINE_COUNT = 12           # Skipper, 2 Thumpers, 4 Sepratrons, Terrier, 4x 24-77
CRANE_ISP = 290.0           # 24-77 in vacuum (250 at sea level)
ROVER_MAX_SPEED = 4.0       # m/s; Duna's low gravity makes fast rovers flip
ROVER_TIP_LIMIT = 25.0      # degrees of pitch or roll: stop
BATTERY_LOW, BATTERY_FULL = .25, .8
G0 = 9.80665

PARKING_PERIAPSIS = 80_000.0
LAUNCH_LEAD = 1800.0        # launch this long before the planner's best departure
DUNA_PERIAPSIS = 80_000.0   # aim point of the course corrections
DUNA_BAND = (60_000.0, 150_000.0)
CAPTURE_APOAPSIS = 300_000.0   # well below Ike's orbit (3,200 km)
DEORBIT_PERIAPSIS = 10_000.0
LATE_FIX_FACTOR = 3.0       # a miss fixed later costs more than the same fix now
LANDING_RESERVE = 600.0     # lander delta-v that a capture may never use (deorbit + touchdown)
DUNA_MU, DUNA_RADIUS, DUNA_ATMOSPHERE = 3.0136321e11, 320_000.0, 50_000.0   # stock values, for the cost estimate
CHUTE_MIN_PRESSURE = 0.01   # atm; Duna's surface has only ~0.067 atm
TRANSFER_STAGE_DV = 2350.0  # usable transfer-stage delta-v (2,523 ideal, minus margin)
BURN_LEAD = 180.0           # real alignment time before ignition (small reaction wheel)
MOON_PENALTY = 100.0       # m/s added to a course through a moon's sphere of influence

# Order of the phases. A goal stops the autopilot when this phase is reached.
PHASES = ("launch", "eject", "depart", "cruise", "capture", "duna_orbit",
          "deorbit", "descent", "release", "drive", "done")
GOAL_STOP = {"orbit": "eject", "eject": "depart", "arrive": "duna_orbit", "land": "release",
             "rover": "drive", "drive": "done"}


class FlightError(RuntimeError):
    pass


# --- pure functions (tested offline) -----------------------------------------

def warp_factor_for(remaining, cycle_seconds, maximum=7):
    """Leave at least five real seconds for RPC latency and rate transitions."""
    budget = max(5.0, 8.0 * cycle_seconds)
    for factor, rate in ((7, 100000), (6, 10000), (5, 1000), (4, 100),
                         (3, 50), (2, 10), (1, 5)):
        if factor <= maximum and remaining > rate * budget:
            return factor
    return 0


@dataclass(frozen=True)
class State:
    body: str
    situation: str
    stage: int
    periapsis: float
    eccentricity: float
    leaving: bool = False      # the trajectory leaves the current body's SOI into the Sun's
    rover_free: bool = False   # the active vessel is the rover alone (crane released)


def mission_phase(s: State) -> str:
    """Infer the phase from the actual vessel, never from a progress file.

    Stage numbers keep the legs apart: 6 = on the pad, 3-5 = ascent/parking
    orbit with the core attached, 2 = transfer stage, 1 = lander, 0 = chutes armed.
    """
    flying = s.situation not in ("landed", "splashed", "pre_launch")
    if s.body == "Kerbin":
        if s.situation == "pre_launch" and s.stage == 6:
            return "launch"
        if flying and s.stage in (2, 3, 4):
            # 06.12.2026 (flight 3): right after the PostBurn save kRPC briefly
            # had no next patch; a hyperbolic orbit around Kerbin leaves anyway.
            if s.leaving or s.eccentricity >= 1:
                return "depart"
            if s.periapsis > 70_000 and s.eccentricity < 1:
                return "eject"
    if s.body in ("Mun", "Minmus") and s.stage == 2 and s.situation == "escaping":
        return "depart"      # an unplanned flyby on the way out (flight 3)
    if s.body == "Sun" and s.stage == 2:
        return "cruise"
    if s.body == "Duna":
        if not flying:
            return "drive" if s.rover_free else "release"
        if s.stage == 2:
            if s.eccentricity >= 1:
                return "capture"
            if s.periapsis > 45_000:
                return "duna_orbit"
        if s.stage in (0, 1):
            if s.situation == "orbiting" and s.periapsis > 40_000:
                return "deorbit"
            return "descent"
    raise FlightError(f"No automatic continuation from {s}. "
                      "Check the vessel or load a checkpoint.")


def bearing_and_distance(lat1, lon1, lat2, lon2, radius):
    """Initial compass bearing (degrees, 0 = north, 90 = east) and great-circle
    distance (m) from point 1 to point 2."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    bearing = math.degrees(math.atan2(y, x)) % 360
    h = math.sin((p2 - p1) / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return bearing, 2 * radius * math.asin(min(1.0, math.sqrt(h)))


def destination(lat, lon, bearing, distance, radius):
    """Point reached from (lat, lon) after distance m on this bearing."""
    p1, l1, b = math.radians(lat), math.radians(lon), math.radians(bearing)
    d = distance / radius
    p2 = math.asin(math.sin(p1) * math.cos(d) + math.cos(p1) * math.sin(d) * math.cos(b))
    l2 = l1 + math.atan2(math.sin(b) * math.sin(d) * math.cos(p1),
                         math.cos(d) - math.sin(p1) * math.sin(p2))
    return math.degrees(p2), (math.degrees(l2) + 540) % 360 - 180


def drive_command(bearing, heading, distance, speed, max_speed=ROVER_MAX_SPEED):
    """(wheel_throttle, wheel_steering, brakes). kRPC: steering +1 turns left.
    Slow down for sharp turns and near the target."""
    error = (bearing - heading + 540) % 360 - 180          # + = target to the right
    steering = max(-1.0, min(1.0, -error / 30.0))
    target = min(max_speed, max(.5, distance / ROVER_SLOWDOWN))
    if abs(error) > 45:
        target = min(target, 1.5)
    if speed > target + ROVER_BRAKE_MARGIN:
        # 19.12.2026 (flight 6): downhill at 6.6 m/s, then full brakes from
        # 5-6 m/s near the waypoint tipped the rover onto its front and the
        # batteries/panels broke off. Slow down with reverse wheel torque,
        # proportional and capped like the throttle; never the brakes.
        return -min(ROVER_MAX_THROTTLE, (speed - target) * .3), steering, False
    if speed > target:
        return 0.0, steering, False                 # coast
    throttle = max(0.0, min(ROVER_MAX_THROTTLE, (target - speed) * .5 + .15))
    return throttle, steering, False


# 18.12.2026 (flight 5, first drive): the rover is controlled from its root,
# the TD-06 of the crane stack, whose y axis points up (rocket orientation).
# kRPC's pitch/roll/heading then gave roll 44 deg on level ground (tilt stop at
# once) and the heading of the up axis. Measured on Duna: the rover drives
# along the vessel's +z axis; +y is its up axis; steering +0.5 turned +z from
# east towards north (left), as drive_command assumes.
# 18.12.2026 (flight 5): at full wheel throttle the rover reared up 27 deg on
# start (Duna's low gravity; measured: throttle 0.3 -> 4.4 deg, 2 m/s^2), and
# full brakes at ~4 m/s by the waypoint pitched it onto its front: the four
# batteries and two sensors on the front face and the four OX-STAT on top broke
# off. The part limits (ModuleWheelMotor.driveLimiter, brakeTweakable) cannot
# be set through kRPC (the game writes 65 back), so: capped throttle, coast
# instead of braking, slow down earlier.
ROVER_MAX_THROTTLE = 0.3
ROVER_BRAKE_MARGIN = 0.5    # m/s over the target speed before reverse torque slows the rover
ROVER_STOP_SPEED = 1.0      # the brakes are only set below this (final stop)
ROVER_SLOWDOWN = 15.0       # metres per m/s of speed before the waypoint
ROVER_FORWARD = (0.0, 0.0, 1.0)
ROVER_UP = (0.0, 1.0, 0.0)


def rover_attitude(forward, up):
    """(heading, pitch, roll) in degrees of the rover from its forward and up
    axes in the surface frame (x up, y north, z east)."""
    heading = math.degrees(math.atan2(forward[2], forward[1])) % 360
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, forward[0]))))
    side = (up[1] * forward[2] - up[2] * forward[1],
            up[2] * forward[0] - up[0] * forward[2],
            up[0] * forward[1] - up[1] * forward[0])
    roll = math.degrees(math.asin(max(-1.0, min(1.0, side[0]))))
    return heading, pitch, roll


def rover_must_stop(pitch, roll, battery_fraction, charging):
    """Reason to stop driving, or None. Charging lasts until BATTERY_FULL."""
    if abs(pitch) > ROVER_TIP_LIMIT or abs(roll) > ROVER_TIP_LIMIT:
        return "tilt"
    if battery_fraction < BATTERY_LOW or (charging and battery_fraction < BATTERY_FULL):
        return "battery"
    return None


def should_stop(goal, phase):
    """A descent is never left uncontrolled, whatever the goal."""
    if phase == "descent":
        return False
    return PHASES.index(phase) >= PHASES.index(GOAL_STOP[goal])


def booster_separation_ready(solid_fuel, altitude, dynamic_pressure):
    # Munfalke 1: avoid the dense-air, high-load separation that destroyed the carrier.
    return solid_fuel < .1 and altitude >= 15000 and dynamic_pressure <= 8000


def fairing_jettison_ready(altitude, dynamic_pressure):
    return altitude >= 60_000 and dynamic_pressure < 50


def liquid_propellant_mass(liquid_fuel, oxidizer):
    return max(0.0, min(liquid_fuel / .9, oxidizer / 1.1) * 10.0)


def rocket_delta_v(mass, propellant, isp=345):
    if not (0 < propellant < mass) or isp <= 0:
        return 0.0
    return isp * G0 * math.log(mass / (mass - propellant))


def burn_duration(mass, thrust, isp, delta_v):
    if min(mass, thrust, isp) <= 0 or delta_v < 0:
        raise FlightError("Invalid engine data for the burn duration.")
    ve = isp * G0
    return mass * ve / thrust * (1 - math.exp(-delta_v / ve))


def burn_tolerance(delta_v):
    """Remaining delta-v at which a burn counts as done: 2 %, 0.05-0.5 m/s."""
    return min(.5, max(.05, .02 * delta_v))


def residual_is_noise(remaining, delta_v):
    """The rest of a burn whose direction no longer means much: < 10 %, >= 1 m/s."""
    return remaining < max(1.0, .1 * delta_v)


def solar_power_problem(body, panels):
    """None if the solar panels can charge, else the reason.

    panels: (deployed, energy_flow, sun_exposure) per panel; fixed panels count
    as deployed. Near a planet it may shade the panels, so only extension counts
    there; around the Sun they must deliver power (Kerbolsegler flight 1 lost all
    power in 128 days; 07.12.2026 Dunastrauss has only 635 EC for ~280 days).
    """
    if not panels:
        return "no solar panels on the vessel"
    if not all(deployed for deployed, _, _ in panels):
        return "solar panels not extended"
    if body == "Sun" and sum(flow for _, flow, _ in panels) <= 0:
        return "solar panels deliver no power in sunlight"
    return None


def balance_thrust_limits(torques, low=.5, iterations=400, high=1.0, target=None):
    """Thrust limits (low..high) per engine whose total torque is closest to
    target (default: zero, i.e. cancel the torque).

    torques: torque vector (Nm) of each engine at full thrust about the centre
    of mass. 07.12.2026, Dunastrauss deorbit: the crane's four tilted 24-77 sit
    at the height of the centre of mass, so their gimbals give no torque at all;
    each produces ~13.5 kNm and a 3.5 cm offset left 1,051 Nm, twice the reaction
    wheel. The burn lost 13 deg in 1.4 s. Trimming the stronger side a few
    percent cancels it. Projected gradient on |sum l_i t_i|^2, starting at 1.
    """
    n = len(torques)
    if n < 2:
        return [1.0] * n
    target = target or (0.0, 0.0, 0.0)
    limits = [high] * n
    scale = sum(sum(c * c for c in t) for t in torques)
    if scale <= 0:
        return limits
    step = 1.0 / scale
    for _ in range(iterations):
        miss = [sum(l * t[k] for l, t in zip(limits, torques)) - target[k] for k in range(3)]
        limits = [min(high, max(low, l - step * sum(miss[k] * t[k] for k in range(3))))
                  for l, t in zip(limits, torques)]
    return limits


# Closed-loop attitude control with the crane's thrust limits (18.12.2026).
# The trim above is feed-forward only; the deorbit burn still drifted to 10 deg
# (model error ~12 %, centre of mass moving). Measured in game at Duna: a 0.5 s
# pulse at 30 % with one engine at 100 % and the others at 50 % turned the crane
# by 0.44-0.53 rad/s, as predicted by p x f with an inertia of ~2,000 kg m^2:
# the engines steer ~25 times stronger than the reaction wheel.
# Measured conventions (vessel frame): a fixed direction u moves as
# du/dt = -w x u, so the forward axis (0, 1, 0) turns towards the target d with
# w along forward x d = (d_z, 0, -d_x); engine torques p x f have the same sign.
STEER_FREQUENCY = 1.5       # rad/s, natural frequency of the steering loop
STEER_DAMPING = 0.9
STEER_LOW = 0.5             # lowest thrust limit, as a share of CRANE_THRUST_CAP


def attitude_error_vector(direction):
    """Rotation (rad, vessel frame) that turns the forward axis onto
    direction (unit vector in the vessel frame)."""
    dx, dy, dz = direction
    axis = (dz, 0.0, -dx)
    size = math.hypot(dz, dx)
    angle = math.atan2(size, dy)
    if size < 1e-9:
        return (0.0, 0.0, 0.0) if dy > 0 else (angle, 0.0, 0.0)
    return tuple(c / size * angle for c in axis)


def steering_torque(error, angular_velocity, inertia,
                    frequency=STEER_FREQUENCY, damping=STEER_DAMPING):
    """Torque (Nm, vessel frame) of a PD loop: turn by error (rad), damp the
    rotation (rad/s). Roll (y) is only damped: the side engines barely roll."""
    kp, kd = frequency ** 2, 2 * damping * frequency
    out = [inertia[k] * (kp * error[k] - kd * angular_velocity[k]) for k in range(3)]
    out[1] = -inertia[1] * kd * angular_velocity[1]
    return tuple(out)


# 24-77 thrust from its part (07.12.2026): kRPC's thrust_position failed on the
# crane after a checkpoint load ("Object reference not set", also after an engine
# pulse). Measured thrust point 0.28 m back along the part axis, force tilted 30
# instead of the part's 25 deg (lateral component x 1.236).
# Trimmed, the crane held 0.5 deg at 30 % and 60 % thrust, but drifted at 100 %
# and the deorbit burn reached the 10 deg limit (07.12.2026). 60 % still gives a
# thrust-to-weight of ~6 on Duna. Applied through the thrust limits, so
# available_thrust and every burn/descent calculation see it.
CRANE_THRUST_CAP = 0.6
NOZZLE_OFFSET = -0.28
THRUST_LATERAL_SCALE = 1.236


def part_thrust_torque(position, direction, thrust):
    """Torque (Nm) of a radial engine from its part position/direction (vessel
    frame, y = rocket axis, origin = centre of mass)."""
    p = [a + NOZZLE_OFFSET * b for a, b in zip(position, direction)]
    d = [direction[0] * THRUST_LATERAL_SCALE, direction[1], direction[2] * THRUST_LATERAL_SCALE]
    size = math.sqrt(sum(c * c for c in d))
    f = [c / size * thrust for c in d]
    return (p[1] * f[2] - p[2] * f[1], p[2] * f[0] - p[0] * f[2], p[0] * f[1] - p[1] * f[0])


def residual_torque(torques, limits):
    return [sum(l * t[k] for l, t in zip(limits, torques)) for k in range(3)]


def check_burn_time(now, planned_start):
    if now > planned_start + 2:
        raise FlightError(f"Maneuver missed by {now - planned_start:.1f} game seconds; "
                          "no thrust on a stale maneuver plan. Check the orbit.")


def capture_delta_v(mu, periapsis_radius, sma, target_apoapsis_radius):
    """Prograde dv (negative = brake) at periapsis to reach the target apoapsis."""
    if target_apoapsis_radius <= periapsis_radius:
        raise FlightError("Target apoapsis must be above the periapsis.")
    incoming = math.sqrt(mu * (2 / periapsis_radius - 1 / sma))
    target = math.sqrt(mu * (2 / periapsis_radius - 2 / (periapsis_radius + target_apoapsis_radius)))
    return target - incoming


def deorbit_delta_v(mu, radius, sma, target_periapsis_radius):
    """Prograde dv (negative) at this radius to lower the opposite apsis."""
    if not 0 < target_periapsis_radius < radius:
        raise FlightError("Deorbit target must lie below the burn point.")
    current = math.sqrt(mu * (2 / radius - 1 / sma))
    target = math.sqrt(mu * (2 / radius - 2 / (radius + target_periapsis_radius)))
    return target - current


@dataclass(frozen=True)
class Course:
    """Predicted arrival at Duna. periapsis is set when the trajectory enters
    Duna's sphere of influence; otherwise miss is the closest approach distance.
    v_inf: speed relative to Duna on arrival; time_to_go: seconds until then.
    flyby: name of a moon (Mun, Minmus, Ike) whose sphere of influence the
    trajectory crosses on the way, or None."""
    periapsis: float | None = None
    miss: float | None = None
    v_inf: float | None = None
    time_to_go: float | None = None
    flyby: str | None = None


def course_cost(course, delta_v, mu=DUNA_MU, radius=DUNA_RADIUS):
    """Delta-v in m/s that this course costs from now on: the burn itself plus
    the capture at Duna, plus a small penalty for a periapsis outside the band.

    06.12.2026: the first version accepted ANY Duna encounter. The ejection found
    a fast orbit arriving 104 days early at 2,130 m/s instead of 891 m/s, and the
    capture would have cost 1,489 m/s instead of ~650: more than the stage had.
    A miss of the target band costs about distance / time_to_go to fix later.
    It is weighted x3 (LATE_FIX_FACTOR): at exactly x1 a correction now and one
    later looked equally good, and the search never moved off 0 m/s (06.12.2026).
    Near misses and encounters use the same measure, so entering Duna's sphere
    of influence with a high periapsis is not punished more than missing it."""
    if course is None or course.v_inf is None or not math.isfinite(course.v_inf):
        return math.inf
    low, high = DUNA_BAND
    periapsis, tie_break = DUNA_PERIAPSIS, 0.0    # outside the band: it gets corrected to this
    if course.periapsis is not None:
        offset = max(0.0, low - course.periapsis, course.periapsis - high)
        if offset == 0:
            periapsis = course.periapsis
            tie_break = abs(periapsis - DUNA_PERIAPSIS) / 10_000.0
    else:
        offset = course.miss
    fix = LATE_FIX_FACTOR * offset / max(course.time_to_go or 0.0, o.KERBIN_DAY) + tie_break
    if course.periapsis is not None and course.periapsis < low:
        # Too low is not just "a bit off": it means air (Duna's ends at 50 km) or
        # the ground. 1 m/s per km, however far away Duna still is (06.12.2026:
        # a 0.8 m/s correction aimed at 48 km because the time-scaled term was tiny).
        fix += (low - course.periapsis) / 1000.0
    if course.flyby:
        # 06.12.2026 (flight 2): an Ike flyby bent the arrival after the capture
        # was planned; the warp stopped at Ike's border and the burn no longer fit.
        # Flight 3: the ejection passed the Mun and left Kerbin far too fast.
        # Steering past a moon costs a few m/s at most.
        fix += MOON_PENALTY
    sma = -mu / max(course.v_inf, 1.0) ** 2
    capture = -capture_delta_v(mu, radius + periapsis, sma, radius + max(CAPTURE_APOAPSIS, periapsis + 50_000))
    return abs(delta_v) + capture + fix


def correction_rejected(cost_after, cost_before, delta_v):
    """An early correction fails only if it makes the course worse.
    18.12.2026 (flight 6, Correction4): periapsis 216 km, 66 km above the band
    with weeks to go; every step cost more than fixing it later, so the search
    stayed at 0 m/s - the right answer - but ">=" stopped the flight. After the
    next warp the empty node's prediction differed from the vessel's own by a
    few tenths (capture 462.04 vs 462.26 m/s) and stopped it again. A correction
    below 0.3 m/s is not burned at all, so it cannot make anything worse."""
    if delta_v < .3:
        return False
    return not math.isfinite(cost_after) or cost_after > cost_before + .5


def compass_search(evaluate, start, steps, max_evals=500):
    """Derivative-free minimisation: try +-step on every axis, shrink when stuck.

    `steps` is a list of step sizes, each a number (all axes) or a tuple per axis.
    Returns (best point, best score, evaluations)."""
    best_x = tuple(float(x) for x in start)
    best = evaluate(best_x)
    evals = 1
    for step in steps:
        sizes = step if isinstance(step, (tuple, list)) else (step,) * len(best_x)
        improved = True
        while improved and evals < max_evals:
            improved = False
            for axis, size in enumerate(sizes):
                for sign in (1, -1):
                    if evals >= max_evals:
                        break
                    x = list(best_x)
                    x[axis] += sign * size
                    x = tuple(x)
                    score = evaluate(x)
                    evals += 1
                    if score < best:
                        best, best_x, improved = score, x, True
                        break
    return best_x, best, evals


def braking_needed(surface_altitude, speed, vertical_speed, maximum_acceleration, gravity,
                   margin=1.6, floor=1500.0, low_altitude=8000.0, low_speed=300.0):
    """Brake now? Only the sink rate has to be stopped by the engine: the air
    takes away most of the horizontal speed. 06.12.2026: the first rule used the
    total speed and started braking at 36.5 km with ~990 m/s, which cost ~1,000
    m/s of the lander's 1,733. Hard limit: never faster than 300 m/s below 8 km."""
    if speed < 70:
        return False
    usable = maximum_acceleration - gravity
    if usable <= 0:
        return True
    sink = max(0.0, -vertical_speed)
    if surface_altitude < sink * sink / (2 * usable) * margin + floor:
        return True
    return surface_altitude < low_altitude and speed > low_speed


def final_approach_needed(surface_altitude, speed, vertical_speed, maximum_acceleration, gravity,
                          margin=2.5, floor=300.0):
    """Hand over from retrograde braking to the touchdown controller. Braking
    along retrograde mostly removes the horizontal speed; 06.12.2026 (flight 3)
    the sink rate stayed at ~130 m/s down to 290 m above a slope, and only the
    300 m floor switched over. Now: as soon as the ground is closer than 2.5x
    the vertical stopping distance (plus 300 m)."""
    if speed < 50 or surface_altitude < floor:
        return True
    usable = maximum_acceleration - gravity
    if usable <= 0:
        return True
    sink = max(0.0, -vertical_speed)
    return surface_altitude < sink * sink / (2 * usable) * margin + floor


def turning_throttle(throttle, error_degrees):
    """Throttle while the lander still turns towards the commanded direction."""
    if not math.isfinite(error_degrees) or error_degrees <= 20:
        return throttle
    if error_degrees >= 90:
        return min(throttle, .05)    # it would push the wrong way
    return throttle * max(.1, math.cos(math.radians(error_degrees)))


def descent_command(altitude, velocity, gravity, maximum_acceleration):
    """Munfalke 1 touchdown controller. Velocity is (up, north, east), body-relative."""
    if maximum_acceleration <= gravity:
        raise FlightError("Landing thrust is too weak to brake.")
    up, north, east = velocity
    target = -min(250.0, math.sqrt(4.4 * max(0.0, altitude - 15)) + 1)
    if altitude < 500:
        target = -min(35.0, math.sqrt(1.6 * max(0.0, altitude - 40)) + 1)
    if altitude < 80:
        target = -min(6.0, max(.7, (altitude - 5) * .08))
    vertical = max(0.0, gravity + (target - up) / 2)
    if vertical == 0 and math.hypot(north, east) < 1.0:
        return (1, 0, 0), 0.0
    limit = max(.3, vertical * .5)
    lateral = [max(-limit, min(limit, -x / 2)) for x in (north, east)]
    direction = (vertical, *lateral)
    acceleration = math.sqrt(sum(x * x for x in direction))
    return ((direction if acceleration > .05 else (1, 0, 0)),
            min(1.0, acceleration / maximum_acceleration))


def stable_ground(landed, horizontal_speed, vertical_speed, tilt, angular_speed):
    return (landed and all(math.isfinite(v) for v in
            (horizontal_speed, vertical_speed, tilt, angular_speed))
            and horizontal_speed < .15 and abs(vertical_speed) < .15
            and tilt < 10 and angular_speed < .03)


def should_arm_chute_on_abort(body, stage, situation):
    """An abort on the way down must not leave the parachutes packed. They are
    in 'deploy when safe' mode, so arming them early is harmless."""
    return (body == "Duna" and stage == 1
            and situation not in ("landed", "splashed", "pre_launch"))


@contextmanager
def flight_lock(path: Path):
    """Protect against two instances of THIS script; other autopilots must be off."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a+") as file:
        if os.name == "nt":
            import msvcrt
            file.seek(0)
            try:
                msvcrt.locking(file.fileno(), msvcrt.LK_NBLCK, 1)
            except OSError as exc:
                raise FlightError("Another Dunastrauss autopilot is already running.") from exc
            try:
                yield
            finally:
                file.seek(0)
                msvcrt.locking(file.fileno(), msvcrt.LK_UNLCK, 1)
            return
        import fcntl
        try:
            fcntl.flock(file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise FlightError("Another Dunastrauss autopilot is already running.") from exc
        try:
            yield
        finally:
            fcntl.flock(file, fcntl.LOCK_UN)


# --- the mission -----------------------------------------------------------------

class Mission:
    def __init__(self, conn, log_path: Path | None = None):
        self.conn = conn
        self.sc = conn.space_center
        self.v = self.sc.active_vessel
        self.log_path = log_path
        self.last_report = 0.0
        self.last_stage = -math.inf
        self.session = datetime.now().strftime("%Y%m%d-%H%M%S")
        self.checkpoint_number = 0
        self.wait_for_window = True
        self.launch_at = None       # --launch-at: UT chosen by the user
        self.drive_to = None        # (latitude, longitude) for the drive phase
        self.drive_distance = 300.0 # default: this far east of the landing site
        if self.v.name not in (VESSEL, ROVER_NAME):
            raise FlightError(f"Expected {VESSEL!r} or {ROVER_NAME!r}, active vessel is {self.v.name!r}.")

    # -- logging ---------------------------------------------------------------
    def emit(self, event, **fields):
        row = {"time": datetime.now(timezone.utc).isoformat(), "event": event, **fields}
        print(json.dumps(row, ensure_ascii=False), flush=True)
        if self.log_path:
            with self.log_path.open("a", encoding="utf-8") as file:
                file.write(json.dumps(row, ensure_ascii=False) + "\n")

    def snapshot(self):
        v = self.v
        f = v.flight(v.orbit.body.reference_frame)
        return dict(body=v.orbit.body.name, situation=v.situation.name,
                    stage=v.control.current_stage, ut=self.sc.ut, date=o.calendar(self.sc.ut),
                    altitude=f.mean_altitude, altitude_agl=f.surface_altitude,
                    speed=f.speed, vertical_speed=f.vertical_speed,
                    apoapsis=v.orbit.apoapsis_altitude, periapsis=v.orbit.periapsis_altitude,
                    mass=v.mass, electricity=v.resources.amount("ElectricCharge"),
                    reserve_dv=self.reserve(), throttle=v.control.throttle)

    def report(self, force=False):
        if force or time.monotonic() - self.last_report >= 5:
            self.emit("telemetry", **self.snapshot())
            self.last_report = time.monotonic()

    def save(self, label):
        self.checkpoint_number += 1
        name = f"Dunastrauss-auto-{self.session}-{self.checkpoint_number:02d}-{label}"
        self.sc.save(name)
        self.emit("checkpoint", name=name, **self.snapshot())

    # -- state -----------------------------------------------------------------
    @staticmethod
    def patch(orbit, body_name, limit=6):
        """First orbit patch around this body on the predicted trajectory."""
        for _ in range(limit):
            if orbit is None:
                return None
            if orbit.body.name == body_name:
                return orbit
            orbit = orbit.next_orbit
        return None

    def state(self):
        orbit = self.v.orbit
        leaving = False
        if orbit.body.name == "Kerbin":
            following = orbit.next_orbit
            leaving = following is not None and following.body.name == "Sun"
        return State(orbit.body.name, self.v.situation.name, self.v.control.current_stage,
                     orbit.periapsis_altitude, orbit.eccentricity, leaving,
                     self.v.name == ROVER_NAME)

    def next_window(self, start_ut=None):
        system = planner.system_from_space_center(self.sc)
        windows, _ = planner.find_windows(system, "Kerbin", "Duna", 1, start_ut=start_ut)
        if not windows:
            raise FlightError("The planner found no transfer window.")
        return windows[0]

    def plan_launch(self, launch_at=None):
        """(launch UT, window). Default: the planner's cheapest date. With a date
        from the user: the best departure from that date on, if it is still in a
        window and the transfer stage can afford it."""
        best = self.next_window()
        if launch_at is None:
            return best.depart_ut - LAUNCH_LEAD, best
        if launch_at < self.sc.ut - 60:
            raise FlightError(f"{o.calendar(launch_at)} is in the past "
                              f"(now {o.calendar(self.sc.ut)}).")
        window = self.next_window(start_ut=launch_at + LAUNCH_LEAD)
        late = window.depart_ut - (launch_at + LAUNCH_LEAD)
        if late > o.KERBIN_DAY:
            raise FlightError(
                f"No transfer from {o.calendar(launch_at)}: the next window departs "
                f"{o.calendar(window.depart_ut)} ({late / o.KERBIN_DAY:.0f} days later). "
                f"Cheapest launch: {o.calendar(best.depart_ut - LAUNCH_LEAD)}.")
        need = window.eject_dv + window.capture_circular_dv + 100
        if need > TRANSFER_STAGE_DV:
            raise FlightError(
                f"Launching {o.calendar(launch_at)} needs about {need:,.0f} m/s from the "
                f"transfer stage, it has about {TRANSFER_STAGE_DV:,.0f}. "
                f"Cheapest launch: {o.calendar(best.depart_ut - LAUNCH_LEAD)}.")
        self.emit("launch_date_check", launch=o.calendar(launch_at),
                  extra_dv=window.total_dv - best.total_dv,
                  flight_days=window.flight_days, arrive=o.calendar(window.arrive_ut))
        return launch_at, window

    def guard(self, deadline=None, require_power=True):
        if self.sc.active_vessel != self.v:
            raise FlightError("Active vessel changed; autopilot stopped.")
        if deadline is not None and time.monotonic() > deadline:
            raise FlightError("Flight phase time limit exceeded.")
        if require_power and self.v.resources.amount("ElectricCharge") < 3:
            raise FlightError("Electric charge below 3 units.")

    # -- staging and propellant ------------------------------------------------
    def _activate_stage(self, expected):
        """One command, then acknowledge the new stage. No policy on which stage."""
        self.guard()
        if self.v.control.current_stage != expected:
            raise FlightError(f"Staging refused: expected {expected}, "
                              f"current {self.v.control.current_stage}.")
        if time.monotonic() - self.last_stage < 2:
            raise FlightError("Staging events too close together.")
        self.v.control.activate_next_stage()
        self.last_stage = time.monotonic()
        deadline = time.monotonic() + 6
        while self.v.control.current_stage == expected:
            self.guard(deadline)
            time.sleep(.1)
        time.sleep(1)
        if self.v.control.current_stage != expected - 1:
            raise FlightError("Unexpected extra staging; check autostage.")
        self.emit("stage", old=expected, new=expected - 1)

    def stage(self, expected):
        """Launcher staging only. The transfer stage (2) and the parachutes (1)
        have their own methods with their own conditions."""
        if expected <= 2:
            raise FlightError(f"Staging {expected} refused here.")
        self._activate_stage(expected)

    def can_stage(self):
        return time.monotonic() - self.last_stage > 2.5

    def stage_resource(self, decouple_stage, resource):
        return sum(p.resources.amount(resource) for p in self.v.parts.all
                   if p.decouple_stage == decouple_stage)

    def reserve(self):
        """Delta-v left in the stage that is burning now."""
        stage = self.v.control.current_stage
        group = {4: 2, 3: 2, 2: 1, 1: -1, 0: -1}.get(stage)
        if group is None:
            return 0.0
        prop = liquid_propellant_mass(self.stage_resource(group, "LiquidFuel"),
                                      self.stage_resource(group, "Oxidizer"))
        return rocket_delta_v(self.v.mass, prop, {2: 320}.get(group, CRANE_ISP if group == -1 else 345))

    # -- attitude and time warp --------------------------------------------------
    def align(self, reference_frame, direction, timeout=150):
        a = self.v.auto_pilot
        self.v.control.sas = False
        a.reference_frame = reference_frame
        a.target_direction = direction
        a.engaged = True  # kRPC 0.6: not the old engage() method
        deadline = time.monotonic() + timeout
        while a.error > 3:
            self.guard(deadline)
            time.sleep(.1)

    def stop_warp(self, timeout=15):
        """A requested factor of zero is not an acknowledgement of actual 1x."""
        self.v.control.throttle = 0
        self.sc.rails_warp_factor = 0
        if self.sc.physics_warp_factor != 0:
            self.sc.physics_warp_factor = 0
        deadline = time.monotonic() + timeout
        stable_since = None
        while True:
            now = time.monotonic()
            rate = self.sc.warp_rate
            if math.isfinite(rate) and abs(rate - 1) < .01:
                if stable_since is None:
                    stable_since = now
                if now - stable_since >= .3:
                    return
            else:
                stable_since = None
            if now > deadline:
                raise FlightError("Time warp did not confirm 1x; maneuver not started.")
            time.sleep(.05)

    def warp(self, target_ut, expected_body, timeout=900, stop_altitude=None):
        """Rails warp until target_ut, a change of sphere of influence, or (when
        stop_altitude is given) a descent below that altitude."""
        v = self.v
        v.control.throttle = 0
        v.auto_pilot.engaged = False
        self.stop_warp()
        deadline = time.monotonic() + timeout
        cycle = .2
        next_report = time.monotonic()
        self.emit("warp_start", target_ut=target_ut, ut=self.sc.ut,
                  expected_body=expected_body, until=o.calendar(target_ut))
        try:
            while True:
                tick = time.monotonic()
                self.guard(deadline)
                body = v.orbit.body
                if body.name != expected_body:
                    break
                ut = self.sc.ut
                remaining = target_ut - ut
                on_ground = v.situation.name in ("landed", "splashed", "pre_launch")
                if not on_ground:
                    f = v.flight(body.reference_frame)
                    altitude = f.mean_altitude
                    if body.has_atmosphere and altitude < body.atmosphere_depth + 1000:
                        raise FlightError("No rails warp inside the atmosphere.")
                    if stop_altitude is not None:
                        if altitude < stop_altitude:
                            break
                        sinking = -f.vertical_speed
                        if sinking > 1:
                            remaining = min(remaining, (altitude - stop_altitude) / sinking)
                if remaining <= .5:
                    break
                factor = warp_factor_for(remaining, cycle, self.sc.maximum_rails_warp_factor)
                if self.sc.rails_warp_factor != factor:
                    self.sc.rails_warp_factor = factor
                if tick >= next_report:
                    self.emit("warp_progress", ut=ut, remaining=remaining, factor=factor,
                              actual_rate=self.sc.warp_rate, cycle_seconds=cycle)
                    next_report = tick + 5
                time.sleep(.05)
                cycle = max(cycle, time.monotonic() - tick)
        finally:
            self.stop_warp()
            ut = self.sc.ut
            self.emit("warp_end", target_ut=target_ut, ut=ut, date=o.calendar(ut),
                      overshoot=max(0.0, ut - target_ut), body=v.orbit.body.name)

    # -- maneuvers -----------------------------------------------------------------
    def lander_reserve(self):
        """Delta-v of crane + rover (parts that are never decoupled by staging)."""
        parts = [p for p in self.v.parts.all if p.decouple_stage == -1]
        mass = sum(p.mass for p in parts)
        prop = liquid_propellant_mass(sum(p.resources.amount("LiquidFuel") for p in parts),
                                      sum(p.resources.amount("Oxidizer") for p in parts))
        return rocket_delta_v(mass, prop, CRANE_ISP)

    def burn(self, node, target_reached=None, guard_periapsis=True, lander_fallback=False):
        """Run _burn; on any error remove the node, so a restart does not find it.
        06.12.2026 (flight 2): an alignment timeout before ignition left the
        capture node behind; it had to be removed by hand."""
        try:
            return self._burn(node, target_reached, guard_periapsis, lander_fallback)
        except BaseException:
            self.v.control.throttle = 0
            try:
                node.remove()
            except Exception:
                pass
            raise

    def _burn(self, node, target_reached, guard_periapsis, lander_fallback):
        """Execute a maneuver node with the active engine. Returns False when the
        burn had to be cut short because the periapsis dropped towards the air.
        lander_fallback (Duna capture only): if the transfer stage runs dry, drop
        it and finish the burn with the lander engine."""
        v = self.v
        v.control.throttle = 0
        dv = node.delta_v
        available = self.reserve()
        if lander_fallback and v.control.current_stage == 2:
            available += self.lander_reserve() - LANDING_RESERVE
        if dv + 5 > available:
            raise FlightError(f"Maneuver {dv:.1f} m/s exceeds the stage reserve "
                              f"({available:.0f} m/s).")
        duration = burn_duration(v.mass, v.available_thrust, v.specific_impulse, dv)
        start = node.ut - duration / 2
        if start < self.sc.ut + 20:
            raise FlightError("Maneuver time too close or past; replan.")
        self.emit("burn_start", delta_v=dv, duration=duration, at=o.calendar(start))
        if start - BURN_LEAD > self.sc.ut + 1:
            self.warp(start - BURN_LEAD, v.orbit.body.name)
        self.align(node.reference_frame, (0, 1, 0))
        # Aligned early (the reaction wheel is small); the rest of the wait in
        # warp, which freezes the attitude, then a quick check. Saves ~2.5 real
        # minutes per burn.
        if start - self.sc.ut > 45:
            self.warp(start - 30, v.orbit.body.name)
            self.align(node.reference_frame, (0, 1, 0), timeout=25)
        now = self.sc.ut
        check_burn_time(now, start)
        deadline = time.monotonic() + duration * 3 + BURN_LEAD + 60
        while self.sc.ut < start:
            self.guard(deadline)
            time.sleep(.1)
        self.stop_warp()
        check_burn_time(self.sc.ut, start)
        self.trim_engines(force=True)
        self.emit("ignition", ut=self.sc.ut, alignment_error=v.auto_pilot.error)
        body = v.orbit.body
        safe_periapsis = None
        if guard_periapsis and body.has_atmosphere:
            safe_periapsis = body.atmosphere_depth + 5000
            if v.orbit.periapsis_altitude < safe_periapsis:
                safe_periapsis = None
        minimum = node.remaining_delta_v
        # 06.12.2026: a fixed 0.5 m/s stop left most of a 0.8 m/s correction
        # unburned (planned Duna pass 48 km, flown 480 km). Scale with the burn.
        tolerance = burn_tolerance(dv)
        cut_short = False
        try:
            while node.remaining_delta_v > tolerance:
                self.guard(deadline)
                remaining = node.remaining_delta_v
                if target_reached is not None and target_reached():
                    self.emit("burn_target_reached", remaining_delta_v=remaining,
                              periapsis=v.orbit.periapsis_altitude)
                    break
                if remaining > minimum + 3 and minimum < 10:
                    raise FlightError("Remaining delta-v rising again; thrust stopped, check the orbit.")
                minimum = min(minimum, remaining)
                if v.available_thrust < 1 or not any(e.active and e.has_fuel for e in v.parts.engines):
                    if lander_fallback and v.control.current_stage == 2:
                        v.control.throttle = 0
                        self.emit("transfer_stage_empty", remaining_delta_v=remaining)
                        self.deploy_antennas(False)
                        time.sleep(max(0.0, 2.1 - (time.monotonic() - self.last_stage)))
                        self._activate_stage(2)
                        continue
                    raise FlightError("Engine out of fuel; no automatic staging.")
                error = v.auto_pilot.error
                if not math.isfinite(error) or error > 10:
                    v.control.throttle = 0
                    if residual_is_noise(remaining, dv):
                        # 06.12.2026: the last tenths of a 4.3 m/s correction swing
                        # in all directions; that is the end of the burn, not a fault.
                        self.emit("burn_residual_left", remaining_delta_v=remaining,
                                  alignment_error=error)
                        break
                    raise FlightError(f"Alignment lost during the burn ({error:.1f}°).")
                if safe_periapsis is not None and v.orbit.periapsis_altitude < safe_periapsis:
                    self.emit("burn_cut_short", periapsis=v.orbit.periapsis_altitude,
                              remaining_delta_v=remaining)
                    cut_short = True
                    break
                acceleration = v.available_thrust / v.mass
                throttle = min(1, max(.015, remaining / (acceleration * 2)))
                self.steer_engines(throttle)
                v.control.throttle = throttle
                self.report()
                time.sleep(.08)
        finally:
            v.control.throttle = 0
        node.remove()
        if cut_short:
            return False
        self.save("PostBurn")
        return True

    @staticmethod
    def moon_on_the_way(orbit):
        """First moon whose sphere of influence the patches enter before the Duna
        periapsis (Mun or Minmus on the way out, Ike on the way in), or None."""
        start = orbit.body.name
        patch = orbit
        for _ in range(8):
            patch = patch.next_orbit
            if patch is None:
                return None
            name = patch.body.name
            if name not in (start, "Kerbin", "Sun", "Duna"):
                return name
            if name == "Duna":
                after = patch.next_orbit
                if after is not None and after.body.name not in ("Sun", "Duna"):
                    return after.body.name
                return None
        return None

    def trajectory(self, orbit):
        """Predicted arrival at Duna (Course), or None if Kerbin is never left."""
        duna_body = self.sc.bodies["Duna"]
        flyby = self.moon_on_the_way(orbit)
        duna = self.patch(orbit, "Duna")
        if duna is not None:
            v_inf = math.sqrt(duna_body.gravitational_parameter / -duna.semi_major_axis) \
                if duna.semi_major_axis < 0 else 0.0
            if orbit.body.name == "Duna":
                time_to_go = orbit.time_to_periapsis
            else:            # time until the patch before Duna ends at Duna's SOI
                before = orbit
                while before.next_orbit is not None and before.next_orbit.body.name != "Duna":
                    before = before.next_orbit
                time_to_go = before.time_to_soi_change
            return Course(periapsis=duna.periapsis_altitude, v_inf=v_inf, time_to_go=time_to_go,
                          flyby=flyby)
        sun = self.patch(orbit, "Sun")
        if sun is None:
            return None
        frame = self.sc.bodies["Sun"].non_rotating_reference_frame
        t = sun.time_of_closest_approach(duna_body.orbit)
        miss = sun.distance_at_closest_approach(duna_body.orbit)

        def velocity(o_):
            a, b = o_.position_at(t - 60, frame), o_.position_at(t + 60, frame)
            return [(y - x) / 120 for x, y in zip(a, b)]
        relative = [x - y for x, y in zip(velocity(sun), velocity(duna_body.orbit))]
        return Course(miss=miss, v_inf=math.sqrt(sum(c * c for c in relative)),
                      time_to_go=t - self.sc.ut, flyby=flyby)

    @staticmethod
    def describe(course):
        if course is None:
            return {"course": "stays at Kerbin"}
        return {"duna_periapsis": course.periapsis, "miss_distance": course.miss,
                "v_inf": course.v_inf, "flyby": course.flyby,
                "capture_dv": course_cost(course, 0)}

    # -- phases ---------------------------------------------------------------------
    def launch(self):
        v = self.v
        if v.situation.name != "pre_launch" or v.control.current_stage != 6:
            raise FlightError("Launch only from the unchanged launch pad, stage 6.")
        if len(v.parts.all) != PART_COUNT or len(v.parts.engines) != ENGINE_COUNT:
            raise FlightError(f"Dunastrauss build: {len(v.parts.all)} parts / "
                              f"{len(v.parts.engines)} engines, expected {PART_COUNT} / {ENGINE_COUNT}.")
        if len(v.parts.parachutes) != 1 or len(v.parts.wheels) != 4:
            raise FlightError("Expected one parachute and four rover wheels.")
        sepratrons = [p for p in v.parts.all if p.name == "sepMotor1"]
        if (len(sepratrons) != 4
                or any(p.stage != 4 or p.decouple_stage != 4
                       or p.resources.amount("SolidFuel") < 7.9 for p in sepratrons)):
            raise FlightError("Expected four full Sepratrons on the boosters in stage 4.")
        if (v.resources.amount("LiquidFuel") < 3320 or v.resources.amount("Oxidizer") < 4060
                or v.resources.amount("SolidFuel") < 1670):
            raise FlightError("Launch tanks are not full.")
        launch_ut, window = self.plan_launch(self.launch_at)
        self.emit("transfer_window", depart=o.calendar(window.depart_ut),
                  arrive=o.calendar(window.arrive_ut), flight_days=window.flight_days,
                  eject_dv=window.eject_dv, capture_dv=window.capture_circular_dv,
                  launch=o.calendar(launch_ut), wait_days=(launch_ut - self.sc.ut) / o.KERBIN_DAY)
        if launch_ut > self.sc.ut + 60:
            if not self.wait_for_window:
                self.emit("launch_now", note="--launch-now: the ejection must wait in orbit")
            else:
                self.save("PadWait")
                self.warp(launch_ut, "Kerbin", timeout=900)
        self.save("PreLaunch")
        self.ascend()

    def verify_parts(self, expected):
        if set(self.v.parts.all) != expected:
            self.v.control.throttle = 0
            raise FlightError("Unexpected part loss during the ascent; flight stopped.")

    def ascend(self):
        """Munfalke 1 ascent profile, plus the payload fairing above 60 km."""
        v = self.v
        self.align(v.surface_reference_frame, (1, 0, 0), timeout=35)
        v.control.rcs = False
        v.control.throttle = 1
        self.stage(6)
        carrier_parts = set(p for p in v.parts.all if p.decouple_stage != 4)
        f = v.flight(v.orbit.body.reference_frame)
        deadline = time.monotonic() + 1100
        expected = 5
        while v.orbit.periapsis_altitude < PARKING_PERIAPSIS:
            self.guard(deadline)
            stage = v.control.current_stage
            if stage != expected:
                raise FlightError("External staging detected; flight stopped.")
            alt, q = f.mean_altitude, f.dynamic_pressure
            core_dry = self.stage_resource(2, "LiquidFuel") < .2
            if stage == 5 and self.can_stage() and booster_separation_ready(
                    sum(p.resources.amount("SolidFuel") for p in v.parts.all
                        if p.name == "solidBooster1-1"), alt, q):
                expected = 4   # set BEFORE the RPC; no duplicate commands
                self.stage(5)
                self.verify_parts(carrier_parts)
            elif stage == 4 and self.can_stage() and (fairing_jettison_ready(alt, q) or core_dry):
                expected = 3
                self.stage(4)
            elif stage == 3 and self.can_stage() and core_dry:
                expected = 2
                v.control.throttle = 0
                self.stage(3)       # core off, transfer Terrier takes over
                v.control.throttle = 1
            if expected in (4, 3):
                self.verify_parts(carrier_parts)
            vs = f.vertical_speed
            apo, tta = v.orbit.apoapsis_altitude, v.orbit.time_to_apoapsis
            if alt < 1000:
                pitch = 90
            elif alt < 10000:
                pitch = 90 - 45 * (alt - 1000) / 9000
            elif alt < 40000:
                pitch = 45 - 35 * (alt - 10000) / 30000
            else:
                pitch = max(-5, min(20, (45 - tta) * .7))
            # Munfalke 26.09.2026: time_to_apoapsis jumps to the next lap after
            # passing the apoapsis; only coast while really still climbing.
            coasting = apo > 100000 and vs > 0 and tta > 45
            throttle = 0 if coasting else 1
            if apo > 100000 and not coasting:
                pitch = max(-10, min(15, (20 - min(tta, 45)) * .6))
            v.auto_pilot.target_pitch_and_heading(pitch, 90)
            v.control.throttle = throttle
            if alt > 5000 and vs < -150:
                raise FlightError("Ascent failed: descending too fast.")
            self.report()
            time.sleep(.15)
        v.control.throttle = 0
        if v.control.current_stage == 4:
            time.sleep(2.5)
            self.stage(4)
        self.deploy_antennas(True)
        self.save("KerbinOrbit")

    def deploy_antennas(self, deployed):
        for antenna in self.v.parts.antennas:
            if antenna.deployable and antenna.deployed != deployed:
                antenna.deployed = deployed
                self.emit("antenna", part=antenna.part.title, deployed=deployed)

    def engine_torques(self):
        """Torque (Nm) of each active engine at full thrust about the centre of mass."""
        rf = self.v.reference_frame          # origin: centre of mass
        engines, torques = [], []
        for e in self.v.parts.engines:
            if not e.active:
                continue
            try:
                total = [0.0, 0.0, 0.0]
                share = e.max_thrust / max(1, len(e.thrusters))
                for t in e.thrusters:
                    p, d = t.thrust_position(rf), t.thrust_direction(rf)
                    f = [c * share for c in d]
                    total = [a + b for a, b in zip(total, (p[1] * f[2] - p[2] * f[1],
                                                           p[2] * f[0] - p[0] * f[2],
                                                           p[0] * f[1] - p[1] * f[0]))]
            except Exception:
                if not getattr(self, "_part_model_used", False):
                    self._part_model_used = True
                    self.emit("engine_trim_part_model", reason="kRPC thrust_position unavailable")
                total = part_thrust_torque(e.part.position(rf), e.part.direction(rf), e.max_thrust)
            engines.append(e)
            torques.append(total)
        return engines, torques

    def trim_engines(self, force=False):
        """Balance several engines (the crane) so thrust adds no torque; see
        balance_thrust_limits. At most every 0.5 s: the centre of mass moves slowly."""
        now = time.monotonic()
        if not force and now - getattr(self, "_last_trim", 0.0) < .5:
            return
        self._last_trim = now
        # 07.12.2026: right after a time warp kRPC threw "Object reference not set"
        # in thrust_position (the vessel was still packed). Before ignition retry
        # for 3 s; during the burn keep the last limits.
        deadline = now + 3
        while True:
            try:
                engines, torques = self.engine_torques()
                break
            except Exception as exc:
                if not force or time.monotonic() > deadline:
                    if force:
                        raise FlightError(f"Engine trim not possible: {str(exc).splitlines()[0]}")
                    return
                time.sleep(.25)
        if len(engines) < 2:
            self._trim = None
            return
        limits = [CRANE_THRUST_CAP * x for x in balance_thrust_limits(torques)]
        for e, limit in zip(engines, limits):
            e.thrust_limit = limit
        residual = residual_torque(torques, [x / CRANE_THRUST_CAP for x in limits])
        if force:
            self.emit("engine_trim", limits=[round(x, 3) for x in limits],
                      torque_before=[round(sum(t[k] for t in torques)) for k in range(3)],
                      torque_after=[round(x) for x in residual])
        self._trim = (engines, torques)

    def steer_engines(self, throttle):
        """Closed loop: thrust limits that give the PD torque towards the
        autopilot's target (see steering_torque). Every loop step; the engine
        torques come from the last trim_engines (every 0.5 s)."""
        self.trim_engines()
        trim = getattr(self, "_trim", None)
        if trim is None or throttle <= .01:
            return
        engines, torques = trim
        v, sc, a = self.v, self.sc, self.v.auto_pilot
        rf = v.reference_frame
        inertial = v.orbit.body.non_rotating_reference_frame
        try:
            direction = sc.transform_direction(a.target_direction, a.reference_frame, rf)
            omega = sc.transform_direction(v.angular_velocity(inertial), inertial, rf)
            inertia = v.moment_of_inertia
        except Exception:
            return
        size = math.sqrt(sum(c * c for c in direction)) or 1.0
        error = attitude_error_vector([c / size for c in direction])
        want = steering_torque(error, omega, inertia)
        # torques are at full thrust; the engines run at throttle x limit
        target = [c / throttle for c in want]
        limits = balance_thrust_limits(torques, low=STEER_LOW * CRANE_THRUST_CAP,
                                       high=CRANE_THRUST_CAP, target=target, iterations=150)
        for e, limit in zip(engines, limits):
            e.thrust_limit = limit

    def face_sun(self):
        """Around the Sun: nose on the orbit normal, always perpendicular to the
        Sun, so two of the four transfer-tank panels face it at any roll (the
        attitude stays frozen during rails warp)."""
        v = self.v
        if v.orbit.body.name != "Sun":
            return
        rf = v.orbit.body.non_rotating_reference_frame
        pos, vel = v.position(rf), v.velocity(rf)
        normal = (pos[1] * vel[2] - pos[2] * vel[1], pos[2] * vel[0] - pos[0] * vel[2],
                  pos[0] * vel[1] - pos[1] * vel[0])
        size = math.sqrt(sum(c * c for c in normal))
        self.align(rf, tuple(c / size for c in normal), timeout=120)
        self.emit("sun_facing", electricity=v.resources.amount("ElectricCharge"))

    def check_solar_power(self):
        """Face the Sun and confirm the panels charge (see solar_power_problem)."""
        self.face_sun()
        panels = self.v.parts.solar_panels
        for panel in panels:
            if panel.deployable and not panel.deployed:
                panel.deployed = True
                self.emit("solar_panel", part=panel.part.title, deployed=True)
        deadline = time.monotonic() + 15
        while True:
            readings = [(p.deployed or not p.deployable, p.energy_flow, p.sun_exposure) for p in panels]
            problem = solar_power_problem(self.v.orbit.body.name, readings)
            if problem is None or time.monotonic() > deadline:
                break
            time.sleep(.5)
        self.emit("solar_power", flow=sum(r[1] for r in readings),
                  exposure=[round(r[2], 3) for r in readings],
                  electricity=self.v.resources.amount("ElectricCharge"))
        if problem:
            raise FlightError(f"Power: {problem}.")

    def eject(self):
        v = self.v
        if v.orbit.periapsis_altitude <= 70_000:
            raise FlightError("The ejection needs a safe Kerbin orbit.")
        window = self.next_window()
        wait = window.depart_ut - self.sc.ut
        if wait > o.KERBIN_DAY:
            raise FlightError(f"The transfer window opens in {wait / o.KERBIN_DAY:.0f} days. "
                              "Time warp in low orbit is too slow for that; "
                              "launch from the pad with the default window wait.")
        if v.control.current_stage == 4:
            self.stage(4)
            time.sleep(2.5)
        if v.control.current_stage == 3:
            v.control.throttle = 0
            self.save("PreCoreSeparation")
            self.stage(3)          # core off in orbit, transfer Terrier ready
        if v.control.current_stage != 2:
            raise FlightError("Expected the transfer stage (stage 2) for the ejection.")
        need = window.eject_dv + window.capture_circular_dv + 100
        if self.reserve() < need:
            raise FlightError(f"Transfer stage reserve {self.reserve():.0f} m/s, "
                              f"needed about {need:.0f} m/s.")
        self.save("PreEjection")
        self.sc.target_body = self.sc.bodies["Duna"]
        for attempt in range(3):
            node = self.plan_ejection(window)
            if self.burn(node):
                break
            self.emit("ejection_retry", attempt=attempt + 1)
        else:
            raise FlightError("Ejection not completed after several partial burns.")
        course = self.trajectory(v.orbit)
        self.emit("ejection_done", **self.describe(course))
        if course is None:
            raise FlightError("The trajectory does not leave Kerbin; check the orbit.")
        self.save("KerbinEjection")

    def plan_ejection(self, window):
        v = self.v
        orbit = v.orbit
        mu = orbit.body.gravitational_parameter
        seed = o.burn_from_circular(window.v_inf_depart, mu, orbit.semi_major_axis)
        period = orbit.period
        earliest = self.sc.ut + BURN_LEAD + 240
        node = v.control.add_node(earliest, prograde=seed)
        deadline = time.monotonic() + 300

        def evaluate(x):
            ut, prograde = x
            if ut < earliest or prograde <= 0:
                return math.inf
            self.guard(deadline)
            node.ut, node.prograde = ut, prograde
            time.sleep(.02)
            return course_cost(self.trajectory(node.orbit), prograde)

        try:
            best = None
            for i in range(73):
                for factor in (.94, .98, 1.0, 1.02, 1.06, 1.1):
                    x = (earliest + 1.2 * period * i / 72, seed * factor)
                    score = evaluate(x)
                    if best is None or score < best[1]:
                        best = (x, score)
            if not math.isfinite(best[1]):
                raise FlightError("No ejection towards the Sun found; no thrust applied.")
            x, score, evals = compass_search(
                evaluate, best[0],
                [(period / 72, 20), (period / 300, 5), (period / 1200, 1), (period / 4800, .2)],
                max_evals=400)
            node.ut, node.prograde = x
            time.sleep(.05)
            self.emit("ejection_plan", delta_v=node.delta_v, at=o.calendar(node.ut),
                      evaluations=evals, **self.describe(self.trajectory(node.orbit)))
        except BaseException:
            node.remove()
            raise
        return node

    def depart(self):
        """Warp out to the Sun, through a moon's sphere of influence if need be."""
        for _ in range(3):
            body = self.v.orbit.body.name
            if body == "Sun":
                break
            transition = self.v.orbit.time_to_soi_change
            if not math.isfinite(transition) or transition <= 0:
                raise FlightError(f"No valid exit from {body}'s sphere of influence.")
            self.warp(self.sc.ut + transition + 5, body)
        if self.v.orbit.body.name != "Sun":
            raise FlightError("Kerbin's sphere of influence was not left.")
        self.save("SunCruise")

    def correct_course(self, label, final=False):
        """Lower the total delta-v (correction + capture). Logs the course before
        and after. Early corrections only have to improve the course (fine-tuning
        is cheaper later); the final one, inside Duna's sphere of influence, must
        put the periapsis into DUNA_BAND."""
        v = self.v
        before = self.trajectory(v.orbit)
        if before is not None and before.periapsis is not None and not before.flyby \
                and DUNA_BAND[0] < before.periapsis < DUNA_BAND[1]:
            self.emit("course_ok", label=label, **self.describe(before))
            return
        node = v.control.add_node(self.sc.ut + BURN_LEAD + 240)
        deadline = time.monotonic() + 300

        def evaluate(x):
            self.guard(deadline)
            node.prograde, node.radial, node.normal = x
            time.sleep(.02)
            return course_cost(self.trajectory(node.orbit), math.sqrt(sum(c * c for c in x)))

        try:
            x, score, evals = compass_search(evaluate, (0, 0, 0), (50, 20, 5, 1, .2), max_evals=600)
            node.prograde, node.radial, node.normal = x
            time.sleep(.05)
            after = self.trajectory(node.orbit)
            self.emit("course_correction", label=label, delta_v=node.delta_v, evaluations=evals,
                      before=self.describe(before), **self.describe(after))
            if final and after is not None and after.flyby:
                raise FlightError(f"No course correction avoids {after.flyby} before the capture.")
            if final and (after is None or after.periapsis is None
                          or not DUNA_ATMOSPHERE + 5_000 < after.periapsis < DUNA_BAND[1] + 100_000):
                raise FlightError("No course correction to a safe Duna pass found.")
            if not final and correction_rejected(course_cost(after, node.delta_v),
                                                 course_cost(before, 0), node.delta_v):
                raise FlightError("No course correction improves the course.")
        except BaseException:
            node.remove()
            raise
        if node.delta_v < .3:
            node.remove()               # not worth a burn; the band check above was close
        else:
            self.burn(node, guard_periapsis=False)
        after = self.trajectory(v.orbit)
        if final and (after is None or after.periapsis is None or after.periapsis < 40_000):
            raise FlightError("Course after the correction is not safe; no further warp.")
        if after is None:
            raise FlightError("No course after the correction; no further warp.")
        self.save(label)

    def cruise(self):
        """Correct, coast halfway to Duna, correct again (each correction is
        cheaper and more precise than one big early one), then coast into Duna's
        sphere of influence. The final fine-tuning happens in capture()."""
        v = self.v
        if v.control.current_stage != 2:
            raise FlightError("The cruise needs the transfer stage.")
        for number in range(1, 5):
            self.correct_course(f"Correction{number}")
            course = self.trajectory(v.orbit)
            if course is None or course.time_to_go is None:
                raise FlightError("No course towards Duna after the correction.")
            if course.time_to_go < 20 * o.KERBIN_DAY:
                break
            self.face_sun()
            self.warp(self.sc.ut + course.time_to_go / 2, "Sun")
        if course.periapsis is None:
            raise FlightError("No Duna encounter after the corrections.")
        self.face_sun()
        self.warp(self.sc.ut + v.orbit.time_to_soi_change + 5, "Sun")
        if v.orbit.body.name != "Duna":
            raise FlightError("Duna's sphere of influence was not reached.")
        self.save("DunaArrival")

    def capture(self):
        v = self.v
        self.correct_course("DunaApproach", final=True)
        orbit = v.orbit
        if orbit.body.name != "Duna" or not DUNA_ATMOSPHERE + 5_000 < orbit.periapsis_altitude:
            raise FlightError("Duna arrival is not on a safe capture trajectory.")
        body = orbit.body
        dv = capture_delta_v(body.gravitational_parameter, orbit.periapsis, orbit.semi_major_axis,
                             body.equatorial_radius + max(CAPTURE_APOAPSIS, orbit.periapsis_altitude + 50_000))
        if dv >= 0:
            raise FlightError("No valid retrograde capture burn.")
        node = v.control.add_node(self.sc.ut + orbit.time_to_periapsis, prograde=dv)
        self.emit("capture_plan", delta_v=-dv, periapsis=orbit.periapsis_altitude,
                  transfer_stage_dv=self.reserve(), lander_dv=self.lander_reserve())
        self.burn(node, lander_fallback=True)
        if v.orbit.eccentricity >= 1 or v.orbit.periapsis_altitude < 45_000:
            raise FlightError("No safe Duna orbit reached.")
        self.save("DunaOrbit")

    def separate_transfer_stage(self):
        v = self.v
        if v.orbit.body.name != "Duna" or v.control.current_stage != 2:
            raise FlightError("The transfer stage is only dropped in Duna orbit.")
        if v.orbit.periapsis_altitude < 45_000:
            raise FlightError("Transfer stage separation only in a stable Duna orbit.")
        v.control.throttle = 0
        v.auto_pilot.engaged = False
        self.deploy_antennas(False)    # the dish would break in the air
        self.save("PreLanderSeparation")
        self._activate_stage(2)
        time.sleep(5)                   # let the empty stage drift away

    def deorbit(self):
        v = self.v
        if v.control.current_stage not in (0, 1):
            raise FlightError("Deorbit only with the lander.")
        self.deploy_antennas(False)
        orbit = v.orbit
        body = orbit.body
        tta = orbit.time_to_apoapsis
        when = self.sc.ut + tta
        if tta < BURN_LEAD + 60:
            when += orbit.period
        radius = body.equatorial_radius + orbit.apoapsis_altitude
        dv = deorbit_delta_v(body.gravitational_parameter, radius, orbit.semi_major_axis,
                             body.equatorial_radius + DEORBIT_PERIAPSIS)
        self.save("PreDeorbit")
        node = v.control.add_node(when, prograde=dv)
        self.emit("deorbit_plan", delta_v=-dv, at=o.calendar(when))
        self.burn(node, guard_periapsis=False,
                  target_reached=lambda: v.orbit.periapsis_altitude < DEORBIT_PERIAPSIS + 1000)
        if v.orbit.periapsis_altitude > 30_000:
            raise FlightError("The deorbit burn did not lower the periapsis enough.")

    def module_fields(self, module_name, field_name):
        """(part, PartField) for every module of that name with that field."""
        for part in self.v.parts.all:
            for module in part.modules:
                if module.name == module_name:
                    for field in module.field_list:
                        if field.name == field_name:
                            yield part, field

    def prepare_parachutes(self):
        """Through the part module, not kRPC's Parachute class: in this install
        kRPC 0.6 takes the stock chutes for RealChute ones and refuses the
        pressure setting (06.12.2026; no RealChute mod is installed)."""
        v = self.v
        for part, field in self.module_fields("ModuleParachute", "minAirPressureToOpen"):
            try:
                if field.float_value > CHUTE_MIN_PRESSURE + .001:
                    field.float_value = CHUTE_MIN_PRESSURE
            except Exception as exc:  # the craft file already sets 0.01 atm
                self.emit("chute_pressure_unchanged", part=part.title,
                          reason=str(exc).splitlines()[0])
        if v.control.current_stage == 1:
            self._activate_stage(1)     # arm: they open when the air is safe
        self.emit("parachutes_armed", stage=v.control.current_stage)

    def descend(self):
        """Entry, parachute, engine braking when needed, touchdown on the rover's wheels."""
        v, b = self.v, self.v.orbit.body
        if b.name != "Duna" or v.control.current_stage not in (0, 1):
            raise FlightError("The descent needs the lander at Duna.")
        self.prepare_parachutes()
        f = v.flight(b.reference_frame)
        if f.mean_altitude > b.atmosphere_depth + 10_000:
            self.warp(self.sc.ut + v.orbit.time_to_periapsis, "Duna",
                      stop_altitude=b.atmosphere_depth + 8_000)
        a = v.auto_pilot
        v.control.sas = False
        a.reference_frame = v.surface_reference_frame
        a.target_direction = (1, 0, 0)
        a.engaged = True
        mode = "coast"
        self.trim_engines(force=True)
        self.emit("descent_mode", mode=mode, **self.snapshot())
        deadline = time.monotonic() + 2400
        landed_states = {self.sc.VesselSituation.landed, self.sc.VesselSituation.splashed}
        while v.situation not in landed_states:
            self.guard(deadline, require_power=False)
            velocity = self.sc.transform_direction(v.velocity(b.reference_frame),
                                                    b.reference_frame, v.surface_reference_frame)
            speed = math.sqrt(sum(c * c for c in velocity))
            altitude = f.surface_altitude
            gravity = b.gravitational_parameter / (b.equatorial_radius + f.mean_altitude) ** 2
            acceleration = v.available_thrust / v.mass
            new_mode = mode
            if mode == "coast" and braking_needed(altitude, speed, f.vertical_speed, acceleration, gravity):
                new_mode = "brake"
            elif (mode == "brake" and final_approach_needed(altitude, speed, f.vertical_speed,
                                                            acceleration, gravity)) \
                    or (mode == "coast" and (speed < 50 or altitude < 300
                                             or (speed < 90 and altitude < 5000))):
                new_mode = "final"
            if new_mode != mode:
                mode = new_mode
                self.emit("descent_mode", mode=mode, altitude=altitude, speed=speed)
            retrograde = tuple(-c / speed for c in velocity) if speed > 1 else (1, 0, 0)
            if mode == "coast":
                a.target_direction, throttle = retrograde, 0.0
            elif mode == "brake":
                a.target_direction = retrograde
                throttle = 1.0 if a.error < 15 else 0.0
            else:
                direction, throttle = descent_command(altitude, velocity, gravity, acceleration)
                a.target_direction = direction
                # 06.12.2026 (flight 3 retest): a 10 % cap while turning from
                # retrograde let the lander speed up from 202 to 233 m/s at 1 km.
                # Thrust along the wrong axis is wasted, not harmful: scale it.
                throttle = turning_throttle(throttle, a.error)
            if throttle > 0:
                self.steer_engines(throttle)
            v.control.throttle = throttle
            self.report()
            time.sleep(.1)
        v.control.throttle = 0
        # Stock chutes cut themselves below 0.5 m/s (autoCutSpeed) after touchdown.
        self.confirm_ground()
        self.save("DunaLanding")
        self.emit("landed", latitude=f.latitude, longitude=f.longitude,
                  remaining_delta_v=self.reserve(), **self.snapshot())

    # -- rover ---------------------------------------------------------------------
    def release(self):
        """Touchdown confirmed on the wheels: fire the TD-06, send the crane away,
        hand control to the rover. Needs requireSignalForControl = False in the
        save (KSP default): after the release the crane has no link to Kerbin."""
        v = self.v
        if v.orbit.body.name != "Duna" or v.situation != self.sc.VesselSituation.landed:
            raise FlightError("The rover is only released after a landing on Duna.")
        self.confirm_ground()
        releases = [p for p in v.parts.all if p.name == "Decoupler.0" and p.decoupler]
        if len(releases) != 1:
            raise FlightError("Rover release decoupler not found.")
        self.save("PreRelease")
        v.control.throttle = 0
        crane = v
        rover = releases[0].decoupler.decouple()
        crane.name, rover.name = CRANE_NAME, ROVER_NAME
        self.emit("rover_released", rover=rover.name, rover_parts=len(rover.parts.all))
        # 18.12.2026: the steering loop (steer_engines) leaves uneven thrust
        # limits; at full throttle without it the crane could flip onto the
        # rover. Balance the limits for the light crane first (self.v = crane).
        self.trim_engines(force=True)
        # Crane: straight up a few metres, then away to the east, then engines off.
        a = crane.auto_pilot
        a.reference_frame = crane.surface_reference_frame
        a.engaged = True
        a.target_pitch_and_heading(90, 90)
        crane.control.throttle = .5
        time.sleep(1.5)
        a.target_pitch_and_heading(45, 90)
        crane.control.throttle = 1
        time.sleep(3)
        crane.control.throttle = 0
        a.engaged = False   # kRPC 0.6 has no disengage() (18.12.2026, flight 5)
        self.sc.active_vessel = rover
        self.v = rover
        time.sleep(1)
        self.emit("crane_away", distance=self.separation(crane), rover_parts=len(rover.parts.all))
        for antenna in rover.parts.antennas:
            if antenna.deployable:
                antenna.deployed = True
        for panel in rover.parts.solar_panels:
            if panel.deployable:
                panel.deployed = True
        self.save("RoverFree")

    def separation(self, other):
        try:
            return math.dist(self.v.position(other.reference_frame), (0, 0, 0))
        except Exception:
            return None

    def battery_fraction(self):
        r = self.v.resources
        full = r.max("ElectricCharge")
        return r.amount("ElectricCharge") / full if full else 0.0

    def drive(self):
        """Drive to self.drive_to (default: drive_distance m east of here)."""
        v, b = self.v, self.v.orbit.body
        if v.name != ROVER_NAME or v.situation != self.sc.VesselSituation.landed:
            raise FlightError("Driving needs the released rover on the ground.")
        f = v.flight(b.reference_frame)
        if self.drive_to is None:
            self.drive_to = destination(f.latitude, f.longitude, 90.0, self.drive_distance,
                                        b.equatorial_radius)
        target = self.drive_to
        self.emit("drive_start", target_latitude=target[0], target_longitude=target[1])
        c = v.control
        c.sas, c.brakes = False, False
        srf = v.surface_reference_frame

        def forward_speed():
            """Signed speed along the rover's forward axis: reverse torque must
            never speed up a rover that rolls backwards (19.12.2026)."""
            vel = self.sc.transform_direction(v.velocity(b.reference_frame), b.reference_frame,
                                              v.reference_frame)
            return sum(a * b_ for a, b_ in zip(vel, ROVER_FORWARD))

        def attitude():
            return rover_attitude(self.sc.transform_direction(ROVER_FORWARD, v.reference_frame, srf),
                                  self.sc.transform_direction(ROVER_UP, v.reference_frame, srf))
        deadline = time.monotonic() + 3600
        charging = False
        parts = len(v.parts.all)
        max_pitch = 0.0
        while True:
            self.guard(deadline, require_power=False)
            # 18.12.2026: batteries and panels broke off while driving or at the
            # stop; log the moment (speed, brakes, throttle) when it happens.
            now_parts = len(v.parts.all)
            if now_parts != parts:
                self.emit("rover_parts_lost", parts=now_parts, before=parts, speed=f.horizontal_speed,
                          brakes=c.brakes, wheel_throttle=c.wheel_throttle, attitude=attitude())
                parts = now_parts
            bearing, distance = bearing_and_distance(f.latitude, f.longitude, *target,
                                                     b.equatorial_radius + f.surface_altitude)
            if distance < 10:
                break
            heading, pitch, roll = attitude()
            max_pitch = max(max_pitch, abs(pitch))
            reason = rover_must_stop(pitch, roll, self.battery_fraction(), charging)
            if reason:
                c.wheel_throttle, c.brakes = 0, True
                if reason == "tilt":
                    self.emit("rover_tilt", pitch=pitch, roll=roll)
                    raise FlightError("Rover tilted beyond the limit; stopped.")
                if not charging:
                    self.emit("rover_charging", battery=self.battery_fraction())
                charging = True
                time.sleep(2)
                continue
            charging = False
            throttle, steering, brakes = drive_command(bearing, heading, distance, forward_speed())
            c.wheel_throttle, c.wheel_steering, c.brakes = throttle, steering, brakes
            self.report()
            time.sleep(.2)
        slow = time.monotonic()
        while forward_speed() > ROVER_STOP_SPEED and time.monotonic() - slow < 30:
            c.wheel_throttle, c.wheel_steering = -ROVER_MAX_THROTTLE, 0
            max_pitch = max(max_pitch, abs(attitude()[1]))
            time.sleep(.1)
        c.wheel_throttle, c.wheel_steering, c.brakes = 0, 0, True
        stop = time.monotonic()
        while time.monotonic() - stop < 10:          # watch the stop itself
            now_parts = len(v.parts.all)
            if now_parts != parts:
                self.emit("rover_parts_lost", parts=now_parts, before=parts, speed=f.horizontal_speed,
                          brakes=c.brakes, wheel_throttle=c.wheel_throttle, attitude=attitude(),
                          after_stop=time.monotonic() - stop)
                parts = now_parts
            time.sleep(.1)
        self.emit("drive_done", latitude=f.latitude, longitude=f.longitude, parts=parts,
                  max_pitch=max_pitch)
        self.save("RoverAtWaypoint")

    def ground_status(self):
        v = self.v
        body = v.orbit.body
        f = v.flight(body.reference_frame)
        direction = v.direction(v.surface_reference_frame)
        tilt = math.degrees(math.acos(max(-1, min(1, direction[0]))))
        angular = math.sqrt(sum(x * x for x in v.angular_velocity(body.reference_frame)))
        return dict(landed=v.situation == self.sc.VesselSituation.landed,
                    horizontal_speed=f.horizontal_speed, vertical_speed=f.vertical_speed,
                    tilt=tilt, angular_speed=angular)

    def confirm_ground(self, timeout=180):
        # 06.12.2026: 60 s were too short; the parachute kept tugging the lander
        # after a 0.7 m/s touchdown, it was stable only after more than a minute.
        v = self.v
        v.control.throttle = 0
        # 18.12.2026 (flight 5): the lander stands on the rover's wheels and
        # rolled downhill at ~1 m/s without brakes; "stable" never came (180 s).
        v.control.brakes = True
        v.auto_pilot.engaged = False
        v.control.sas = True
        v.control.sas_mode = self.sc.SASMode.stability_assist
        deadline = time.monotonic() + timeout
        stable_since = None
        while True:
            self.guard(deadline, require_power=False)
            state = self.ground_status()
            if state["tilt"] > 30:
                self.emit("tipped_over", **state)
                raise FlightError("The lander tipped over.")
            if stable_ground(**state):
                if stable_since is None:
                    stable_since = time.monotonic()
                if time.monotonic() - stable_since >= 8:
                    self.emit("ground_stable", **state)
                    return
            else:
                stable_since = None
            time.sleep(.2)

    # -- control loop -------------------------------------------------------------
    def hibernate_in_warp(self):
        """The probe core uses 0.05 EC/s, about what one OX-STAT panel delivers at
        Duna's distance. Over a 270-day cruise the battery ran flat (06.12.2026).
        'Hibernate in Warp' cuts the core to 0.0002 EC/s while time warp runs."""
        for part, field in self.module_fields("ModuleCommand", "hibernateOnWarp"):
            if not field.bool_value:
                field.bool_value = True
                self.emit("hibernate_in_warp", part=part.title)

    def run(self, goal):
        self.hibernate_in_warp()
        if self.v.control.nodes:
            raise FlightError("Check/remove existing maneuver nodes first. "
                              "They are never silently overwritten.")
        self.sc.rails_warp_factor = self.sc.physics_warp_factor = 0
        self.v.control.throttle = 0
        for _ in range(16):
            phase = mission_phase(self.state())
            self.emit("phase", phase=phase, goal=goal)
            if should_stop(goal, phase):
                self.report(force=True)
                return
            if phase in ("eject", "depart", "cruise", "capture"):
                self.check_solar_power()       # every space phase, also after a restart
            {"launch": self.launch, "eject": self.eject, "depart": self.depart,
             "cruise": self.cruise, "capture": self.capture,
             "duna_orbit": self.separate_transfer_stage, "deorbit": self.deorbit,
             "descent": self.descend, "release": self.release, "drive": self.drive}[phase]()
            if phase == "drive":
                self.report(force=True)
                return
        raise FlightError("Too many phase changes; mission stopped.")

    def stop_sas(self, mode):
        self.v.control.sas = True
        if not self.v.control.sas:
            self.emit("sas_unavailable", reason="SAS unavailable; throttle and time warp are off.")
            return
        try:
            self.v.control.sas_mode = mode
        except Exception as exc:
            self.emit("sas_mode_unavailable", reason=str(exc).splitlines()[0])
            self.v.control.sas_mode = self.sc.SASMode.stability_assist

    def arm_chutes_on_abort(self):
        v = self.v
        if should_arm_chute_on_abort(v.orbit.body.name, v.control.current_stage, v.situation.name):
            v.control.activate_next_stage()
            self.emit("parachutes_armed_on_abort")

    def surface_speed_mode(self):
        b = self.v.orbit.body
        if b.has_atmosphere and self.v.flight(b.reference_frame).mean_altitude < b.atmosphere_depth:
            self.v.control.speed_mode = self.sc.SpeedMode.surface

    def stop(self):
        """Best effort: throttle and warp off, attitude hold, parachutes armed."""
        try:
            ground = self.v.situation.name in ("landed", "splashed", "pre_launch")
        except Exception:
            ground = False
        mode = self.sc.SASMode.stability_assist if ground else self.sc.SASMode.retrograde
        for action in (lambda: setattr(self.v.control, "throttle", 0),
                       lambda: setattr(self.sc, "rails_warp_factor", 0),
                       lambda: setattr(self.sc, "physics_warp_factor", 0),
                       lambda: setattr(self.v.auto_pilot, "engaged", False),
                       self.surface_speed_mode,
                       lambda: self.stop_sas(mode),
                       self.arm_chutes_on_abort):
            try:
                action()
            except Exception as exc:
                print(f"Shutdown not confirmed: {exc}", flush=True)


def parse_launch_date(text):
    try:
        return o.parse_date(text)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from exc


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--execute", action="store_true", help="actually fly the vessel")
    parser.add_argument("--drive-distance", type=float, default=300.0,
                        help="drive phase: metres east of the landing site (default 300)")
    parser.add_argument("--goal", choices=tuple(GOAL_STOP), default="drive",
                        help="orbit: Kerbin parking orbit; eject: after the ejection burn; "
                             "arrive: Duna orbit; land: landing on Duna (default)")
    parser.add_argument("--launch-now", action="store_true",
                        help="do not wait on the pad for the transfer window (tests only)")
    parser.add_argument("--launch-at", metavar="DATE", type=parse_launch_date,
                        help="launch at this game date instead of the cheapest one, e.g. "
                             "'Year 1, Day 235 03:00' (or UT seconds); refused when no "
                             "transfer is possible from then")
    parser.add_argument("--load-checkpoint", help="explicitly load this KSP save first")
    parser.add_argument("--address", default="127.0.0.1")
    parser.add_argument("--rpc-port", type=int, default=50000)
    parser.add_argument("--stream-port", type=int, default=50001)
    args = parser.parse_args(argv)
    if args.launch_at is not None and args.launch_now:
        parser.error("--launch-at and --launch-now exclude each other.")
    if args.load_checkpoint and not args.execute:
        parser.error("--load-checkpoint needs --execute; the default mode is read-only.")
    return args


def main(argv=None):
    args = parse_args(argv)
    try:
        client_version = importlib.metadata.version("krpc")
    except importlib.metadata.PackageNotFoundError as exc:
        raise FlightError("kRPC is missing: python -m pip install -r requirements.txt") from exc
    if client_version != "0.6.0":
        raise FlightError("Python client 0.6.0 required: python -m pip install -r requirements.txt")
    with socket.create_connection((args.address, args.rpc_port), timeout=3):
        pass
    import krpc
    conn = krpc.connect(name="Dunastrauss autopilot" if args.execute else "Dunastrauss status",
                        address=args.address, rpc_port=args.rpc_port, stream_port=args.stream_port)
    try:
        if conn.krpc.get_status().version != "0.6.0":
            raise FlightError("This script needs kRPC server 0.6.0.")
        if not args.execute:
            mission = Mission(conn)
            mission.report(force=True)
            try:
                mission.emit("detected_phase", phase=mission_phase(mission.state()))
            except FlightError as exc:
                mission.emit("unsupported_state", reason=str(exc))
            w = mission.next_window()
            mission.emit("next_window", depart=o.calendar(w.depart_ut),
                         cheapest_launch=o.calendar(w.depart_ut - LAUNCH_LEAD),
                         in_days=(w.depart_ut - mission.sc.ut) / o.KERBIN_DAY,
                         arrive=o.calendar(w.arrive_ut), eject_dv=w.eject_dv)
            if args.launch_at is not None:
                try:
                    mission.plan_launch(args.launch_at)
                except FlightError as exc:
                    mission.emit("launch_date_refused", reason=str(exc))
            return 0
        with flight_lock(ROOT / "logs/dunastrauss-autopilot.lock"):
            if args.load_checkpoint:
                conn.space_center.load(args.load_checkpoint)
                time.sleep(3)
            stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
            (ROOT / "logs").mkdir(exist_ok=True)
            mission = Mission(conn, ROOT / f"logs/dunastrauss-autopilot-{stamp}.jsonl")
            mission.wait_for_window = not args.launch_now
            mission.launch_at = args.launch_at
            mission.drive_distance = args.drive_distance
            try:
                mission.run(args.goal)
            finally:
                mission.stop()
    finally:
        conn.close()
    return 0


if __name__ == "__main__":
    def interrupt(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("Autopilot interrupted; shutdown was attempted.")
        raise SystemExit(130)
    except (FlightError, OSError) as exc:
        print(f"Not started / stopped: {exc}")
        raise SystemExit(1)
