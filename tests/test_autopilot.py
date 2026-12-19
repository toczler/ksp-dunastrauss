"""Offline tests of the autopilot's decisions: no game connection."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "dunastrauss"))
import autopilot as ap
from autopilot import State

DUNA_MU, DUNA_R = 3.0136321e11, 320_000.0


class Phases(unittest.TestCase):
    def phase(self, *args, **kw):
        return ap.mission_phase(State(*args, **kw))

    def test_whole_mission_in_order(self):
        self.assertEqual(self.phase("Kerbin", "pre_launch", 6, -600_000, 1.0), "launch")
        self.assertEqual(self.phase("Kerbin", "orbiting", 3, 81_000, .01), "eject")
        self.assertEqual(self.phase("Kerbin", "orbiting", 2, 81_000, .01), "eject")
        self.assertEqual(self.phase("Kerbin", "escaping", 2, 80_000, 1.3, leaving=True), "depart")
        self.assertEqual(self.phase("Sun", "escaping", 2, 1.3e10, .2), "cruise")
        self.assertEqual(self.phase("Duna", "escaping", 2, 80_000, 1.5), "capture")
        self.assertEqual(self.phase("Duna", "orbiting", 2, 78_000, .3), "duna_orbit")
        self.assertEqual(self.phase("Duna", "orbiting", 1, 78_000, .3), "deorbit")
        self.assertEqual(self.phase("Duna", "orbiting", 0, 10_000, .4), "descent")
        self.assertEqual(self.phase("Duna", "flying", 0, -300_000, .9), "descent")
        self.assertEqual(self.phase("Duna", "landed", 0, -300_000, .9), "release")
        self.assertEqual(ap.mission_phase(ap.State("Duna", "landed", 0, -300_000, .9, False, True)), "drive")

    def test_hyperbola_without_next_patch_is_departure(self):
        # Flight 3: kRPC had no next patch for a moment after the save.
        self.assertEqual(self.phase("Kerbin", "escaping", 2, 92_000, 1.06, leaving=False), "depart")

    def test_mun_flyby_on_the_way_out_is_departure(self):
        self.assertEqual(self.phase("Mun", "escaping", 2, 157_000, 6.6), "depart")

    def test_elliptic_orbit_that_leaves_kerbin_is_departure(self):
        self.assertEqual(self.phase("Kerbin", "orbiting", 2, 80_000, .98, leaving=True), "depart")

    def test_states_without_automatic_continuation(self):
        for args in (("Kerbin", "flying", 5, -500_000, .9),         # ascent interrupted
                     ("Kerbin", "sub_orbital", 2, 30_000, .2),      # parking orbit too low
                     ("Kerbin", "landed", 6, -600_000, 1.0),        # rolled out but not pre_launch
                     ("Duna", "sub_orbital", 2, 20_000, .1),        # transfer stage in the air
                     ("Sun", "orbiting", 1, 1e10, .1)):              # lander alone in space
            with self.assertRaises(ap.FlightError, msg=args):
                self.phase(*args)

    def test_goals(self):
        self.assertTrue(ap.should_stop("orbit", "eject"))
        self.assertFalse(ap.should_stop("orbit", "launch"))
        self.assertTrue(ap.should_stop("eject", "cruise"))
        self.assertFalse(ap.should_stop("arrive", "capture"))
        self.assertTrue(ap.should_stop("arrive", "deorbit"))
        self.assertFalse(ap.should_stop("land", "deorbit"))
        self.assertTrue(ap.should_stop("land", "release"))
        self.assertFalse(ap.should_stop("drive", "release"))
        self.assertTrue(ap.should_stop("rover", "drive"))
        # A falling lander is always flown, whatever the goal.
        for goal in ap.GOAL_STOP:
            self.assertFalse(ap.should_stop(goal, "descent"))


class Warp(unittest.TestCase):
    def test_long_waits_use_the_highest_rate(self):
        self.assertEqual(ap.warp_factor_for(194 * 21600, .2), 7)
        self.assertEqual(ap.warp_factor_for(194 * 21600, .2, maximum=4), 4)

    def test_close_to_the_target_slows_down(self):
        self.assertEqual(ap.warp_factor_for(3, .2), 0)
        self.assertEqual(ap.warp_factor_for(40, .2), 1)
        self.assertEqual(ap.warp_factor_for(60_000, .2), 6)


class Burns(unittest.TestCase):
    def test_capture_to_300_km_from_hyperbola(self):
        rp = DUNA_R + 80_000
        v_inf = 891.0
        sma = -DUNA_MU / v_inf ** 2
        dv = ap.capture_delta_v(DUNA_MU, rp, sma, DUNA_R + 300_000)
        self.assertLess(dv, 0)
        self.assertTrue(400 < -dv < 700, dv)

    def test_deorbit_lowers_periapsis_cheaply(self):
        ra, rp = DUNA_R + 300_000, DUNA_R + 80_000
        dv = ap.deorbit_delta_v(DUNA_MU, ra, (ra + rp) / 2, DUNA_R + 10_000)
        self.assertTrue(-60 < dv < -20, dv)
        # Check with vis-viva: the new orbit really has the wanted periapsis.
        v_new = math.sqrt(DUNA_MU * (2 / ra - 1 / ((ra + rp) / 2))) + dv
        sma_new = 1 / (2 / ra - v_new ** 2 / DUNA_MU)
        self.assertAlmostEqual(2 * sma_new - ra, DUNA_R + 10_000, delta=1)

    def test_deorbit_target_above_burn_point_is_refused(self):
        with self.assertRaises(ap.FlightError):
            ap.deorbit_delta_v(DUNA_MU, DUNA_R + 100_000, DUNA_R + 90_000, DUNA_R + 200_000)

    def test_transfer_stage_covers_ejection_corrections_and_capture(self):
        # Masses from craft/Dunabussard-checks.json: lander 2.495 t, transfer 5.115 t (4 t fuel).
        dv = ap.rocket_delta_v(7.61, 4.0, 345)
        self.assertGreater(dv, 1055 + 100 + 652 + 300)


class BurnPrecision(unittest.TestCase):
    def test_small_corrections_are_flown_almost_completely(self):
        self.assertLessEqual(ap.burn_tolerance(.8), .05)
        self.assertLess(ap.burn_tolerance(7.2), .2)
        self.assertEqual(ap.burn_tolerance(1100), .5)   # big burns: as before

    def test_direction_swing_at_the_end_is_not_a_fault(self):
        # 06.12.2026: 4.3 m/s correction, alignment 10.4° off near its end.
        self.assertTrue(ap.residual_is_noise(.4, 4.3))
        self.assertFalse(ap.residual_is_noise(3.0, 4.3))
        self.assertFalse(ap.residual_is_noise(200, 1030))   # real problem mid-burn
        self.assertTrue(ap.residual_is_noise(90, 1030))


class CourseSearch(unittest.TestCase):
    def test_moon_flyby_is_avoided(self):
        # Flight 2, 06.12.2026: in the band, but through Ike's sphere first.
        clean = ap.Course(periapsis=80_000, v_inf=900, time_to_go=30 * 21600)
        through_ike = ap.Course(periapsis=80_000, v_inf=900, time_to_go=30 * 21600, flyby="Ike")
        self.assertGreater(ap.course_cost(through_ike, 0), ap.course_cost(clean, 5) + 50)

    def test_capture_cost_matches_the_game(self):
        # 06.12.2026, Duna arrival: v_inf 2,130 m/s, periapsis 66 km, the game's
        # capture to 80 x 300 km needed 1,489 m/s. The planned transfer: v_inf 891 m/s.
        fast = ap.course_cost(ap.Course(periapsis=66_252, v_inf=2130), 0)
        self.assertAlmostEqual(fast, 1489, delta=15)
        planned = ap.course_cost(ap.Course(periapsis=80_000, v_inf=891), 0)
        self.assertTrue(400 < planned < 700, planned)

    def test_early_fast_encounter_loses_against_the_planned_near_miss(self):
        fast_hit = ap.Course(periapsis=80_000, v_inf=2130)
        slow_miss = ap.Course(miss=5e7, v_inf=891, time_to_go=200 * 21600)
        self.assertLess(ap.course_cost(slow_miss, 1055), ap.course_cost(fast_hit, 1110))

    def test_periapsis_outside_the_band_costs_extra(self):
        inside = ap.course_cost(ap.Course(periapsis=100_000, v_inf=900), 0)
        impact = ap.course_cost(ap.Course(periapsis=-200_000, v_inf=900), 0)
        far = ap.course_cost(ap.Course(periapsis=3_000_000, v_inf=900), 0)
        self.assertLess(inside, impact)
        self.assertLess(inside, far)
        # Inside the band the exact height hardly matters (no burn to chase 80 km).
        self.assertLess(abs(inside - ap.course_cost(ap.Course(periapsis=80_000, v_inf=900), 0)), 15)

    def test_correcting_a_near_miss_early_pays_off(self):
        # 06.12.2026: at weight x1 a 1 m/s correction looked exactly as good as
        # none, and the search never left 0 m/s with a 228,000 km miss.
        ttg = 260 * 21600
        miss = ap.Course(miss=2.28e8, v_inf=835, time_to_go=ttg)
        for dv in (1.0, 20.0):
            better = ap.Course(miss=2.28e8 - dv * ttg, v_inf=835, time_to_go=ttg)
            self.assertLess(ap.course_cost(better, dv), ap.course_cost(miss, 0))

    def test_grazing_encounter_costs_about_the_same_as_grazing_miss(self):
        ttg, soi = 100 * 21600, 47_921_949
        graze_in = ap.course_cost(ap.Course(periapsis=soi - 400_000, v_inf=835, time_to_go=ttg), 0)
        graze_out = ap.course_cost(ap.Course(miss=soi, v_inf=835, time_to_go=ttg), 0)
        self.assertLess(abs(graze_in - graze_out), 5)

    def test_too_low_is_penalised_even_far_from_duna(self):
        ttg = 20 * 21600
        low = ap.course_cost(ap.Course(periapsis=48_000, v_inf=893, time_to_go=ttg), .8)
        inside = ap.course_cost(ap.Course(periapsis=70_000, v_inf=893, time_to_go=ttg), 1.0)
        self.assertLess(inside, low)
        self.assertGreater(low - inside, 10)

    def test_no_course_is_infinitely_bad(self):
        self.assertEqual(ap.course_cost(None, 0), math.inf)

    def test_compass_search_finds_a_shifted_minimum(self):
        target = (12.4, -37.0, 3.2)
        f = lambda x: sum((a - b) ** 2 for a, b in zip(x, target))
        x, score, evals = ap.compass_search(f, (0, 0, 0), (50, 20, 5, 1, .2), max_evals=600)
        self.assertLess(score, .1)
        self.assertLessEqual(evals, 600)

    def test_compass_search_with_per_axis_steps(self):
        f = lambda x: ((x[0] - 1234) / 100) ** 2 + (x[1] - 7.5) ** 2
        x, score, _ = ap.compass_search(f, (1000, 0), [(100, 5), (10, 1), (1, .1)])
        self.assertAlmostEqual(x[0], 1234, delta=1)
        self.assertAlmostEqual(x[1], 7.5, delta=.1)

    def test_compass_search_respects_the_budget(self):
        calls = []
        f = lambda x: calls.append(x) or -x[0]     # never converges
        ap.compass_search(f, (0,), (1,), max_evals=25)
        self.assertEqual(len(calls), 25)


class Landing(unittest.TestCase):
    def test_braking_follows_the_sink_rate_not_the_orbital_speed(self):
        a, g = 60 / 2.4, 2.94
        # 06.12.2026 entry: 36.5 km, 986 m/s mostly horizontal. Old rule braked here.
        self.assertFalse(ap.braking_needed(36_500, 986, -230, a, g))
        self.assertTrue(ap.braking_needed(4_000, 600, -500, a, g))   # falling fast, low
        self.assertTrue(ap.braking_needed(7_000, 450, -100, a, g))   # hard limit below 8 km
        self.assertFalse(ap.braking_needed(500, 40, -40, a, g))      # under parachutes
        self.assertTrue(ap.braking_needed(10_000, 200, -150, 2.0, g))  # engine too weak

    def test_touchdown_controller_under_parachutes(self):
        g, a = 2.94, 25.0
        # High up and slow under the canopy: engine stays off.
        _, throttle = ap.descent_command(2000, (-15, 0, 0), g, a)
        self.assertEqual(throttle, 0)
        # Near the ground still at 15 m/s: brake.
        direction, throttle = ap.descent_command(30, (-15, 0, 0), g, a)
        self.assertGreater(throttle, .1)
        self.assertGreater(direction[0], 0)

    def test_parachutes_are_armed_on_abort_only_when_falling_at_duna(self):
        self.assertTrue(ap.should_arm_chute_on_abort("Duna", 1, "sub_orbital"))
        self.assertTrue(ap.should_arm_chute_on_abort("Duna", 1, "flying"))
        self.assertFalse(ap.should_arm_chute_on_abort("Duna", 1, "landed"))
        self.assertFalse(ap.should_arm_chute_on_abort("Duna", 2, "orbiting"))
        self.assertFalse(ap.should_arm_chute_on_abort("Kerbin", 1, "flying"))

    def test_staging_rules_of_the_ascent(self):
        self.assertFalse(ap.booster_separation_ready(.05, 12_000, 4000))
        self.assertTrue(ap.booster_separation_ready(.05, 16_000, 4000))
        self.assertFalse(ap.fairing_jettison_ready(45_000, 900))
        self.assertTrue(ap.fairing_jettison_ready(61_000, 10))


class GroundConfirmation(unittest.TestCase):
    def test_brakes_set_before_waiting_for_stable_ground(self):
        """18.12.2026, flight 5: the crane landed on the rover's wheels and
        rolled downhill (0.95 m/s) until the 180 s limit; brakes stop it."""
        import inspect
        src = inspect.getsource(ap.Mission.confirm_ground)
        self.assertIn("brakes = True", src)
        self.assertLess(src.index("brakes = True"), src.index("stable_ground("))


class KrpcApi(unittest.TestCase):
    def test_no_engage_or_disengage_methods(self):
        """kRPC 0.6 has only AutoPilot.engaged; disengage() crashed the rover
        release on 18.12.2026 (flight 5)."""
        src = (Path(ap.__file__)).read_text()
        self.assertNotIn(".disengage(", src)
        self.assertNotIn(".engage(", src)


class RoverAttitude(unittest.TestCase):
    """18.12.2026, Duna: axes of the rover (TD-06 root) in the surface frame."""
    def test_level_rover_heading_east(self):
        h, p, r = ap.rover_attitude((0.028, -0.023, 0.999), (1.0, -0.015, -0.028))
        self.assertAlmostEqual(h, 91.3, delta=.3)
        self.assertLess(abs(p), 3)
        self.assertLess(abs(r), 3)
        self.assertIsNone(ap.rover_must_stop(p, r, 1, False))

    def test_side_slope_shows_as_roll(self):
        a = math.radians(30)
        h, p, r = ap.rover_attitude((0, 1, 0), (math.cos(a), 0, math.sin(a)))
        self.assertAlmostEqual(h, 0, delta=.01)
        self.assertAlmostEqual(abs(r), 30, delta=.01)
        self.assertEqual(ap.rover_must_stop(p, r, 1, False), "tilt")

    def test_uphill_shows_as_pitch(self):
        a = math.radians(20)
        h, p, r = ap.rover_attitude((math.sin(a), 0, math.cos(a)), (math.cos(a), 0, -math.sin(a)))
        self.assertAlmostEqual(p, 20, delta=.01)
        self.assertAlmostEqual(h, 90, delta=.01)


class CorrectionCheck(unittest.TestCase):
    def test_no_burn_is_not_a_failure(self):
        """18.12.2026, flight 6: zero correction, same cost -> keep the course."""
        self.assertFalse(ap.correction_rejected(462.04, 462.04, 0.0))
        self.assertFalse(ap.correction_rejected(462.26, 462.04, 0.0))   # prediction noise, no burn
        self.assertFalse(ap.correction_rejected(450.0, 462.0, 5.0))
        self.assertTrue(ap.correction_rejected(470.0, 462.0, 5.0))
        self.assertTrue(ap.correction_rejected(math.inf, 462.0, 5.0))


if __name__ == "__main__":
    unittest.main()


class MoonOnTheWay(unittest.TestCase):
    @staticmethod
    def chain(*names):
        from types import SimpleNamespace as NS
        orbit = None
        for name in reversed(names):
            orbit = NS(body=NS(name=name), next_orbit=orbit)
        return orbit

    def test_flights(self):
        moon = ap.Mission.moon_on_the_way
        self.assertIsNone(moon(self.chain("Kerbin", "Sun", "Duna")))
        self.assertEqual(moon(self.chain("Kerbin", "Mun", "Kerbin", "Sun")), "Mun")   # flight 3
        self.assertEqual(moon(self.chain("Sun", "Duna", "Ike", "Duna")), "Ike")       # flight 2
        self.assertIsNone(moon(self.chain("Mun", "Kerbin", "Sun")))   # already inside it
        self.assertIsNone(moon(self.chain("Duna")))


class FinalApproach(unittest.TestCase):
    def test_flight_3_sink_rate(self):
        # Flight 3 telemetry, lander ~38.7 m/s^2 thrust, Duna g 2.94.
        self.assertFalse(ap.final_approach_needed(1881, 224, -133, 38.7, 2.94))
        self.assertTrue(ap.final_approach_needed(645, 194, -130, 38.7, 2.94))   # was missed
        self.assertTrue(ap.final_approach_needed(850, 205, -130, 38.7, 2.94))

    def test_brake_start_is_not_final(self):
        self.assertFalse(ap.final_approach_needed(7990, 504, -133, 38.7, 2.94))

    def test_slow_or_low(self):
        self.assertTrue(ap.final_approach_needed(2000, 45, -40, 38.7, 2.94))
        self.assertTrue(ap.final_approach_needed(250, 80, -5, 38.7, 2.94))


class TurningThrottle(unittest.TestCase):
    def test_scaled_by_pointing_error(self):
        self.assertEqual(ap.turning_throttle(1.0, 10), 1.0)
        self.assertAlmostEqual(ap.turning_throttle(1.0, 60), .5)
        self.assertGreater(ap.turning_throttle(1.0, 45), .5)   # flight 3 handover
        self.assertEqual(ap.turning_throttle(1.0, 120), .05)  # pushing the wrong way


class Rover(unittest.TestCase):
    R = 320_000.0

    def test_bearing_and_distance(self):
        b, d = ap.bearing_and_distance(0, 0, 0, 1, self.R)
        self.assertAlmostEqual(b, 90, places=6)                     # due east
        self.assertAlmostEqual(d, 2 * math.pi * self.R / 360, delta=1)
        b, _ = ap.bearing_and_distance(0, 0, 1, 0, self.R)
        self.assertAlmostEqual(b, 0, places=6)                      # due north

    def test_destination_round_trip(self):
        lat, lon = ap.destination(-49.1, 66.1, 90, 300, self.R)
        b, d = ap.bearing_and_distance(-49.1, 66.1, lat, lon, self.R)
        self.assertAlmostEqual(d, 300, delta=.01)
        self.assertAlmostEqual(b, 90, delta=.1)

    def test_steering_side(self):
        # kRPC: +1 steers left. Target to the right (bearing > heading) -> negative.
        _, steer, _ = ap.drive_command(100, 80, 200, 2)
        self.assertLess(steer, 0)
        _, steer, _ = ap.drive_command(350, 10, 200, 2)            # across north
        self.assertGreater(steer, 0)

    def test_speed_limits(self):
        throttle, _, brakes = ap.drive_command(90, 90, 300, 8)      # far too fast: reverse torque
        # 19.12.2026: full brakes from 5-6 m/s tipped the rover over; never brake while driving
        self.assertFalse(brakes)
        self.assertAlmostEqual(throttle, -ap.ROVER_MAX_THROTTLE)
        throttle, _, brakes = ap.drive_command(90, 90, 30, 2.8)      # a little too fast: gentle
        self.assertFalse(brakes)
        self.assertTrue(-ap.ROVER_MAX_THROTTLE < throttle < 0)
        throttle, _, brakes = ap.drive_command(90, 90, 300, 4.3)    # a bit fast: coast
        self.assertFalse(brakes)
        self.assertEqual(throttle, 0)
        throttle, _, brakes = ap.drive_command(90, 90, 300, 0)      # standing: go, gently
        # 18.12.2026: full throttle reared the rover up 27 deg on Duna
        self.assertAlmostEqual(throttle, ap.ROVER_MAX_THROTTLE)
        self.assertFalse(brakes)
        # slow before the waypoint: 30 m out at most 2 m/s
        throttle, _, _ = ap.drive_command(90, 90, 30, 2.1)
        self.assertEqual(throttle, 0)
        throttle_turn, _, _ = ap.drive_command(180, 0, 300, 1.4)    # sharp turn: slow
        self.assertLess(throttle_turn, .3)

    def test_stops(self):
        self.assertEqual(ap.rover_must_stop(30, 0, 1, False), "tilt")
        self.assertEqual(ap.rover_must_stop(0, -26, 1, False), "tilt")
        self.assertEqual(ap.rover_must_stop(5, 5, .2, False), "battery")
        self.assertEqual(ap.rover_must_stop(5, 5, .5, True), "battery")   # charge to 80 %
        self.assertIsNone(ap.rover_must_stop(5, 5, .5, False))


class SolarPower(unittest.TestCase):
    """Kerbolsegler flight 1 (06.12.2026) and Dunastrauss flight 1 (07.12.2026)."""
    def test_sun_needs_power(self):
        self.assertIsNotNone(ap.solar_power_problem("Sun", [(True, 0.0, 0.0)] * 8))
        self.assertIsNone(ap.solar_power_problem("Sun", [(True, .2, .7)] * 2 + [(True, 0.0, 0.0)] * 6))

    def test_planet_shadow_is_fine(self):
        for body in ("Kerbin", "Duna"):
            self.assertIsNone(ap.solar_power_problem(body, [(True, 0.0, 0.0)] * 8))

    def test_no_panels(self):
        self.assertIsNotNone(ap.solar_power_problem("Sun", []))


class EngineTrim(unittest.TestCase):
    """Dunastrauss deorbit (07.12.2026): crane engines at the height of the centre
    of mass; the game reported 1,051 Nm of torque, the reaction wheel has 500."""
    @staticmethod
    def flight_torques():
        engines = [((-0.0, 0.052, 0.942), (-0.002, 0.869, -0.495)),
                   ((0.924, 0.052, 0.018), (-0.502, 0.865, 0.007)),
                   ((0.0, 0.052, -0.907), (0.0, 0.862, 0.507)),
                   ((-0.924, 0.052, 0.018), (0.5, 0.866, 0.005))]
        out = []
        for p, d in engines:
            f = [c * 16000 for c in d]
            out.append((p[1] * f[2] - p[2] * f[1], p[2] * f[0] - p[0] * f[2], p[0] * f[1] - p[1] * f[0]))
        return out

    def test_untrimmed_torque_matches_the_game(self):
        total = ap.residual_torque(self.flight_torques(), [1, 1, 1, 1])
        self.assertAlmostEqual(total[0], -1051, delta=60)

    def test_trim_cancels_the_torque(self):
        torques = self.flight_torques()
        limits = ap.balance_thrust_limits(torques)
        residual = ap.residual_torque(torques, limits)
        # pitch/yaw cancelled; ~60 Nm of roll stays (skewed side engines), far
        # below the 500 Nm reaction wheel
        self.assertLess(max(abs(residual[0]), abs(residual[2])), 50)
        self.assertLess(max(abs(c) for c in residual), 150)
        self.assertGreater(min(limits), .9)          # only a few percent off

    def test_single_engine_untouched(self):
        self.assertEqual(ap.balance_thrust_limits([(100.0, 0.0, 0.0)]), [1.0])

    def test_limits_stay_in_range(self):
        limits = ap.balance_thrust_limits([(5000.0, 0, 0), (-1000.0, 0, 0)])
        self.assertTrue(all(.5 <= x <= 1 for x in limits))


class PartThrustModel(unittest.TestCase):
    """07.12.2026: part readings after the checkpoint load vs thruster readings
    before (same crane, nearly the same centre of mass)."""
    PARTS = [((-0.0, 0.308, 0.795), (-0.0, 0.906, -0.423)), ((0.778, 0.308, 0.017), (-0.423, 0.906, -0.0)),
             ((-0.0, 0.308, -0.761), (0.0, 0.906, 0.423)), ((-0.778, 0.308, 0.017), (0.423, 0.906, -0.0))]

    def test_single_engine_close_to_thruster(self):
        model = ap.part_thrust_torque(*self.PARTS[0], 16000)
        self.assertAlmostEqual(model[0], -13509, delta=600)

    def test_trim_from_the_model_leaves_little_for_the_wheel(self):
        model = [ap.part_thrust_torque(p, d, 16000) for p, d in self.PARTS]
        limits = ap.balance_thrust_limits(model)
        measured = EngineTrim.flight_torques()
        left = ap.residual_torque(measured, limits)
        self.assertLess(max(abs(left[0]), abs(left[2])), 250)    # reaction wheel: 500 Nm


class EngineSteering(unittest.TestCase):
    """18.12.2026: closed-loop steering with the crane's thrust limits
    (conventions and gains measured at Duna, see autopilot.py)."""
    INERTIA = (2023, 1629, 2165)

    def test_error_vector_points_along_forward_cross_target(self):
        # target tilted towards +x: forward must turn about -z
        e = ap.attitude_error_vector((math.sin(.1), math.cos(.1), 0))
        self.assertAlmostEqual(e[2], -.1, places=6)
        self.assertAlmostEqual(e[0], 0, places=6)
        e = ap.attitude_error_vector((0, math.cos(.2), math.sin(.2)))
        self.assertAlmostEqual(e[0], .2, places=6)

    def test_aligned_has_no_error(self):
        self.assertEqual(ap.attitude_error_vector((0, 1, 0)), (0.0, 0.0, 0.0))

    def test_torque_turns_towards_target_and_damps(self):
        t = ap.steering_torque((.1, 0, 0), (0, 0, 0), self.INERTIA)
        self.assertGreater(t[0], 0)
        t = ap.steering_torque((0, 0, 0), (.2, .1, -.3), self.INERTIA)
        self.assertLess(t[0], 0)
        self.assertLess(t[1], 0)
        self.assertGreater(t[2], 0)

    def test_limits_reach_a_target_torque(self):
        model = [ap.part_thrust_torque(p, d, 16000) for p, d in PartThrustModel.PARTS]
        target = (1500.0, 0.0, -800.0)
        limits = ap.balance_thrust_limits(model, low=.3, high=.6, target=target)
        got = ap.residual_torque(model, limits)
        self.assertAlmostEqual(got[0], 1500, delta=100)
        self.assertAlmostEqual(got[2], -800, delta=100)
        self.assertTrue(all(.3 <= x <= .6 for x in limits))

    def test_closed_loop_holds_with_the_flight_disturbance(self):
        """Simulated deorbit: real torques (EngineTrim) but steering from the
        part model (12 % off), 100 % throttle, 0.1 s steps with one step delay."""
        real = EngineTrim.flight_torques()
        model = [ap.part_thrust_torque(p, d, 16000) for p, d in PartThrustModel.PARTS]
        angle, omega, limits, worst = [.05, 0, -.03], [0, 0, 0], [.6] * 4, 0
        for _ in range(100):                       # 10 s burn
            torque = ap.residual_torque(real, limits)
            omega = [w + tq / i * .1 for w, tq, i in zip(omega, torque, self.INERTIA)]
            angle = [a + w * .1 for a, w in zip(angle, omega)]
            error = [-a for a in angle]
            want = ap.steering_torque(error, omega, self.INERTIA)
            limits = ap.balance_thrust_limits(model, low=.3, high=.6, target=want, iterations=150)
            worst = max(worst, math.degrees(math.hypot(angle[0], angle[2])))
        self.assertLess(worst, 5)
        # PD without integral: ~0.7 deg steady offset from the model error (wheel not simulated)
        self.assertLess(math.degrees(math.hypot(angle[0], angle[2])), 1.5)
