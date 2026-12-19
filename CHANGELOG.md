# Changelog

## v0.1 (2026-12-19)

- First full flight in KSP: launch pad to Duna without manual input, engine landing with
  917 m/s left, rover released and driven 300 m; a second drive of 1,000 m stayed intact (17 parts).
- Skycrane attitude by differential thrust: PD controller plus per-engine thrust limits
  (`attitude_error_vector`, `steering_torque`, `balance_thrust_limits(target=...)`).
- Brakes set after touchdown so the crane cannot roll downhill on the rover's wheels.
- The rover becomes the active vessel right after the release (never packed and unpacked on the ground).
- Rover attitude read from its axes (`rover_attitude`); the root part is the decoupler, so kRPC's
  pitch/roll do not fit the rover.
- Gentle driving: throttle at most 0.3, slow down with reverse wheel torque, brakes only below 1 m/s;
  parts are watched for 10 s after the stop.
- Course corrections: a correction under 0.3 m/s or within 0.5 m/s of the best course no longer aborts.

- Mission concept and delta-v budget.
