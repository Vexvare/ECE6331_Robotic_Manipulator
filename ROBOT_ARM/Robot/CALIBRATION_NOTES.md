# Joint 3 elbow: configured ±90° relative-angle range

**Caution: movement to the new negative endpoint is NOT validated.** The code now allows a requested J3 `-90` angle, but there is **no automatic J3/J4 collision interlock** in these modules. Use only after physically checking clearance with power off, in small increments, with easy access to disconnect servo power. Do not run automatic sequences / IK with these new ranges until collision checks are developed.

## Why `J 3 -90` previously failed

`JointTravelLimits.h` applied a temporary **−40°** minimum, and `ServoController.cpp` also clipped any larger negative pulse to that threshold. Both restrictions are now removed.

## Updated values

- Desired J3 physical relative range: **−90° to +90°**.
- `CAL[J_ELBOW]`: `{803, 1800, 2813, -90, 90, -1}`; zero still **1800 µs**.
- New piecewise elbow calibration point **(−90°, 2813 µs)** was **extrapolated**, NOT measured or verified on the powered arm. Based on the nearest old estimated physical-relative observations: (−62.5°, 2500 µs) and (−42°, 2267 µs).
- Positive +90° maps to approximately **803 µs** using available positive-side anchors; verify physically.
- Original J1 and J2 calibration points and mappings are **unchanged**.
- `writeJointPulse()` clamps J3 raw pulses to the configured **803–2813 µs** envelope; this is NOT collision detection.

## Known J4-dependent collision condition

With J2 vertical and J3 moved passively (power disconnected), the user observed about **−120° to +150° J3 mechanical travel**, but near-extreme positions collide with the circuit board unless the **outgoing J4 link orientation is around +150° or more with respect to world vertical**. **This is NOT `J 4 150`!** J4 has not been calibrated, and we cannot turn that observation into a joint-space collision boundary yet.

Passive travel of a mechanism is **not** evidence the servo can generate/hold the necessary torque or that a 2813 µs pulse is safe at that position. Do not confuse inferred interpolation with validated angle feedback.

## Updated files

- `RobotConfig.cpp`: J3 table contains estimated -90° pulse anchor; adjusted J3 CAL pulse cap. J1/J2 unchanged.
- `ServoController.cpp`: J3 forward/inverse conversion now spans ±90°; removes extra −40° clamp in the raw pulse writer.
- `JointTravelLimits.h`: returns configured CAL limits without the old −40° override.
- `RobotConfig.h` and `ServoController.h`: unchanged, included for convenience.

## Low-risk diagnostic approach

1. Keep the arm powered off first. Physically verify that the complete path you intend to test is clear for the **actual** J2/J4 pose, and remove loose objects.
2. Ensure the outgoing J4 link is in a configuration you independently verified as collision-free **against the PCB**. Its world-vertical orientation is NOT the J4 command angle.
3. If cleared, do NOT jump straight to `J 3 -90`. From a stable small negative angle, test only a few degrees farther at a time. Check actual elbow angle by subtracting the measured shoulder link angle from the elbow-to-wrist link angle. Stop on any obstruction, hum, unexpected motion, or loss of torque; disconnect servo power rather than sending ever larger pulse widths.
4. Keep `GO`, `AUTO`, `STACK`, and legacy IK-generated movements disabled. The larger joint range is exposed but **coupled collision safety is not implemented**.
5. Once J5 calibration is complete, revisit extending J3 beyond ±90° only after confirming actuator pulse limits and implementing the J3/J4 collision condition.

## Validation

Software compile/tests use a desktop Arduino/PCA9685 stub; no upload to the robot and no actual PWM or powered-endpoint measurement was performed.
