SLIP DETECTION (slip_detector.h / slip_detector.cpp)
====================================================

What it does
------------
Runs every 100 Hz classifier tick, next to the terrain classifier. It compares
the wheel speed (encoder) with the car's real speed (estimated from the IMU).
When they disagree, the wheel is slipping:

  BRAKING slip  : wheel much slower than the car  (full throttle -> sudden stop, wheel locks, car slides)
  TRACTION slip : wheel much faster than the car  (wheelspin on a full-throttle launch)

The built-in LED (LED_BUILTIN, the orange one, D13) is now the slip indicator. It
replaces the old heartbeat blink. It turns ON when slip is detected and OFF 2 s after
the last slip sample. If slip continues, the 2 s timer restarts.

Serial output (alongside the "Terrain: ..." lines):
  Slip: forward axis learned = -Y
  SLIP DETECTED: BRAKING (wheel lock / slide) (wheel 0.00 m/s, car 2.10 m/s, wheel accel -49.7 m/s^2)
  Slip ended: 0.35 s, peak slip ratio 1.00

How it works (two checks; either one can trigger)
-------------------------------------------------
1. Velocity mismatch
   Car speed v_car = integral of the IMU forward acceleration. While the
   wheel and IMU agree, a PI observer pulls v_car toward the wheel speed and
   learns the accel bias (tilt, calibration error). It stops correcting as soon
   as they disagree, so a real slip isn't "corrected away". When the car is
   stationary (wheel at 0 and IMU quiet), v_car is reset to 0.
   Slip if |v_wheel - v_car| > 0.40 m/s AND slip ratio > 0.35 for 30 ms,
   with speed > 0.5 m/s.
     braking ratio  = (v_car - v_wheel) / v_car
     traction ratio = (v_wheel - v_car) / v_wheel

2. Impossible wheel acceleration (axis-independent)
   If the wheel speed changes faster than 8 m/s^2 (~0.8 g) and more than
   6 m/s^2 above what the IMU measures horizontally, for 30 ms, the tyre
   can't be gripping. A locked wheel going 2 m/s -> 0 shows ~50 m/s^2 while
   the body only sees ~3-5 m/s^2.

Forward axis
------------
SET TO -Y (SLIP_AXIS_Y_NEG). This was inferred from the Tuesday data logs:
  - In turns, IMU X matches speed x yaw rate (centripetal accel), with slope about 1.0
    and correlation 0.85-0.97 in all 7 runs with real turns. Y shows nothing, so X is
    sideways (pointing left) and Y is fore/aft.
  - In every clear launch or stop, Y has the opposite sign to the wheel
    acceleration (e.g. wheel +0.20 g vs Y -0.035 g; wheel -0.063 g vs Y +0.063 g).
  => forward = -Y. If the IMU is ever remounted, re-check this or use AUTO.

(Original AUTO option:) The firmware doesn't know which way the IMU is mounted, so by default it
LEARNS the forward axis (+/-X or +/-Y). It correlates wheel acceleration with
IMU acceleration during normal driving, and skips samples while the wheel is
slipping. One normal launch (about 0.5 s of accelerating) is usually enough.
"Slip: forward axis learned = ..." is printed when done. Until then only check 2 runs.

To skip learning, for example to be safe for the demo, set the axis in
slip_detector.h:
    #define SLIP_FWD_AXIS  SLIP_AXIS_X_POS   (or _X_NEG, _Y_POS, _Y_NEG)
To find it, open the serial monitor with print_slip_debug = true. Push the car
forward sharply by hand, or lift its front: the axis that goes POSITIVE is forward.
Alternatively, let it learn once and copy the printed value.

Tuning
------
Set print_slip_debug = true in firmware.ino to stream at 20 Hz:
  slipdbg v_w=... v_car=... ratio=... a_w=... a_h=... a_fwd=... axis=... slip=...
All thresholds are #defines at the top of slip_detector.h.
  - False alarms on rough ground -> raise SLIP_V_DIFF_MPS / SLIP_ACC_MARGIN
  - Missing real slips           -> lower SLIP_RATIO_THRESH / SLIP_ACC_WHEEL_MIN

Limitations
-----------
- One encoder, no direction: assumes the car is driving forward. Reversing
  is not handled, and axis learning is paused while throttle < 1397.
- Integrating the IMU drifts. It is fine for slip events lasting under ~1.5 s.
  Longer disagreements are treated as estimator error and re-synced.
- Verified in a host simulation (normal driving, full-throttle -> lockup,
  wheelspin launch, bumpy ground with +/-0.05 g tilt; 30 random seeds each):
  no false alarms, all slips caught, lockup detected in ~20 ms. It has NOT
  been compiled with arduino-cli or run on the car yet.
