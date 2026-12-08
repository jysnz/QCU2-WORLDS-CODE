#pragma once

// ─── IMU calibration (inertial scale) ────────────────────────────────────────
// Open it from the driver menu (IMU CALIBRATION). The page shows the IMU's current heading, the raw
// rotation and the inertial scale in use.
//
//   START CALIBRATION   the robot spins in place for 10 full turns (clockwise, slowly, so the wheels do not
//                       slip) while the page counts the IMU's raw rotation. Put it on a flat floor, with its
//                       front lined up with a tape mark or a wall, before you tap START.
//   (it stops)          close to the mark. Get it exactly onto the mark: a tap on < or > jogs it 1 degree (so a
//                       click in the laptop window works too), holding a button keeps turning, and so does the
//                       controller's left stick. Then tap CALCULATE.
// The laptop window (tools/remote_touch.py) mirrors this page from the "RUI|IMU|..." line it publishes.
//   CALCULATE           it has now turned exactly 10 true turns, so   scale = raw degrees measured / 10.
//                       A turn that reads `scale` degrees counts as 360 (see ScaledImu in motors.hpp).
//   APPLY & SAVE        uses the new scale at once and writes it to the SD card (/usd/imu_scale.txt), where
//                       imuLoadSavedScale() finds it at the next start. DISCARD keeps the old one.
//
// Ten turns instead of one makes the same alignment mistake ten times smaller in the result.
void imuCalibrationControl();

// Loads the scale saved by the page, if there is one, into the IMU. Call it once from initialize(), before
// the IMU is calibrated. Without a saved file the built-in INERTIAL_SCALE in main.cpp stays in use.
void imuLoadSavedScale();
