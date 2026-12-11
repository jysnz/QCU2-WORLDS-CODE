#pragma once

// Loads the inertial scale saved on the SD card (/usd/imu_scale.txt), if there is one, into the IMU. Call it
// once from initialize(), before the IMU is calibrated. Without a saved file the built-in INERTIAL_SCALE in
// main.cpp stays in use. (The on-brain calibration page is not part of the tournament build.)
void imuLoadSavedScale();
