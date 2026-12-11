#include "imu_calibration.hpp"
#include "motors.hpp"
#include <cmath>
#include <cstdio>

namespace {
const char *kPath = "/usd/imu_scale.txt";
const double SCALE_MIN = 324, SCALE_MAX = 396; // 360 +/- 10%: anything else is a wrong measurement
} // namespace

void imuLoadSavedScale() {
    FILE *f = std::fopen(kPath, "r");
    if (!f) return;
    double scale;
    if (std::fscanf(f, "SCALE %lf", &scale) == 1 && std::isfinite(scale) && scale >= SCALE_MIN && scale <= SCALE_MAX)
        imu.setScale(scale);
    std::fclose(f);
}
