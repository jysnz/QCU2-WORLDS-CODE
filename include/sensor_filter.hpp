#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include "pros/rtos.hpp"

// The filter adds lag (about (median - 1) / 2 + (average - 1) / 2 samples, one per 10 ms odometry
// update). The angular PID is derivative-heavy, so lag turns into a violent oscillation: keep the
// windows small. SENSOR_FILTER_ENABLED = false passes readings through untouched (to A/B test).
constexpr bool SENSOR_FILTER_ENABLED = true;
constexpr int SENSOR_FILTER_MEDIAN = 3;
constexpr int SENSOR_FILTER_AVERAGE = 2;

// Median-then-average filter for noisy raw sensor readings.
// Each new sample goes into a window of MEDIAN_N raw samples; the median of that window (which
// throws out single-sample spikes) is pushed into a window of AVERAGE_N medians, and the output is
// their mean (which smooths what is left). Until the windows fill, they use what they have.
// Non-finite samples (e.g. an IMU that is calibrating) clear the filter and pass through unchanged.
// Thread-safe: LemLib's odometry task and the UI can both call update().
template <int MEDIAN_N = SENSOR_FILTER_MEDIAN, int AVERAGE_N = SENSOR_FILTER_AVERAGE>
class MedianAverageFilter {
  static_assert(MEDIAN_N >= 1 && AVERAGE_N >= 1, "window sizes must be positive");

public:
  double update(double sample) {
    if (!SENSOR_FILTER_ENABLED) return sample;
    if (!std::isfinite(sample)) {
      reset();
      return sample;
    }
    mutex.take();
    rawWindow[rawHead] = sample;
    rawHead = (rawHead + 1) % MEDIAN_N;
    if (rawCount < MEDIAN_N) rawCount++;

    std::array<double, MEDIAN_N> sorted = rawWindow;
    std::sort(sorted.begin(), sorted.begin() + rawCount);
    const double median = (rawCount % 2) ? sorted[rawCount / 2]
                                         : 0.5 * (sorted[rawCount / 2 - 1] + sorted[rawCount / 2]);

    medianWindow[medHead] = median;
    medHead = (medHead + 1) % AVERAGE_N;
    if (medCount < AVERAGE_N) medCount++;
    double sum = 0;
    for (int i = 0; i < medCount; i++) sum += medianWindow[i]; // unfilled slots are beyond medCount
    const double result = sum / medCount;
    mutex.give();
    return result;
  }

  void reset() {
    mutex.take();
    rawHead = rawCount = medHead = medCount = 0;
    mutex.give();
  }

private:
  mutable pros::Mutex mutex;
  std::array<double, MEDIAN_N> rawWindow{};
  std::array<double, AVERAGE_N> medianWindow{};
  int rawHead = 0, rawCount = 0, medHead = 0, medCount = 0;
};
