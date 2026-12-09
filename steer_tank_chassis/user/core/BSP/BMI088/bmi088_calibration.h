#ifndef BMI088_CALIBRATION_H
#define BMI088_CALIBRATION_H

// This board's stationary gyro mean from bmi数据14.csv + bmi数据15.csv.
// 96169 unique I20 observations, measured at 49.75..50.25 C.
// Raw CSV gyro channels are deg/s; these values are rad/s.
// No accelerometer transform: one stationary orientation cannot identify its calibration.
#ifndef BMI088_USE_BOARD_GYRO_CALIBRATION
#define BMI088_USE_BOARD_GYRO_CALIBRATION 1
#endif

#if BMI088_USE_BOARD_GYRO_CALIBRATION
namespace BMI088_Calibration
{
// Bias to SUBTRACT once at the EKF input: corrected = measured - Gyro_Bias.
static const float Gyro_Bias[3] = {
    -0.005520834472721704f,
    -0.005564898853467652f,
    -0.0003097906012880919f
};
}
#endif

#endif
