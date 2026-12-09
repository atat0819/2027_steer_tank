#include "BSP/BMI088/bsp_bmi088.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>

static void Near(float actual, float expected, float tolerance, const char *message)
{
    if (!std::isfinite(actual) || std::fabs(actual - expected) > tolerance)
    {
        std::fprintf(stderr, "FAIL: %s: got %.9g, expected %.9g\n", message, actual, expected);
        std::exit(1);
    }
}

// Independent fixture: pooled unique I20 means from the user's CSV14 and CSV15,
// expressed in its original deg/s units (not read back from the firmware constants).
static const float DEG_TO_RAD = 0.017453292519943295f;
static const float resting[3] = {
    -0.3163205146772869f * DEG_TO_RAD,
    -0.3188452177208872f * DEG_TO_RAD,
    -0.01774969398662771f * DEG_TO_RAD
};
static const float level[3] = {0, 0, 9.80665f};

int main()
{
    Class_BMI088 imu;
    imu.Init();
    assert(imu.Push_Accel(level, 1000000));
    assert(imu.Push_Gyro(resting, 1000000));
    for (unsigned i = 0; i < 3; ++i)
        Near(imu.Get_Original_Gyro()[i][0], 0, 2e-9f, "measured stationary mean cancels");

    assert(!imu.Push_Gyro(resting, 1000000));
    assert(imu.Push_Gyro(resting, 1000500));
    for (unsigned i = 0; i < 3; ++i)
        Near(imu.Get_Original_Gyro()[i][0], 0, 2e-9f, "bias applies once to each new sample");

    const float tilted[3] = {-0.8f, 1.2f, 9.6f};
    imu.Init();
    assert(imu.Push_Accel(tilted, 1000000));
    for (unsigned i = 0; i < 3; ++i)
        Near(imu.Get_Original_Accel()[i][0], tilted[i], 1e-7f, "no foreign accel transformation");
    const auto tilt = imu.Get_Euler_Angle();
    const float norm = std::sqrt(tilted[0]*tilted[0] + tilted[1]*tilted[1] + tilted[2]*tilted[2]);
    Near(tilt[1][0], std::asin(-tilted[0]/norm), 2e-6f, "pitch follows measured gravity");
    Near(tilt[2][0], std::atan2(tilted[1],tilted[2]), 2e-6f, "roll follows measured gravity");

    // At 2000/1600 Hz, a constant measured bias must not rotate a stationary board.
    imu.Init();
    assert(imu.Push_Accel(level, 1000000));
    uint64_t next_accel = 1000625;
    for (uint64_t time = 1000500; time <= 11000000; time += 500)
    {
        while (next_accel <= time)
        {
            assert(imu.Push_Accel(level, next_accel));
            next_accel += 625;
        }
        assert(imu.Push_Gyro(resting, time));
    }
    imu.Update_Output(11000000);
    for (unsigned i = 0; i < 3; ++i)
        Near(imu.Get_Euler_Angle()[i][0], 0, 2e-6f, "ten-second stationary biased input holds attitude");
    assert(imu.Get_Dropped_Sample_Count() == 0);

    // A real rotation plus the same bias must keep the rotation's sign and scale.
    imu.Init();
    assert(imu.Push_Accel(level, 1000000));
    const float rotating[3] = {resting[0], resting[1], resting[2] + 0.25f};
    next_accel = 1000625;
    for (uint64_t time = 1000500; time <= 2000000; time += 500)
    {
        while (next_accel <= time)
        {
            assert(imu.Push_Accel(level, next_accel));
            next_accel += 625;
        }
        assert(imu.Push_Gyro(rotating, time));
    }
    imu.Update_Output(2000000);
    Near(imu.Get_Euler_Angle()[0][0], 0.25f, 3e-5f, "known one-second rotation survives bias removal");
    const float zero[3] = {0, 0, 0};
    assert(!imu.Push_Accel(zero, 2000500));
    auto before_bias_change = imu.Get_Quaternion();
    const float next_bias[3] = {resting[0] + 0.001f, resting[1], resting[2]};
    assert(imu.Set_Gyro_Bias(next_bias));
    for (unsigned i=0; i<4; ++i)
        Near(imu.Get_Quaternion()[i], before_bias_change[i], 1e-7f, "RAM bias change preserves attitude");
    Near(imu.Get_Original_Gyro()[0][0], -0.001f, 2e-9f, "held gyro updates once when bias changes");
    imu.Init();
    for (unsigned i=0; i<3; ++i)
        Near(imu.Get_Gyro_Bias()[i][0], next_bias[i], 1e-9f, "sensor reinit retains accepted RAM bias");
    assert(imu.Push_Gyro(next_bias, 0));
    for (unsigned i=0; i<3; ++i)
        Near(imu.Get_Original_Gyro()[i][0], 0, 1e-9f, "new RAM bias applies after reinit");
    const float invalid_bias[3] = {NAN, 0, 0};
    assert(!imu.Set_Gyro_Bias(invalid_bias));
    std::puts("PASS board gyro bias, neutral accel, single application and biased rotation");
}
