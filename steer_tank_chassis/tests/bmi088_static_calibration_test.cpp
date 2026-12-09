#include "BSP/BMI088/bmi088_static_calibration.h"
#include <cassert>
#include <cmath>
#include <cstdio>

static const float initial[3] = {-0.005f, -0.006f, -0.0001f};
static const float measured[3] = {-0.0052f, -0.0057f, -0.0002f};
static const float gravity[3] = {0, 0, 9.80665f};
static const float rad = 0.017453292519943295f;

static void near(float a, float b, float eps = 1e-7f) { assert(std::fabs(a-b) <= eps); }

static void warm(Class_BMI088_StaticCalibration &c)
{
    assert(c.Start(1000, initial));
    c.Poll(1000, true, true);
    c.Poll(10001000, true, true);
    assert(c.Get_State() == BMI088_CAL_COLLECT);
}

static void run(Class_BMI088_StaticCalibration &c, float drift, bool expect_success, bool fail_commit = false)
{
    warm(c);
    float update[3];
    bool candidate = false;
    const uint64_t start = 10001000;
    uint64_t next_accel = start;
    for (uint64_t t = start; t <= start + 130000000 && c.Is_Busy(); t += 500)
    {
        while (next_accel <= t)
        {
            c.Add_Accel(gravity, next_accel);
            next_accel += 625;
        }
        c.Add_Gyro(measured, t);
        if (c.Take_Bias_Update(update))
        {
            candidate = true;
            for (unsigned i=0;i<3;++i) near(update[i], measured[i]);
        }
        c.Poll(t, true, !fail_commit || t < start + 126000000);
        // A genuine EKF observation, crossing +180 degrees during validation.
        const float yaw = std::remainder((179.99f + drift * float(t-start)*1e-6f/60.0f)*rad, 2.0f*3.14159265358979323846f);
        c.Add_Yaw(yaw, t);
    }
    assert(candidate);
    if (expect_success)
    {
        assert(c.Get_State() == BMI088_CAL_SUCCESS);
        assert(c.Get_Progress() == 100);
        assert(c.Get_Drift_Deg_Min() < 0.1f);
        assert(!c.Take_Bias_Update(update));
    }
    else
    {
        assert(c.Get_State() == (fail_commit ? BMI088_CAL_DATA_FAILED : BMI088_CAL_DRIFT_FAILED));
        assert(c.Take_Bias_Update(update));
        for (unsigned i=0;i<3;++i) near(update[i], initial[i]);
    }
}

int main()
{
    Class_BMI088_StaticCalibration pass;
    run(pass, 0.05f, true);
    Class_BMI088_StaticCalibration reject;
    run(reject, 0.15f, false);
    Class_BMI088_StaticCalibration fault_at_commit;
    run(fault_at_commit, 0.05f, false, true);
    Class_BMI088_StaticCalibration cancel;
    warm(cancel);
    assert(!cancel.Start(10002000, initial)); // Repeated C does not restart a running fit.
    cancel.Abort(BMI088_CAL_CANCELLED);
    assert(cancel.Get_State() == BMI088_CAL_CANCELLED);

    Class_BMI088_StaticCalibration bad_temperature;
    warm(bad_temperature);
    bad_temperature.Poll(10002000, false, true);
    assert(bad_temperature.Get_State() == BMI088_CAL_TEMPERATURE_FAILED);
    Class_BMI088_StaticCalibration bad_sensor;
    warm(bad_sensor);
    bad_sensor.Poll(10002000, true, false);
    assert(bad_sensor.Get_State() == BMI088_CAL_DATA_FAILED);

    Class_BMI088_StaticCalibration moving;
    warm(moving);
    const float fast[3] = {20.0f*rad, 0, 0};
    moving.Add_Accel(gravity, 10002000);
    moving.Add_Gyro(fast, 10002000);
    assert(moving.Get_State() == BMI088_CAL_MOTION_FAILED);

    Class_BMI088_StaticCalibration gap;
    warm(gap);
    gap.Add_Accel(gravity, 10002000);
    gap.Add_Gyro(measured, 10002000);
    gap.Add_Accel(gravity, 10012000);
    gap.Add_Gyro(measured, 10012000);
    assert(gap.Get_State() == BMI088_CAL_DATA_FAILED);
    Class_BMI088_StaticCalibration single_lost_sample;
    warm(single_lost_sample);
    single_lost_sample.Add_Accel(gravity, 10001000);
    single_lost_sample.Add_Gyro(measured, 10001000);
    single_lost_sample.Add_Accel(gravity, 10002000);
    single_lost_sample.Add_Gyro(measured, 10002000); // One missing 500 us frame.
    assert(single_lost_sample.Get_State() == BMI088_CAL_DATA_FAILED);

    // A realistic 501 us period leaves a partial block at the 60 s deadline.
    // Motion in that trailing block must be checked before accepting a candidate.
    Class_BMI088_StaticCalibration trailing_motion;
    warm(trailing_motion);
    const uint64_t start = 10001000;
    uint64_t next_accel = start;
    float update[3];
    for (uint64_t t=start; t<=start+130000000 && trailing_motion.Is_Busy(); t+=501)
    {
        while (next_accel<=t)
        {
            const float accel[3] = {next_accel-start>=124600000 ? 1.0f : 0.0f, 0, 9.80665f};
            trailing_motion.Add_Accel(accel,next_accel);
            next_accel+=625;
        }
        trailing_motion.Add_Gyro(measured,t);
        trailing_motion.Take_Bias_Update(update);
        trailing_motion.Poll(t,true,true);
        trailing_motion.Add_Yaw(0,t);
    }
    assert(trailing_motion.Get_State()==BMI088_CAL_MOTION_FAILED);
    assert(!trailing_motion.Take_Bias_Update(update)); // Loop already applied the rollback.
    for (unsigned i=0;i<3;++i) near(update[i],initial[i]);
    std::puts("PASS full-rate fit, held-out drift, wrap, cancel, temperature, motion and gaps");
}
