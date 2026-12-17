#include "BSP/BMI088/bsp_bmi088.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

static void Check(bool ok, const char *message)
{
    if (!ok) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); }
}

static void Near(float actual, float expected, float tolerance, const char *message)
{
    if (!std::isfinite(actual) || std::fabs(actual - expected) > tolerance)
    {
        std::fprintf(stderr, "FAIL: %s (got %.9g, expected %.9g)\n", message, actual, expected);
        std::exit(1);
    }
}

static void Healthy(const Class_BMI088 &imu)
{
    const auto &q = imu.EKF_Quaternion.Vector_X;
    const auto &p = imu.EKF_Quaternion.Matrix_P;
    Near(q.Get_Modulus(), 1.0f, 2e-6f, "posterior quaternion unit length");
    for (int i = 0; i < 4; ++i)
    {
        float radial = 0;
        for (int j = 0; j < 4; ++j)
        {
            Check(std::isfinite(p[i][j]), "finite covariance");
            Near(p[i][j], p[j][i], 2e-6f, "symmetric covariance");
            radial += p[i][j] * q[j][0];
        }
        Near(radial, 0, 2e-6f, "covariance lies in quaternion tangent space");
        Check(p[i][i] >= -2e-6f, "nonnegative covariance diagonal");
    }
    for (int k = 0; k < 16; ++k)
    {
        float form = 0;
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j)
                form += ((k >> i) & 1 ? 1.0f : -1.0f) * p[i][j] * ((k >> j) & 1 ? 1.0f : -1.0f);
        Check(form >= -4e-6f, "covariance quadratic forms nonnegative");
    }
}

static const float level[3] = {0, 0, 9.80665f};
static const float zero[3] = {0, 0, 0};

static void Initialization()
{
    Class_BMI088 imu;
    imu.Init();
    Check(!imu.Is_Ready(), "reset waits for acceleration");
    Check(imu.Push_Accel(level, 1234567), "accept first acceleration");
    Check(imu.Is_Ready(), "first acceleration initializes tilt");
    Check(imu.Get_State_Timestamp() == 1234567, "state starts at acquisition timestamp");
    imu.Update_Output(1234567);
    auto e = imu.Get_Euler_Angle();
    for (int i = 0; i < 3; ++i) Near(e[i][0], 0, 1e-6f, "level attitude");
    Near(imu.Get_Accel_Body()[2][0], 0, 1e-5f, "gravity removed in SI units");
    Near(imu.Get_Original_Accel()[2][0], level[2], 1e-6f, "neutral calibration");
    Healthy(imu);

    const float pitch = 0.35f, roll = -0.5f;
    const float tilted[3] = {-9.80665f * std::sin(pitch),
        9.80665f * std::cos(pitch) * std::sin(roll),
        9.80665f * std::cos(pitch) * std::cos(roll)};
    imu.Init();
    Check(imu.Push_Accel(tilted, 0), "zero timestamp valid");
    imu.Update_Output(0);
    e = imu.Get_Euler_Angle();
    Near(e[0][0], 0, 2e-6f, "initial yaw zero");
    Near(e[1][0], pitch, 2e-6f, "tilted pitch");
    Near(e[2][0], roll, 2e-6f, "tilted roll");
    Healthy(imu);
    std::puts("PASS initialization and SI units");
}

static void RotationAndTiming(uint64_t gyro_period, uint64_t accel_period)
{
    Class_BMI088 imu;
    imu.Init();
    imu.Push_Accel(level, 1000000);
    const float gyro[3] = {0, 0, 1.0f};
    uint64_t next_accel = 1000000 + accel_period;
    for (uint64_t t = 1000000 + gyro_period; t <= 2000000; t += gyro_period)
    {
        while (next_accel <= t)
        {
            Check(imu.Push_Accel(level, next_accel), "asynchronous accel accepted");
            next_accel += accel_period;
        }
        Check(imu.Push_Gyro(gyro, t), "asynchronous gyro accepted");
        Check(imu.Get_State_Timestamp() == t, "prediction ends at gyro timestamp");
        imu.Update_Output(t);
        Healthy(imu);
    }
    Near(imu.Get_Euler_Angle()[0][0], 1, 3e-5f, "constant rotation integral");
    Near(imu.Get_Gyro_Body()[2][0], 1, 1e-6f, "rad/s gyro has no author's bias");
    Check(imu.Get_Dropped_Sample_Count() == 0, "ideal event schedule loses no samples");

    // A same-time accel can complete after the gyro DMA transfer.
    const auto prior = imu.EKF_Quaternion.Matrix_P;
    const float nudge[3] = {0.3f, 0, 9.8f};
    Check(imu.Push_Accel(nudge, 2000625), "future accel retained");
    Check(imu.Get_State_Timestamp() == 2000000, "accel waits for covering gyro");
    Check(imu.Push_Gyro(gyro, 2000500), "gyro before pending accel");
    Check(imu.Push_Gyro(gyro, 2000625), "gyro covers pending accel");
    Check(imu.Push_Gyro(gyro, 2001000), "next gyro");
    Check(imu.Push_Accel(nudge, 2001000), "same-time accel after gyro accepted");
    Check(imu.EKF_Quaternion.Matrix_P[1][1] < prior[1][1], "same-time measurement updates covariance");
    Healthy(imu);
    std::printf("PASS %uHz/%uHz timing and constant rotation\n",
        static_cast<unsigned>(1000000 / gyro_period), static_cast<unsigned>(1000000 / accel_period));
}

static void StaleGapInvalid()
{
    Class_BMI088 imu;
    imu.Init();
    const float nan[3] = {std::numeric_limits<float>::quiet_NaN(), 0, 9.8f};
    const float inf[3] = {0, std::numeric_limits<float>::infinity(), 0};
    Check(!imu.Push_Accel(zero, 100), "zero acceleration rejected");
    Check(!imu.Push_Accel(nan, 100), "NaN acceleration rejected");
    Check(!imu.Push_Gyro(inf, 100), "infinite gyro rejected");
    Check(!imu.Is_Ready(), "invalid samples never initialize");
    imu.Push_Accel(level, 1000000);
    const float gyro[3] = {0, 0, 1};
    imu.Push_Gyro(gyro, 1000500);
    const auto state = imu.EKF_Quaternion.Vector_X;
    Check(!imu.Push_Gyro(gyro, 1000400), "out-of-order gyro rejected");
    Check(!imu.Push_Gyro(gyro, 1000500), "duplicate gyro rejected");
    Check(!imu.Push_Accel(level, 999999), "out-of-order acceleration rejected");
    Check(!imu.Push_Accel(level, 1000250), "accel older than committed state rejected");
    Check(imu.Is_Ready(), "stale samples cannot reset filter through unsigned underflow");
    for (int i = 0; i < 4; ++i) Near(imu.EKF_Quaternion.Vector_X[i][0], state[i][0], 0, "stale state unchanged");
    imu.Update_Output(1000000); // Earlier than the committed state: no subtraction underflow.
    auto held = imu.Get_Quaternion();
    imu.Update_Output(9000000);
    auto late = imu.Get_Quaternion();
    for (int i = 0; i < 4; ++i) Near(late.Data[i], held.Data[i], 1e-7f, "stale output holds committed attitude");

    const float tilt[3] = {-4.903325f, 0, 8.492808f};
    Check(imu.Push_Accel(tilt, 1300000), "fresh accel after gap");
    Check(imu.Push_Gyro(zero, 1300500), "gyro gap recovers from fresh accel");
    Check(imu.Is_Ready(), "gap recovery ready");
    imu.Update_Output(1300500);
    Near(imu.Get_Euler_Angle()[1][0], PI / 6, 3e-6f, "gap resets tilt");
    Near(imu.Get_Euler_Angle()[0][0], 0, 3e-6f, "gap resets unobservable yaw");
    Check(imu.Push_Gyro(zero, 1600500), "gap sample accepted even without recent acceleration");
    Check(!imu.Is_Ready(), "gap without fresh accel waits for initialization");
    Check(imu.Push_Accel(level, 1600600), "next acceleration initializes");
    Check(imu.Get_State_Timestamp() == 1600600, "recovery uses accel timestamp");
    Healthy(imu);
    std::puts("PASS stale timestamps, invalid data and gap recovery");
}

static void CorrectionAndCovariance()
{
    Class_BMI088 imu;
    imu.Init();
    imu.Push_Accel(level, 1000000);
    const float tilt[3] = {-2.4f, 1.1f, 9.44f};
    for (uint64_t t = 1000500; t <= 1200000; t += 500)
    {
        imu.Push_Accel(tilt, t);
        imu.Push_Gyro(zero, t);
        Healthy(imu);
    }
    imu.Update_Output(1200000);
    Check(imu.Get_Euler_Angle()[1][0] > 0.15f, "accelerometer corrections move tilt");

    // Independently differentiate donor prediction model: covariance must use
    // the derivative of its normalized quaternion, including radial projection.
    auto &ekf = imu.EKF_Quaternion;
    const float rate_data[3] = {1.2f, -0.7f, 0.8f};
    const Class_Matrix_f32<3, 1> rate(rate_data);
    const float dt = 0.01f, eps = 0.0002f;
    auto jac = ekf.Function_Jacobian_F_X(ekf.Vector_X, rate, dt);
    for (int j = 0; j < 4; ++j)
    {
        auto plus = ekf.Vector_X, minus = plus;
        plus[j][0] += eps; minus[j][0] -= eps;
        auto xp = ekf.Function_F(plus, rate, dt), xm = ekf.Function_F(minus, rate, dt);
        for (int i = 0; i < 4; ++i)
            Near(jac[i][j], (xp[i][0] - xm[i][0]) / (2 * eps), 0.0005f, "normalized prediction Jacobian");
    }

    auto noise_jac = ekf.Function_Jacobian_F_W(ekf.Vector_X, rate, dt);
    for (int j = 0; j < 3; ++j)
    {
        auto plus = rate, minus = plus;
        plus[j][0] += 0.01f; minus[j][0] -= 0.01f;
        auto xp = ekf.Function_F(ekf.Vector_X, plus, dt), xm = ekf.Function_F(ekf.Vector_X, minus, dt);
        for (int i = 0; i < 4; ++i)
            Near(noise_jac[i][j], (xp[i][0] - xm[i][0]) / 0.02f, 1e-5f, "normalized process-noise Jacobian");
    }

    auto predicted_accel = ekf.Function_H(ekf.Vector_X, 0);
    float reversed[3];
    for (int i = 0; i < 3; ++i) reversed[i] = -9.80665f * predicted_accel[i][0];
    const auto before_outlier = ekf.Vector_X;
    Check(imu.Push_Accel(reversed, 1200001), "acceleration outlier accepted as a sample");
    imu.Push_Gyro(zero, 1200001);
    Check(imu.Get_Accel_Chi_Square_Loss() > 5, "chi-square gate rejects acceleration outlier");
    for (int i = 0; i < 4; ++i) Near(ekf.Vector_X[i][0], before_outlier[i][0], 2e-6f, "outlier leaves attitude unchanged");

    // An unusable innovation inverse must skip the correction, rather than
    // relying on donor Matrix::Get_Inverse's identity fallback.
    ekf.Matrix_P = Namespace_ALG_Matrix::Zero<4, 4>();
    ekf.Matrix_R = Namespace_ALG_Matrix::Zero<3, 3>();
    ekf.Matrix_Q = Namespace_ALG_Matrix::Zero<3, 3>();
    const auto before = ekf.Vector_X;
    Check(imu.Push_Accel(level, 1200002), "sample for singular innovation");
    Check(imu.Push_Gyro(zero, 1200002), "predict with singular covariance");
    Check(imu.Get_Accel_Chi_Square_Loss() > 5.0f, "singular innovation fails the gate");
    for (int i = 0; i < 4; ++i) Near(ekf.Vector_X[i][0], before[i][0], 2e-6f, "singular innovation leaves attitude unchanged");
    Healthy(imu);
    std::puts("PASS correction normalization, covariance and degenerate inverse");
}

static void PendingStorageAndSplit()
{
    Class_BMI088 imu;
    imu.Init();
    imu.Push_Accel(level, 0);
    const float gyro[3] = {0, 0, 10};
    imu.Push_Accel(level, 10000);
    imu.Push_Gyro(gyro, 20000);
    imu.Update_Output(20000);
    Near(imu.Get_Euler_Angle()[0][0], 4 * std::atan(0.05f), 1e-6f, "prediction splits at accel acquisition time");

    imu.Init();
    imu.Push_Accel(level, 0);
    for (uint64_t t = 1; t <= 20; ++t) Check(imu.Push_Accel(level, t * 500), "pending burst accepted");
    Check(imu.Get_Dropped_Sample_Count() == 12, "bounded pending FIFO counts overrun");
    Check(imu.Push_Gyro(zero, 10500), "consume bounded FIFO");
    Healthy(imu);
    const auto count = imu.Get_Dropped_Sample_Count();
    Check(!imu.Push_Gyro(zero, 10500), "count duplicate");
    Check(imu.Get_Dropped_Sample_Count() == count + 1, "rejection count increments once");
    imu.Init();
    Check(!imu.Is_Ready() && imu.Get_Dropped_Sample_Count() == 0 && imu.Get_State_Timestamp() == 0,
        "reset clears stream state");
    std::puts("PASS bounded pending storage and split prediction");
}

static void MixedAxisRotation(uint64_t gyro_period, uint64_t accel_period)
{
    Class_BMI088 imu;
    imu.Init();
    imu.Push_Accel(level, 0);
    const float gyro[3] = {1.3f, -0.8f, 0.6f};
    const float speed = std::sqrt(gyro[0] * gyro[0] + gyro[1] * gyro[1] + gyro[2] * gyro[2]);
    uint64_t accel_time = accel_period;
    for (uint64_t t = gyro_period; t <= 10000000; t += gyro_period)
    {
        while (accel_time <= t)
        {
            const float angle = speed * static_cast<float>(accel_time) * 0.5e-6f;
            const float w = std::cos(angle), s = std::sin(angle) / speed;
            const float x = gyro[0] * s, y = gyro[1] * s, z = gyro[2] * s;
            const float accel[3] = {9.80665f * 2 * (x * z - w * y),
                9.80665f * 2 * (y * z + w * x), 9.80665f * (w * w - x * x - y * y + z * z)};
            Check(imu.Push_Accel(accel, accel_time), "mixed-axis acceleration accepted");
            accel_time += accel_period;
        }
        Check(imu.Push_Gyro(gyro, t), "mixed-axis gyro accepted");
        if (t % 50000 == 0) Healthy(imu);
    }
    imu.Update_Output(10000000);
    auto q = imu.Get_Quaternion();
    const float angle = speed * 5.0f;
    float dot = q.Data[0] * std::cos(angle);
    for (int i = 0; i < 3; ++i) dot += q.Data[i + 1] * gyro[i] * std::sin(angle) / speed;
    Check(std::fabs(dot) > 0.99999f, "mixed-axis orientation follows analytic rotation");
    Check(imu.Get_Dropped_Sample_Count() == 0, "mixed-axis schedule loses no samples");
    std::printf("PASS %uHz/%uHz ten-second mixed-axis rotation and covariance stability\n",
        static_cast<unsigned>(1000000 / gyro_period), static_cast<unsigned>(1000000 / accel_period));
}

static void YawDecoupledAndImpactGate()
{
    Class_BMI088 imu;
    imu.Init();
    imu.Push_Accel(level, 0);

    // High-g impact must be rejected by the magnitude gate without changing attitude.
    const float impact[3] = {20.0f, 30.0f, 120.0f};
    const auto before_impact = imu.Get_Quaternion();
    Check(imu.Push_Accel(impact, 625), "impact sample accepted for gating");
    Check(imu.Push_Gyro(zero, 1000), "gyro steps across impact");
    Check(imu.Get_Accel_Chi_Square_Loss() > 5.0f, "magnitude gate rejects high-g impact");
    for (int i = 0; i < 4; ++i)
        Near(imu.Get_Quaternion().Data[i], before_impact.Data[i], 1e-6f, "impact leaves attitude unchanged");

    // Pure single-axis tilted accel disturbances on a stationary board must
    // produce near-zero Yaw drift (no covariance cross-coupling).
    uint64_t next_accel = 1250;
    for (uint64_t t = 1500; t <= 1000000; t += 500)
    {
        while (next_accel <= t)
        {
            const float lat_x = ((next_accel / 625) % 2 == 0) ? 0.6f : -0.6f;
            const float disturbed[3] = {lat_x, 0.0f, 9.80665f};
            imu.Push_Accel(disturbed, next_accel);
            next_accel += 625;
        }
        imu.Push_Gyro(zero, t);
    }
    imu.Update_Output(1000000);
    Near(imu.Get_Euler_Angle()[0][0], 0.0f, 1e-5f, "single-axis accel disturbance produces zero Yaw drift");

    // 2D asymmetric tilted lateral accel disturbances keep Yaw coupling tiny (< 0.005 rad).
    for (uint64_t t = 1000500; t <= 2000000; t += 500)
    {
        while (next_accel <= t)
        {
            const float lat_x = ((next_accel / 625) % 2 == 0) ? 3.5f : -2.5f;
            const float lat_y = ((next_accel / 625) % 3 == 0) ? -2.2f : 2.8f;
            const float disturbed[3] = {lat_x, lat_y, 9.80665f};
            imu.Push_Accel(disturbed, next_accel);
            next_accel += 625;
        }
        imu.Push_Gyro(zero, t);
    }
    imu.Update_Output(2000000);
    Near(imu.Get_Euler_Angle()[0][0], 0.0f, 0.005f, "2D tilted accel disturbances stay bounded in Yaw");
    Healthy(imu);

    // High angular rate + 20 deg wrong-direction 1g accel must inflate R and keep tilt stable.
    const float fast_spin[3] = {0.0f, 0.0f, 5.0f};
    const float wrong_dir_1g[3] = {9.80665f * std::sin(0.35f), 0.0f, 9.80665f * std::cos(0.35f)};
    for (uint64_t t = 2000500; t <= 2250000; t += 500)
    {
        while (next_accel <= t)
        {
            imu.Push_Accel(wrong_dir_1g, next_accel);
            next_accel += 625;
        }
        imu.Push_Gyro(fast_spin, t);
    }
    imu.Update_Output(2250000);
    Check(std::fabs(imu.Get_Euler_Angle()[1][0]) < 0.015f, "high angular rate suppresses 1g centripetal tilt pull");
    Healthy(imu);
    std::puts("PASS Yaw-decoupled accel update and high-g impact gate");
}

static void NegativeAxisAngle()
{
    const Class_Quaternion_f32 q(std::cos(PI / 8), -std::sin(PI / 8), 0, 0);
    const auto axis_angle = q.Get_Axis_Angle();
    Near(axis_angle[3][0], PI / 4, 1e-6f, "negative-X rotation angle");
    const float sin_half_angle = std::sin(axis_angle[3][0] * 0.5f);
    Near(std::cos(axis_angle[3][0] * 0.5f), q.Data[0], 1e-6f, "axis-angle reconstruction scalar");
    for (int i = 0; i < 3; ++i)
        Near(axis_angle[i][0] * sin_half_angle, q.Data[i + 1], 1e-6f,
            "negative-X axis-angle reconstructs original quaternion");
    std::puts("PASS negative-X axis-angle reconstruction");
}

int main()
{
    NegativeAxisAngle();
    Initialization();
    RotationAndTiming(1000, 1250);
    RotationAndTiming(500, 625);
    StaleGapInvalid();
    CorrectionAndCovariance();
    PendingStorageAndSplit();
    MixedAxisRotation(1000, 1250);
    MixedAxisRotation(500, 625);
    YawDecoupledAndImpactGate();
    std::puts("All BMI088 portable EKF tests passed.");
}
