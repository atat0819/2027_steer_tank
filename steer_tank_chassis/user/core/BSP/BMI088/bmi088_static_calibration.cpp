#include "bmi088_static_calibration.h"
#include "bmi088_config.h"
#include <math.h>
#include <string.h>

namespace {
const uint64_t SECOND = 1000000;
const uint64_t FIT_TIME = 60 * SECOND, VALIDATION_TIME = 60 * SECOND, SETTLE_TIME = 5 * SECOND;
const float RAD = 0.017453292519943295f;
bool Finite(const float xyz[3]) {
    return isfinite(xyz[0]) && isfinite(xyz[1]) && isfinite(xyz[2]);
}
}

void Class_BMI088_StaticCalibration::Statistics::Clear() {
    Count = 0;
    memset(Mean, 0, sizeof(Mean));
    memset(M2, 0, sizeof(M2));
}
void Class_BMI088_StaticCalibration::Statistics::Add(const float xyz[3]) {
    ++Count;
    for (unsigned i = 0; i < 3; ++i) {
        const float delta = xyz[i] - Mean[i];
        Mean[i] += delta / Count;
        M2[i] += delta * (xyz[i] - Mean[i]);
    }
}

bool Class_BMI088_StaticCalibration::Start(uint64_t now, const float previous_bias[3]) {
    if (Is_Busy() || Pending_Bias || !Finite(previous_bias)) return false;
    memcpy(Previous_Bias, previous_bias, sizeof(Previous_Bias));
    State = BMI088_CAL_WAIT_TEMPERATURE;
    Phase_Start = now;
    Progress = 0;
    Drift = 0;
    Temperature_Stable = Candidate_Live = Has_Reference = false;
    Validation_Complete = false;
    Tail_Block_Validated = false;
    Guard_Time = Final_Block_Time = 0;
    Yaw_Count = 0;
    Last_Gyro = 0;
    return true;
}

void Class_BMI088_StaticCalibration::Abort(BMI088_CalibrationStatus reason) {
    if (!Is_Busy()) return;
    State = reason;
    if (Candidate_Live) {
        memcpy(Desired_Bias, Previous_Bias, sizeof(Desired_Bias));
        Pending_Bias = true;
    }
    Candidate_Live = false;
}

bool Class_BMI088_StaticCalibration::Take_Bias_Update(float bias[3]) {
    if (!Pending_Bias) return false;
    memcpy(bias, Desired_Bias, sizeof(Desired_Bias));
    Pending_Bias = false;
    return true;
}

void Class_BMI088_StaticCalibration::Poll(uint64_t now, bool temperature_ok, bool sensors_ok) {
    if (!Is_Busy()) return;
    if (!sensors_ok) { Abort(BMI088_CAL_DATA_FAILED); return; }
    if (State == BMI088_CAL_WAIT_TEMPERATURE) {
        if (now - Phase_Start > 300 * SECOND) { Abort(BMI088_CAL_TEMPERATURE_FAILED); return; }
        if (!temperature_ok) { Temperature_Stable = false; return; }
        if (!Temperature_Stable) { Stable_Start = now; Temperature_Stable = true; }
        if (now - Stable_Start >= 10 * SECOND) {
            State = BMI088_CAL_COLLECT;
            Phase_Start = Block_Start = now;
            Gyro_Total.Clear(); Gyro_Block.Clear(); Accel_Block.Clear();
        }
        return;
    }
    if (!temperature_ok) { Abort(BMI088_CAL_TEMPERATURE_FAILED); return; }
    if (State == BMI088_CAL_VALIDATE && now - Phase_Start > SETTLE_TIME + VALIDATION_TIME + 5*SECOND) {
        Abort(BMI088_CAL_DATA_FAILED); return;
    }
    const uint64_t last = Last_Gyro ? Last_Gyro : Phase_Start;
    if (now >= last && now - last > 5000) { Abort(BMI088_CAL_DATA_FAILED); return; }
    Guard_Time = now;
    if (State == BMI088_CAL_COLLECT) {
        const uint64_t value = (now - Phase_Start) * 50 / FIT_TIME;
        Progress = static_cast<uint8_t>(value < 50 ? value : 49);
    } else {
        const uint64_t elapsed = now - Phase_Start;
        const uint64_t value = elapsed > SETTLE_TIME ? (elapsed - SETTLE_TIME) * 50 / VALIDATION_TIME : 0;
        Progress = static_cast<uint8_t>(50 + (value < 50 ? value : 49));
    }
}

void Class_BMI088_StaticCalibration::Add_Accel(const float xyz[3], uint64_t timestamp) {
    const uint64_t previous = Last_Accel;
    Last_Accel = timestamp;
    if (!Sampling() || timestamp < Phase_Start) return;
    if (previous && (timestamp <= previous || timestamp - previous > 1100)) { Abort(BMI088_CAL_DATA_FAILED); return; }
    const float norm2 = xyz[0]*xyz[0] + xyz[1]*xyz[1] + xyz[2]*xyz[2];
    if (!Finite(xyz) || norm2 < 64.0f || norm2 > 144.0f) { Abort(BMI088_CAL_MOTION_FAILED); return; }
    Accel_Block.Add(xyz);
}

bool Class_BMI088_StaticCalibration::Check_Block(uint64_t now) {
    if (now - Block_Start < SECOND) return true;
    if (Gyro_Block.Count < 1900 || Accel_Block.Count < 1500) { Abort(BMI088_CAL_DATA_FAILED); return false; }
    for (unsigned i = 0; i < 3; ++i) {
        if (fabsf(Gyro_Block.Mean[i]) > RAD ||
            Gyro_Block.M2[i] / (Gyro_Block.Count - 1) > (1.5f*RAD)*(1.5f*RAD) ||
            Accel_Block.M2[i] / (Accel_Block.Count - 1) > 0.04f ||
            (Has_Reference && fabsf(Accel_Block.Mean[i] - Reference_Accel[i]) > 0.15f)) {
            Abort(BMI088_CAL_MOTION_FAILED); return false;
        }
    }
    if (!Has_Reference) {
        memcpy(Reference_Accel, Accel_Block.Mean, sizeof(Reference_Accel));
        Has_Reference = true;
    }
    Gyro_Block.Clear(); Accel_Block.Clear(); Block_Start = now;
    // Commit only after the complete trailing motion block has been checked.
    if (State == BMI088_CAL_VALIDATE && Validation_Complete) {
        Tail_Block_Validated = true;
        Final_Block_Time = now;
    }
    return true;
}

void Class_BMI088_StaticCalibration::Add_Gyro(const float xyz[3], uint64_t timestamp) {
    if (!Sampling() || timestamp < Phase_Start) return;
    if (!Finite(xyz)) { Abort(BMI088_CAL_DATA_FAILED); return; }
    if ((Last_Gyro && (timestamp <= Last_Gyro || timestamp - Last_Gyro > 900)) ||
        (timestamp > Last_Accel ? timestamp - Last_Accel : Last_Accel - timestamp) > 5000) {
        Abort(BMI088_CAL_DATA_FAILED); return;
    }
    for (unsigned i = 0; i < 3; ++i)
        if (fabsf(xyz[i]) > 10.0f*RAD) { Abort(BMI088_CAL_MOTION_FAILED); return; }
    Last_Gyro = timestamp;
    Gyro_Block.Add(xyz);
    Gyro_Total.Add(xyz);
    if (!Check_Block(timestamp)) return;
    if (State == BMI088_CAL_COLLECT && timestamp - Phase_Start >= FIT_TIME) {
        if (Gyro_Total.Count < 114000) { Abort(BMI088_CAL_DATA_FAILED); return; }
        memcpy(Desired_Bias, Gyro_Total.Mean, sizeof(Desired_Bias));
        Pending_Bias = Candidate_Live = true;
        State = BMI088_CAL_VALIDATE;
        Phase_Start = timestamp;
        Gyro_Total.Clear();
        Yaw_Count = 0;
        Progress = 50;
    }
}

void Class_BMI088_StaticCalibration::Add_Yaw(float yaw_rad, uint64_t timestamp) {
    if (State != BMI088_CAL_VALIDATE || timestamp < Phase_Start + SETTLE_TIME) return;
    if (!isfinite(yaw_rad)) { Abort(BMI088_CAL_DATA_FAILED); return; }
    const bool commit = Tail_Block_Validated && timestamp >= Final_Block_Time &&
        timestamp - Final_Block_Time <= 2000 && Guard_Time == timestamp;
    if (Yaw_Count && (timestamp <= Yaw_Last_Time || (timestamp < Yaw_Last_Time + 10000 && !commit))) return;
    if (!Yaw_Count) {
        Yaw_Start = timestamp;
        Yaw_Previous = yaw_rad;
        Yaw_Unwrapped = Yaw_Min = Yaw_Max = Mean_Time = Mean_Yaw = Sum_TT = Sum_TY = 0;
    } else {
        float delta = yaw_rad - Yaw_Previous;
        const float pi = 3.14159265358979323846f;
        if (delta > pi) delta -= 2*pi;
        if (delta < -pi) delta += 2*pi;
        Yaw_Unwrapped += delta;
        Yaw_Previous = yaw_rad;
    }
    Yaw_Last_Time = timestamp;
    const float time = (timestamp - Yaw_Start) * 1e-6f;
    ++Yaw_Count;
    const float dt = time - Mean_Time, dy = Yaw_Unwrapped - Mean_Yaw;
    Mean_Time += dt / Yaw_Count;
    Mean_Yaw += dy / Yaw_Count;
    Sum_TT += dt * (time - Mean_Time);
    Sum_TY += dt * (Yaw_Unwrapped - Mean_Yaw);
    if (Yaw_Unwrapped < Yaw_Min) Yaw_Min = Yaw_Unwrapped;
    if (Yaw_Unwrapped > Yaw_Max) Yaw_Max = Yaw_Unwrapped;
    if (time > 0 && Sum_TT > 0) {
        const float slope = fabsf(Sum_TY / Sum_TT) / RAD * 60;
        const float range = (Yaw_Max - Yaw_Min) / RAD / time * 60;
        Drift = slope > range ? slope : range;
    }
    if (timestamp - Yaw_Start < VALIDATION_TIME) return;
    if (Yaw_Count < 5000 || Gyro_Total.Count < 114000) { Abort(BMI088_CAL_DATA_FAILED); return; }
    if (!isfinite(Drift) || Drift > BMI088_CALIBRATION_MAX_DRIFT_DEG_MIN) { Abort(BMI088_CAL_DRIFT_FAILED); return; }
    Validation_Complete = true;
    if (commit) {
        State = BMI088_CAL_SUCCESS;
        Candidate_Live = false;
        Progress = 100;
    }
}
