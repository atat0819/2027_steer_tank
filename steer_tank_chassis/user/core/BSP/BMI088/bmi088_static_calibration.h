#ifndef BMI088_STATIC_CALIBRATION_H
#define BMI088_STATIC_CALIBRATION_H

#include <stdint.h>

typedef enum {
    BMI088_CAL_IDLE = 0,
    BMI088_CAL_WAIT_TEMPERATURE = 1,
    BMI088_CAL_COLLECT = 2,
    BMI088_CAL_VALIDATE = 3,
    BMI088_CAL_SUCCESS = 4,
    BMI088_CAL_CANCELLED = 5,
    BMI088_CAL_MOTION_FAILED = 6,
    BMI088_CAL_TEMPERATURE_FAILED = 7,
    BMI088_CAL_DATA_FAILED = 8,
    BMI088_CAL_DRIFT_FAILED = 9
} BMI088_CalibrationStatus;

#ifdef __cplusplus
class Class_BMI088_StaticCalibration {
public:
    bool Start(uint64_t now, const float previous_bias[3]);
    void Poll(uint64_t now, bool temperature_ok, bool sensors_ok);
    void Add_Accel(const float xyz[3], uint64_t timestamp);
    void Add_Gyro(const float xyz[3], uint64_t timestamp);
    void Add_Yaw(float yaw_rad, uint64_t timestamp);
    void Abort(BMI088_CalibrationStatus reason);
    bool Take_Bias_Update(float bias[3]);
    bool Is_Busy() const { return State >= BMI088_CAL_WAIT_TEMPERATURE && State <= BMI088_CAL_VALIDATE; }
    BMI088_CalibrationStatus Get_State() const { return State; }
    uint8_t Get_Progress() const { return Progress; }
    float Get_Drift_Deg_Min() const { return Drift; }

private:
    struct Statistics {
        uint32_t Count = 0;
        float Mean[3] = {}, M2[3] = {};
        void Clear();
        void Add(const float xyz[3]);
    } Gyro_Total, Gyro_Block, Accel_Block;
    BMI088_CalibrationStatus State = BMI088_CAL_IDLE;
    uint8_t Progress = 0;
    float Drift = 0, Previous_Bias[3] = {}, Desired_Bias[3] = {}, Reference_Accel[3] = {};
    bool Pending_Bias = false, Candidate_Live = false, Has_Reference = false, Temperature_Stable = false;
    bool Validation_Complete = false;
    bool Tail_Block_Validated = false;
    uint64_t Phase_Start = 0, Stable_Start = 0, Block_Start = 0, Last_Gyro = 0, Last_Accel = 0;
    uint64_t Yaw_Start = 0, Yaw_Last_Time = 0;
    uint64_t Guard_Time = 0, Final_Block_Time = 0;
    uint32_t Yaw_Count = 0;
    float Yaw_Previous = 0, Yaw_Unwrapped = 0, Yaw_Min = 0, Yaw_Max = 0;
    float Mean_Time = 0, Mean_Yaw = 0, Sum_TT = 0, Sum_TY = 0;
    bool Sampling() const { return State == BMI088_CAL_COLLECT || State == BMI088_CAL_VALIDATE; }
    bool Check_Block(uint64_t now);
};
#endif
#endif
