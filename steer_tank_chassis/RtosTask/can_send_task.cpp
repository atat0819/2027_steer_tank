#include "can_send_task.hpp"
#include "main.h"
#include "watchdog_heartbeat.h"
#include "remote_task.hpp"
#include "gantry_task.hpp"
#include "transfer_image_task.hpp"
#include "FreeRTOS.h"
#include "queue.h"
#include "cmsis_os.h"
#include "Alg/PID/pid.hpp"
#include "usart.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "Alg/Filter/Filter.hpp"
#include <algorithm>
#include <math.h>
#include <string.h>
// 必须包含实现类的头文件，否则编译器不知道 FdcanDevice 是什么
#include "HAL/FDCAN/fdcan_hal.hpp"
// 确保包含这个头文件以获取 hfdcan1 / hfdcan2 / hfdcan3 的定义
#include "fdcan.h"
#include "../user/core/Alg/ChassisCalculation/SwerveForceControl.hpp"
#include "../user/core/BSP/Motor/Dji/DjiMotor.hpp"
#include "../fsm/chassis_fsm.hpp"
#include "../user/core/Alg/PowerControl-TestVersion/PowerControlTestVersion.hpp"
#include "../user/core/Alg/PowerControl/PowerControl.hpp"
#include "../user/core/Alg/PowerControl/ChassisPowerAllocator.hpp"
#include "../user/core/HAL/UART/uart_hal.hpp"
#include "../communication/super_cupacitor.hpp"
#include "../communication/boards_communication_uart_485.hpp"

#include "../user/core/APP/Referee/RM_RefereeSystem.h"
#include "../user/core/Alg/UtilityFunction/SlopePlanning.hpp"
#include "../fsm/chassis_keyboard_fsm.hpp"

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

using namespace ChassisConfig;

QueueHandle_t motorspeedtargetQueue; // 声明一个全局队列句柄，用于在任务之间传递电机转速数据
QueueHandle_t motorCurrentDataQueue; // 声明一个全局队列句柄，用于在任务之间传递电机当前数据
QueueHandle_t chassisCurrentDataQueue; // 声明一个全局队列句柄，用于在任务之间传递底盘当前数据


MotorSpeedTarget_t motorSpeedTarget; // 定义一个全局变量来存储电机速度数据
MotorCurrentData_t motorCurrentData[4]; // 定义一个结构体来存储电机当前数据
chassisCurrentData_t chassisCurrentData; // 定义一个结构体来存储底盘当前数据

ControlInputSnapshot chassis_input_watch{}; // Keil observation copy, written by the drive task.

ControlInputSnapshot GetControlInputSnapshot()
{
    ControlInputSnapshot input;
    taskENTER_CRITICAL();
    // 取时和读取 ISR 更新时间戳必须在同一临界区，避免新帧比采样时间更新。
    const uint32_t now_tick = HAL_GetTick();
    input.source = SelectControlInputSource(now_tick, local_remote_received,
                                            local_remote_last_tick);
    if (input.source == ControlInputSource::LOCAL) {
        // 本地 DBUS 摇杆是底盘坐标；同一帧提供档位、键盘和失联心跳。
        input.s1 = remoteData.s1;
        input.s2 = remoteData.s2;
        input.keyboard = local_remote_keyboard;
        input.mouse_x = local_remote_mouse_x;
        input.yaw_mouse_active = local_remote_yaw_mouse_active;
        input.keyboard_online = true;
        input.vx = remoteData.vy;
        input.vy = remoteData.vx;
        input.wz = remoteData.wz;
    }
    // 看门狗复位后，只有底盘接收机的新鲜双下帧才能解除停车锁定。
    if (g_watchdog_rearm_required)
    {
        if (input.source != ControlInputSource::NONE && input.s1 == 2U && input.s2 == 2U)
            g_watchdog_rearm_required = 0;
        else
            input = {};
    }
    taskEXIT_CRITICAL();
    return input;
}
volatile bool gantry_fdcan_ready = false;
GantryCommand gantry_command{};

ChassisKeyboardFSM keyboard_fsm;
volatile bool chassis_gyro_active = false;

// 超级电容通信实例
Communication::SuperCapacitor supercap(500); // 500ms 超时阈值

// 板间回复使用的 42mm 热量诊断值
volatile uint16_t heat_42mm = 0;

using Alg::CalculationBase::SwerveForceControl;
// 车体速度 PID、舵轮力矩前馈与四轮局部速度反馈。
SwerveForceControl chassis_force;
// Keil Watch 切换 UART7 的 8 路诊断。0 舵向标定，1 前向轮速，2 前向电流，3 车速，4 力控。
volatile uint8_t chassis_vofa_page = 0;

// 仅键鼠 vx/vy 启动限加速；遥控器直通，w 保持转向响应。
// 1 ms 周期下 0.008 m/s ≈ 8 m/s²；下降步长 100 使减速/松键目标立即到位。
Alg::Utility::SlopePlanning ramp_vx(KEYBOARD_SPEED_RAMP_STEP, 100.0f);
Alg::Utility::SlopePlanning ramp_vy(KEYBOARD_SPEED_RAMP_STEP, 100.0f);


// 模板参数 <N> 表示电机数量
// 4 个底盘电机
const uint8_t chassis_motor_idxs[4] = {1, 2, 3, 4};
BSP::Motor::Dji::GM3508<4> chassis_motor(0x200, chassis_motor_idxs, 0x200);
// GM6020 ID1～4：0x1FF 为电压指令帧，驱动器需关闭电流环。
BSP::Motor::Dji::GM6020<4> steer_motor(0x204, chassis_motor_idxs, 0x1FF);

float steer_angle[4] = {}, steer_speed[4] = {}, steer_target[4] = {}, steer_speed_target[4] = {}, steer_voltage_raw[4] = {};
static Alg::Utility::SlopePlanning steer_speed_ramp[4] = {
    {STEER_SPEED_RAMP_STEP, 100.0f}, {STEER_SPEED_RAMP_STEP, 100.0f},
    {STEER_SPEED_RAMP_STEP, 100.0f}, {STEER_SPEED_RAMP_STEP, 100.0f}
};
static LPFFilter steer_speed_filter[4] = {1.0f, 1.0f, 1.0f, 1.0f};
// 角度外环 rad -> rad/s；速度内环 rad/s -> 6020 电压指令 (V)。
ALG::PID::PID steer_angle_pid[4] = {
    {STEER_ANGLE_KP_MAX, 0.0f, 0.0f, 12.0f, 0.0f, 0.0f},
    {STEER_ANGLE_KP_MAX, 0.0f, 0.0f, 12.0f, 0.0f, 0.0f},
    {STEER_ANGLE_KP_MAX, 0.0f, 0.0f, 12.0f, 0.0f, 0.0f},
    {STEER_ANGLE_KP_MAX, 0.0f, 0.0f, 12.0f, 0.0f, 0.0f}
};
ALG::PID::PID steer_speed_pid[4] = {
    {STEER_SPEED_KP_MAX, 0.0f, 0.0f, 24.0f, 0.0f, 0.0f},
    {STEER_SPEED_KP_MAX, 0.0f, 0.0f, 24.0f, 0.0f, 0.0f},
    {STEER_SPEED_KP_MAX, 0.0f, 0.0f, 24.0f, 0.0f, 0.0f},
    {STEER_SPEED_KP_MAX, 0.0f, 0.0f, 24.0f, 0.0f, 0.0f}
};


extern "C" {
typedef struct
{
    volatile uint32_t ok_count;
    volatile uint32_t fail_count;
    volatile uint32_t consecutive_fail_count;
    volatile uint32_t last_fail_tick;
    volatile uint8_t last_ok;
} ChassisMotorCanTxWatch;

volatile ChassisMotorCanTxWatch chassis_motor_can_tx_watch = {0, 0, 0, 0, 1};
}

static inline void ChassisMotorSendCANChecked()
{
    bool ok = chassis_motor.sendCAN();
    steer_motor.sendCAN();
    chassis_motor_can_tx_watch.last_ok = ok ? 1 : 0;

    if (ok)
    {
        chassis_motor_can_tx_watch.ok_count++;
        chassis_motor_can_tx_watch.consecutive_fail_count = 0;
    }
    else
    {
        chassis_motor_can_tx_watch.fail_count++;
        chassis_motor_can_tx_watch.consecutive_fail_count++;
        chassis_motor_can_tx_watch.last_fail_tick = HAL_GetTick();
    }
}

void ControlTask();


RemoteData_t ChassisData;



// 创建滤波器
// 参数：滤波系数 α（0-1），越小滤波越强
LPFFilter acc_filter_x(0.2f);
LPFFilter acc_filter_y(0.2f);
LPFFilter acc_filter_z(0.2f);


ALG::PID::PID test_pid = {0.0f, 0.0f, 0.0f, 10000.0f, 5000.0f, 500.0f};

// 底盘状态机实例
Chassis_FSM chassis_fsm(8.0f, 0.0f, 0.0f, 100.0f, 25.0f, 2.5f); // PID 参数可以根据需要调整

float output = 0.0f; // PID 输出变量
float target = 10.0f; // 目标速度（示例值）
// ALG::PID::PID chassis_pid[3] = {
// 	{0.0f, 0.0f, 0.0f, 10000.0f, 5000.0f, 500.0f},    //底盘X轴速度PID
// 	{0.0f, 0.0f, 0.0f, 10000.0f, 5000.0f, 500.0f},    //底盘Y轴速度PID
// 	{0.0f, 0.0f, 0.0f, 10000.0f, 5000.0f, 500.0f}		 //底盘旋转速度PID
// };


float motor_target_speed[4];
float motor_output[4];
float motor_output_pre[4];  // 功率控制前的电流，用于VOFA对比
float current_speed_rads[4];
float chassis_velocity_feedback[3] = {}; // 轮速正解，m/s、m/s、rad/s
float phase_comp = 0.0f; // Pitch 固定在车体上，此补偿保持为 0
    constexpr float yaw_offset_rad = 0.0f; // UART5 输入使用底盘坐标。
// 底盘预测功率 (W), 每个控制周期由 post_power 赋值更新 (只赋值不累加!)
// 其他文件读取: extern float chassis_power_pred;
float chassis_power_pred = 0.0f;

// ========== 功率校准扫频测试 ==========
Alg::PowerControlTestVersion::PowerControlTestVersion sweep_tester; // 扫频信号生成器
// Power model: P = K0 + K1*I + K2*abs(w) + K3*I*w + K4*I*I + K5*w*w
// 电机空载新.csv 与功率采集1新.csv 正确接线数据联合拟合，共 89785 条记录。
//   目标函数按组归一化：落地总权重 99.9%，空载总权重 0.1%。
//   P_total = 4*K0 + K1*ΣI + K2*Σabs(w) + K3*Σ(I*w) + K4*Σ(I²) + K5*Σ(w²)
//   落地/空载拟合 RMSE=2.4699/10.6442W，分段验证 RMSE=2.5356/10.7209W。
//   注: K0 已是每电机常数, 无需 -3*K0 修正 (已置 0)
float poly_coeffs[6] = {
     1.075387955765f,  // K0
    -0.231331346558f,  // K1
     0.004604969878f,  // K2, fabsf(w)
     0.018325841773f,  // K3
     0.123775233102f,  // K4
     0.000007258752f   // K5
};

// CorrectionConstant = 0.0f
// CorrectionConstant = 0.0f
// ========== 功率校准扫频测试结束 ==========

// ========== 底盘功率控制 (衰减电流法) ==========
// 临时调试速度 PID：false=直接使用 PID 电流输出，true=恢复原功率限制。
constexpr bool CHASSIS_POWER_LIMIT_ENABLED = true;
// 超电配置 (根据实际硬件修改总容量)
const float SUPERCAP_TOTAL_CAPACITY = 2000.0f;                        // 超电总容量 (J)
const float ABUNDANCE_LINE          = SUPERCAP_TOTAL_CAPACITY * 0.8f; // 富足线 = 80%总容量
const float POVERTY_LINE            = 250.0f;                         // 贫困线 (生死线, <250J强制80%功率)

// 功率控制器 (衰减电流法执行层)
ALG::PowerControl::ChassisPowerAllocator chassis_power_allocator;

// 能量环状态机                                        //富足线，贫困线，最小功率限制(防止功率太小跑不动)
ALG::PowerControl::EnergyRing energy_ring(ABUNDANCE_LINE, POVERTY_LINE, 56.0f);

// 策略层 (数据源仲裁: 裁判系统/超电 在线/离线判断)
ALG::PowerControl::PowerControlStrategy power_strategy(ABUNDANCE_LINE);

// 富足环 PID — 目标: 1600J(80%总容量), 仅energy≥1600J时被EnergyRing使用
//   能量越高 → AbundanceOut越负 → P_max越大 → 释放过剩能量, 防过充
//   能量<1600J → EnergyRing走中间分支, 直接P_ref, 此PID不参与
//   Kp=0.05 → 能量2000J时AbundanceOut≈-20W, P_max≈100W
ALG::PID::PID abundance_energy_pid(4.2361f, 0.0f, 0.0f, 80.0f, 80.0f, 0.0f);

// 贫困环 PID — 目标: 250J (POVERTY_LINE), Shift爆发模式生效
//   能量>>250J → PovertyOut为负 → P_max = P_ref - (负数) = P_ref + 增量 → 超功率！
//   Kp=0.05 → 能量1000J时PovertyOut≈-37.5W, P_max≈117.5W
ALG::PID::PID poverty_energy_pid(2.0754f, 0.0f, 0.0f, 80.0f, 80.0f, 0.0f);
// ========== 功率控制初始化结束 ==========

volatile uint32_t fdcan_bus_off_recovery_count[3] = {0, 0, 0};

static void RecoverFdcanBusOffIfNeeded(FDCAN_HandleTypeDef *hfdcan)
{
    if (hfdcan == nullptr || hfdcan->Instance == nullptr)
    {
        return;
    }

    const uint32_t psr = READ_REG(hfdcan->Instance->PSR);
    const uint32_t cccr = READ_REG(hfdcan->Instance->CCCR);
    if ((psr & FDCAN_PSR_BO) != 0U && (cccr & FDCAN_CCCR_INIT) != 0U)
    {
        // STM32H7 进入 Bus-Off 后硬件自动置位 INIT 并停机，清除 INIT 触发恢复序列。
        CLEAR_BIT(hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
        if (hfdcan->Instance == FDCAN1) ++fdcan_bus_off_recovery_count[0];
        else if (hfdcan->Instance == FDCAN2) ++fdcan_bus_off_recovery_count[1];
        else if (hfdcan->Instance == FDCAN3) ++fdcan_bus_off_recovery_count[2];
    }
}

extern "C" void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != 0U)
    {
        RecoverFdcanBusOffIfNeeded(hfdcan);
    }
}

extern "C" void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t)
{
    HAL::FDCAN::Frame frame;
    HAL::FDCAN::IFdcanDevice *device = nullptr;
    if (hfdcan->Instance == FDCAN1) device = &HAL::FDCAN::get_fdcan_bus_instance().get_fdcan1();
    else if (hfdcan->Instance == FDCAN2) device = &HAL::FDCAN::get_fdcan_bus_instance().get_fdcan2();
    else if (hfdcan->Instance == FDCAN3) device = &HAL::FDCAN::get_fdcan_bus_instance().get_fdcan3();
    if (device) while (device->receive(frame)) {}
}
/******************************************************* */
    float wz_cmd = 0.0f;

extern "C" void can_send_task(void *argument)
{

    // 等待裁判系统就位（约需5秒），确保电机上电前裁判系统已就绪
    osDelay(1000);

    // 触发 FDCAN bus 初始化：HAL_FDCAN_Start + 激活中断通知
    HAL::FDCAN::get_fdcan_bus_instance();

    auto &fdcan1 = HAL::FDCAN::get_fdcan_bus_instance().get_device(HAL::FDCAN::FdcanDeviceId::HAL_Fdcan1);
    auto &fdcan2 = HAL::FDCAN::get_fdcan_bus_instance().get_device(HAL::FDCAN::FdcanDeviceId::HAL_Fdcan2);
    auto &fdcan3 = HAL::FDCAN::get_fdcan_bus_instance().get_device(HAL::FDCAN::FdcanDeviceId::HAL_Fdcan3);
/************************************************************************************** */
/************************************************************************************** */
    fdcan1.register_rx_callback([](const HAL::FDCAN::Frame &frame) {
        if (frame.id >= 0x201 && frame.id <= 0x204 && frame.dlc == 8 && !frame.is_extended_id && !frame.is_remote_frame)
        {
        // 这是底盘电机的数据，交给 chassis_motor 解析
            chassis_motor.Parse(frame);
        }
        if (frame.id >= 0x205 && frame.id <= 0x208 && frame.dlc == 8 && !frame.is_extended_id && !frame.is_remote_frame)
       {
           steer_motor.Parse(frame);
       }
    });
/************************************************************************************** */
    // 板间输入改为 USART3；解析和心跳更新由 remote_task 的 UART lambda 接入。
/************************************************************************************** */
    fdcan2.register_rx_callback([](const HAL::FDCAN::Frame &frame) {
        if ((frame.id == 0x205 || frame.id == 0x206) && frame.dlc == 8 && !frame.is_extended_id && !frame.is_remote_frame) {
           gantry_3508_motor.Parse(frame);
       }
        else if (frame.id >= 0x201 && frame.id <= 0x204 && frame.dlc == 8 && !frame.is_extended_id && !frame.is_remote_frame) {
           gantry_2006_motor.Parse(frame);
       }

   });
/************************************************************************************** */
    // 通知龙门架任务 FDCAN 接收回调已准备好。
    gantry_fdcan_ready = true;

    fdcan3.register_rx_callback(
        [](const HAL::FDCAN::Frame &frame) {
            if (frame.id == 0x777 && frame.dlc == 8 && !frame.is_extended_id && !frame.is_remote_frame)
                supercap.parse(frame);
            else if (frame.id == 0x1A)
                dm3510_motor.Parse(frame);
        });

    MotorCurrentData_t MotorCurrentData[4];
    
    
    float vx_gimbal = 0.0f;
    float vy_gimbal = 0.0f;
    float vx_body = 0.0f;
    float vy_body = 0.0f;

    // 初始化底盘状态机
    chassis_fsm.Init();
    keyboard_fsm.Init();

for (int i = 0; i < 4; i++)
{
    chassis_motor.setCAN((int16_t)0, i + 1);
    steer_motor.setCAN((int16_t)0, i + 1);
}
ChassisMotorSendCANChecked();

// 在循环前声明
Enum_Chassis_Mode last_mode = CHASSIS_STOP; //为了不疯车
ControlInputSource last_input_source = ControlInputSource::NONE;
uint8_t can_tx_div = 0U;
bool was_force_control_active = false;

    //IMU的变量
    IMUData_t IMUData;           // IMU 数据结构体
osDelay(500);
    uint32_t previous_tick = HAL_GetTick() - 1U;
    for (;;)
    {
         const uint32_t now_tick = HAL_GetTick();
         const uint32_t elapsed_ms = now_tick - previous_tick;
         const float control_dt = elapsed_ms == 0U ? SwerveForceControl::CONTROL_PERIOD : elapsed_ms * 0.001f;
         previous_tick = now_tick;
         RecoverFdcanBusOffIfNeeded(&hfdcan1);
         RecoverFdcanBusOffIfNeeded(&hfdcan2);
         float force_target[3] = {};
         bool force_control_active = false;
         const ControlInputSnapshot input = GetControlInputSnapshot();
         chassis_input_watch = input;
         const bool source_changed = input.source != last_input_source;
         last_input_source = input.source;
         const bool keyboard_mode =
             (input.s1 == 3U) && (input.s2 == 3U);
         const bool keyboard_online =
             input.keyboard_online && !source_changed;

         keyboard_fsm.Update(
             input.keyboard,
             keyboard_mode,
             keyboard_online,
             now_tick);
        const KeyboardMotionCommand& keyboard_cmd =
            keyboard_fsm.GetCommand();


         taskENTER_CRITICAL();
         gantry_command = {keyboard_cmd.gantry_forward, keyboard_cmd.gantry_reverse,
                           keyboard_cmd.valid, now_tick,
                           keyboard_cmd.gantry_2006_cv_forward, keyboard_cmd.gantry_2006_cv_reverse,
                           keyboard_cmd.gantry_2006_fg_forward, keyboard_cmd.gantry_2006_fg_reverse,
                           keyboard_cmd.gantry_fast};
         taskEXIT_CRITICAL();

         //获取底盘旋转速度
         ChassisData.vx = input.vx * CHASSIS_MAX_VX_M_S;
         ChassisData.vy = input.vy * MAX_VY_M_S;
         ChassisData.wz = 0.0f; // 有效控制周期由状态机输出更新。
         ChassisData.s1 = input.s1;
         ChassisData.s2 = input.s2;

                 //获取底盘旋转速度
         //ChassisData.wz = remoteController.get_right_x() * MAX_WZ_RAD_S;


         // 超级电容在线状态更新
         supercap.updateOnlineStatus();
         // 舵轮几何统一为 X 前、Y 左；方向系数须实车确认。
         float steer_encoder_rad[4] = {};
         float rotor_speed[4] = {};
         bool steer_feedback_valid[4] = {};
         bool wheel_feedback_valid = true;
         taskENTER_CRITICAL();
         for (uint8_t i = 0; i < 4; ++i)
         {
             const uint8_t drive_id = drive_motor_id[i];
             const uint8_t steer_id = steer_motor_id[i];
             const bool drive_online = chassis_motor.isConnected(drive_id, drive_id);
             const bool steer_online = steer_motor.isConnected(steer_id, steer_id + 4);
             rotor_speed[i] = chassis_motor.getVelocityRads(drive_id);
             current_speed_rads[i] = drive_direction[i] * rotor_speed[i] / SwerveForceControl::REDUCTION_RATIO;
             steer_encoder_rad[i] = steer_motor.getAngleRad(steer_id);
             steer_angle[i] = steer_direction[i] * (steer_encoder_rad[i] - steer_zero_rad[i]);
             steer_speed[i] = steer_direction[i] * steer_motor.getVelocityRads(steer_id);
             const bool steer_valid = steer_online && isfinite(steer_angle[i]) && isfinite(steer_speed[i]);
             constexpr float STEER_SPEED_FILTER_RATIO = 0.8f;  // 1.0 = bypass, 0.8 = 80% new sample
             if (steer_valid) steer_speed[i] = steer_speed_filter[i].filter(steer_speed[i]);
             steer_speed_filter[i].setRatio(steer_valid ? STEER_SPEED_FILTER_RATIO : 1.0f);
             steer_feedback_valid[i] = steer_valid;
             wheel_feedback_valid = wheel_feedback_valid && drive_online && steer_valid && isfinite(current_speed_rads[i]);
         }
         taskEXIT_CRITICAL();
         if (input.source == ControlInputSource::NONE || source_changed || !wheel_feedback_valid || !SWERVE_CALIBRATED)
    {
        chassis_gyro_active = false;
        chassis_fsm.StateUpdate(input.s1, input.s2, false, false, false,
            (input.keyboard & BSP::REMOTE_CONTROL::RemoteController::KEY_CTRL) != 0);

        for (int i = 0; i < 4; i++) 
        {
        motor_target_speed[i] = 0;
        motor_output[i] = 0;
        motor_output_pre[i] = 0;
        steer_target[i] = wheel_feedback_valid ? steer_angle[i] : 0.0f;
        steer_speed_target[i] = 0.0f;
        steer_speed_ramp[i].TIM_Calculate_PeriodElapsedCallback(0.0f, 0.0f);
        steer_voltage_raw[i] = 0.0f;
        chassis_motor.setCAN((int16_t)0, i + 1);
        steer_motor.setCAN((int16_t)0, i + 1);
        steer_angle_pid[i].reset();
        steer_speed_pid[i].reset();
        }
         chassis_force.Reset();
         ramp_vx.TIM_Calculate_PeriodElapsedCallback(0.0f, 0.0f);
         ramp_vy.TIM_Calculate_PeriodElapsedCallback(0.0f, 0.0f);
         chassis_fsm.Get_Follow_PID().reset();
    }
    else {
             ControlTask(); // 获取电机当前数据并更新全局 变量



           // 当前来源完整且新鲜才允许退出 STOP；本地输入以车体为坐标系。
           const ImageYawFeedback image_yaw = GetImageYawFeedback();
           chassis_fsm.StateUpdate(
               input.s1, input.s2, input.source != ControlInputSource::NONE,
               keyboard_cmd.valid,
               transfer_image_fsm.Get_State() == TRANSFER_IMAGE_TARGET_HOLD && image_yaw.ready,
               (input.keyboard & BSP::REMOTE_CONTROL::RemoteController::KEY_CTRL) != 0);
           chassis_gyro_active = chassis_fsm.Get_Mode() == CHASSIS_GYRO_SPIN;
           wz_cmd = chassis_fsm.Get_wz_cmd(
               yaw_offset_rad, input.wz, input.mouse_x, MAX_WZ_RAD_S, input.yaw_mouse_active);
           ChassisData.wz = wz_cmd;

        // 2. 获取电机当前反馈 (当前轮速)
        phase_comp = 0.0f; // Pitch 固定在车体上，无相对云台旋转的相位补偿。
            // --- A. 运动学逆解算：底盘速度 -> 4个轮子的目标转速 ---
            // 直接解算遥控器给出的目标值
            if (keyboard_cmd.valid)
            {
                vx_gimbal = keyboard_cmd.vx;
                vy_gimbal = keyboard_cmd.vy;
            }
            else
            {
                vx_gimbal = input.vx;
                vy_gimbal = input.vy;
            }
if (chassis_fsm.Get_Mode() != last_mode)
{
    // 模式切换：重置轮速控制器微分历史与状态。
    chassis_force.Reset();
    ramp_vx.TIM_Calculate_PeriodElapsedCallback(0, 0);
    ramp_vy.TIM_Calculate_PeriodElapsedCallback(0, 0);
    last_mode = chassis_fsm.Get_Mode();
}
// 自旋时先在图传坐标系规划实际速度，再旋转到车体X前/Y右坐标。
if (chassis_gyro_active)
{
    const float x = vx_gimbal * CHASSIS_MAX_VX_M_S;
    const float y = vy_gimbal * MAX_VY_M_S;
    if (x * ramp_vx.GetOut() < 0) ramp_vx.TIM_Calculate_PeriodElapsedCallback(0, 0);
    if (y * ramp_vy.GetOut() < 0) ramp_vy.TIM_Calculate_PeriodElapsedCallback(0, 0);
    ramp_vx.TIM_Calculate_PeriodElapsedCallback(x, ramp_vx.GetOut());
    ramp_vy.TIM_Calculate_PeriodElapsedCallback(y, ramp_vy.GetOut());
    const float c = cosf(image_yaw.relative_rad), s = sinf(image_yaw.relative_rad);
    vx_body = ramp_vx.GetOut() * c + ramp_vy.GetOut() * s;
    vy_body = -ramp_vx.GetOut() * s + ramp_vy.GetOut() * c;
    // 按共同倍率限速，防止不同X/Y上限改变图传指令的行走方向。
    const float scale = std::max(1.0f, std::max(fabsf(vx_body) / CHASSIS_MAX_VX_M_S,
                                               fabsf(vy_body) / MAX_VY_M_S));
    vx_body /= scale;
    vy_body /= scale;
}
else
{
    float compensated_angle = yaw_offset_rad + phase_comp;
    vx_body = (vx_gimbal * cosf(compensated_angle) + vy_gimbal * sinf(compensated_angle)) * CHASSIS_MAX_VX_M_S;
    vy_body = (-vx_gimbal * sinf(compensated_angle) + vy_gimbal * cosf(compensated_angle)) * MAX_VY_M_S;
}
/**************************************************************** */
/**************************************************************** */
           // STOP 模式：直接清零，跳过后续控制，防疯车
if (chassis_fsm.Get_Mode() == CHASSIS_STOP)
{
   for (int i = 0; i < 4; i++)
   {
       motor_target_speed[i] = 0;
       motor_output[i] = 0;
       motor_output_pre[i] = 0;
       steer_target[i] = wheel_feedback_valid ? steer_angle[i] : 0.0f;
       steer_speed_target[i] = 0.0f;
       steer_speed_ramp[i].TIM_Calculate_PeriodElapsedCallback(0.0f, 0.0f);
       steer_voltage_raw[i] = 0.0f;
       chassis_motor.setCAN((int16_t)0, i + 1);
       steer_motor.setCAN((int16_t)0, i + 1);
       steer_angle_pid[i].reset();
       steer_speed_pid[i].reset();
   }
   chassis_force.Reset();
   ramp_vx.TIM_Calculate_PeriodElapsedCallback(0.0f, 0.0f);
   ramp_vy.TIM_Calculate_PeriodElapsedCallback(0.0f, 0.0f);
 }
 else
 {
/**************************************************************** */
          // 三轴目标独立限幅，直接使用 m/s、rad/s，不再乘旧操作倍率。
          vx_body = std::clamp(vx_body, -CHASSIS_MAX_VX_M_S, CHASSIS_MAX_VX_M_S);
          vy_body = std::clamp(vy_body, -MAX_VY_M_S, MAX_VY_M_S);
          const float max_wz_rad_s = chassis_fsm.Get_wz_limit(MAX_WZ_RAD_S);
          wz_cmd = std::clamp(wz_cmd, -max_wz_rad_s, max_wz_rad_s);
          if (keyboard_cmd.valid)
          {
              if (!chassis_gyro_active)
              {
              // 反向时先撤销旧方向目标，再从零向新方向加速。
              if (vx_body * ramp_vx.GetOut() < 0.0f)
              {
                  ramp_vx.TIM_Calculate_PeriodElapsedCallback(0.0f, 0.0f);
              }
              if (vy_body * ramp_vy.GetOut() < 0.0f)
              {
                  ramp_vy.TIM_Calculate_PeriodElapsedCallback(0.0f, 0.0f);
              }
              // 使用上次规划输出，避免实测反馈同步逻辑跳过启动斜坡。
              ramp_vx.TIM_Calculate_PeriodElapsedCallback(vx_body, ramp_vx.GetOut());
              ramp_vy.TIM_Calculate_PeriodElapsedCallback(vy_body, ramp_vy.GetOut());
              vx_body = ramp_vx.GetOut();
              vy_body = ramp_vy.GetOut();
              }

          }
          else
          {
              // 遥控器直接使用目标；清空键鼠规划，防止再次进入时沿用旧速度。
              ramp_vx.TIM_Calculate_PeriodElapsedCallback(0.0f, 0.0f);
              ramp_vy.TIM_Calculate_PeriodElapsedCallback(0.0f, 0.0f);
          }
          force_target[0] = std::clamp(vx_body, -CHASSIS_MAX_VX_M_S, CHASSIS_MAX_VX_M_S);
          force_target[1] = -std::clamp(vy_body, -MAX_VY_M_S, MAX_VY_M_S);
          force_target[2] = wz_cmd;
          const bool mouse_mode = chassis_fsm.Get_Mode() == CHASSIS_MOUSE_ROTATE;
          const bool translating = force_target[0] != 0.0f || force_target[1] != 0.0f;
          const bool moving_turn = mouse_mode && wz_cmd != 0.0f && translating;
          // 偏航误差只进车体力矩环。纯平移时，四轮的目标滚动方向始终由平移指令决定。
          if (mouse_mode)
              chassis_force.PlanTurnTranslation(force_target, moving_turn,
                                                MOUSE_TURN_WHEEL_SPEED_M_S, KEYBOARD_SPEED_RAMP_STEP);
          chassis_fsm.Apply_Gyro_Offset(force_target);
          float priority_amps[4] = {}, wheel_amps[4] = {};
          chassis_force.UpdateDrive(force_target, steer_angle, current_speed_rads, steer_target,
                                    chassis_velocity_feedback, wheel_amps,
                                    moving_turn ? MOUSE_TURN_PRIORITY_A : YAW_PRIORITY_A,
                                    !CHASSIS_POWER_LIMIT_ENABLED, control_dt);
          for (int i = 0; i < 4; ++i)
          {
              const float angle_error = steer_target[i] - steer_angle[i];

              const float abs_error = fabsf(angle_error);
              const float kp_ratio = std::clamp(abs_error / STEER_KP_RANGE_RAD, 0.0f, 1.0f);
              const float large_ratio = std::clamp((abs_error - STEER_FF_START_RAD) /
                                                   (STEER_FF_FULL_RAD - STEER_FF_START_RAD), 0.0f, 1.0f);
              const float angle_kp = STEER_ANGLE_KP_MIN + (STEER_ANGLE_KP_MID - STEER_ANGLE_KP_MIN) * kp_ratio
                                   + (STEER_ANGLE_KP_MAX - STEER_ANGLE_KP_MID) * large_ratio;
              const float speed_kp = STEER_SPEED_KP_MIN + (STEER_SPEED_KP_MID - STEER_SPEED_KP_MIN) * kp_ratio
                                   + (STEER_SPEED_KP_MAX - STEER_SPEED_KP_MID) * large_ratio;
              steer_angle_pid[i].setK(angle_kp, 0.0f, 0.0f);
              steer_speed_pid[i].setK(speed_kp, 0.0f, 0.0f);
              const float requested_speed = steer_angle_pid[i].UpDate(angle_error, 0.0f);
              // 仅限制加速；减速直接跟随，反向时从零起步。
              auto &ramp = steer_speed_ramp[i];
              if (requested_speed * ramp.GetOut() < 0.0f)
                  ramp.TIM_Calculate_PeriodElapsedCallback(0.0f, 0.0f);
              ramp.TIM_Calculate_PeriodElapsedCallback(requested_speed, ramp.GetOut());
              const float speed_target = ramp.GetOut();
              steer_speed_target[i] = speed_target;

              const float pid_v = steer_speed_pid[i].UpDate(speed_target, steer_speed[i]);
              const float ff_v = large_ratio * STEER_FF_V_PER_RAD_S * speed_target;
              const float voltage_v = std::clamp(pid_v + ff_v, -24.0f, 24.0f);
              const float voltage_raw = voltage_v * 25000.0f / 24.0f;
              steer_voltage_raw[i] = voltage_raw;
              steer_motor.setCAN(static_cast<int16_t>(steer_direction[i] * voltage_raw), steer_motor_id[i]);
/************************************************************************************************************** */
              motor_target_speed[i] = chassis_force.wheel_target_speed[i];
              wheel_amps[i] *= drive_direction[i];
              priority_amps[i] = drive_direction[i] * chassis_force.priority_amps[i];
              motor_output[i] = wheel_amps[i] * SwerveForceControl::RAW_PER_AMP;
          }
          force_control_active = true;
	// 保存功率控制前的电流，用于VOFA对比衰减前后
		memcpy(motor_output_pre, motor_output, sizeof(motor_output_pre));

	// ========== 底盘功率控制 (衰减电流法) ==========
        float PowerMax = 1.e30f; // 关闭功率限制时仍执行单轮电流限幅和 CAN 量化。
	if (CHASSIS_POWER_LIMIT_ENABLED)
	{
	    // 1. 策略层: 数据源仲裁 (裁判系统 / 超电 在线判断)
	    power_strategy.Update(
	        supercap.isOnline(),                              // 超电在线状态
	        !RM_RefereeSystemDirFlag,                         // 裁判系统在线
	        (float)ext_power_heat_data_0x0201.chassis_power_limit,  // 裁判功率上限 (W)
	        (float)ext_power_heat_data_0x0202.chassis_power_buffer, // 缓冲能量 (J)
	        supercap.getEnergy()                              // 超电剩余能量 (J)
	    );

	    float current_energy = power_strategy.GetInputEnergy();  //超电剩余能量
	    float ref_limit      = power_strategy.GetInputLimit();   //

	    // 2. 富足环 PID — 目标=ABUNDANCE_LINE(1600J), 仅energy≥1600J时被EnergyRing使用
	    //    能量>1600J → AbundanceOut<0 → P_max放大(防过充)
	    //    能量<1600J → EnergyRing走中间分支, 直接P_ref, 此PID不参与
	    // 对能量开根号：E = ½CU²，√E ∝ U，保证全电压区间PID响应一致
	    float abundance_out = abundance_energy_pid.UpDate(sqrtf(ABUNDANCE_LINE), sqrtf(current_energy));

	    // 3. 贫困环 PID — 目标=POVERTY_LINE(250J), Shift爆发模式用
	    //    能量>>250J → PovertyOut为负 → P_max = P_ref - (负数) = 超功率!
	    float poverty_out = poverty_energy_pid.UpDate(sqrtf(POVERTY_LINE), sqrtf(current_energy));

	    // 4. 能量环状态机: 根据能量状态动态计算 PowerMax
	    energy_ring.energyring(
	        abundance_out,      // 富足环输出
	        poverty_out,        // 贫困环输出
	        ref_limit,          // 裁判系统功率上限
	        current_energy,     // 当前能量 (策略层可能伪造)
             keyboard_cmd.valid && keyboard_cmd.shift_pressed,
	        false               // isPower (充电模式暂未实现)
	    );
	    PowerMax = energy_ring.GetPowerMax();

            // 和速度环复用本拍采样，保留真实转子符号和减速比。
            chassis_power_allocator.Allocate(
                wheel_amps, rotor_speed, poly_coeffs,
                PowerMax, SwerveForceControl::MAX_CURRENT, priority_amps);
            for (unsigned i = 0; i < 4; ++i)
                motor_output[i] = chassis_power_allocator.current[i] * SwerveForceControl::RAW_PER_AMP;
            chassis_force.ApplyAllocationScale(chassis_power_allocator.scale, chassis_power_allocator.correction_scale);
        }
        chassis_power_pred = ALG::PowerControl::ChassisPowerAllocator::QuantizeCommands(
            motor_output, rotor_speed, poly_coeffs, SwerveForceControl::RAW_PER_AMP,
            SwerveForceControl::MAX_CURRENT, PowerMax);
        for (int i = 0; i < 4; ++i)
            chassis_motor.setCAN((int16_t)motor_output[i], drive_motor_id[i]);
 }
    }
        // 闭环计算保持 1 kHz，底盘驱动与舵向 CAN 报文 2 分频为 500 Hz 发送；切入停机/故障首拍立即发送清零帧。
        const bool send_can_now = ((can_tx_div++ & 1U) == 0U) || (!force_control_active && was_force_control_active);
        was_force_control_active = force_control_active;
        if (send_can_now)
        {
            ChassisMotorSendCANChecked();
        }

        // 更新待发送的裁判数据，由 remote_task 调用 Chassis485_Send() 周期发送。
        Chassis485_UpdateReferee(
            ext_power_heat_data_0x0201.shooter_barrel_cooling_value,   // 枪管冷却值
            ext_power_heat_data_0x0201.shooter_barrel_heat_limit,      // 枪管热量上限
            (heat_42mm = ext_power_heat_data_0x0202.shooter_id1_42mm_cooling_heat), // 最新转发热量
            RM_RefereeSystemDirFlag ? 0 : 1,                           // 裁判系统在线标志 (1=在线)
            ext_power_heat_data_0x0201.robot_id
        );

        // UART7 JustFloat，前左、前右、后右、后左。直行诊断按车体 X 轴投影，兼容翻轮。
        const uint8_t page = chassis_vofa_page;
        float channels[8] = {};
        for (unsigned i = 0; i < 4; ++i)
        {
            if (page == 1 || page == 2)
            {
                if (!force_control_active) continue;
                const float forward = cosf(steer_angle[i]);
                if (page == 1)
                {
                    channels[i] = motor_target_speed[i] * forward * SwerveForceControl::WHEEL_RADIUS;
                    channels[i+4] = current_speed_rads[i] * forward * SwerveForceControl::WHEEL_RADIUS;
                }
                else
                {
                    const float factor = drive_direction[i] * forward / SwerveForceControl::RAW_PER_AMP;
                    channels[i] = motor_output_pre[i] * factor;
                    channels[i+4] = motor_output[i] * factor;
                }
            }
            else
            {
                channels[i] = steer_zero_rad[i] / DEG_TO_RAD;
                channels[i+4] = steer_feedback_valid[i] ? steer_encoder_rad[i] / DEG_TO_RAD : 0.0f;
            }
        }
        if (page == 3 || page == 4)
        {
            for (unsigned j = 0; j < 3; ++j)
            {
                channels[2*j] = !force_control_active ? 0.0f :
                    (page == 3 ? chassis_force.body_target[j] : chassis_force.body_force[j]);
                channels[2*j+1] = !force_control_active ? 0.0f :
                    (page == 3 ? chassis_velocity_feedback[j] : chassis_force.integral[j]);
            }
            channels[6] = force_control_active ? chassis_force.output_scale : 0.0f;
            channels[7] = force_control_active ? chassis_force.yaw_output_scale : 0.0f;
        }
        vofa_send(channels[0], channels[1], channels[2], channels[3],
                  channels[4], channels[5], channels[6], channels[7]);

        supercap.sendToSuperCap(
            (float)ext_power_heat_data_0x0201.chassis_power_limit,   // 等级功率 (W)
            0,                                                        // 超电指令: 0=开启
            (float)ext_power_heat_data_0x0202.chassis_power_buffer,   // 缓冲能量 (J)
            supercap.isOnline() ? 1 : 0,                              // 超电在线标志
            RM_RefereeSystemDirFlag ? 0 : 1                           // 裁判系统在线标志
        );

Watchdog_RecordHeartbeat(WATCHDOG_TASK_CAN_SEND);
osDelay(1); 
    }
}



void vofa_send(float x1, float x2, float x3, float x4, float x5, float x6, float x7, float x8)
{
    if (huart7.gState != HAL_UART_STATE_READY) return;

    static float send_str2[9];
    send_str2[0] = x1;
    send_str2[1] = x2;
    send_str2[2] = x3;
    send_str2[3] = x4;
    send_str2[4] = x5;
    send_str2[5] = x6;
    send_str2[6] = x7;
    send_str2[7] = x8;
    const uint32_t frame_tail = 0x7F800000;
    memcpy(&send_str2[8], &frame_tail, sizeof(frame_tail));

    HAL::UART::Data vofa_tx_data{reinterpret_cast<uint8_t *>(send_str2), sizeof(send_str2)};
    HAL::UART::get_uart_bus_instance().get_uart7().transmit_dma(vofa_tx_data);
}


void vofa_sendN(const float *data, uint8_t count)
{
    if (data == nullptr || count == 0 || count > 34)
    {
        return;
    }

    // USB 异步发送：缓冲区必须持久有效，且忙时不能改写。
    static uint8_t send_str2[sizeof(float) * 34 + 4];
    const uint8_t frame_tail[4] = {0x00, 0x00, 0x80, 0x7F};
    // USB IRQ 优先级为 5；短临界区防止检查后被断连中断释放 pClassData。
    taskENTER_CRITICAL();
    USBD_CDC_HandleTypeDef *hcdc = static_cast<USBD_CDC_HandleTypeDef*>(hUsbDeviceHS.pClassData);
    if (hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED || hcdc == nullptr || hcdc->TxState != 0)
    {
        taskEXIT_CRITICAL();
        return;
    }

    memcpy(send_str2, data, sizeof(float) * count);
    memcpy(send_str2 + sizeof(float) * count, frame_tail, sizeof(frame_tail));
    CDC_Transmit_HS(send_str2, static_cast<uint16_t>(sizeof(float) * (count + 1)));
    taskEXIT_CRITICAL();
}


 void ControlTask() {
    for (int i = 0; i < 4; i++) {
        uint8_t motor_id = drive_motor_id[i]; // 按逻辑轮序（前左/前右/后右/后左）映射到物理电调 ID
        
        motorCurrentData[i].angle_deg   = chassis_motor.getAngleDeg(motor_id);
        motorCurrentData[i].angle_rad   = chassis_motor.getAngleRad(motor_id);
        motorCurrentData[i].last_angle  = chassis_motor.getLastAngleDeg(motor_id);
        motorCurrentData[i].delta_angle = chassis_motor.getAddAngleDeg(motor_id);
        motorCurrentData[i].speed_rpm   = chassis_motor.getVelocityRpm(motor_id);
        motorCurrentData[i].speed_rads  = chassis_motor.getVelocityRads(motor_id);   //角速度，用这个控制电机
        motorCurrentData[i].current     = chassis_motor.getCurrent(motor_id);
        motorCurrentData[i].temp        = chassis_motor.getTemperature(motor_id);
        motorCurrentData[i].torque      = chassis_motor.getTorque(motor_id);
    }
}






