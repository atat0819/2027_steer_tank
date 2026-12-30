/**
 * @file can_send_task.cpp
 * @brief 云台通信、输入调度及 Pitch 闭环控制任务。
 *
 * 控制顺序：读取输入和反馈 -> 在线保护 -> 故障恢复锚定 -> Pitch FSM 更新
 *           -> 目标限位检查 -> 控制器复位 -> PID 与补偿
 *           -> +/-27 N*m 幅值限制 -> FSM 向外力矩拦截 -> MIT 指令发送。
 *
 * Pitch 仅使用编码器反馈；角为 rad、速度为 rad/s、力矩为 N*m。
 * Pitch 目标、反馈和机械限位使用同一原始电机编码器参考系。
 * 编码器到边界后向外目标收回到当前控制角，全部补偿叠加后再拦截向外力矩。
 * 本任务更新 Pitch 云台 FSM。
 */
#include "can_send_task.hpp"
#include "watchdog_heartbeat.h"
#include "remote_control_task.hpp"
#include "../communication_between_boards/boards_communication_uart_485.hpp"
#include "FreeRTOS.h"
#include "queue.h"
#include "cmsis_os.h"
#include "gimbal_task.hpp"
#include "usart.h"
#include "usbd_cdc_if.h"
#include "../feeder_fsm/gimbal_fsm.hpp"
#include "../feeder_fsm/yaw_fsm.hpp"
#include "../feeder_fsm/imu_feedback_fsm.hpp"
#include "../feeder_fsm/motor_recovery_fsm.hpp"
#include "../feeder_fsm/pitch_id_excitation.hpp"
#include "../feeder_fsm/pitch_load_table.hpp"
#include "imu_task.hpp"
#include "../communication_between_boards/input_dispatcher.hpp"
#include "../communication_between_boards/vision_target.hpp"
#include "../YAW_Auto_Controller-main/yaw_auto_lqr_eso_controller.h"
#include "../user/core/Alg/Feedforward/Feedforward.hpp"
#include "../user/core/HAL/UART/uart_hal.hpp"
#include "../user/core/BSP/Motor/DM/DmMotor.hpp"
#include <algorithm>
#include <cmath>
#include <string.h>

extern "C" USBD_HandleTypeDef hUsbDeviceHS;

namespace
{
constexpr float kPi = 3.14159265358979323846f;
constexpr float kTwoPi = 2.0f * kPi;
constexpr float DEG_TO_RAD = kPi / 180.0f;
constexpr float RAD_TO_DEG = 180.0f / kPi;
constexpr float J4340_TORQUE_LIMIT_NM = 27.0f; // 与 J4340 Parameters 的 T_MIN/T_MAX 对齐，N*m
constexpr float PITCH_MAX_SPEED_RAD_S = 10.0f;
constexpr float YAW_MAX_SPEED_RAD_S = 10.0f;
constexpr float PITCH_ENCODER_HORIZONTAL_RAD = -70.37f * DEG_TO_RAD; // 暂以 ID8 最低点为水平零点，待标定
// Pitch 机械限位：HI12 在线时按枪管陀螺仪角限位（避开电机与枪管间 ~3.5° 回差），离线回退编码器限位。
constexpr float PITCH_HI12_MIN_ANGLE_RAD = -34.97f * DEG_TO_RAD; // 最高点（抬头极限）实测 -34.97°
constexpr float PITCH_HI12_MAX_ANGLE_RAD = +0.69f * DEG_TO_RAD;  // 最低点（低头极限）实测 +0.69°
constexpr float PITCH_ENC_MIN_ANGLE_RAD = -95.7f * DEG_TO_RAD;   // 编码器回退最高点实测 -95.69°
constexpr float PITCH_ENC_MAX_ANGLE_RAD = -67.0f * DEG_TO_RAD;   // 编码器回退最低点实测 -67.06°
constexpr float PITCH_IMU_SIGN = 1.0f; // HI12 为 RFU 坐标系，Pitch 欧拉角(angle[1])与 X 轴角速度(gyro[0])绕 Pitch 转轴且与 ID8 编码器同向，仅转换反馈。

// 编码器度数和配置中的角度数值，进入控制计算前统一转换为弧度。
float DegreesToRadians(float value)
{
    return value * DEG_TO_RAD;
}




}


/* 注：原 bxCAN 时代的 txDataBuffer / rxDataBuffer0 / rxDataBuffer1 / txHeader /
   rxHeader0 / rxHeader1 已删除 —— H7 的 FDCAN 收发缓冲区由 HAL::FDCAN 内部管理。*/

/******************************************************************************** */
// ============ 主控角度 PID → 目标速度，电机 MIT 速度反馈 → 力矩 ============
// PID 构造参数依次为 Kp、Ki、Kd、输出幅值上限、积分状态上限、积分分离误差阈值。
// 输入角度误差(rad)，输出目标速度(rad/s)；输出限幅为 ±10 rad/s。

// Pitch 遥控 + 编码器
ALG::PID::PID pitch_remote_angle_encoder_pid(10.0f,0.0f, 0.0f, PITCH_MAX_SPEED_RAD_S, 1000.0f, 100.0f);
 float PITCH_REMOTE_ANGLE_ENCODER_MIT_KD = 1.3f;

// Pitch 遥控 + HI12（外环角度 PID -> 内环速度 PID 纯力矩）
ALG::PID::PID pitch_remote_angle_hi12_pid(12.0f, 0.0f, 0.0f, PITCH_MAX_SPEED_RAD_S, 500.0f, 0.0f);
ALG::PID::PID pitch_remote_speed_hi12_pid(10.0f, 0.015f, 0.0f, 20.0f, 750.0f, 0.0f);
 float PITCH_REMOTE_ANGLE_HI12_MIT_KD = 1.7f;

// Pitch 键鼠 + 编码器
ALG::PID::PID pitch_keymouse_angle_encoder_pid(26.5f, 0.0f, 0.0f, PITCH_MAX_SPEED_RAD_S, 1000.0f, 100.0f);
constexpr float PITCH_KEYMOUSE_ENCODER_MIT_KD = 1.3f;

// Pitch 键鼠 + HI12（外环角度 PID -> 内环速度 PID 纯力矩）
ALG::PID::PID pitch_keymouse_angle_hi12_pid(12.0f, 0.0f, 0.0f, PITCH_MAX_SPEED_RAD_S, 500.0f, 0.0f);
ALG::PID::PID pitch_keymouse_speed_hi12_pid(10.0f, 0.015f, 0.0f, 20.0f, 750.0f, 0.0f);
constexpr float PITCH_KEYMOUSE_HI12_MIT_KD = 1.3f;

constexpr float PITCH_REMOTE_SPEED_MIT_KD = 1.3f; // 遥控器单速度环

// Pitch 重力前馈参数依次为补偿幅值(N*m)、相位(rad)；沿用原值，待实机标定。
Alg::Feedforward::Gravity pitch_gravity_ff(
    0.0f, 0.0f);
// 20 节点重力+双弹簧静态负载前馈缩放系数（按枪管 HI12 角查表，1.0 = 全额生效，LiveWatch 置 0.0 可临时关闭）。
volatile float g_pitch_static_load_ff_scale = 0.0f;
/********************************************************************************** */

ALG::PID::PID yaw_center_encoder_pid(26.5f, 0.0f, 0.0f, YAW_MAX_SPEED_RAD_S, 1000.0f, 100.0f);

ALG::PID::PID yaw_angle_encoder_pid(26.5f, 0.0f, 0.0f, YAW_MAX_SPEED_RAD_S, 1000.0f, 100.0f);
float yaw_angle_kd = 1.3f;  // Yaw 鼠标微调的 MIT 速度反馈增益
float yaw_center_kd = 1.3f; // Yaw 回中的 MIT 速度反馈增益


using Remote = BSP::REMOTE_CONTROL::RemoteController;


Struct_Gimbal_FSM_Config pitch_gimbal_fsm_config;  // pitch 轴的 FSM 配置结构体
Class_Gimbal_FSM pitch_gimbal_fsm;   // 定义 pitch 轴的 FSM 实例

DM4340_State_t dm4340_state[2]; // 下标 0=Yaw ID7，1=Pitch ID8
RemoteData_t RemoteData;


float pitch_target_angle = 0.0f; // 目标角(rad)；此处为原有初值，启动时由编码器和 FSM 覆盖
float pitch_current_angle = 0.0f; // Pitch 当前控制反馈角(rad)

float pitch_target_speed = 0.0f; // 目标角速度(rad/s)：角度分支由外环 PID 产生
float pitch_current_speed = 0.0f; // Pitch 当前控制反馈角速度(rad/s)

ImuFeedbackFSM pitch_imu_feedback_fsm;
bool pitch_using_encoder = true;
YawAutoLqrEso_t pitch_vision_lqr = {};
YawAutoLqrEsoOutput_t pitch_vision_lqr_output = {};
// Pitch 视觉 LQR-ESO：基于 pitch辨识3.csv 枪管 IMU 坐标系 23 参数联合 ISID（t_cmd 25ms 对齐，验证 R^2=0.917）：
// J=0.0907 kg*m^2, B=0.1533 N*m*s/rad, Fc=2.4452 N*m (smooth=0.05 rad/s)；k_theta=35, k_omega=1.3, eso=0 暂关
YawAutoLqrEsoConfig_t pitch_vision_lqr_cfg = {
    0.0907f, 0.1533f, 35.0f, 1.3f, 0.0f, 0.5f, 2.4452f, 0.05f, 0.0f, 0.0f, 4.0f, 0.0f,
    0.0f, 0.0f, 2.0f, 0.1f, 0.0f, 10.0f, -J4340_TORQUE_LIMIT_NM, J4340_TORQUE_LIMIT_NM,
    120.0f, 0U, 0U, 1U
};
YawAutoLqrEso_t pitch_angle_lqi = {};
YawAutoLqrEsoOutput_t pitch_angle_lqi_output = {};
// Pitch 普通角度模式纯力矩 LQI（HI12 在线时遥控/键鼠角度共用，LiveWatch 可在线调参）：
// k_theta=110, k_omega=5.0, k_i=60, 积分限幅 0.15 (最大 9 N*m), 软限 20 N*m, 斜率 350 N*m/s, eso=0
YawAutoLqrEsoConfig_t pitch_angle_lqi_cfg = {
    0.0907f, 0.1533f, 110.0f, 5.0f, 60.0f, 0.15f, 0.0f, 0.05f, 0.0f, 0.0f, 4.0f, 0.0f,
    0.0f, 0.0f, 2.0f, 0.1f, 0.0f, 20.0f, -J4340_TORQUE_LIMIT_NM, J4340_TORQUE_LIMIT_NM,
    350.0f, 0U, 0U, 1U
};
// 角度 LQI 可选电机侧微阻尼（默认 0.0f 纯力矩；过 3.55° 间隙若有撞齿，可在 LiveWatch 给 0.3~0.6 抑制）。
volatile float pitch_angle_lqi_mit_kd = 0.0f;
float pitch_vision_vel_ref = 0.0f;
float pitch_vision_acc_ref = 0.0f;






// Yaw：控制 CAN ID 0x07，反馈 Master ID 0x17，逻辑槽 1，挂载在 FDCAN3。
BSP::Motor::DM::J4340<1> yaw_motor(
    0,{0x17},{0x07},HAL::FDCAN::FdcanDeviceId::HAL_Fdcan3);
static volatile uint8_t yaw_drive_status = 0U;
static Yaw_FSM yaw_fsm;

// Pitch：控制 CAN ID 0x08，反馈 Master ID 0x18，逻辑槽 1，挂载在 FDCAN1。
BSP::Motor::DM::J4340<1> pitch_motor(
    0,{0x18},{0x08},HAL::FDCAN::FdcanDeviceId::HAL_Fdcan1);
static volatile uint8_t pitch_drive_status = 0U;

static void UpdatePitchMotorFeedback();
static void UpdateYawMotorFeedback();





extern "C" void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t)
{
    // H7 上原来的 CAN1/CAN2 两个 bxCAN 接收回调合并为 FDCAN 的单个 RxFifo0 回调。
    // 按 Instance 找到对应设备后把该 FIFO 取空；每取到一帧，
    // receive() 内部会触发 register_rx_callback() 注册的解析器。
    HAL::FDCAN::Frame frame;
    HAL::FDCAN::IFdcanDevice *device = nullptr;

    if (hfdcan->Instance == FDCAN1)
    {
        device = &HAL::FDCAN::get_fdcan_bus_instance().get_fdcan1();
    }
    else if (hfdcan->Instance == FDCAN2)
    {
        device = &HAL::FDCAN::get_fdcan_bus_instance().get_fdcan2();
    }
    else if (hfdcan->Instance == FDCAN3)
    {
        device = &HAL::FDCAN::get_fdcan_bus_instance().get_fdcan3();
    }

    if (device != nullptr)
    {
        while (device->receive(frame))
        {
        }
    }
}

/* 本文件使用 H7 FDCAN 接口，不设置 bxCAN 的 CAN_MCR_ABOM。
   下方在线检查按电机反馈有效性停止输出；这里没有单独实现 FDCAN bus-off 恢复流程。 */

float pitch_error = 0.0f; // 目标减反馈(rad)，计算后将误差归一化到 [-pi, pi]
float pitch_control_output = 0.0f; // Pitch 受限估算力矩(N*m)，并非电机实测力矩
volatile uint8_t gimbal_remote_offline = 0; // 遥控数据无效标志：1=本任务判定失联/异常
volatile uint8_t g_pitch_id_enable = 0U; // VOFA+ (ID_START/ID_STOP/ID_TOGGLE) 或 LiveWatch 触发辨识激励
PitchIdExcitation pitch_id_exc;
static PitchIdUsbCommandParser pitch_id_usb_parser;

extern "C" void PitchId_HandleUsbRx(const uint8_t *buf, uint32_t len)
{
    pitch_id_usb_parser.ApplyToFlag(buf, len, g_pitch_id_enable);
}

// 复位 Pitch 控制器和补偿状态。
static void ResetPitchAnglePids()
{
    pitch_remote_angle_encoder_pid.reset();
    pitch_remote_angle_hi12_pid.reset();
    pitch_keymouse_angle_encoder_pid.reset();
    pitch_keymouse_angle_hi12_pid.reset();
    pitch_remote_speed_hi12_pid.reset();
    pitch_keymouse_speed_hi12_pid.reset();
}

static void ResetPitchControlState()
{
    pitch_control_output = 0.0f;
    pitch_target_speed = 0.0f;
    ResetPitchAnglePids();
    YawAutoLqrEso_Reset(&pitch_angle_lqi, pitch_current_angle, pitch_current_speed);
    pitch_angle_lqi_output = {};
    YawAutoLqrEso_Reset(&pitch_vision_lqr, pitch_current_angle, pitch_current_speed);
    pitch_vision_lqr_output = {};
    pitch_vision_vel_ref = 0.0f;
    pitch_vision_acc_ref = 0.0f;
}

static void ResetYawControlState()
{
    yaw_fsm.Reset();
    yaw_angle_encoder_pid.reset();
    yaw_center_encoder_pid.reset();
}

static bool UpdateMotorEnable(BSP::Motor::DM::DMMotorBase<1> &motor, MotorRecoveryFSM &recovery,
                              bool online, uint8_t drive_status, uint32_t now_tick, bool &was_ready)
{
    if (!online)
    {
        if (was_ready)
        {
            motor.Off(1, BSP::Motor::DM::MIT);
            recovery.Reset();
        }
        else
            motor.ctrl_Mit(1, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f); // 请求新反馈，等待确认驱动状态。
        was_ready = false;
        return false;
    }

    if (recovery.Update(true, drive_status, now_tick) == MotorRecoveryFSM::Request::On)
        motor.On(1, BSP::Motor::DM::MIT);
    was_ready = drive_status == 1U;
    return was_ready;
}

void vofa_send(float x1, float x2, float x3, float x4, float x5, float x6);
void vofa_sendN(const float *data, uint8_t count);


extern "C" void can_send_task(void *argument)
{
    // CAN 任务负责初始化总线、注册反馈回调，并周期性运行云台控制。
    // 延时 1000 个 CMSIS-OS tick，给其他任务和通信外设初始化留出时间。
    osDelay(1000);

/*********************************************************************************** */
// ==================== Pitch 状态机参数 ====================
// Pitch 闭环与机械限位均取 ID8 原始编码器。
// 上下限沿用用户提供的原始编码器角。
pitch_gimbal_fsm_config.angle_step = DegreesToRadians(0.07f); // 单位摇杆每次累加 0.11 度
pitch_gimbal_fsm_config.speed_scale = PITCH_MAX_SPEED_RAD_S; // 满杆对应 10 rad/s
pitch_gimbal_fsm_config.mouse_speed_scale = DegreesToRadians(0.2f);   // 预留鼠标速度比例，当前 FSM 未读取
pitch_gimbal_fsm_config.mouse_angle_scale = DegreesToRadians(0.007f);  // 累计鼠标 Y 位移每像素改变目标 0.013 度
pitch_gimbal_fsm_config.min_angle = PITCH_HI12_MIN_ANGLE_RAD;    // HI12 在线最高点（抬头上限）实测 -34.97°
pitch_gimbal_fsm_config.max_angle = PITCH_HI12_MAX_ANGLE_RAD;    // HI12 在线最低点（低头下限）实测 +0.69°；离线回退编码器 [-95.7°, -67.0°]
pitch_gimbal_fsm_config.limit_angle = 1U; // 限位总开关：保留两端边界目标保护防累加跑飞
pitch_gimbal_fsm_config.limit_upper_torque = 0U; // 最低点不拦正力矩，最高点仍拦负力矩
// 沿用现有限位策略：机械边界收回向外目标，最终发送前拦截向外力矩。
// 到机械边界后，Update_Angle_Limit 收回向外目标，最终 Limit_Torque 拦截向外力矩。
pitch_gimbal_fsm_config.limit_target_angle = 0U; // 遥控、键鼠、视觉目标均使用边界目标保护
pitch_gimbal_fsm_config.normalize_angle = 0U; // Pitch 不做 Yaw 式圈数对齐/角度归一化
pitch_gimbal_fsm_config.continuous_angle = 0U; // 配合上面的归一化关闭，不使用连续圈数展开
pitch_gimbal_fsm.Init(pitch_gimbal_fsm_config, GIMBAL_STATUS_STOP); // 初始停止，运行时由输入决定状态
/************************************************************************************* */

	static uint32_t can2_tick = 0; // 有效遥控分支中的调度拍数，用于 VOFA 分频，不是毫秒时间戳
static bool remote_was_offline = false; // 遥控失联或双下停车后，恢复时用当前反馈重建目标
static bool pitch_motor_was_unready = false; // Pitch 恢复后只重新锚定自身

static uint16_t startup_protect = 0; // 遥控有效且 Pitch 在线时累计的启动保护次数

	// --- 在进入循环前初始化 ---
    // 这行代码执行时会触发 HAL_FDCAN_Start 和开启接收中断     
	HAL::FDCAN::get_fdcan_bus_instance(); // 触发 FDCAN bus 初始化：HAL_FDCAN_Start + 激活中断通知
	    auto &fdcan1 = HAL::FDCAN::get_fdcan_bus_instance().get_device(HAL::FDCAN::FdcanDeviceId::HAL_Fdcan1);
        auto &fdcan2 = HAL::FDCAN::get_fdcan_bus_instance().get_device(HAL::FDCAN::FdcanDeviceId::HAL_Fdcan2);
        auto &fdcan3 = HAL::FDCAN::get_fdcan_bus_instance().get_device(HAL::FDCAN::FdcanDeviceId::HAL_Fdcan3);
    // FDCAN1：Pitch(Tx 0x08 / Rx 0x18)；FDCAN2：摩擦轮 0x202~0x204；FDCAN3：Yaw(Tx 0x07 / Rx 0x17) 与 拨弹轮 0x201。


    fdcan1.register_rx_callback([](const HAL::FDCAN::Frame &frame) {
        if (frame.id == 0x18 && frame.dlc == 8 && !frame.is_extended_id &&
            !frame.is_remote_frame && (frame.data[0] & 0x0F) == 0x08)
        {
            pitch_motor.Parse(frame);
            pitch_drive_status = frame.data[0] >> 4;
        }
    });

    fdcan2.register_rx_callback([](const HAL::FDCAN::Frame &frame) {
        if (frame.id >= 0x202 && frame.id <= 0x204 &&
            frame.dlc == 8 && !frame.is_extended_id && !frame.is_remote_frame)
        {
            friction_motor.Parse(frame);
        }
    });

    fdcan3.register_rx_callback([](const HAL::FDCAN::Frame &frame) {
        if (frame.id == 0x17 && frame.dlc == 8 && !frame.is_extended_id &&
            !frame.is_remote_frame && (frame.data[0] & 0x0F) == 0x07)
        {
            yaw_motor.Parse(frame);
            yaw_drive_status = frame.data[0] >> 4;
        }
        else if (frame.id == 0x201 && frame.dlc == 8 && !frame.is_extended_id &&
            !frame.is_remote_frame)
        {
            feeder_motor.Parse(frame);
        }
    });

// 启动时短暂等待有效的底盘遥控数据；摇杆 -1 是合法值，不用于判断失联。
for (uint32_t wait = 0; wait < 200; wait++)
{
    vTaskDelay(1);
    if (Gimbal485_RemoteOnline())
    {
        break;  // 遥控器数据有效了，提前退出
    }
}

UpdatePitchMotorFeedback();
UpdateYawMotorFeedback();

// 初始目标使用编码器，恢复时按当前反馈源重新锚定。
pitch_current_angle = dm4340_state[1].angle_rad;
pitch_target_angle = pitch_current_angle;

// 两轴启动先失能，进入各自的正常控制分支后再请求使能。
MotorRecoveryFSM pitch_recovery_fsm;
MotorRecoveryFSM yaw_recovery_fsm;
yaw_motor.Off(1, BSP::Motor::DM::MIT);
pitch_motor.Off(1, BSP::Motor::DM::MIT);
vTaskDelay(500); // 等电机上电完成

    bool yaw_wait_for_release = false;
    bool yaw_was_ready = false;
    bool pitch_was_ready = false;
    uint32_t yaw_last_off_tick = 0U;

    // 主循环：采集输入、更新状态机、计算控制量并发送 CAN。
    for(;;)
    {
        UpdateYawMotorFeedback();

        RemoteData_t remote_input{};
        int32_t unused_mouse_delta_x = 0;
        int32_t mouse_delta_y = 0;
        // 同一临界区取出两个轴共用的 DBUS 输入和各自待消费的鼠标位移。
        taskENTER_CRITICAL();
        UpdatePitchMotorFeedback();
        const bool pitch_motor_online = pitch_motor.isConnected(1, 8);
        const uint8_t pitch_status = pitch_drive_status;
        const auto yaw_mouse = Gimbal485_ConsumeYawMouseInput();
        remoteController.ConsumeMouseDelta(unused_mouse_delta_x, mouse_delta_y);
        const bool remote_enabled = yaw_mouse.online && !g_watchdog_rearm_required;
        if (yaw_mouse.online)
        {
            remote_input.chassis_vx = remoteController.get_left_y();
            remote_input.chassis_vy = remoteController.get_left_x();
            remote_input.gimbal_pitch = remoteController.get_right_y();
            remote_input.s1 = remoteController.get_s1();
            remote_input.s2 = remoteController.get_s2();
            remote_input.mouse_x = remoteController.get_mouseX();
            remote_input.mouse_y = remoteController.get_mouseY();
            remote_input.mouse_z = remoteController.get_mouseZ();
            remote_input.mouse_left = remoteController.get_mouseLeft() ? 1 : 0;
            remote_input.mouse_right = remoteController.get_mouseRight() ? 1 : 0;
            remote_input.keyboard = remoteController.get_keyboard();
        }
        const bool valid_switches = remote_input.s1 >= Remote::UP && remote_input.s1 <= Remote::MIDDLE &&
                                    remote_input.s2 >= Remote::UP && remote_input.s2 <= Remote::MIDDLE;
        RemoteData = remote_enabled && valid_switches ? remote_input : RemoteData_t{};
        taskEXIT_CRITICAL();

        // 停车时也更新 HI12 健康状态和反馈，供 VOFA 显示。
        taskENTER_CRITICAL();
        const uint32_t pitch_imu_tick = HAL_GetTick();
        const bool pitch_imu_online = imu.GetFrameCount() != 0U && pitch_imu_tick - imu.GetLastFrameMs() < 100U;
        const ImuFeedbackFSM::Sample pitch_imu_sample = {
            0.0f, PITCH_IMU_SIGN * DegreesToRadians(imu.GetAngle(1)),
            0.0f, PITCH_IMU_SIGN * DegreesToRadians(imu.GetGyro(0))
        };
        taskEXIT_CRITICAL();
        const bool pitch_feedback_source_changed =
            pitch_imu_feedback_fsm.Update(pitch_imu_online, pitch_imu_sample, HAL_GetTick());
        pitch_using_encoder = pitch_imu_feedback_fsm.UsingEncoder();
        pitch_current_angle = pitch_using_encoder ? dm4340_state[1].angle_rad : pitch_imu_sample.pitch_rad;
        pitch_current_speed = pitch_using_encoder ? dm4340_state[1].velocity_rads : pitch_imu_sample.pitch_speed_rad_s;

        const bool double_down = remote_enabled && remote_input.s1 == Remote::DOWN && remote_input.s2 == Remote::DOWN;
         if (!remote_enabled || !valid_switches || double_down)
        {
            gimbal_remote_offline = !remote_enabled || !valid_switches;
            // 安全停车期间没有有效的键鼠释放帧。
            if (yaw_fsm.Is_Target_Valid())
                yaw_wait_for_release = true;
            ResetYawControlState();
            yaw_was_ready = false;
            pitch_was_ready = false;

            const uint32_t now_tick = HAL_GetTick();
            if (yaw_recovery_fsm.Update(false, MotorRecoveryFSM::UNKNOWN_DRIVE_STATUS, now_tick) ==
                MotorRecoveryFSM::Request::Off)
            {
                yaw_motor.Off(1, BSP::Motor::DM::MIT);
                yaw_last_off_tick = now_tick;
            }
            if (pitch_recovery_fsm.Update(false, MotorRecoveryFSM::UNKNOWN_DRIVE_STATUS, now_tick) ==
                MotorRecoveryFSM::Request::Off)
                pitch_motor.Off(1, BSP::Motor::DM::MIT);
            remote_was_offline = true;
            const uint8_t stop_switch = double_down ? static_cast<uint8_t>(Remote::DOWN) : 0U;
            input_dispatcher.Update(stop_switch, stop_switch, 0U, false, false);
            g_pitch_id_enable = 0U;
            pitch_id_exc.Reset();
            ResetPitchControlState();
        }
         else   //遥控器正常，看门狗正常
         {
        // 普通 MIT 速度环按电机速度估算力矩，视觉控制再选用 HI12 角速度。
        pitch_current_speed = dm4340_state[1].velocity_rads;
        if (remote_was_offline)
        {
            yaw_recovery_fsm.Reset();
            pitch_recovery_fsm.Reset();
        }
        input_dispatcher.Update(
            remote_input.s1,
            remote_input.s2,
            remote_input.keyboard,
            remote_input.mouse_left != 0,
            remote_input.mouse_right != 0
        );
        const InputSource input_source = input_dispatcher.GetSource();
        const bool is_keymouse = input_source == InputSource::KeyMouse;
        // 相机 Yaw：按状态计算速度，并在发送前处理限位和失联。
        {
            Struct_Yaw_Input input{};
            input.is_keymouse = is_keymouse;
            input.enabled = pitch_motor_online;
            input.pitch_deg = dm4340_state[1].angle_deg;
            input.mouse_active = yaw_mouse.mouse_active;
            input.reanchor = yaw_mouse.reanchor;
            input.mouse_delta_x = yaw_mouse.mouse_delta_x;

            taskENTER_CRITICAL();
            const uint32_t now_tick = HAL_GetTick();
            const bool online = yaw_motor.isConnected(1, 7);
            const uint8_t drive_status = yaw_drive_status;
            const float feedback_angle = yaw_motor.getAngleRad(1);
            const float feedback_speed = yaw_motor.getVelocityRads(1);
            taskEXIT_CRITICAL();

            const bool mouse_active = is_keymouse && input.mouse_active;
            // 角度越界由 Yaw FSM 停止输出，驱动保持使能。
            const bool finite_feedback = std::isfinite(feedback_angle) && std::isfinite(feedback_speed);
            const bool ready = online && finite_feedback && drive_status == 1U;

            const bool target_valid = yaw_fsm.Is_Target_Valid();
            const bool interrupted = target_valid && (!ready || yaw_mouse.reset);
            // 失联时的空输入不能当成松手，必须收到一帧有效的键鼠释放。
            if (interrupted && mouse_active)
                yaw_wait_for_release = true;
            else if (is_keymouse && !mouse_active)
                yaw_wait_for_release = false;

            const bool inhibit_enable = (target_valid && yaw_mouse.reset) ||
                                        (online && (!finite_feedback || drive_status > 1U));
            if (inhibit_enable)
            {
                if (yaw_was_ready || yaw_recovery_fsm.HasPendingOn() ||
                    (online && drive_status == 1U &&
                     now_tick - yaw_last_off_tick >= MotorRecoveryFSM::ENABLE_RETRY_MS))
                {
                    yaw_motor.Off(1, BSP::Motor::DM::MIT);
                    yaw_last_off_tick = now_tick;
                }
                yaw_recovery_fsm.Reset();
                yaw_was_ready = false;
            }

            if (inhibit_enable ||
                !UpdateMotorEnable(yaw_motor, yaw_recovery_fsm, online, drive_status, now_tick, yaw_was_ready))
            {
                ResetYawControlState();
            }
            else
            {
                const auto previous_mode = yaw_fsm.Get_Mode();
                // 键鼠档自动使能；失联恢复后等待右键释放期间保持零力矩。
                if (is_keymouse && yaw_wait_for_release)
                    yaw_fsm.Reset();
                else
                    yaw_fsm.Update(input, feedback_angle, now_tick);
                const auto mode = yaw_fsm.Get_Mode();
                if (mode != previous_mode || input.reanchor || mode == Yaw_FSM::Mode::Stop)
                {
                    yaw_angle_encoder_pid.reset();
                    yaw_center_encoder_pid.reset();
                }

                float target_speed = 0.0f;
                float mit_kd = 0.0f;
                const float target_angle = yaw_fsm.Get_Target_Angle();
                if (mode == Yaw_FSM::Mode::Mouse)
                {
                    target_speed = yaw_angle_encoder_pid.UpDate(target_angle, feedback_angle);
                    mit_kd = yaw_angle_kd;
                }
                else if (mode == Yaw_FSM::Mode::Center)
                {
                    const float pid_speed = yaw_center_encoder_pid.UpDate(target_angle, feedback_angle);
                    target_speed = std::clamp(pid_speed, -Yaw_FSM::CENTER_SPEED_RAD_S, Yaw_FSM::CENTER_SPEED_RAD_S);
                    mit_kd = yaw_center_kd;
                }

                float torque_command = 0.0f;
                if (!std::isfinite(mit_kd) || mit_kd <= 0.0f)
                {
                    mit_kd = 0.0f;
                }
                else
                {
                    // 与 Pitch 一样，正常由 MIT 速度反馈闭环，保护触发时改发限幅后的直接力矩。
                    const float estimated_torque = mit_kd * (target_speed - feedback_speed);
                    const float limited_torque = yaw_fsm.Limit_Torque(estimated_torque, feedback_angle);
                    if (yaw_fsm.Is_Soft_Limit_Active(feedback_angle) || limited_torque != estimated_torque)
                    {
                        mit_kd = 0.0f;
                        torque_command = limited_torque;
                    }
                }
                yaw_motor.ctrl_Mit(1, 0.0f, target_speed, 0.0f, mit_kd, torque_command);
            }
        }

        gimbal_remote_offline = 0;
        if (!is_keymouse)
        {
            // 遥控器档丢弃鼠标累计量，避免切到键鼠后继承此前移动。
            mouse_delta_y = 0;
        }




        
/******************************************************************** */
// 每轮提交最新快照，收到回复后即可发送；无回复最多等待 2ms，未使用字段归零。
// 仅发送操作输入，协议不包含云台 IMU 字段。
// Chassis transmits control data and the gimbal replies with yaw only.
 // tick 用于分频发送和周期任务调度。
 can2_tick++;/************************************************************************************** */

/************************************************************************************** */
  const bool pitch_motor_ready = UpdateMotorEnable(pitch_motor, pitch_recovery_fsm, pitch_motor_online,
                                                   pitch_status, HAL_GetTick(), pitch_was_ready);
  // Pitch 驱动未确认使能时保持 STOP，恢复后从当前角度接管。
  if (!pitch_motor_ready)
  {
      pitch_motor_was_unready = true;
      ResetPitchControlState();
  }
  else if (pitch_motor_was_unready || remote_was_offline)
  {
      pitch_gimbal_fsm.ReAnchor(pitch_current_angle);
      ResetPitchControlState();
      pitch_motor_was_unready = false;
      mouse_delta_y = 0;
  }
  remote_was_offline = false;

  if (pitch_motor_ready && pitch_feedback_source_changed)
  {
      pitch_gimbal_fsm.ReAnchor(pitch_current_angle);
      ResetPitchControlState();
      mouse_delta_y = 0;
  }

/************************************************************************************** */
//判断为何种模式

if (startup_protect < 500)
{
    // 前 500 次 Pitch 在线的有效更新强制 STOP；Pitch 掉线不累计。
    if (pitch_motor_online) startup_protect++;
    Struct_Gimbal_Input stop_input = {};
    stop_input.s1 = Remote::DOWN;
    stop_input.s2 = Remote::DOWN;
    pitch_gimbal_fsm.Update(stop_input, pitch_current_angle);
}
else
{
    /************************************************************************************* */
    // FSM 内部自行判断模式：传入原始输入，FSM 根据 s1/s2/键鼠 自行决定
    // 遥控双下为 STOP；其他档位沿用 FSM 的角度/速度映射。
    // 视觉模式仅在 HI12 健康且 vision_target 有效/新鲜时允许进入，由 YawAutoLqrEso 执行纯力矩控制。
    BSP::Vision::VisionTarget::Snapshot pitch_vision_snapshot{};
    taskENTER_CRITICAL();
    pitch_vision_snapshot = vision_target.GetSnapshot();
    taskEXIT_CRITICAL();
    const bool pitch_vision_valid = !pitch_using_encoder && pitch_vision_snapshot.valid;
    pitch_vision_vel_ref = pitch_vision_valid ? pitch_vision_snapshot.pitch_velocity : 0.0f;
    pitch_vision_acc_ref = pitch_vision_valid ? pitch_vision_snapshot.pitch_acceleration : 0.0f;

    Struct_Gimbal_Input pitch_input = {};
    pitch_input.s1       = remote_input.s1;
    pitch_input.s2       = remote_input.s2;
    pitch_input.is_keymouse = is_keymouse;
    pitch_input.joystick_speed = -remote_input.gimbal_pitch;
    pitch_input.mouse_speed = static_cast<float>(remote_input.mouse_y);
    pitch_input.mouse_angle_delta = -static_cast<float>(mouse_delta_y); // Pitch 目标角与鼠标 Y 累计位移反向
    pitch_input.mouse_dx = remote_input.mouse_x;
    pitch_input.mouse_dy = remote_input.mouse_y;
    pitch_input.mouse_right_held = input_dispatcher.IsVisionMode();
    pitch_input.vision_ready = pitch_vision_valid;
    pitch_input.vision_fresh = pitch_vision_snapshot.fresh;
    pitch_input.vision_angle = pitch_vision_snapshot.pitch_angle;
    if (!pitch_motor_ready)
    {
        pitch_input = {};
        pitch_input.s1 = Remote::DOWN;
        pitch_input.s2 = Remote::DOWN;
    }
    pitch_gimbal_fsm.Update(pitch_input, pitch_current_angle);
}

// Pitch 在线时用原始编码器更新机械限位。
// 第一个角用于与 min/max 比较；第二个角用于收回向外目标。
// 到机械边界且目标仍向外时，收回到当前控制角；最终再拦截向外力矩。
// HI12 在线时按枪管 HI12 角限位（[-34.97°, +0.69°]）；离线回退编码器时自动切回编码器限位（[-95.7°, -67.0°]）。
const float pitch_limit_min = pitch_using_encoder ? PITCH_ENC_MIN_ANGLE_RAD : PITCH_HI12_MIN_ANGLE_RAD;
const float pitch_limit_max = pitch_using_encoder ? PITCH_ENC_MAX_ANGLE_RAD : PITCH_HI12_MAX_ANGLE_RAD;
const float pitch_limit_feedback = pitch_using_encoder ? dm4340_state[1].angle_rad : pitch_current_angle;
pitch_gimbal_fsm_config.min_angle = pitch_limit_min;
pitch_gimbal_fsm_config.max_angle = pitch_limit_max;
pitch_gimbal_fsm.Set_Angle_Limit_Bounds(pitch_limit_min, pitch_limit_max);
if (pitch_motor_online)
    pitch_gimbal_fsm.Update_Angle_Limit(pitch_limit_feedback, pitch_current_angle);
const uint8_t pitch_mode_changed = pitch_gimbal_fsm.Take_Mode_Changed_Flag();
const uint8_t pitch_limit_reset = pitch_gimbal_fsm.Take_Limit_Reset_Flag();

// Pitch 参数辨识激励更新：仅在启动保护完成且 Pitch 使能后允许运行；g_pitch_id_enable==0 时不影响原控制。
if (!pitch_motor_ready || startup_protect < 500U)
{
    if (pitch_id_exc.IsActive())
    {
        g_pitch_id_enable = 0U;
        pitch_id_exc.Reset();
    }
}
else
{
    const bool pitch_id_toggled = pitch_id_exc.Update(
        g_pitch_id_enable != 0U, dm4340_state[1].angle_rad, HAL_GetTick());
    if (pitch_id_exc.WasAborted())
    {
        g_pitch_id_enable = 0U;
    }
    if (pitch_id_toggled)
    {
        pitch_gimbal_fsm.ReAnchor(pitch_current_angle);
        ResetPitchControlState();
    }
}

// Take_* 返回后清除标志：模式/输入源切换或目标保护引起的复位在本周期控制计算前处理。
// 本周期末 Limit_Torque 产生的新标志则留待下一周期处理，避免旧积分和观测状态继续向外推。
if (pitch_mode_changed != 0U || pitch_limit_reset != 0U)
{
    ResetPitchAnglePids();
    YawAutoLqrEso_Reset(&pitch_angle_lqi, pitch_current_angle, pitch_current_speed);
    pitch_angle_lqi_output = {};
    YawAutoLqrEso_Reset(&pitch_vision_lqr, pitch_current_angle, pitch_current_speed);
    pitch_vision_lqr_output = {};
}

// 完成目标保护后再取目标，确保 PID 不使用已被 FSM 撤回的向外目标。
pitch_target_angle = pitch_gimbal_fsm.Get_Target_Angle();
const bool pitch_in_vision =
    !pitch_using_encoder && pitch_gimbal_fsm.Get_Now_Status_Serial() == GIMBAL_STATUS_VISION;
if (pitch_in_vision && pitch_mode_changed == 0U && pitch_limit_reset == 0U)
{
    pitch_current_speed = pitch_imu_sample.pitch_speed_rad_s;
    const bool at_min = pitch_gimbal_fsm_config.limit_angle != 0U &&
                        pitch_limit_feedback <= pitch_gimbal_fsm_config.min_angle;
    const bool at_max = pitch_gimbal_fsm_config.limit_angle != 0U &&
                        pitch_limit_feedback >= pitch_gimbal_fsm_config.max_angle;
    if ((at_min && pitch_vision_vel_ref < 0.0f) || (at_max && pitch_vision_vel_ref > 0.0f))
        pitch_vision_vel_ref = 0.0f;
    if ((at_min && pitch_vision_acc_ref < 0.0f) || (at_max && pitch_vision_acc_ref > 0.0f))
        pitch_vision_acc_ref = 0.0f;
}
else
{
    if (pitch_in_vision) pitch_current_speed = pitch_imu_sample.pitch_speed_rad_s;
    pitch_vision_vel_ref = 0.0f;
    pitch_vision_acc_ref = 0.0f;
}

pitch_error = pitch_target_angle - pitch_current_angle;
// 目标和选定反馈均为弧度，将 Pitch 误差归一化到 [-pi, pi]。
while (pitch_error > kPi)  pitch_error -= kTwoPi;
while (pitch_error < -kPi) pitch_error += kTwoPi;

/********************************************************************************* */
 // 重力补偿按当前生效参考系计算水平角：IMU 模式下 0 rad 即水平，回退编码器时扣除实测水平零点。
 const float pitch_gravity_angle = pitch_using_encoder
     ? (dm4340_state[1].angle_rad - PITCH_ENCODER_HORIZONTAL_RAD)
     : pitch_current_angle;
 pitch_gravity_ff.GravityFeedforward(pitch_gravity_angle);
 // 叠加 20 节点重力+双弹簧静态负载查表前馈（优先按枪管 HI12 角 CH7 索引，避开电机侧间隙；HI12 离线时回退编码器映射）。
 const float pitch_static_load_output = g_pitch_static_load_ff_scale *
     (pitch_using_encoder
          ? PitchStaticLoadTable::EvaluateFromEncoderFallback(dm4340_state[1].angle_rad)
          : PitchStaticLoadTable::Evaluate(pitch_current_angle));
 const float pitch_gravity_output = pitch_gravity_ff.getFeedforward() + pitch_static_load_output;
 float pitch_mit_kd = 0.0f;
 float pitch_feedforward = 0.0f;
 // Pitch STOP 时不进入角度/速度控制计算。
 if (pitch_gimbal_fsm.Get_Control_Type() == GIMBAL_CONTROL_STOP)
{
    pitch_target_speed = 0.0f;
    pitch_control_output = 0.0f;
    ResetPitchAnglePids();
    YawAutoLqrEso_Reset(&pitch_angle_lqi, pitch_current_angle, pitch_current_speed);
    pitch_angle_lqi_output = {};
    YawAutoLqrEso_Reset(&pitch_vision_lqr, pitch_current_angle, pitch_current_speed);
    pitch_vision_lqr_output = {};
}
 // 角度模式：HI12 在线且非视觉时使用主控角度-速度双环 PID 纯力矩（mit_kd=0）；回退编码器时保留原外环 PID + MIT 速度环。
 else if (pitch_gimbal_fsm.Get_Control_Type() == GIMBAL_CONTROL_ANGLE)
{
    if (!pitch_using_encoder && pitch_gimbal_fsm.Get_Now_Status_Serial() != GIMBAL_STATUS_VISION)
    {
        YawAutoLqrEso_Reset(&pitch_angle_lqi, pitch_current_angle, pitch_current_speed);
        pitch_angle_lqi_output = {};
        auto &pitch_angle_pid = is_keymouse ? pitch_keymouse_angle_hi12_pid : pitch_remote_angle_hi12_pid;
        auto &pitch_speed_pid = is_keymouse ? pitch_keymouse_speed_hi12_pid : pitch_remote_speed_hi12_pid;
        pitch_target_speed = pitch_angle_pid.UpDate(pitch_error, 0.0f);
        const float pitch_speed_torque = pitch_speed_pid.UpDate(pitch_target_speed, pitch_current_speed);
        pitch_mit_kd = 0.0f;
        pitch_feedforward = pitch_speed_torque + pitch_gravity_output;
    }
    else
    {
        YawAutoLqrEso_Reset(&pitch_angle_lqi, pitch_current_angle, pitch_current_speed);
        pitch_angle_lqi_output = {};
        pitch_remote_speed_hi12_pid.reset();
        pitch_keymouse_speed_hi12_pid.reset();
        auto &pitch_angle_pid = is_keymouse
            ? (pitch_using_encoder ? pitch_keymouse_angle_encoder_pid : pitch_keymouse_angle_hi12_pid)
            : (pitch_using_encoder ? pitch_remote_angle_encoder_pid : pitch_remote_angle_hi12_pid);
        pitch_target_speed = pitch_angle_pid.UpDate(pitch_error, 0.0f);
        pitch_mit_kd = is_keymouse
            ? (pitch_using_encoder ? PITCH_KEYMOUSE_ENCODER_MIT_KD : PITCH_KEYMOUSE_HI12_MIT_KD)
            : (pitch_using_encoder ? PITCH_REMOTE_ANGLE_ENCODER_MIT_KD : PITCH_REMOTE_ANGLE_HI12_MIT_KD);
        pitch_feedforward = pitch_gravity_output;
    }
}
 // 遥控速度档直接给 MIT 目标速度，保留重力补偿。
 else if (pitch_gimbal_fsm.Get_Control_Type() == GIMBAL_CONTROL_SPEED)
{
    YawAutoLqrEso_Reset(&pitch_angle_lqi, pitch_current_angle, pitch_current_speed);
    pitch_angle_lqi_output = {};
    pitch_remote_speed_hi12_pid.reset();
    pitch_keymouse_speed_hi12_pid.reset();
    pitch_target_speed = pitch_gimbal_fsm.Get_Control_Output();
    pitch_mit_kd = PITCH_REMOTE_SPEED_MIT_KD;
    pitch_feedforward = pitch_gravity_output;
}
 if (!pitch_using_encoder && pitch_gimbal_fsm.Get_Now_Status_Serial() == GIMBAL_STATUS_VISION)
{
    YawAutoLqrEso_Reset(&pitch_angle_lqi, pitch_current_angle, pitch_current_speed);
    pitch_angle_lqi_output = {};
    pitch_remote_speed_hi12_pid.reset();
    pitch_keymouse_speed_hi12_pid.reset();
    const YawAutoLqrEsoFeedback_t lqr_fb = {
        pitch_current_angle,
        pitch_current_speed,
        dm4340_state[1].torque_nm,
        1U
    };
    const YawAutoLqrEsoReference_t lqr_ref = {
        pitch_current_angle + pitch_error,
        pitch_vision_vel_ref,
        pitch_vision_acc_ref
    };
    YawAutoLqrEso_Calc(&pitch_vision_lqr, &pitch_vision_lqr_cfg, &lqr_fb, &lqr_ref,
                       0.001f, &pitch_vision_lqr_output);
    pitch_target_speed = pitch_vision_vel_ref;
    pitch_mit_kd = 0.0f;
    pitch_feedforward = pitch_vision_lqr_output.tau_cmd_nm + pitch_gravity_output;
}
 else
{
    YawAutoLqrEso_Reset(&pitch_vision_lqr, pitch_current_angle, pitch_current_speed);
    pitch_vision_lqr_output = {};
}

 // 辨识激励激活时切换为主控角度-速度双环纯力矩（mit_kd=0），使 CH3 严格等于下发指令；随后仍经过 +/-27 N*m 与 Limit_Torque 保护。
 if (pitch_id_exc.IsActive())
{
    pitch_target_angle = pitch_id_exc.GetTargetAngleInControlFrame(
        dm4340_state[1].angle_rad, pitch_current_angle);
    pitch_target_speed = pitch_id_exc.omega_ref_rad_s;
    pitch_mit_kd = 0.0f;
    pitch_feedforward = pitch_id_exc.ComputePureTorqueCommand(
        dm4340_state[1].angle_rad, dm4340_state[1].velocity_rads, pitch_gravity_output);
    ResetPitchAnglePids();
    YawAutoLqrEso_Reset(&pitch_angle_lqi, pitch_current_angle, pitch_current_speed);
    pitch_angle_lqi_output = {};
    YawAutoLqrEso_Reset(&pitch_vision_lqr, pitch_current_angle, pitch_current_speed);
    pitch_vision_lqr_output = {};
}

/********************************************************************************** */
        // Kp=0：按本周期反馈估算 MIT 合成力矩，原有保护作用于总量而非仅前馈。
        const float pitch_estimated_torque =
            pitch_mit_kd * (pitch_target_speed - pitch_current_speed) + pitch_feedforward;
        pitch_control_output = pitch_estimated_torque;
        // 第一层：主控 +/-27 N*m 限幅，与用户给定的 J4340 力矩范围对齐。
        pitch_control_output = BSP::Motor::DM::ClampMitCommandValue(
            pitch_control_output, -J4340_TORQUE_LIMIT_NM, J4340_TORQUE_LIMIT_NM);

        // 第二层：Pitch 在下限拦负，保留上限正力矩支撑/制动。
        // 等于边界也拦截，朝范围内的制动/回退力矩允许通过；这里不主动规划减速轨迹。
        // 必须放在全部补偿之后，否则后加的惯量或重力前馈可能重新产生向外力矩。
        pitch_control_output = pitch_gimbal_fsm.Limit_Torque(pitch_control_output);

        // 方向限位生效期间始终关闭 MIT 速度反馈，避免电机随后自行生成向外力矩。
        // 限位判断与 Update_Angle_Limit 共用同一反馈源（HI12 在线取枪管角，离线回退编码器）。
        const bool pitch_torque_limit_active = pitch_gimbal_fsm_config.limit_angle != 0U &&
            (pitch_limit_feedback <= pitch_gimbal_fsm_config.min_angle ||
             (pitch_gimbal_fsm_config.limit_upper_torque != 0U &&
              pitch_limit_feedback >= pitch_gimbal_fsm_config.max_angle));
        if (pitch_torque_limit_active || pitch_control_output != pitch_estimated_torque)
        {
            pitch_mit_kd = 0.0f;
            pitch_feedforward = pitch_control_output;
        }

        // 最终发送保护：Pitch 驱动未确认使能时力矩清零。
        if (!pitch_motor_ready)
        {
            pitch_target_speed = 0.0f;
            pitch_control_output = 0.0f;
            pitch_mit_kd = 0.0f;
            pitch_feedforward = 0.0f;
        }

            // MIT 参数顺序为电机槽、位置(rad)、速度(rad/s)、Kp、Kd、力矩(N*m)。
            // IMU 纯力矩模式或保护触发时 Kd=0，速度项同时置 0 只发力矩；编码器模式由 MIT 速度环闭环。
            const float pitch_mit_velocity = (pitch_mit_kd == 0.0f) ? 0.0f : pitch_target_speed;
            if (pitch_motor_ready)
                pitch_motor.ctrl_Mit(1, 0.0f, pitch_mit_velocity, 0.0f, pitch_mit_kd, pitch_feedforward);
        // UART10 的 VOFA 六通道 JustFloat 帧为 28 字节；当前每 4 个调度拍尝试 DMA 发送一次。
        // 发送发生在有效控制分支；实际频率取决于任务周期及故障跳过，不是固定每 10 ms。
        
        
            // if ((can2_tick % 4) == 0)
            // {
            //     vofa_send(
            //         pitch_target_angle,       // 通道 1：Pitch 目标角，rad
            //         pitch_current_angle,      // 通道 2：Pitch 选定反馈角，rad
            //         pitch_target_speed,              // 通道 3：Pitch 目标角速度，rad/s
            //         pitch_current_speed,       // 通道 4：Pitch 选定反馈角速度，rad/s
            //         pitch_target_angle,      // 通道 5：再次发送 Pitch 目标角，当前与通道 1 重复
            //         pitch_control_output      // 通道 6：Pitch 受限估算力矩，N*m（非实测）
            //     );
            // }
        

         }



        // 通信采样：与原控制解耦，停车时仍回传姿态和反馈有效性。
        float camera_q[4];
        taskENTER_CRITICAL();
        const bool imu_online = imu.GetFrameCount() != 0U && HAL_GetTick() - imu.GetLastFrameMs() < 100U;
        for (unsigned i = 0; i < 4; ++i) camera_q[i] = imu.GetQuaternion(i);
        taskEXIT_CRITICAL();
        BoardLink::GimbalData feedback{};
        float q_norm_sq = 0.0f;
        for (unsigned i = 0; i < 4; ++i) q_norm_sq += camera_q[i] * camera_q[i];
        if (imu_online && std::isfinite(q_norm_sq) && q_norm_sq > 0.0f)
        {
            const float norm = std::sqrt(q_norm_sq);
            for (unsigned i = 0; i < 4; ++i) feedback.q[i] = camera_q[i] / norm;
            feedback.valid_flags |= BoardLink::kImuValid;
        }
        taskENTER_CRITICAL();
        const float yaw_raw = yaw_motor.getAngleRad(1);
        const float pitch_raw = pitch_motor.getAngleRad(1);
        if (yaw_motor.isConnected(1, 7) && std::isfinite(yaw_raw))
        {
            feedback.yaw_encoder = yaw_raw - DegreesToRadians(BoardLink::kYawForwardDeg);
            feedback.valid_flags |= BoardLink::kYawValid;
        }
        if (pitch_motor.isConnected(1, 8) && std::isfinite(pitch_raw))
        {
            feedback.pitch_encoder = pitch_raw - PITCH_ENCODER_HORIZONTAL_RAD;
            feedback.valid_flags |= BoardLink::kPitchValid;
        }
        const bool vision_requested =
            (remote_input.s1 == Remote::MIDDLE && remote_input.s2 == Remote::MIDDLE &&
             input_dispatcher.IsRightButtonHeld()) ||
            (remote_input.s1 == Remote::UP && remote_input.s2 == Remote::UP);
        feedback.mode = remote_enabled && valid_switches && vision_requested &&
                        startup_protect >= 500U && yaw_drive_status == 1U && pitch_drive_status == 1U &&
                        feedback.valid_flags == BoardLink::kFeedbackAllValid ? 1U : 0U;
        taskEXIT_CRITICAL();
        Gimbal485_UpdateFeedback(feedback);
        // USB JustFloat CH0–14：角度/角速度统一转为 ° 和 °/s，CH9/CH10 直接发 HI12 原始数据。
        taskENTER_CRITICAL();
        const float hi12_raw_pitch_deg = imu.GetAngle(1);
        const float hi12_raw_gyro_x_dps = imu.GetGyro(0);
        taskEXIT_CRITICAL();
        const bool pitch_motor_enabled =
            (feedback.valid_flags & BoardLink::kPitchValid) != 0U && pitch_drive_status == 1U;
        vofa_send_pitch_id_sample(
            static_cast<float>(HAL_GetTick()) * 0.001f,
            pitch_current_angle * RAD_TO_DEG,
            pitch_current_speed * RAD_TO_DEG,
            pitch_control_output,
            dm4340_state[1].torque_nm,
            dm4340_state[1].angle_deg,
            dm4340_state[1].velocity_rads * RAD_TO_DEG,
            hi12_raw_pitch_deg,
            hi12_raw_gyro_x_dps,
            pitch_target_angle * RAD_TO_DEG,
            pitch_target_speed * RAD_TO_DEG,
            pitch_imu_online,
            pitch_using_encoder,
            pitch_motor_enabled,
            static_cast<uint8_t>(pitch_id_exc.state));

        Watchdog_RecordHeartbeat(WATCHDOG_TASK_CAN_SEND);
        vTaskDelay(1); // 相对延时 1 个 FreeRTOS tick；实际循环周期还包含本周期执行时间
    }
}







// 辅助安全检查接口：本任务主循环另有按轴零力矩保护，不依赖此函数执行。
// 此函数更新在线/蜂鸣器状态并清除共享 remote 输入，没有直接发送零力矩 CAN 帧。
void SafetyCheck()
{
    // 遍历所有电机
    for (int i = 1; i <= 1; i++)
    {
        // 逻辑槽 1 对应物理 ID8 的 Pitch。
        if (!pitch_motor.isConnected(i, 8))
        {
            // 电机 i 掉线了！
            // 蜂鸣器会自动报警

            // 清除共享输入和档位，阻止继续使用此前操作；实际电机零力矩发送在主循环保护中。
			remote.chassis_vx = 0.0f;
			remote.chassis_vy = 0.0f;
			remote.gimbal_yaw = 0.0f;
			remote.gimbal_pitch = 0.0f;
			remote.s1 = 0;
			remote.s2 = 0;
        }
    }

    // 或者直接获取掉线的电机编号
    uint8_t offline_motor = pitch_motor.getOfflineStatus();
	
    // 返回 0 表示都在线
    // 非零值表示驱动报告的掉线电机；当前只配置一台 Pitch J4340，返回值在本函数中未进一步使用。

}

//开vofa软件的justfloat模式
uint8_t send_str2[sizeof(float) * 31]; // 30 个数据和 1 个帧尾，共 124 字节
// 可变通道 JustFloat 发送：USB CDC-HS 路径，最多 30 个 float，另附 4 字节帧尾。
// USB 未就绪或正在发送时直接跳过；与下方六通道 UART10 DMA 发送接口不同。
void vofa_sendN(const float *data, uint8_t count)
{
    if (data == nullptr || count == 0)
    {
        return;
    }

    if (count > 30)
    {
        count = 30;
    }

    USBD_CDC_HandleTypeDef *hcdc = static_cast<USBD_CDC_HandleTypeDef*>(hUsbDeviceHS.pClassData);
    if (hcdc == nullptr || hcdc->TxState != 0)
    {
        return;
    }

    memcpy(send_str2, data, sizeof(float) * count);
    const uint32_t tail = 0x7F800000;
    memcpy(&send_str2[sizeof(float) * count], &tail, sizeof(tail));

    CDC_Transmit_HS(send_str2, static_cast<uint16_t>(sizeof(float) * (count + 1)));
}

// USB JustFloat, CH0..29. Read the latest snapshots without waiting for either sensor.
[[maybe_unused]] static void vofa_send_imu(const BMI088_State &bmi)
{
    // Skip HI12 sampling and packing if USB cannot accept this frame.
    const auto *cdc = static_cast<const USBD_CDC_HandleTypeDef *>(hUsbDeviceHS.pClassData);
    if (hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED || !cdc || cdc->TxState != 0) return;

    float ch[30];
    ch[4] = bmi.online;

    // USART10 DMA/IDLE updates all HI12 fields in interrupt context.
    taskENTER_CRITICAL();
    const uint32_t now_ms = HAL_GetTick();
    const uint32_t rx_ms = imu.GetLastFrameMs();
    const uint32_t frames = imu.GetFrameCount();
    ch[9]  = imu.GetAngle(2);
    ch[10] = imu.GetAngle(1);
    ch[11] = imu.GetAngle(0);
    ch[15] = imu.GetGyro(0);
    ch[16] = imu.GetGyro(1);
    ch[17] = imu.GetGyro(2);
    ch[24] = imu.GetAcc(0);
    ch[25] = imu.GetAcc(1);
    ch[26] = imu.GetAcc(2);
    taskEXIT_CRITICAL();

    constexpr float rad_to_deg = 180.0f / kPi;
    ch[0] = now_ms * 0.001f;                // HAL time, s
    ch[1] = bmi.gyro_timestamp_us * 1e-6f;  // TIM2, s
    ch[2] = bmi.accel_timestamp_us * 1e-6f;
    ch[3] = rx_ms * 0.001f;                 // HI12 valid frame arrival, HAL time, s
    ch[5] = frames != 0 && now_ms - rx_ms < 100U;
    for (unsigned i = 0; i < 3; ++i)
    {
        ch[6 + i] = bmi.euler_rad[i] * rad_to_deg;          // Yaw, Pitch, Roll
        ch[12 + i] = bmi.gyro_cal_rad_s[i] * rad_to_deg;   // corrected XYZ, deg/s
        ch[18 + i] = bmi.gyro_rad_s[i] * rad_to_deg;       // raw XYZ, deg/s
        ch[21 + i] = bmi.accel_mps2[i];                    // XYZ, m/s^2
        ch[24 + i] *= 9.80665f;
    }
    ch[27] = bmi.temperature_c;
    ch[28] = static_cast<float>(frames);
    ch[29] = static_cast<float>(bmi.sample_overruns);
    vofa_sendN(ch, 30);
}

void vofa_send_usb_sample(float x0, float x1, float x2, float x3)
{
    const float data[4] = {x0, x1, x2, x3};
    vofa_sendN(data, 4);
}

void vofa_send_pitch_id_sample(float timestamp_s,
                               float current_angle,
                               float current_speed,
                               float cmd_torque_nm,
                               float fb_torque_nm,
                               float encoder_angle_rad,
                               float encoder_speed_rads,
                               float imu_angle_rad,
                               float imu_speed_rads,
                               float target_angle_rad,
                               float target_speed_rads,
                               bool imu_online,
                               bool using_encoder,
                               bool motor_enabled,
                               uint8_t id_state)
{
    const float data[15] = {
        target_angle_rad,
        current_angle,
        target_speed_rads,
        current_speed,
        cmd_torque_nm,
        fb_torque_nm,
        timestamp_s,
        encoder_angle_rad,
        encoder_speed_rads,
        imu_angle_rad,
        imu_speed_rads,
        imu_online ? 1.0f : 0.0f,
        using_encoder ? 1.0f : 0.0f,
        motor_enabled ? 1.0f : 0.0f,
        static_cast<float>(id_state)
    };
    vofa_sendN(data, 15);
}


// uint8_t send_str2[sizeof(float) * 7]; // 6个float数据 + 4字节帧尾（28字节）

// 开vofa软件的justfloat模式
// 固定六通道 JustFloat 发送：UART10 DMA；6 个小端 float(24 字节)加帧尾(4 字节)。
// 单位由调用方定义；该函数只封装数据，不把 rad 转为度，也不更改通道物理意义。
void vofa_send(float x1, float x2, float x3, float x4, float x5, float x6)
{
    const uint8_t sendSize = sizeof(float); // 单浮点数占4字节

    // 将6个浮点数据写入缓冲区（小端模式）
    *((float*)&send_str2[sendSize * 0]) = x1;
    *((float*)&send_str2[sendSize * 1]) = x2;
    *((float*)&send_str2[sendSize * 2]) = x3;
    *((float*)&send_str2[sendSize * 3]) = x4;
    *((float*)&send_str2[sendSize * 4]) = x5;
    *((float*)&send_str2[sendSize * 5]) = x6;

    // 写入帧尾（协议要求 0x00 0x00 0x80 0x7F）
    *((uint32_t*)&send_str2[sizeof(float) * 6]) = 0x7F800000; // 小端存储为 00 00 80 7F

    HAL::UART::Data vofa_tx_data{send_str2, sizeof(float) * 7};
    HAL::UART::get_uart_bus_instance().get_uart10().transmit_dma(vofa_tx_data);
}

// 读取物理 ID8（逻辑槽 1）的原始反馈，控制反馈由主循环选择。
static void UpdatePitchMotorFeedback()
{
    dm4340_state[1].angle_deg      = pitch_motor.getAngleDeg(1);
    dm4340_state[1].angle_rad      = pitch_motor.getAngleRad(1);
    dm4340_state[1].velocity_rpm   = pitch_motor.getVelocityRpm(1);
    dm4340_state[1].velocity_rads  = pitch_motor.getVelocityRads(1);
    dm4340_state[1].current_a      = pitch_motor.getCurrent(1);
    dm4340_state[1].torque_nm      = pitch_motor.getTorque(1);
    dm4340_state[1].temperature    = pitch_motor.getTemperature(1);
    dm4340_state[1].delta_angle    = pitch_motor.getAddAngleDeg(1);
}

// 读取 Yaw ID7（逻辑槽 1）的反馈缓存供调试观测。
static void UpdateYawMotorFeedback()
{
    dm4340_state[0].angle_deg = yaw_motor.getAngleDeg(1);
    dm4340_state[0].angle_rad = yaw_motor.getAngleRad(1);
    dm4340_state[0].velocity_rpm = yaw_motor.getVelocityRpm(1);
    dm4340_state[0].velocity_rads = yaw_motor.getVelocityRads(1);
    dm4340_state[0].torque_nm = yaw_motor.getTorque(1);
    dm4340_state[0].temperature = yaw_motor.getTemperature(1);
    dm4340_state[0].delta_angle = yaw_motor.getAddAngleDeg(1);
}
