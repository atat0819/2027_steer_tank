# 板载 BMI088：FreeRTOS 事件驱动接入

板载 BMI088 独立运行，HI12、UART7 和图传 Yaw 的数据来源保持原状。

板载数据通过 USB CDC 以目标 1 kHz 输出 VOFA JustFloat，接线、通道及精度观测方法见 [USB 观测说明](bmi088_usb.md)。

## CubeMX 配置

先修改 `tank_chassis.ioc`，使用本机 CubeMX 在隔离目录生成，再仅合入新增外设代码：

- TIM2：内部时钟，240 MHz 定时器时钟除以 240，1 MHz 计数，ARR 为 `4294967295`。时间戳在短临界区内扩展为 64 位。IMU 任务持续读取计数器，不依赖额外周期中断。
- TIM3_CH4 / PB1：100 Hz 加热 PWM，PSC 为 `240-1`、ARR 为 `10000-1`，初始比较值为零。
- ADC1_INP4 / PC4：16 位单端，32.5 周期采样，异步 /128，连续转换；沿用原版 CKPER=24 MHz HSE 时钟源。新增 DMA2_Stream5 半字循环采集和优先级 5 中断，未改动现有 DMA 分配。
- SPI2：复用原模式 3、10 Mbit/s 和 DMA2_Stream3/4，不修改配置。
- PE10 / PE12：复用原上升沿 EXTI 和优先级 5；加速度 / 陀螺仪片选仍为 PC0 / PC3。
- 原 TIM6、蜂鸣器 TIM12_CH2、HAL 时基 TIM23、串口、CAN、USB 和主时钟用途保持不变。

## 数据流

EXTI 记录数据就绪时间，SPI2 空闲时启动 DMA。DMA 完成后把完整原始数据、类型和启动读取时捕获的时间戳一起复制到 32 项队列。`imu_task` 独占解析和 EKF 状态；ISR 不执行矩阵运算。

传感器恢复为加速度 1600 Hz / ±24g、陀螺仪 2000 Hz / ±2000°/s，分别每 625 μs / 500 μs 产生新数据。加速度 `ACC_CONF=0xAC`，陀螺仪 `GYRO_BANDWIDTH=0x81`，与本次 USB 接入前配置一致。温度仍每 128 ms 请求一次；温控、HI12 和 CubeMX 外设配置不变。

待采集的新样本覆盖旧请求或队列满时递增 `sample_overruns`。传输超过 2 ms、SPI 报错或任一数据流超过 100 ms 无更新时停止采集、关闭加热，在任务中中止传输并重新初始化。初始化写后回读且重试有上限，等待使用 RTOS 延时。

## 温控开关

`user/core/BSP/BMI088/bmi088_config.h` 中：

```c
#define BMI088_HEATER_DEFAULT_ENABLE 1
```

默认开启温控，初始化完成且温度、电压有效后加热，目标为 50℃。改成 `0` 可设置启动默认关闭；运行时修改全局 `g_bmi088_heater_enable` 为 `0` / `1` 即可切换。运行时关闭在任务下一次处理时归零 PWM；SPI 故障会在回调中直接归零。

保留原作者温度 PID，目标 50℃，低于 45℃预热。预热基准为 1000 比较计数，PID 输出上限 500；按原版进行电压补偿：`实际PWM = 基准PWM / 实测电压² × 25.2²`，再限幅到 `0..10000` 的完整 PWM 周期。25.2 V 时，预热基准对应 10% 占空比；其他电压时按平方关系调整。没有新鲜温度、电压无效/过期、温度达到 60℃、关闭开关或采集故障时输出为零。实际加热能力和稳定性仍需在本板供电条件下确认。

ADC 采集在温控关闭时也持续运行。64 项半字循环缓冲区每次处理完成的 32 项，按原版换算：`电压 = ADC均值 / 65536 × 3.3 × 11`。`3.3 V` 参考电压和 `11` 倍分压系数集中在 `bmi088_config.h`，应按本板实测标定。零值、满量程和低于 1 V 的结果无效；超过 250 ms 没有新样本时电压无效并关闭加热，ADC 故障也立即关闭加热。重启/校准在 IMU 任务中重试，不修改 HI12 数据来源或停止 BMI088 姿态融合。

## 读取结果

任务中包含 `imu_task.hpp`：

```cpp
BMI088_State state;
if (BMI088_GetState(&state)) {
    // state.euler_rad: [Yaw, Pitch, Roll]，rad
    // state.gyro_rad_s: [X, Y, Z]，rad/s
    // state.accel_mps2: [X, Y, Z]，m/s²，包含静止时的重力响应
    // state.quaternion: [w, x, y, z]
    // state.supply_voltage_v / supply_adc_raw / voltage_valid：供电电压及采集状态
}
```

`BMI088_GetState` 提供任务上下文中的一致快照，同时检查数据新鲜度。`g_bmi088_state` 可供调试器观察，包括采样计数、传输错误、队列/请求覆盖、过时观测、初始化失败、解算耗时和温度。业务任务使用快照接口，不跨任务直接操作 `BSP_BMI088` 的 EKF。

手动校准发送USB `C`启动、`X`取消，板端全量采样并独立验收0.1°/分钟目标；操作见 [板端全量静止校准](bmi088_static_calibration.md)。快照新增 `gyro_bias_rad_s[3]`、`calibration_state`、`calibration_progress`、`calibration_drift_deg_min`。RAM零偏在滤波器重新初始化时保留，重新上电恢复固定初值；未通过或取消时回退开始前零偏。

供电电压独立于 BMI088 在线状态：`BMI088_GetState(&state)` 即使返回 0，也会填入当前 ADC 电压、原始值及有效标志。读取电压时检查 `state.voltage_valid`；不要用 IMU 在线返回值替代电压有效标志。ADC 过期或故障后，在任务中完整 DeInit/Init ADC1 和其 DMA，再校准/启动，以清除 H7 HAL 保留的 DMA/内部错误状态。

## 修正和校准

- 加速度计复位使用 0x7E；所有配置值（包括零）均执行写入和回读。
- 温度按有符号 11 位补码解析。
- EKF 接收显式时间戳；过时样本先检查再计算差值，避免无符号回绕；数据与时间戳成对传递。
- 保留原四元数状态模型、加速度观测、卡方门限和 Joseph 协方差更新，补充归一化一致性与无效观测保护。
- 按用户选择，使用本板约 50℃ 静止 CSV 估计的固定陀螺仪零偏，参数集中在 `user/core/BSP/BMI088/bmi088_calibration.h`。在 EKF 输入端仅执行一次 `测量角速度 - 本板零偏`；`BMI088_USE_BOARD_GYRO_CALIBRATION=0` 可关闭此修正，与温控开关独立。外来加速度矩阵、偏置和陀螺仪修正已移除，加速度保留原始 SI 测量值，完整校准仍需多个已知姿态。USB 原始采集通道不变，数据来源、参数和复核方法见 [本板校准说明](bmi088_board_calibration.md)。六轴系统没有绝对航向参考，实际 Yaw 漂移改善需重新上板采集验证。
- EKF 按时间戳差计算实际 `dt`，在陀螺仪数据到达时推进，并按加速度采集时间分段融合，不使用固定的 500 μs 积分周期。Q 是角速度样本的噪声协方差，经含 `dt` 的 `F_W` 传播为 `F_W Q F_Wᵀ`；R 对应归一化加速度观测。2000/1600 Hz 下继续保留原作者经验 Q/R 作为初始整定值，不代表已完成本板噪声标定。最优数值需由本板稳定温度下的数据确定；同一帧角速度分段传播时沿用原过程噪声近似，分段之间的噪声相关性没有额外建模。

## 验证范围

主机行为测试覆盖初始化、单位换算、负温度、温控保护、DMA 排队、时间戳回绕、数据与时间戳一致性，以及 EKF 的静止、转动和异步融合。Keil 编译检查分别覆盖温控默认关闭和开启。

2026-12-10 首轮移植验证记录：`python tests/run_bmi088_tests.py` 通过，包括 7 组 EKF 测试及驱动、采集平台回归。温控默认开启和关闭的 Keil 构建均为 0 错误、4 条原有 `remote_task.hpp` C 链接类型警告；日志为 `MDK-ARM/bmi088_heater_on_build.log` 和 `MDK-ARM/bmi088_event_build.log`。该轮最终配置及生成的固件为默认关闭。主机编译另有原始 Basic 辅助函数的 5 条告警，未修改无关的求和/位解析实现。

DMA 缓冲区经链接映射确认位于 AXI SRAM，按 32 字节对齐。所有原外设 IOC 参数、HI12 及其业务调用源码均与移植前快照比对通过；原 TIM6/TIM12 初始化函数保持一致。

ADC 电压补充验证：电压换算、DMA 完成半区、过期保护、HAL 错误状态恢复、独立电压快照和原版温控平方补偿回归均通过；完整测试日志为 `MDK-ARM/bmi088_adc_host_tests.log`。温控开启/关闭构建均为 0 错误、4 条上述原有警告，日志为 `MDK-ARM/bmi088_adc_heater_on_build.log` 与 `MDK-ARM/bmi088_adc_build.log`，该轮最终默认关闭。电压 DMA 缓冲区在 AXI SRAM，32 字节对齐；本次补充前的原引脚、DMA、IRQ、时钟选择及 HI12 源码比对通过。

温控开启验证：按用户要求将 `BMI088_HEATER_DEFAULT_ENABLE` 改为 `1`，保留运行时开关及全部保护；主机回归全部通过，日志为 `MDK-ARM/bmi088_heater_enabled_host_tests.log`。Keil 构建 `MDK-ARM/bmi088_heater_enabled_build.log` 为 0 错误、4 条上述原有警告，已生成默认开启温控的 HEX。USB 当前 1 ms 周期、2000/1600 Hz 采样、HI12 和原外设配置未改。

本板固定零偏验证：`tests/run_bmi088_tests.py` 和 `tests/run_bmi088_usb_test.py` 均通过，新增本板静止均值抵消、加速度不变、重复输入、十秒静止和已知转动叠加零偏测试；原解析解测试在关闭本板零偏开关时仍通过。日志为 `MDK-ARM/bmi088_board_calibration_host_tests.log`，Keil 构建 `MDK-ARM/bmi088_board_calibration_build.log` 为 0 错误、4 条上述原有警告。参数来自用户静止 CSV，已经独立复算；尚未烧录验证实际 Yaw 漂移改善。

编译和主机测试不代表已经烧录或完成上板验证。烧录后可通过 USB 通道 9 观察温度、通道 18 确认电压有效、通道 19 观察温控使能；需要关闭时将 `g_bmi088_heater_enable` 置为 `0`。HI12 控制来源保持不变。
