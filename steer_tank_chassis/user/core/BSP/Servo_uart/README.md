# RA8-U35H-M 单圈舵机

`FashionStarServo_uart.hpp` 声明类和接口，`FashionStarServo_uart.cpp` 实现协议收发与解析；两文件已加入 Keil 的 `Bsp` 分组。

底盘使用 UC-01，UART10 沿用当前源码230400、8N1，舵机端波特率需一致。PE3/TX 接 UC-01 RX，PE2/RX 接 UC-01 TX，两板共地。UART10 RX 使用普通 DMA+Idle；回调和接收重启由 `RtosTask/remote_task.cpp` 处理。UART7用于HI12，保持921600、8N1。

`RtosTask/transfer_image_task.cpp` 创建全局对象，`transfer_image_task.hpp` 中通过 `extern` 声明；图传任务负责舵机控制和周期查询，`remote_task.cpp` 中的UART接收回调使用同一个对象解析反馈。构造参数依次为串口设备引用、舵机 ID：

```cpp
BSP::SERVO::FashionStarServo servo(
    HAL::UART::get_uart_bus_instance().get_uart10(), 1);
```

构造函数仅保存串口引用和 ID。串口对象的生命周期应覆盖舵机对象；工程 UART 总线中的设备始终有效。当前实例ID为1，与上位机设置一致。任务每20 ms尝试查询绝对角度，首次有效回包前读取失败，反馈超过100 ms也读取失败。

`transfer_image_fsm.hpp/.cpp` 复用 `Class_FSM`，正常遥控模式回0°；键鼠模式Ctrl按下沿切换90°/0°；长按不重复切换，退出键鼠清除90°目标。双下或现有输入/反馈无效时释放锁力，恢复后先回0°。进入键鼠时已经按住Ctrl，需要松开再按。角度和1000 ms运动时间集中在FSM头文件中，±2°容差仅用于到位状态判断。

`Class_Transfer_Image_FSM transfer_image_fsm` 不持有舵机对象，也不调用驱动。`transfer_image_task.cpp` 每5 ms读取遥控快照和舵机反馈，调用 `Update(enabled, is_keymouse, ctrl_pressed, feedback_valid, current_angle_deg)`，再用if/else判断 `Is_Enabled()`：失能时卸力，使能时按 `Get_Target_Angle()` 给出的0°或90°定位。

状态机提供 `is_upto_target_position()` 判断有效反馈是否在90°±2°内，`is_upto_home_position()` 判断是否在0°±2°内；这两个接口反映最近一次Update传入的反馈位置，与控制是否使能分别判断。任务通过 `Need_Send_Command(now)` 判断是否需要发送，驱动返回发送成功后才调用 `Mark_Command_Sent(now)`。目标变化或重新启用时发送一次，忙时下一循环重试，到位后由舵机内部保持；卸力期间每100 ms重发释放命令。动作优先于20 ms角度查询。任务复用底盘 `GetControlInputSnapshot()` 的输入和已有解锁门限，当前角度保存在全局 `servo_angle_deg`。保留DM3510实例，本次未加入DM使能或控制调用。

`Core/Src/freertos.c` 创建 `Transfer_Image_Task`，周期5 ms、普通优先级。UART10仅用于舵机，原功率计接口和机械臂转发已移除。六通道 `vofa_send()` 改用USB `vofa_sendN()`，龙门架6通道和底盘力控24通道调用按用户要求保留，由用户后续注释选择。

UI功率显示读取已有的 `chassis_power_pred` 模型预测值，标签为 `PRED`；功率上限和缓冲能量仍来自裁判系统。

改用其他串口时，需将该串口的接收回调连接到 `servo.DataUpdate()`，并启动对应的 DMA+Idle 接收；当前工程接收回调及 DMA 启动连接的是 UART10，构造函数不替代这些配置。

应用代码包含 `RtosTask/transfer_image_task.hpp`，可读取已有全局对象的反馈；运动命令由上述FSM统一下发：

```cpp
float angle_deg;
if (servo.GetAngle(angle_deg))
{
    // angle_deg 是舵机现有原点下的单圈绝对角度，单位°。
}

```

位置闭环和电机驱动由舵机内部完成，STM32 负责发目标及读反馈，无需再实现位置 PID。`0x08` 协议包含目标角度、运动时间及功率；当前调用显式传目标角度和期望时间，功率参数默认0。发出一次有效定位指令后，舵机自行执行；20 ms周期发送的是位置查询，不是运动控制量。反馈可用于判断是否到位，查询本身不参与 MCU 位置闭环。

`SetAngle(100, ...)` 是到绝对100°。如果需要“从当前角度再转100°”，应在动作触发时读取一次起点，按方向计算 `target = start + 100` 或 `start - 100`；检查目标处于实际机械允许范围后，再发送这个目标。若发送忙，保留同一个目标重试，不能在每次循环中用变化后的当前位置再次加100°。

驱动只校验协议的单圈目标范围 ±180°，不把应用的100°行程误当成0～100°绝对限位。舵机设置的零点与实际机构端点仍需实测对应；协议范围不代表机构已确认安全的可动范围。角度参数按0.1°编码，使用舵机内置位置控制；不需要在 MCU 中另写位置 PID。

指令间隔至少10 ms。查询等待回包最多100 ms，在此期间拒绝其他定位发送；`Release()` 不等待查询超时，但仍遵守DMA占用和10 ms间隔。查询超时后跳过本轮查询，留出发送机会。`SetAngle()`、`Release()` 返回值仅代表发送启动。默认功率参数 `0` 按舵机内置功率保护阈值执行，不表示关闭输出，卸力使用明确的释放指令。旧 `GimbalToArm` 代码保留，目前任务未调用其发送接口，不应在同一串口同时启用两种协议。

协议参考：[官方 UART/RS-485 协议](https://fashionstar.com.cn/wiki/protocols/servo/uart-rs485/)。使用 `0x08` 单圈定位、`0x0A` 单圈角度读取、`0x18/0x10` 停止并释放锁力，保持现有原点，不使用多圈指令。
