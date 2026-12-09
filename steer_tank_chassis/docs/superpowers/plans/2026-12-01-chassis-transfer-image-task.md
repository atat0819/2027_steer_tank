# 底盘图传舵机任务接入

目标：UART10沿用源码230400波特率、ID 1；键鼠Ctrl切换90°/0°，正常遥控回0°，双下卸力；1000 ms运动时间。复用已有FSM和驱动，任务中if/else执行控制。

- [x] 将任务文件放到RtosTask，FSM留在fsm；改用GetControlInputSnapshot()读取底盘输入，保留全局servo_angle_deg和DM3510实例。补齐旧DM驱动缺少的H3510型号定义，不增加DM控制。
- [x] UART10接收改为舵机反馈，沿用DMA+Idle和错误恢复；移除同口功率计接收、机械臂周期转发。UART7 HI14暂不改。
- [x] 创建5 ms图传任务，加入Keil源文件及创建失败检查；同步ioc的USART10波特率到当前230400。
- [x] 复用FSM/发送调度和驱动协议测试，补充UART10接收回调、分包和错误恢复验证；检查已有任务及HI14路径，执行Keil编译。不烧录、不提交。

验证：transfer_image_fsm_test.py、fashionstar_servo_test.py、servo_uart10_test.py、watchdog_supervision_test.py（2项）、hi14_uart7_test.py通过。Keil完成链接及HEX生成，0错误、5警告；日志为 %TEMP%/chassis_servo_task_build_20261201.log。未烧录或进行舵机实机验证。

- [x] 清理旧机械臂模块、功率计数据接口和采集代码及退役测试；UI改读chassis_power_pred，标签PRED。六通道VOFA底层改USB，按用户要求保留两组调试调用。修正任务头文件的C/C++包含兼容性，保留freertos.c现有任务头引用。

清理后验证：舵机任务、UART10接收、HI14接收、六通道/24通道USB、状态机、看门狗及6项UI测试通过。比对确认底盘控制/功率限制代码和24通道调试发送段保持原样。Keil完成链接及HEX生成，0错误、4警告；日志为 %TEMP%/chassis_uart10_cleanup_build_20261201.log。未烧录。

- [x] UART7改接HI12：仅调整remote_task.cpp/.hpp及HI12_imu.hpp三个业务源码文件，复用现有HI12流式解析，保持64字节DMA缓冲和921600波特率。Pitch/角速度/Roll分别使用GetAngle(1)、GetGyro(1)、GetAngle(0)，快照Getter及100 ms有效期不变；解析完整有效帧才发布，错误时清半帧并使快照失效。

HI12验证：hi12_receive_test.py、hi12_uart7_test.py、imu_snapshot_test.py、imu_snapshot_contract_test.ps1及servo_uart10_test.py通过；旧UART7绑定测试替换为HI12测试。Keil完成链接及HEX生成，0错误、4警告；日志为 %TEMP%/chassis_hi12_uart7_build_20261201.log。未烧录。

- [x] 按用户要求直接读取imu对象：确认当前任务没有快照调用方，删除PublishImuFromISR/GetImuControlSnapshot及配套结构、超时常量；remote_task.hpp声明现有imu，UART7回调只负责DataUpdate。保留串口分包解析、CRC校验和错误恢复，移除两项专用快照测试，调整UART7测试为直接读取角度/角速度。

直接读取验证：hi12_receive_test.py、hi12_uart7_test.py、servo_uart10_test.py通过。Keil完成链接及HEX生成，0错误、4警告；日志为 %TEMP%/chassis_imu_direct_read_build_20261201.log。未烧录。
