# 图传到位后底盘自旋

**目标：** 键鼠下 Ctrl 请求图传90°，有效反馈到位后底盘自旋 +4 rad/s；再次 Ctrl 回零、反馈失效/偏离到位、退出键鼠时撤销自旋。

**实现：** 图传 FSM 保持现有职责；任务只传入 `TRANSFER_IMAGE_TARGET_HOLD` 条件。底盘 FSM 在双中且键盘有效时据此选择新增的 `CHASSIS_GYRO_SPIN`，输出 `GYRO_SPIN_WZ_RAD_S = 4.0f`。状态机提供当前角速度上限，普通模式仍为2.5 rad/s。WASD及现有停车、标定门限不变。

- [ ] 更新 `tests/chassis_rotation_fsm_test.py`：覆盖到位条件真假、九种拨杆、输入有效性；连接真实图传 FSM 与任务旋转代码，覆盖 Ctrl 按下/保持/再次按下、到位边界、反馈失效、退出键鼠和限幅。
- [ ] 运行 `python tests/chassis_rotation_fsm_test.py`，确认新增能力尚不存在而失败。
- [ ] 修改 `fsm/chassis_fsm.hpp/.cpp`：新增状态、4 rad/s常量，`StateUpdate(..., bool transfer_image_at_target = false)` 选择自旋，`Get_wz_cmd()` 输出自旋速度，`Get_wz_limit()` 提供该模式限幅。
- [ ] 修改 `RtosTask/can_send_task.cpp`：传入图传目标保持状态，以 FSM 返回的上限执行原有角速度限幅。
- [ ] 运行旋转、图传、舵机和舵轮相关测试；用 Keil 编译当前 `MDK-ARM/tank_chassis.uvprojx`，检查链接与 HEX。
- [ ] 核对改动仅涉及上述关联代码；不提交、不烧录。报告验证结果及保留的标定使能门限。
