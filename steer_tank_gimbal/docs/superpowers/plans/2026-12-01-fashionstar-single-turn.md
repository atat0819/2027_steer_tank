# FashionStar 单圈舵机驱动实施计划

**目标：** RA8-U35H-M 经 UC-01 接 UART7，115200、8N1；读取绝对角度并按绝对角度定位。

**设计：** 一个 `BSP::SERVO::FashionStarServo` 类复用现有 UART 封装。使用 `0x0A` 读取、`0x08` 定位；不重设舵机原点，不发送多圈指令。100° 是应用行程，不把绝对目标限制为 0～100°。单圈协议目标范围为 ±180°，机械允许范围仍以实际安装及舵机配置为准。

接口：
```cpp
explicit FashionStarServo(uint8_t servo_id);
bool RequestAngle();
bool GetAngle(float &angle_deg) const;
bool SetAngle(float angle_deg, uint16_t time_ms, uint16_t power_mw = 0);
void DataUpdate(const uint8_t *data, uint16_t size);
void ResetReceiveBuffer();
```

- [x] 先新增 `tests/fashionstar_servo_test.py` 并验证因缺少驱动失败。用官方示例验证字节序、校验及单位；覆盖负角度、无效帧、拆帧、粘帧、反馈超时、发送占用和查询等待。
- [x] 新增 `user/core/BSP/Servo/FashionStarServo.hpp`。固定发送缓冲区由 DMA 独占；查询等待最多100 ms，指令间隔至少10 ms；缓存反馈在100 ms内有效。
- [x] UART7 RX DMA 改为 `DMA_NORMAL`，同步 `.ioc` 的模式和115200波特率。将 UART7 接入已有 RX/error 回调，复用其接收重启流程。
- [x] 遥控任务注册舵机 RX 回调，按20 ms周期尝试读取角度。提供明确的 `servo(0)` 全局实例，ID 可在构造位置修改；不自动发送运动指令。
- [x] 更新实际 UART 回调测试，覆盖 UART7 的路由、半传输忽略、接收重启及错误恢复。增加驱动使用说明。
- [x] 运行 `python tests/fashionstar_servo_test.py`、`python tests/rs485_uart_test.py`，并用 `D:/Keil5/Core/UV4/UV4.exe` 编译 `MDK-ARM/tank_gimbal.uvprojx`。核对编译日志、链接结果，复核修改；不提交、不烧录。

验收：黄金报文与官方示例一致；仅目标 ID、校验正确、合法单圈角度的回包更新反馈；过期反馈不可作为相对行程起点；DMA忙时不覆盖发送缓冲区；启动后只有角度查询，运动必须显式调用 `SetAngle()`。

验证结果：两项主机测试通过；Keil 完成链接及HEX生成，0错误、14警告（日志位于 `%TEMP%/fashionstar_servo_build_20261201_final.log`）。复核发现并通过回归测试修复了无回包时周期查询可能占用全部发送机会的问题：查询超时后跳过本轮，留出一个20 ms轮询间隔。
