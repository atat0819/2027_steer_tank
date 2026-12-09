#include "remote_task.hpp"
#include "transfer_image_task.hpp"
#include "watchdog_heartbeat.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "cmsis_os.h"
#include "usart.h"
#include <string.h>
#include "../user/core/HAL/UART/uart_hal.hpp"
#include "../user/core/APP/Referee/RM_RefereeSystem.h"
#include "../communication/boards_communication_uart_485.hpp"
#include "can_send_task.hpp"
#include "imu_task.hpp"
#include "bmi088_usb.h"
#include "../../rs485_protocol.hpp"


// ================= 全局变量定义 =================
// 1. IMU 相关
BSP::IMU::HI12_float imu;    // 创建 IMU 对象
static uint8_t servo_rx_buffer[64]; // UART10 舵机 DMA 接收缓冲区
QueueHandle_t IMUDataQueue;  // 用于传递 IMU 数据的队列
IMUData_t imuData;           // IMU 数据结构体

// 2. 遥控器相关
uint8_t receivedata[18];     // 遥控器接收缓冲区
QueueHandle_t remoteDataQueue; // 用于传递遥控器数据的队列
RemoteData_t remoteData;     // 遥控器解析后的数据结构体
float a = 0;
uint8_t imu_rx_buffer[256];
static uint8_t uart3_rx_buffer[64];
static HAL::UART::Data uart3_rx_data{uart3_rx_buffer, sizeof(uart3_rx_buffer)};

BSP::REMOTE_CONTROL::RemoteController remoteController(100);
BSP::IMAGE_REMOTER::ImageRemoter imageRemoter(100);
volatile uint16_t local_remote_keyboard = 0U;
volatile int16_t local_remote_mouse_x = 0;
volatile bool local_remote_yaw_mouse_active = false;
volatile uint32_t local_remote_last_tick = 0U;
volatile bool local_remote_received = false;
extern DMA_HandleTypeDef hdma_uart5_rx;   // 遥控器
extern DMA_HandleTypeDef hdma_uart7_rx;   // HI12
extern DMA_HandleTypeDef hdma_usart1_rx;  // 图传遥控器

// 3. 图传遥控器相关
static uint8_t image_remote_rx_buffer[64]; // UART1 图传 DMA 接收缓冲区

// ================= UART 库静态缓冲区描述符 =================
// 对标 CAN 的 Frame 静态分配模式
static HAL::UART::Data uart5_rx_data;   // 遥控器 DMA+空闲接收
static HAL::UART::Data uart7_rx_data;   // HI12 DMA+空闲接收
static HAL::UART::Data uart10_rx_data{servo_rx_buffer, sizeof(servo_rx_buffer)};
static HAL::UART::Data uart1_rx_data{image_remote_rx_buffer, sizeof(image_remote_rx_buffer)};

// ================= 中断回调函数（只做路由，不写业务逻辑） =================

/**
 * @brief UART DMA 接收完成/空闲中断回调函数
 * @note  1. 先重启 DMA（减少死区）再处理数据
 *        2. huart == get_handle() 防止设备查找失败时操作到错误的 UART
 *        3. 局部 Data 避免跨中断静态变量污染
 */
extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == &huart10)
    {
        if (HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_HT)
        {
            return;
        }
        auto &uart10 = HAL::UART::get_uart_bus_instance().get_uart10();
        HAL::UART::Data rx_data{servo_rx_buffer, Size};
        uart10.trigger_rx_callbacks(rx_data);
        // 先复制本帧，再重启 DMA，避免接收覆盖正在解析的数据。
        if (uart10.receive_dma_idle(uart10_rx_data))
        {
            __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
        }
        return;
    }
    // 与云台一致：忽略半传输，先处理数据，再用原缓冲区重启普通 DMA+Idle。
    if (huart == &huart3)
    {
        if (HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_HT)
        {
            return;
        }
        auto &uart3_485 = HAL::UART::get_uart_bus_instance().get_uart3();
        HAL::UART::Data rx{uart3_rx_buffer, Size};
        uart3_485.trigger_rx_callbacks(rx);
        if (uart3_485.receive_dma_idle(uart3_rx_data))
        {
            __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
        }
        return;
    }
    if (huart->Instance == UART5) // 遥控器
    {
        HAL::UART::Data rx_data{receivedata, sizeof(receivedata)};
        auto &uart5 = HAL::UART::get_uart_bus_instance().get_uart5();
        if (huart == uart5.get_handle())
        {
            rx_data.size = Size;
            uart5.trigger_rx_callbacks(rx_data);
            HAL::UART::Data next_rx{receivedata, sizeof(receivedata)};
            if (uart5.receive_dma_idle(next_rx))
                __HAL_DMA_DISABLE_IT(&hdma_uart5_rx, DMA_IT_HT);
        }
    }
    else if (huart->Instance == UART7) // HI12
    {
        if (HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_HT)
        {
            return;
        }
        auto &uart7 = HAL::UART::get_uart_bus_instance().get_uart7();
        if (huart == uart7.get_handle())
        {
            static uint8_t imu_rx_parse_buffer[sizeof(imu_rx_buffer)];
            const uint16_t copy_size = (Size <= sizeof(imu_rx_parse_buffer))
                                           ? Size
                                           : static_cast<uint16_t>(sizeof(imu_rx_parse_buffer));
            if (copy_size > 0U)
            {
                memcpy(imu_rx_parse_buffer, imu_rx_buffer, copy_size);
            }
            // 先复制到备用缓冲并立刻重启 DMA，缩短停收窗口避免高波特率 ORE。
            if (uart7.receive_dma_idle(uart7_rx_data))
            {
                __HAL_DMA_DISABLE_IT(&hdma_uart7_rx, DMA_IT_HT);
            }
            if (copy_size > 0U)
            {
                HAL::UART::Data rx_data{imu_rx_parse_buffer, copy_size};
                uart7.trigger_rx_callbacks(rx_data);
            }
        }
    }
    else if (huart->Instance == USART1) // 图传遥控器
    {
        if (HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_HT)
        {
            return;
        }
        auto &uart1 = HAL::UART::get_uart_bus_instance().get_uart1();
        if (huart == uart1.get_handle())
        {
            HAL::UART::Data rx_data{image_remote_rx_buffer, Size};
            uart1.trigger_rx_callbacks(rx_data);
            // 解析完成后重启，避免 DMA 覆盖仍在读取的缓冲区。
            if (uart1.receive_dma_idle(uart1_rx_data))
            {
                __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
            }
        }
    }
}

/**
 * @brief UART 错误回调
 * @note  完整错误恢复流程：清标志 → 解锁 HAL 状态机 → 重启 DMA 接收
 */
extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart10)
    {
        servo.ResetReceiveBuffer();
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_PEFLAG(huart);
        if (HAL_UART_AbortReceive(huart) != HAL_OK)
        {
            return;
        }
        auto &uart10 = HAL::UART::get_uart_bus_instance().get_uart10();
        if (uart10.receive_dma_idle(uart10_rx_data))
        {
            __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
        }
        return;
    }
    if (huart == &huart3)
    {
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_PEFLAG(huart);
        Chassis485_ResetRx();
        // TX DMA 错误可能只复位 RxState，RX DMA 仍忙；先结束 RX，保留 TX 状态。
        if (HAL_UART_AbortReceive(huart) != HAL_OK)
        {
            return;
        }
        auto &uart3_485 = HAL::UART::get_uart_bus_instance().get_uart3();
        if (uart3_485.receive_dma_idle(uart3_rx_data))
        {
            __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
        }
        return;
    }
    if (huart->Instance == UART5) // 遥控器
    {
        // 1. 关闭 RXNE 中断，清除全部错误标志
        __HAL_UART_DISABLE_IT(huart, UART_IT_RXNE);
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_PEFLAG(huart);

        // 2. 强制解锁 HAL 状态机（解决 HAL_BUSY 导致 DMA 无法重启的关键）
        huart->RxState = HAL_UART_STATE_READY;
        huart->Lock = HAL_UNLOCKED;

        // 3. 重启 DMA+空闲接收
        HAL::UART::get_uart_bus_instance().get_uart5().receive_dma_idle(uart5_rx_data);
    }
    else if (huart->Instance == UART7) // HI12
    {
        __HAL_UART_DISABLE_IT(huart, UART_IT_RXNE);
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_PEFLAG(huart);

        imu.ResetReceiveBuffer(); // 丢弃错误前的半帧，等待下一帧重新同步。
        if (HAL_UART_AbortReceive(huart) != HAL_OK)
        {
            return;
        }
        if (HAL::UART::get_uart_bus_instance().get_uart7().receive_dma_idle(uart7_rx_data))
        {
            __HAL_DMA_DISABLE_IT(&hdma_uart7_rx, DMA_IT_HT);
        }
    }
    else if (huart->Instance == USART1) // 图传遥控器
    {
        __HAL_UART_DISABLE_IT(huart, UART_IT_RXNE);
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_PEFLAG(huart);

        imageRemoter.resetReceiveBuffer();
        if (HAL_UART_AbortReceive(huart) != HAL_OK)
        {
            return;
        }
        if (HAL::UART::get_uart_bus_instance().get_uart1().receive_dma_idle(uart1_rx_data))
        {
            __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
        }
    }
}

extern "C" float HI12_USB_GetYawDeg(void)
{
    taskENTER_CRITICAL();
    const float yaw = imu.GetAngle(2);
    taskEXIT_CRITICAL();
    return yaw;
}

extern "C" void HI12_USB_GetSnapshot(HI12_USB_Snapshot *snapshot)
{
    if (snapshot == nullptr) return;
    taskENTER_CRITICAL();
    snapshot->yaw_deg = imu.GetAngle(2);
    snapshot->pitch_deg = imu.GetAngle(1);
    snapshot->roll_deg = imu.GetAngle(0);
    snapshot->gyro_z_deg_s = imu.GetGyro(2);
    taskEXIT_CRITICAL();
}

//虚拟串口假回调 (见USB_DEVICE\App\usbd_cdc_if.c)
extern "C" void USB_Receive_Callback(uint8_t *Buf, uint32_t Len)
{
    // Byte commands only; replies remain the normal JustFloat status channels.
    for (uint32_t i = 0; i < Len; ++i)
    {
        if (Buf[i] == 'C' || Buf[i] == 'c') g_bmi088_calibration_command = 1;
        else if (Buf[i] == 'X' || Buf[i] == 'x') g_bmi088_calibration_command = 2;
    }
}


// ================= FreeRTOS 任务 =================

/**
 * @brief 遥控器与传感器监控任务
 */
extern "C" void remote_task(void *argument)
{
    // ---- 1. 初始化 UART 总线（懒加载单例） ----
    HAL::UART::get_uart_bus_instance();

    // ---- 2. 获取设备引用（对标 FDCAN 的 get_fdcan1() / get_fdcan2()） ----
    auto &uart3_485 = HAL::UART::get_uart_bus_instance().get_uart3();
    auto &uart5 = HAL::UART::get_uart_bus_instance().get_uart5();
    auto &uart7 = HAL::UART::get_uart_bus_instance().get_uart7();

    // ---- 3. 初始化参数 ----
    uart3_485.register_rx_callback([](const HAL::UART::Data &data) {
        Chassis485_Parse(data.buffer, data.size);
    });
    if (uart3_485.receive_dma_idle(uart3_rx_data))
    {
        __HAL_DMA_DISABLE_IT(uart3_485.get_handle()->hdmarx, DMA_IT_HT);
    }
    remoteController.SetDeadzone(66.0f);

    // ---- 4. UART5 遥控器：注册回调 + 启动 DMA 空闲接收 ----
    uart5_rx_data.buffer = receivedata;
    uart5_rx_data.size   = sizeof(receivedata);
    uart5.register_rx_callback([](const HAL::UART::Data &data) {
        if (data.size == 18)
        {
            // 两端使用同一套通道、拨杆和拨轮范围检查；通过后才更新遥控状态。
            if (!BoardLink::dbusValid(data.buffer))
            {
                return;
            }
            remoteController.parseData(data.buffer);
            const uint8_t s1 = remoteController.get_s1();
            const uint8_t s2 = remoteController.get_s2();
            if (s1 < 1U || s1 > 3U || s2 < 1U || s2 > 3U)
            {
                return;
            }
            remoteController.updateTimestamp();
            // parseData() 已在 [-660, 660] 原始坐标域完成死区处理，此处直接读取归一化后的 [-1, 1] 值。
            remoteData.vx = remoteController.get_left_x();
            remoteData.vy = remoteController.get_left_y();
            remoteData.wz = remoteController.get_right_x();
            remoteData.s1 = remoteController.get_s1();
            remoteData.s2 = remoteController.get_s2();
            // DBUS 同一帧携带键盘位；仅完整且档位合法的帧刷新本地心跳。
            local_remote_keyboard = static_cast<uint16_t>(data.buffer[14]) |
                                    (static_cast<uint16_t>(data.buffer[15]) << 8);
            local_remote_mouse_x = remoteController.get_mouseX();
            local_remote_yaw_mouse_active = BoardLink::dbusYawMouseActive(data.buffer);
            Chassis485_UpdateRemote(data.buffer);
            local_remote_last_tick = HAL_GetTick();
            local_remote_received = true;
        }
    });
    uart5.receive_dma_idle(uart5_rx_data);
    __HAL_DMA_DISABLE_IT(&hdma_uart5_rx, DMA_IT_HT);

    // ---- 5. UART7 HI12：流式解析完整帧 + 启动 DMA 空闲接收 ----
    imu.ResetReceiveBuffer();
    uart7_rx_data.buffer = imu_rx_buffer;
    uart7_rx_data.size = sizeof(imu_rx_buffer);
    uart7.register_rx_callback([](const HAL::UART::Data &data) {
        imu.DataUpdate(data.buffer, data.size);
    });
    if (uart7.receive_dma_idle(uart7_rx_data))
    {
        __HAL_DMA_DISABLE_IT(&hdma_uart7_rx, DMA_IT_HT);
    }

    // ---- 6. USART1 图传遥控器：流式解析 + 启动 DMA 空闲接收 ----
    auto &uart1 = HAL::UART::get_uart_bus_instance().get_uart1();
    imageRemoter.resetReceiveBuffer();
    uart1.register_rx_callback([](const HAL::UART::Data &data) {
        imageRemoter.parseData(data.buffer, data.size);
    });
    if (uart1.receive_dma_idle(uart1_rx_data))
    {
        __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
    }

    // ---- 7. USART10 舵机：解析绝对角度反馈，定位和查询由图传任务发送 ----
    auto &uart10 = HAL::UART::get_uart_bus_instance().get_uart10();
    uart10.register_rx_callback([](const HAL::UART::Data &data) {
        servo.DataUpdate(data.buffer, data.size);
    });
    if (uart10.receive_dma_idle(uart10_rx_data))
    {
        __HAL_DMA_DISABLE_IT(uart10.get_handle()->hdmarx, DMA_IT_HT);
    }

    // ---- 8. 主循环 ----
    for (;;)
    {
        // 保留裁判系统数据超时判定；其 UART 收发和掉线重连当前已停用。
        RM_RefereeSystem::RM_RefereeSystemDir();
        Chassis485_Send();
        Watchdog_RecordHeartbeat(WATCHDOG_TASK_REMOTE);
        osDelay(1);
    }
}
