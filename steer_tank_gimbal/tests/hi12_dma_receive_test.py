"""Check UART10 normal DMA receives actual bytes and restarts after IDLE/TC."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / 'RtosTask/remote_control_task.cpp').read_text(encoding='utf-8-sig')
callbacks = source[source.index('extern "C" void HAL_UART_RxCpltCallback'):source.index('extern "C" void HAL_UART_ErrorCallback')]
assert 'imu.DataUpdate(data.buffer, data.size);' in source
assert 'hdma_usart10_rx.Init.Mode = DMA_NORMAL;' in (root / 'Core/Src/usart.c').read_text(encoding='utf-8-sig')
assert 'Dma.USART10_RX.5.Mode=DMA_NORMAL' in (root / 'tank_gimbal.ioc').read_text(encoding='utf-8-sig')
stub = r'''
#include <cassert>
#include <cstdint>
#include <vector>
struct UART_HandleTypeDef { uint8_t *pRxBuffPtr=nullptr; uint16_t RxXferSize=0; void *hdmarx=nullptr; };
UART_HandleTypeDef huart2, huart3, huart5, huart10;
uint8_t receivedata[18];
unsigned starts=0, ht_disables=0;
enum { HAL_UART_RXEVENT_HT, HAL_UART_RXEVENT_TC, HAL_UART_RXEVENT_IDLE };
int rx_event=HAL_UART_RXEVENT_IDLE;
int HAL_UARTEx_GetRxEventType(UART_HandleTypeDef *) { return rx_event; }
#define __HAL_DMA_DISABLE_IT(h,f) (++ht_disables)
namespace HAL::UART {
struct Data { uint8_t *buffer; uint16_t size; };
struct Uart {
    UART_HandleTypeDef *handle;
    std::vector<uint8_t> bytes;
    UART_HandleTypeDef *get_handle() { return handle; }
    void trigger_rx_callbacks(const Data &d) { bytes.insert(bytes.end(),d.buffer,d.buffer+d.size); }
    bool receive_dma_idle(Data &d) { ++starts; handle->pRxBuffPtr=d.buffer; handle->RxXferSize=d.size; return true; }
};
struct Bus {
    Uart u2{&huart2,{}},u3{&huart3,{}},u5{&huart5,{}},u10{&huart10,{}};
    Uart &get_uart2() { return u2; } Uart &get_uart3() { return u3; }
    Uart &get_uart5() { return u5; } Uart &get_uart10() { return u10; }
} bus;
Bus &get_uart_bus_instance() { return bus; }
}
'''
test = r'''
int main() {
    auto &uart=HAL::UART::bus.get_uart10();
    uint8_t buffer[82];
    HAL::UART::Data rx{buffer,82};
    uart.receive_dma_idle(rx);
    for (unsigned i=0;i<82;++i) buffer[i]=i;
    rx_event=HAL_UART_RXEVENT_HT;
    HAL_UARTEx_RxEventCallback(&huart10,41);
    assert(uart.bytes.empty() && starts==1);
    rx_event=HAL_UART_RXEVENT_IDLE;
    HAL_UARTEx_RxEventCallback(&huart10,20);
    assert(uart.bytes.size()==20 && starts==2 && ht_disables==1);
    for (unsigned i=0;i<62;++i) buffer[i]=20+i;
    HAL_UARTEx_RxEventCallback(&huart10,62);
    assert(uart.bytes.size()==82 && starts==3 && huart10.RxXferSize==82);
    for (unsigned i=0;i<82;++i) assert(uart.bytes[i]==i);
    for (unsigned i=0;i<82;++i) buffer[i]=82+i;
    rx_event=HAL_UART_RXEVENT_TC;
    HAL_UARTEx_RxEventCallback(&huart10,82);
    assert(uart.bytes.size()==164 && starts==4 && ht_disables==3);
    for (unsigned i=0;i<164;++i) assert(uart.bytes[i]==i);
    assert(HAL::UART::bus.u2.bytes.empty() && HAL::UART::bus.u3.bytes.empty());
}
'''
with tempfile.TemporaryDirectory(prefix='hi12_normal_dma_') as directory:
    work = Path(directory)
    (work / 'test.cpp').write_text(stub + callbacks + test, encoding='utf-8')
    subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                    str(work / 'test.cpp'), '-o', str(work / 'test.exe')], check=True)
    subprocess.run([str(work / 'test.exe')], check=True)
print('PASS: UART10 normal DMA ignores HT, delivers IDLE/TC bytes and restarts reception')
