#include "dvc_sbus.h"
#include "1_Middleware/Driver/UART/drv_uart.h"

namespace
{
Class_Sbus_Decoder Sbus_Decoder;
uint32_t Sbus_Rx_Epoch = 0U;

// 在 UART5 DMA 回调或屏蔽中断的任务上下文调用。
bool Sbus_Check_Transport()
{
    const uint32_t epoch = UART_Get_Rx_Epoch(&huart5);
    const bool healthy = UART_Is_Rx_Healthy(&huart5);
    if (!healthy || epoch != Sbus_Rx_Epoch)
    {
        Sbus_Decoder.Invalidate();
        Sbus_Rx_Epoch = epoch;
    }
    return healthy;
}

void Sbus_Rx_Callback(uint8_t *bytes, uint16_t length)
{
    if (Sbus_Check_Transport())
    {
        Sbus_Decoder.Push_Bytes(bytes, length, HAL_GetTick());
    }
}
}

void SBUS_Init()
{
    UART_Init(&huart5, Sbus_Rx_Callback);
}

void SBUS_Service()
{
    (void)UART_Service_Rx_Recovery(&huart5);
    (void)SBUS_Get_Input();
}

Struct_Sbus_Input SBUS_Get_Input()
{
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    Sbus_Check_Transport();
    Sbus_Decoder.Check_Timeout(HAL_GetTick());
    const Struct_Sbus_Input input = Sbus_Decoder.Get_Input();
    __set_PRIMASK(irq_state);
    return input;
}
