/**
 * @file drv_usb.cpp
 * @author yssickjgd (1345578933@qq.com)
 * @brief 仿照SCUT-Robotlab改写的USB通信初始化与配置流程
 * @version 1.1
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2025-08-13 1.1 适配达妙MC02板
 *
 * @copyright USTC-RoboWalker (c) 2023-2025
 *
 */

/**
 * 保留 CubeMX 生成的 usbd_cdc_if.c，通过 C 接口调用本文件中的接收回调。
 * 回调声明位于 drv_usb_callback.h，CubeMX 文件中的修改放在 USER CODE 区域。
 */

/* Includes ------------------------------------------------------------------*/

#include "drv_usb.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

Struct_USB_Manage_Object USB0_Manage_Object = {nullptr};

// USB设备句柄, 由 usbd_cdc_if.c 中定义
extern USBD_HandleTypeDef hUsbDeviceHS;
extern "C" uint8_t UserRxBufferHS[APP_RX_DATA_SIZE];

/* Private function declarations ---------------------------------------------*/

/* function prototypes -------------------------------------------------------*/

/**
 * @brief 初始化USB
 *
 * @param Callback_Function 处理回调函数
 */
void USB_Init(USB_Callback Callback_Function)
{
    USB0_Manage_Object.Callback_Function = Callback_Function;
    USB0_Manage_Object.Rx_Buffer_Ready = UserRxBufferHS;
}

void USB_Set_Tx_Callback(USB_Tx_Callback Callback_Function)
{
    USB0_Manage_Object.Tx_Callback_Function = Callback_Function;
}

bool USB_Is_Rx_Healthy(void)
{
    return USB0_Manage_Object.Link_Configured &&
           (hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED) &&
           (hUsbDeviceHS.pClassData != nullptr);
}

bool USB_Is_Tx_Ready(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    bool ready = false;
    if (USB_Is_Rx_Healthy())
    {
        const auto *hcdc = static_cast<const USBD_CDC_HandleTypeDef *>(hUsbDeviceHS.pClassData);
        ready = (hcdc != nullptr && hcdc->TxState == 0U);
    }
    __set_PRIMASK(primask);
    return ready;
}

uint32_t USB_Get_Rx_Epoch(void)
{
    return USB0_Manage_Object.Rx_Epoch;
}

/**
 * @brief 发送数据帧
 *
 * @param Data 被发送的数据指针
 * @param Length 长度
 */
uint8_t USB_Transmit_Data(uint8_t *Data, uint16_t Length)
{
    return (CDC_Transmit_HS(Data, Length));
}

/**
 * @brief USB CDC OUT 端点接收回调（由 usbd_cdc_if.c 调用）
 *
 * @param Buf 本次接收缓冲区
 * @param Size 接收数据长度
 */
void USB_ReceiveCallback(uint8_t *Buf, uint16_t Size)
{
    if (init_finished && USB0_Manage_Object.Callback_Function != nullptr && Buf != nullptr && Size > 0U)
    {
        USB0_Manage_Object.Rx_Buffer_Ready = Buf;
        USB0_Manage_Object.Rx_Time_Stamp = SYS_Timestamp.Get_Current_Timestamp();
        USB0_Manage_Object.Callback_Function(Buf, Size);
    }

    // 回调消费完成后再重装 OUT 端点；此前 USB 硬件自动 NAK，保证缓冲区独占且拔插重枚举不丢同步。
    USBD_CDC_SetRxBuffer(&hUsbDeviceHS, UserRxBufferHS);
    USBD_CDC_ReceivePacket(&hUsbDeviceHS);
}

void USB_TxCpltCallback(void)
{
    if (USB0_Manage_Object.Tx_Callback_Function != nullptr)
    {
        USB0_Manage_Object.Tx_Callback_Function(true);
    }
}

void USB_LinkStateCallback(uint8_t Configured)
{
    const bool now_configured = (Configured != 0U);
    USB0_Manage_Object.Link_Configured = now_configured;
    USB0_Manage_Object.Rx_Epoch = USB0_Manage_Object.Rx_Epoch + 1U;
    if (!now_configured && USB0_Manage_Object.Tx_Callback_Function != nullptr)
    {
        USB0_Manage_Object.Tx_Callback_Function(false);
    }
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
