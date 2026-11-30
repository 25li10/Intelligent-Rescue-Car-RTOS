#ifndef DRV_USB_CALLBACK_H
#define DRV_USB_CALLBACK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void USB_ReceiveCallback(uint8_t *Buf, uint16_t Size);
void USB_TxCpltCallback(void);
void USB_LinkStateCallback(uint8_t Configured);

#ifdef __cplusplus
}
#endif

#endif
