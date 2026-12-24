#ifndef DRIVER_K10_BLE_H
#define DRIVER_K10_BLE_H

#include <stdbool.h>
#include <stdint.h>

/* UV-K10 Pro BLE module: transparent UART on USART3 (PB10/PB11, 115200),
 * powered by BK4829 GPIO6. The phone side is the module's FF12 service. This
 * driver only carries the K5 programming protocol and the module's own
 * 0x0320/0x0322/0x0323 events; there is no BLE audio, APRS or module hook. */
extern uint8_t BLE_DMA_Buffer[128];

void     K10_BLE_SetEnabled(bool on);
bool     K10_BLE_IsEnabled(void);
void     K10_BLE_Send(const void *p, uint32_t n);
void     K10_BLE_SendFrame(const void *payload, uint16_t n);   /* AB CD .. crc DC BA */
bool     K10_BLE_Linked(void);
uint16_t K10_BLE_Crc8408(const uint8_t *p, uint16_t n);
uint16_t K10_BLE_RxPos(void);
uint16_t K10_BLE_SeenPos(void);
void     K10_BLE_Service10ms(void);
bool     K10_BLE_TxBusy(void);
void     K10_BLE_DropPending(void);

#endif
