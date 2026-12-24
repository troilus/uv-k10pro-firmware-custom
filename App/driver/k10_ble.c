/* UV-K10 Pro BLE link (minimal).
 *
 * Power on = BK4829 GPIO6 + PB10/PB11 AF4 with pull-up, USART3 115200, RX by
 * DMA1 channel 6. The link carries the same K5 programming protocol as the
 * USB-C and K-plug ports (app/uart.c, UART_PORT_BLE); only the module's own
 * 0x0320/0x0322/0x0323 events are decoded here. No BLE audio, no APRS, no
 * module hook. */

#include <string.h>

#include "driver/k10_ble.h"
#include "driver/bk4819.h"
#include "driver/py25q16.h"
#include "settings.h"
#include "py32f071_ll_bus.h"
#include "py32f071_ll_dma.h"
#include "py32f071_ll_gpio.h"
#include "py32f071_ll_rcc.h"
#include "py32f071_ll_system.h"
#include "py32f071_ll_usart.h"
#include "misc.h"

#define BLE_DMA LL_DMA_CHANNEL_6

uint8_t BLE_DMA_Buffer[128];

static bool    gOn;
static bool    gBleLinked;
static uint8_t gRd;
static uint8_t gMf[32];
static uint8_t gMfLen;
static bool    gNameDue;
static uint16_t gNameTicks;

/* The module drops MCU bytes that arrive while it is still handling a phone
 * write. Hold one reply and send it once the link has been quiet for ~30 ms
 * and 70 ms have passed since the previous frame. BLE and USB never run
 * together, so the VCP reply buffer is the pending-frame storage. */
#define BLE_FRAME_MAX 144u
extern uint8_t VCP_ReplyBuf[];
static uint16_t gPendLen;
static uint8_t  gRxQuiet = 255;
static uint8_t  gTxGap = 255;

#define BLE_QUIET_TICKS 3u
#define BLE_TX_GAP_TICKS 7u

/* The stock firmware keeps the advertised name at 0x13118 (16 bytes); fall
 * back to "UV-K10Pro" when that field is blank or not printable. */
static uint8_t stock_ble_name(uint8_t *out)
{
    uint8_t n = 0;
    PY25Q16_ReadBufferPhysical(0x13118u, out, 16);
    while (n < 16 && out[n] >= 0x20 && out[n] < 0x7F)
        n++;
    if (n < 3 || (n < 16 && out[n] != 0)) {
        memcpy(out, "UV-K10Pro", 9);
        n = 9;
    }
    memset(out + n, 0, 16 - n);
    return n;
}

static void pins(bool af)
{
    LL_GPIO_InitTypeDef g;
    LL_GPIO_StructInit(&g);
    g.Pin = LL_GPIO_PIN_10 | LL_GPIO_PIN_11;
    g.Mode = af ? LL_GPIO_MODE_ALTERNATE : LL_GPIO_MODE_INPUT;
    g.Alternate = LL_GPIO_AF4_USART3;
    g.Speed = LL_GPIO_SPEED_FREQ_HIGH;
    g.OutputType = LL_GPIO_OUTPUT_PUSHPULL;
    g.Pull = LL_GPIO_PULL_UP;
    LL_GPIO_Init(GPIOB, &g);
}

void K10_BLE_SetEnabled(bool on)
{
    if (on == gOn)
        return;
    gOn = on;

    if (on) {
        BK4819_K10SetSupply(BK4819_K10_BT_EN, true);
        LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_USART3);
        LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_DMA1);
        LL_APB1_GRP2_EnableClock(LL_APB1_GRP2_PERIPH_SYSCFG);
        pins(true);

        LL_DMA_DisableChannel(DMA1, BLE_DMA);
        LL_DMA_InitTypeDef d;
        LL_DMA_StructInit(&d);
        d.Direction = LL_DMA_DIRECTION_PERIPH_TO_MEMORY;
        d.Mode = LL_DMA_MODE_CIRCULAR;
        d.PeriphOrM2MSrcAddress = LL_USART_DMA_GetRegAddr(USART3);
        d.PeriphOrM2MSrcIncMode = LL_DMA_PERIPH_NOINCREMENT;
        d.PeriphOrM2MSrcDataSize = LL_DMA_PDATAALIGN_BYTE;
        d.MemoryOrM2MDstAddress = (uint32_t)BLE_DMA_Buffer;
        d.MemoryOrM2MDstDataSize = LL_DMA_MDATAALIGN_BYTE;
        d.MemoryOrM2MDstIncMode = LL_DMA_MEMORY_INCREMENT;
        d.NbData = sizeof(BLE_DMA_Buffer);
        d.Priority = LL_DMA_PRIORITY_MEDIUM;
        LL_DMA_Init(DMA1, BLE_DMA, &d);
        LL_SYSCFG_SetDMARemap(DMA1, BLE_DMA, LL_SYSCFG_DMA_MAP_USART3_RD);

        LL_APB1_GRP1_ForceReset(LL_APB1_GRP1_PERIPH_USART3);
        LL_APB1_GRP1_ReleaseReset(LL_APB1_GRP1_PERIPH_USART3);
        LL_USART_InitTypeDef u;
        LL_USART_StructInit(&u);
        u.BaudRate = 115200;
        u.TransferDirection = LL_USART_DIRECTION_TX_RX;
        LL_USART_Init(USART3, &u);
        LL_USART_EnableDMAReq_RX(USART3);
        LL_DMA_EnableChannel(DMA1, BLE_DMA);
        LL_USART_Enable(USART3);

        gRd = (uint8_t)K10_BLE_RxPos();
        gMfLen = 0;
        gNameDue = true;
        gNameTicks = 0;
        gBleLinked = false;
        gPendLen = 0;
        gRxQuiet = 255;
        gTxGap = 255;
    } else {
        gBleLinked = false;
        LL_USART_Disable(USART3);
        LL_DMA_DisableChannel(DMA1, BLE_DMA);
        pins(false);
        BK4819_K10SetSupply(BK4819_K10_BT_EN, false);
    }
}

bool K10_BLE_IsEnabled(void)
{
    return gOn;
}

bool K10_BLE_Linked(void)
{
    return gOn && gBleLinked;
}

uint16_t K10_BLE_RxPos(void)
{
    return (uint16_t)(sizeof(BLE_DMA_Buffer) - LL_DMA_GetDataLength(DMA1, BLE_DMA)) & (sizeof(BLE_DMA_Buffer) - 1u);
}

uint16_t K10_BLE_SeenPos(void)
{
    return gRd;
}

void K10_BLE_Send(const void *p, uint32_t n)
{
    const uint8_t *b = p;

    if (!gOn)
        return;
    while (n--) {
        uint32_t t = 20000u;
        while (!LL_USART_IsActiveFlag_TXE(USART3) && --t) {
        }
        if (!t)
            return;
        LL_USART_TransmitData8(USART3, *b++);
    }
}

uint16_t K10_BLE_Crc8408(const uint8_t *p, uint16_t n)
{
    uint16_t c = 0xFFFF;
    while (n--) {
        c ^= *p++;
        for (uint8_t i = 0; i < 8; i++)
            c = (c & 1u) ? (uint16_t)((c >> 1) ^ 0x8408) : (uint16_t)(c >> 1);
    }
    return (uint16_t)~c;
}

static void frame_now(const void *payload, uint16_t n)
{
    uint8_t frame[160];

    if (!gOn || n > sizeof(frame) - 8u)
        return;
    const uint16_t crc = K10_BLE_Crc8408(payload, n);
    frame[0] = 0xAB; frame[1] = 0xCD;
    frame[2] = (uint8_t)n; frame[3] = (uint8_t)(n >> 8);
    memcpy(frame + 4, payload, n);
    frame[4 + n] = (uint8_t)crc;
    frame[5 + n] = (uint8_t)(crc >> 8);
    frame[6 + n] = 0xDC;
    frame[7 + n] = 0xBA;
    K10_BLE_Send(frame, (uint32_t)n + 8u);
    gTxGap = 0;
}

bool K10_BLE_TxBusy(void)
{
    return gPendLen != 0;
}

void K10_BLE_DropPending(void)
{
    gPendLen = 0;
}

void K10_BLE_SendFrame(const void *payload, uint16_t n)
{
    if (!gOn || n > BLE_FRAME_MAX)
        return;
    if ((uint8_t)K10_BLE_RxPos() != gRd)
        gRxQuiet = 0;
    if (gPendLen)
        return;                     /* busy: drop the new frame, keep the reply */
    if (payload != VCP_ReplyBuf)
        memcpy(VCP_ReplyBuf, payload, n);
    gPendLen = n;
}

static void pend_flush(void)
{
    if (!gPendLen)
        return;
    frame_now(VCP_ReplyBuf, gPendLen);
    gPendLen = 0;
}

static void module_byte(uint8_t b)
{
    if (gMfLen == 0 && b != 0xAB)
        return;
    if (gMfLen == 1 && b != 0xCD) {
        gMfLen = (b == 0xAB) ? 1u : 0u;
        return;
    }
    if (gMfLen >= sizeof(gMf)) {
        gMfLen = 0;
        return;
    }
    gMf[gMfLen++] = b;
    if (gMfLen < 4)
        return;

    const uint16_t n = (uint16_t)(gMf[2] | (gMf[3] << 8));
    if (n > sizeof(gMf) - 8u) {
        gMfLen = 0;
        return;
    }
    if (gMfLen < n + 8u)
        return;
    gMfLen = 0;
    if (gMf[n + 6] != 0xDC || gMf[n + 7] != 0xBA)
        return;
    if (K10_BLE_Crc8408(gMf + 4, n) !=
        (uint16_t)(gMf[n + 4] | (gMf[n + 5] << 8)))
        return;

    const uint16_t id = (uint16_t)(gMf[4] | (gMf[5] << 8));
    if (id == 0x0322) {
        gNameDue = false;
    } else if (id == 0x0320) {
        gNameDue = true;
        gNameTicks = 0;
    } else if (id == 0x0323 && n >= 5) {
        const bool linked = gMf[8] != 0;
        if (linked != gBleLinked)
            gUpdateStatus = true;
        gBleLinked = linked;
        if (linked)
            gNameDue = false;       /* the phone is on: no name exchange needed */
    }
}

void K10_BLE_Service10ms(void)
{
    /* Idempotent: SetEnabled returns immediately when the state matches.  This
     * is what restores the module after a reboot (the menu only calls it when
     * the row is changed) and what turns it off again after factory reset. */
    K10_BLE_SetEnabled(gSetting_k10_ble != 0);
    if (!gOn)
        return;

    if (gRxQuiet < 255u)
        gRxQuiet++;
    if (gTxGap < 255u)
        gTxGap++;

    const uint8_t wr = (uint8_t)K10_BLE_RxPos();
    if (gRd != wr)
        gRxQuiet = 0;
    while (gRd != wr) {
        module_byte(BLE_DMA_Buffer[gRd++]);
    }

    if (gPendLen && gRxQuiet >= BLE_QUIET_TICKS && gTxGap >= BLE_TX_GAP_TICKS)
        pend_flush();

    /* The module asks for its name at power-up. Repeat every 500 ms until it
     * confirms, in case the first answer was lost before a phone connected. */
    if (gNameDue && !gBleLinked && gPendLen == 0) {
        if (gNameTicks == 0) {
            uint8_t m[24] = { 0x21, 0x03, 20, 0 };
            stock_ble_name(m + 4);
            K10_BLE_SendFrame(m, sizeof(m));
        }
        if (++gNameTicks >= 50u)
            gNameTicks = 0;
    }
}
