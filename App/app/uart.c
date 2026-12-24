/* Copyright 2025 muzkr https://github.com/muzkr
 * Copyright 2023 Dual Tachyon
 * https://github.com/DualTachyon
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 *     Unless required by applicable law or agreed to in writing, software
 *     distributed under the License is distributed on an "AS IS" BASIS,
 *     WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 *     See the License for the specific language governing permissions and
 *     limitations under the License.
 */

#include <string.h>

#if !defined(ENABLE_OVERLAY)
    #include "py32f0xx.h"
#endif
#ifdef ENABLE_FMRADIO_EMBEDDED
    #include "app/fm.h"
#endif
#include "app/uart.h"
#ifdef ENABLE_AIRCOPY_UART
#include "app/aircopy.h"
#endif
#include "board.h"
#include "py32f071_ll_dma.h"
#include "driver/backlight.h"
#include "driver/bk4819.h"
#include "driver/crc.h"
#include "driver/eeprom.h"
#include "driver/gpio.h"

#if defined(ENABLE_UART)
#include "driver/uart.h"
#endif

#if defined(ENABLE_USB)
#include "driver/vcp.h"
#endif

#include "functions.h"
#include "misc.h"
#include "settings.h"
#include "version.h"

#ifdef ENABLE_FEAT_F4HWN_MULTIBOOT
    #include "driver/mb_flash.h"
    #ifdef ENABLE_FEAT_F4HWN_EXT_FLASH_RW
        #include "driver/py25q16.h"
    #endif
#endif

#ifdef ENABLE_FEAT_F4HWN_FW_ASSETS
    #include "fw_assets.h"
    #include "ui/multiboot.h"
#endif

#ifdef ENABLE_FEAT_F4HWN_OVERLAY_APPS
    #include "apps/app_overlay.h"
    #include "apps/gpsmap_format.h"
    #include "driver/py25q16.h"
#endif

#ifdef ENABLE_FEAT_F4HWN_RAL_ASSETS
#include "driver/py25q16.h"
#endif

#ifdef ENABLE_K10_KPLUG_SERIAL
#include "app/gps.h"
#endif
#ifdef ENABLE_K10_BLE_PORT
#include "driver/k10_ble.h"
#include "driver/py25q16.h"
#endif
#include "app/k10_clock.h"

#if defined(ENABLE_FEAT_F4HWN_LBJ) || defined(ENABLE_FEAT_F4HWN_TDCS)
    #include "app/rx_event.h"
#endif

#if defined(ENABLE_OVERLAY)
    #include "sram-overlay.h"
#endif

#define UNUSED(x) (void)(x)

#define DMA_INDEX(x, y, z) (((x) + (y)) % (z))

#if defined(ENABLE_UART)
    #define DMA_CHANNEL LL_DMA_CHANNEL_2
#endif

// !! Make sure this is correct!
#define MAX_REPLY_SIZE 144

#ifdef ENABLE_AIRCOPY_UART
#define UART_CMD_AIRCOPY 0x0740u
#endif

#define UVSTUDIO_HW_MODEL_K10PRO       2u
#define UVSTUDIO_CAL_FORMAT_K10_RFPARA 2u
#define UVSTUDIO_K10_CAL_MAGIC         0x31434B55u /* "UKC1" */
#define UVSTUDIO_K10_CAL_PROTOCOL      1u

typedef struct {
    uint16_t ID;
    uint16_t Size;
} Header_t;

typedef struct {
    uint8_t  Padding[2];
    uint16_t ID;
} Footer_t;

typedef struct {
    Header_t Header;
    uint32_t Timestamp;
} CMD_0514_t;

typedef struct {
    Header_t Header;
    struct {
        char     Version[16];
        bool     bHasCustomAesKey;
        bool     bIsInLockScreen;
        uint8_t  HardwareModel;
        uint8_t  CalibrationFormat;
        uint32_t Challenge[4];
    } Data;
} REPLY_0514_t;

typedef struct {
    Header_t Header;
    uint16_t Offset;
    uint8_t  Size;
    uint8_t  Padding;
    uint32_t Timestamp;
} CMD_051B_t;

typedef struct {
    Header_t Header;
    struct {
        uint16_t Offset;
        uint8_t  Size;
        uint8_t  Padding;
        uint8_t  Data[128];
    } Data;
} REPLY_051B_t;

typedef struct {
    Header_t Header;
    uint16_t Offset;
    uint8_t  Size;
    bool     bAllowPassword;
    uint32_t Timestamp;
    uint8_t  Data[0];
} CMD_051D_t;

typedef struct {
    Header_t Header;
    struct {
        uint16_t Offset;
    } Data;
} REPLY_051D_t;

#ifdef ENABLE_EXTRA_UART_CMD
typedef struct {
    Header_t Header;
    struct {
        uint16_t RSSI;
        uint8_t  ExNoiseIndicator;
        uint8_t  GlitchIndicator;
    } Data;
} REPLY_0527_t;

typedef struct {
    Header_t Header;
    struct {
        uint16_t Voltage;
        uint16_t Current;
    } Data;
} REPLY_0529_t;

typedef struct {
    Header_t Header;
    uint32_t Response[4];
} CMD_052D_t;
#endif

typedef struct {
    Header_t Header;
    struct {
        bool bIsLocked;
        uint8_t Padding[3];
    } Data;
} REPLY_052D_t;


#ifdef ENABLE_EXTRA_UART_CMD
typedef struct {
    Header_t Header;
    uint32_t Timestamp;
} CMD_052F_t;
#endif

static const uint8_t Obfuscation[16] =
{
    0x16, 0x6C, 0x14, 0xE6, 0x2E, 0x91, 0x0D, 0x40, 0x21, 0x35, 0xD5, 0x40, 0x13, 0x03, 0xE9, 0x80
};

/* Largest incoming command is 4 B header + 10 B argument header + 128 B data
 * + 2 B CRC = 144 B.  Keeping the union at 160 B instead of 256 B frees 96 B
 * of RAM for the resident K-plug serial port. */
typedef union
{
    uint8_t Buffer[160];
    struct
    {
        Header_t Header;
        uint8_t Data[156];
    };
} UART_Command_t __attribute__ ((aligned (4)));


#if defined(ENABLE_UART)
    static uint32_t UART_Timestamp;
    static UART_Command_t UART_Command;
    static uint16_t gUART_WriteIndex;
#endif
#if defined(ENABLE_USB)
    static uint32_t VCP_Timestamp;
    static UART_Command_t VCP_Command;
    uint16_t VCP_ReadIndex;   /* also read by overlay apps (app_overlay.c) */
#endif
#ifdef ENABLE_K10_KPLUG_SERIAL
    /* K-plug shares the command buffer and session timestamp with the VCP
     * parser: only one host is connected at a time, and the K10 host tools
     * always handshake before issuing commands. */
    static uint8_t  Kplug_State;
    static uint16_t Kplug_Size;
    static uint16_t Kplug_Index;
#endif
#ifdef ENABLE_K10_BLE_PORT
    /* Same deal for BLE: it reuses VCP_Command/VCP_Timestamp and only runs
     * when the USB-C and K-plug links are not in use. */
    static uint8_t  Ble_State;
    static uint16_t Ble_Size;
    static uint16_t Ble_Index;
    static uint16_t Ble_ReadIndex;
    static bool     Ble_PrevOn;
#endif

// static bool     bIsEncrypted = true;
#define bIsEncrypted true

#ifdef ENABLE_USB
/* One frame buffer shared by every VCP reply, including the RAIL push.  The
 * body starts after the transport header; a caller must not touch it while
 * ep_tx_busy_flag is set, or it would overwrite a transfer in flight. */
uint8_t VCP_ReplyBuf[MAX_REPLY_SIZE + sizeof(Header_t) + sizeof(Footer_t)]
    __attribute__((aligned(4)));

static bool VCP_SendBuilt(uint16_t Size)
{
    if (Size > MAX_REPLY_SIZE || ep_tx_busy_flag)
    {
        return false;
    }

    uint8_t *pBody   = VCP_ReplyBuf + sizeof(Header_t);
    uint8_t *pFooter = pBody + Size;

    if (bIsEncrypted)
    {
        unsigned int i;
        for (i = 0; i < Size; i++)
            pBody[i] ^= Obfuscation[i % 16];
    }

    /* Build the transport header/footer byte by byte. The reply body may have
     * an odd size, so pFooter is not necessarily half-word aligned; casting it
     * to Footer_t and storing ID as uint16_t can HardFault on Cortex-M0+. */
    VCP_ReplyBuf[0] = 0xAB;
    VCP_ReplyBuf[1] = 0xCD;
    VCP_ReplyBuf[2] = (uint8_t)(Size & 0xFFu);
    VCP_ReplyBuf[3] = (uint8_t)(Size >> 8);

    if (bIsEncrypted)
    {
        pFooter[0] = Obfuscation[(Size + 0) % 16] ^ 0xFF;
        pFooter[1] = Obfuscation[(Size + 1) % 16] ^ 0xFF;
    }
    else
    {
        pFooter[0] = 0xFF;
        pFooter[1] = 0xFF;
    }
    pFooter[2] = 0xDC;
    pFooter[3] = 0xBA;

    return VCP_SendAsync(VCP_ReplyBuf,
                         sizeof(Header_t) + Size + sizeof(Footer_t)) == 0;
}

static bool SendReply_VCP(void *pReply, uint16_t Size)
{
    if (Size > MAX_REPLY_SIZE || ep_tx_busy_flag)
    {
        return false;
    }

    memcpy(VCP_ReplyBuf + sizeof(Header_t), pReply, Size);
    return VCP_SendBuilt(Size);
}
#endif // ENABLE_USB

static void SendReply(uint32_t Port, void *pReply, uint16_t Size)
{
#if defined(ENABLE_USB)
    if (Port == UART_PORT_VCP)
    {
        SendReply_VCP(pReply, Size);
        return;
    }
#endif

#ifdef ENABLE_K10_KPLUG_SERIAL
    if (Port == UART_PORT_KPLUG)
    {
        Header_t Header;
        Footer_t Footer;

        if (Size > MAX_REPLY_SIZE)
            return;

        if (bIsEncrypted)
        {
            uint8_t *pBytes = (uint8_t *)pReply;
            for (unsigned int i = 0; i < Size; i++)
                pBytes[i] ^= Obfuscation[i % 16];
        }

        Header.ID = 0xCDAB;
        Header.Size = Size;
        GPS_SerialWrite(&Header, sizeof(Header));
        GPS_SerialWrite(pReply, Size);

        if (bIsEncrypted)
        {
            Footer.Padding[0] = Obfuscation[(Size + 0) % 16] ^ 0xFF;
            Footer.Padding[1] = Obfuscation[(Size + 1) % 16] ^ 0xFF;
        }
        else
        {
            Footer.Padding[0] = 0xFF;
            Footer.Padding[1] = 0xFF;
        }
        Footer.ID = 0xBADC;
        GPS_SerialWrite(&Footer, sizeof(Footer));
        return;
    }
#endif

#ifdef ENABLE_K10_BLE_PORT
    if (Port == UART_PORT_BLE)
    {
        if (Size > MAX_REPLY_SIZE)
            return;

        /* BLE carries only the stock K10 plain protocol (CRC-8408). A command
         * reply replaces a queued module-name or push frame. */
        K10_BLE_DropPending();
        K10_BLE_SendFrame(pReply, Size);
        return;
    }
#endif

#if defined(ENABLE_UART)
    Header_t Header;
    Footer_t Footer;

    if (bIsEncrypted)
    {
        uint8_t     *pBytes = (uint8_t *)pReply;
        unsigned int i;
        for (i = 0; i < Size; i++)
            pBytes[i] ^= Obfuscation[i % 16];
    }

    Header.ID = 0xCDAB;
    Header.Size = Size;

    UART_Send(&Header, sizeof(Header));
    UART_Send(pReply, Size);

    if (bIsEncrypted)
    {
        Footer.Padding[0] = Obfuscation[(Size + 0) % 16] ^ 0xFF;
        Footer.Padding[1] = Obfuscation[(Size + 1) % 16] ^ 0xFF;
    }
    else
    {
        Footer.Padding[0] = 0xFF;
        Footer.Padding[1] = 0xFF;
    }
    Footer.ID = 0xBADC;

    UART_Send(&Footer, sizeof(Footer));
#endif
}

#ifdef ENABLE_AIRCOPY_UART
void UART_SendAircopy(const uint16_t *data, uint8_t words)
{
    static union {
        uint8_t Bytes[sizeof(Header_t) + 2u +
                      AIRCOPY_FRAME_WORDS_MAX * sizeof(uint16_t) + sizeof(uint16_t)];
        struct __attribute__((packed, aligned(4))) {
            Header_t Header;
            uint8_t Words;
            uint8_t Reserved;
            uint16_t Data[AIRCOPY_FRAME_WORDS_MAX];
        } Packet;
    } Frame;
    Header_t transportHeader;
    const uint16_t transportFooter = 0xBADCu;

    if (words == 0u || words > AIRCOPY_FRAME_WORDS_MAX)
        return;

    Frame.Packet.Header.ID = UART_CMD_AIRCOPY;
    Frame.Packet.Header.Size = (uint16_t)(2u + words * sizeof(Frame.Packet.Data[0]));
    Frame.Packet.Words = words;
    Frame.Packet.Reserved = 0;
    memcpy(Frame.Packet.Data, data, words * sizeof(Frame.Packet.Data[0]));

    const uint16_t bodySize = (uint16_t)(sizeof(Frame.Packet.Header) +
                                         Frame.Packet.Header.Size);
    const uint16_t crc = CRC_Calculate(Frame.Bytes, bodySize);
    Frame.Bytes[bodySize] = (uint8_t)crc;
    Frame.Bytes[bodySize + 1u] = (uint8_t)(crc >> 8);

    // Peer radios feed this packet back through UART_IsCommandAvailable(), so
    // unlike a PC reply it must carry a real CRC instead of the 0xFFFF marker.
    for (uint16_t i = 0; i < bodySize + sizeof(crc); i++)
        Frame.Bytes[i] ^= Obfuscation[i % 16u];

    transportHeader.ID = 0xCDABu;
    transportHeader.Size = bodySize;
    UART_Send(&transportHeader, sizeof(transportHeader));
    UART_Send(Frame.Bytes, bodySize + sizeof(crc));
    UART_Send(&transportFooter, sizeof(transportFooter));
}
#endif

#if defined(ENABLE_FEAT_F4HWN_LBJ) || defined(ENABLE_FEAT_F4HWN_TDCS)
/* Mode byte and RSSI shared by the 0x0740 poll reply and the unsolicited push,
 * so the two can never disagree. */
static void RAIL_Status(uint8_t *pMode, int8_t *pRssi)
{
    const VFO_Info_t *vfo = &gEeprom.VfoInfo[gEeprom.RX_VFO];

    *pMode = (vfo->Modulation == MODULATION_TDCS) ? 1u
           : (vfo->Modulation == MODULATION_LBJ)  ? 0u : 2u;

    int16_t rssi = (int16_t)(BK4819_GetRSSI_dBm() + dBmCorrTable[vfo->Band]);
    if (rssi < -128) rssi = -128;
    if (rssi >  127) rssi =  127;
    *pRssi = (int8_t)rssi;
}

#if defined(ENABLE_USB)
/* ---- RAIL push: one decoded page per 0x0741, as soon as it is queued ----
 * The host still polls 0x0740 every 200 ms; that poll renews a 2 s lease
 * during which this tick pushes one queued record per 10 ms slot.  Without a
 * lease the poll is the fallback and nothing is sent unsolicited.  The record
 * is peeked from the ring and only removed after the start succeeds, so a busy
 * endpoint costs a retry, never a page.  Decoders, squelch and
 * gSerialConfigCountDown are not touched. */
#define RAIL_PUSH_LEASE 200u         /* 200 x 10 ms = 2 s */

static uint16_t s_pushLease;

void UART_RailPushTick(void)
{
    if (s_pushLease == 0 || dtr_enable == 0 || ep_tx_busy_flag)
        return;

    if (--s_pushLease == 0)
        return;

    if (!RX_EVENT_ConsumePush())
        return;

    /* Body goes straight into the shared reply buffer: no extra RAM copy. */
    uint8_t *pBody = VCP_ReplyBuf + sizeof(Header_t);
    const uint8_t len = RX_EVENT_Peek(pBody + 8, RX_EVENT_PUSH_CAP);
    if (len == 0)
        return;
    if (ep_tx_busy_flag)             /* a reply started while we peeked */
    {
        RX_EVENT_NotifyPush();
        return;
    }

    const uint16_t size = (uint16_t)(4u + len);
    pBody[0] = 0x41;                 /* 0x0741 */
    pBody[1] = 0x07;
    pBody[2] = (uint8_t)(size & 0xFFu);
    pBody[3] = (uint8_t)(size >> 8);
    pBody[4] = len;
    pBody[5] = RX_EVENT_TakeDrops();
    uint8_t mode;
    int8_t  rssi;
    RAIL_Status(&mode, &rssi);
    pBody[6] = mode;
    pBody[7] = (uint8_t)rssi;

    if (VCP_SendBuilt(size))
        RX_EVENT_Skip(len);          /* delivered: the poll must not repeat it */
    else
        RX_EVENT_NotifyPush();       /* busy: retry on the next tick */
}
#endif // ENABLE_USB
#endif // LBJ || TDCS

static void SendVersionWithId(uint32_t Port, uint16_t id)
{
    REPLY_0514_t Reply;

    Reply.Header.ID = id;
    Reply.Header.Size = sizeof(Reply.Data);
    strncpy(Reply.Data.Version, Version, sizeof(Reply.Data.Version));
    Reply.Data.bHasCustomAesKey = bHasCustomAesKey;
    Reply.Data.bIsInLockScreen = bIsInLockScreen;
#if defined(BOARD_UV_K10_PRO)
    Reply.Data.HardwareModel = UVSTUDIO_HW_MODEL_K10PRO;
    Reply.Data.CalibrationFormat = UVSTUDIO_CAL_FORMAT_K10_RFPARA;
#else
    Reply.Data.HardwareModel = 0;
    Reply.Data.CalibrationFormat = 0;
#endif
    Reply.Data.Challenge[0] = gChallenge[0];
    Reply.Data.Challenge[1] = gChallenge[1];
    Reply.Data.Challenge[2] = gChallenge[2];
    Reply.Data.Challenge[3] = gChallenge[3];

    SendReply(Port, &Reply, sizeof(Reply));
}

static void SendVersion(uint32_t Port)
{
    SendVersionWithId(Port, 0x0515);
}

#ifndef ENABLE_FEAT_F4HWN
static bool IsBadChallenge(const uint32_t *pKey, const uint32_t *pIn, const uint32_t *pResponse)
{
    // PY32 has no AES hardware
    /*
    unsigned int i;
    uint32_t     IV[4];

    IV[0] = 0;
    IV[1] = 0;
    IV[2] = 0;
    IV[3] = 0;

    AES_Encrypt(pKey, IV, pIn, IV, true);

    for (i = 0; i < 4; i++)
        if (IV[i] != pResponse[i])
            return true;
    */

    return false;
}
#endif

// session init, sends back version info and state
// timestamp is a session id really
static void CMD_0514(uint32_t Port, const uint8_t *pBuffer)
{
    const CMD_0514_t *pCmd = (const CMD_0514_t *)pBuffer;

    if(0) {}
#if defined(ENABLE_UART)
    else if (Port == UART_PORT_UART)
    {
        UART_Timestamp = pCmd->Timestamp;
    }
#endif
#if defined(ENABLE_USB)
    else if (Port == UART_PORT_VCP)
    {
        VCP_Timestamp = pCmd->Timestamp;
    }
#endif
#ifdef ENABLE_K10_KPLUG_SERIAL
    else if (Port == UART_PORT_KPLUG)
    {
        VCP_Timestamp = pCmd->Timestamp;
    }
#endif
#ifdef ENABLE_K10_BLE_PORT
    else if (Port == UART_PORT_BLE)
    {
        VCP_Timestamp = pCmd->Timestamp;
    }
#endif
    K10_Clock_FromHost(pCmd->Timestamp);

#ifdef ENABLE_FMRADIO_EMBEDDED
    gFmRadioCountdown_500ms = fm_radio_countdown_500ms;
#endif

    gSerialConfigCountDown_500ms = 12; // 6 sec

    // Backlight left untouched: a serial session is neutral, so the normal BLTime
    // inactivity countdown keeps running from the last keypress (no forced turn-off).

    SendVersion(Port);
}

// read eeprom
static void CMD_051B(uint32_t Port, const uint8_t *pBuffer)
{
    const CMD_051B_t *pCmd = (const CMD_051B_t *)pBuffer;
    REPLY_051B_t      Reply;
    bool              bLocked = false;

    uint32_t Timestamp = 0;

    if(0) {}
#if defined(ENABLE_UART)
    else if (Port == UART_PORT_UART)
    {
        Timestamp = UART_Timestamp;
    }
#endif
#if defined(ENABLE_USB)
    else if (Port == UART_PORT_VCP)
    {
        Timestamp = VCP_Timestamp;
    }
#endif
#ifdef ENABLE_K10_KPLUG_SERIAL
    else if (Port == UART_PORT_KPLUG)
    {
        Timestamp = VCP_Timestamp;
    }
#endif
#ifdef ENABLE_K10_BLE_PORT
    else if (Port == UART_PORT_BLE)
    {
        Timestamp = VCP_Timestamp;
    }
#endif
    else
    {
        return;
    }

    if (pCmd->Timestamp != Timestamp)
        return;

    gSerialConfigCountDown_500ms = 12; // 6 sec

    #ifdef ENABLE_FMRADIO_EMBEDDED
        gFmRadioCountdown_500ms = fm_radio_countdown_500ms;
    #endif

    // Reject reads that do not fit in the fixed-size reply buffer.
    if (pCmd->Size > sizeof(Reply.Data.Data))
        return;

    memset(&Reply, 0, sizeof(Reply));
    Reply.Header.ID   = 0x051C;
    Reply.Header.Size = pCmd->Size + 4;
    Reply.Data.Offset = pCmd->Offset;
    Reply.Data.Size   = pCmd->Size;

    if (bHasCustomAesKey)
        bLocked = gIsLocked;

    if (!bLocked)
    {
        EEPROM_ReadBuffer(pCmd->Offset, Reply.Data.Data, pCmd->Size);
    }

    SendReply(Port, &Reply, pCmd->Size + 8);
}

// write eeprom
static void CMD_051D(uint32_t Port, const uint8_t *pBuffer)
{
    const CMD_051D_t *pCmd = (const CMD_051D_t *)pBuffer;
    REPLY_051D_t Reply;
    bool bReloadEeprom;
    bool bIsLocked;

    uint32_t Timestamp = 0;

    /* Bound the write against the received frame: Data[] must hold pCmd->Size
     * bytes, otherwise the loop below would read adjacent RAM and persist it to
     * EEPROM (memory disclosure). A non-multiple-of-8 Size is NOT rejected: the
     * Size/8 loop simply truncates the sub-page tail, matching the historical
     * behavior CHIRP relies on for its final (unaligned) config block. */
    if (pCmd->Header.Size < 8u + pCmd->Size)
        return;

    if(0) {}
#if defined(ENABLE_UART)
    else if (Port == UART_PORT_UART)
    {
        Timestamp = UART_Timestamp;
    }
#endif
#if defined(ENABLE_USB)
    else if (Port == UART_PORT_VCP)
    {
        Timestamp = VCP_Timestamp;
    }
#endif
#ifdef ENABLE_K10_KPLUG_SERIAL
    else if (Port == UART_PORT_KPLUG)
    {
        Timestamp = VCP_Timestamp;
    }
#endif
#ifdef ENABLE_K10_BLE_PORT
    else if (Port == UART_PORT_BLE)
    {
        Timestamp = VCP_Timestamp;
    }
#endif
    else
    {
        return;
    }

    if (pCmd->Timestamp != Timestamp)
        return;

    gSerialConfigCountDown_500ms = 12; // 6 sec
    
    bReloadEeprom = false;

    #ifdef ENABLE_FMRADIO_EMBEDDED
        gFmRadioCountdown_500ms = fm_radio_countdown_500ms;
    #endif

    Reply.Header.ID   = 0x051E;
    Reply.Header.Size = sizeof(Reply.Data);
    Reply.Data.Offset = pCmd->Offset;

    bIsLocked = bHasCustomAesKey ? gIsLocked : false;

    if (!bIsLocked)
    {
        unsigned int i;
        for (i = 0; i < (pCmd->Size / 8); i++)
        {
            const uint16_t Offset = pCmd->Offset + (i * 8U);

            if (Offset >= 0x0F30 && Offset < 0x0F40)
                if (!gIsLocked)
                    bReloadEeprom = true;

            if ((Offset < 0x0E98 || Offset >= 0x0EA0) || !bIsInLockScreen || pCmd->bAllowPassword)
            {    
                EEPROM_WriteBuffer(Offset, &pCmd->Data[i * 8U], 8);
            }
        }

        if (bReloadEeprom)
#ifdef ENABLE_FEAT_F4HWN_MULTIBOOT_HOT_CFG
            SETTINGS_InitEEPROM(false);
#else
            SETTINGS_InitEEPROM();
#endif
    }

    SendReply(Port, &Reply, sizeof(Reply));
}

#ifdef ENABLE_EXTRA_UART_CMD
// read RSSI
static void CMD_0527(uint32_t Port)
{
    REPLY_0527_t Reply;

    Reply.Header.ID             = 0x0528;
    Reply.Header.Size           = sizeof(Reply.Data);
    Reply.Data.RSSI             = BK4819_ReadRegister(BK4819_REG_67) & 0x01FF;
    Reply.Data.ExNoiseIndicator = BK4819_ReadRegister(BK4819_REG_65) & 0x007F;
    Reply.Data.GlitchIndicator  = BK4819_ReadRegister(BK4819_REG_63);

    SendReply(Port, &Reply, sizeof(Reply));
}

// read ADC
static void CMD_0529(uint32_t Port)
{
    REPLY_0529_t Reply;

    Reply.Header.ID   = 0x52A;
    Reply.Header.Size = sizeof(Reply.Data);

    // Original doesn't actually send current!
    BOARD_ADC_GetBatteryInfo(&Reply.Data.Voltage, &Reply.Data.Current);

    SendReply(Port, &Reply, sizeof(Reply));
}

#ifndef ENABLE_FEAT_F4HWN
static void CMD_052D(uint32_t Port, const uint8_t *pBuffer)
{
    const CMD_052D_t *pCmd = (const CMD_052D_t *)pBuffer;
    REPLY_052D_t      Reply;
    bool              bIsLocked;

    #ifdef ENABLE_FMRADIO_EMBEDDED
        gFmRadioCountdown_500ms = fm_radio_countdown_500ms;
    #endif
    Reply.Header.ID   = 0x052E;
    Reply.Header.Size = sizeof(Reply.Data);

    bIsLocked = bHasCustomAesKey;

    if (!bIsLocked)
        bIsLocked = IsBadChallenge(gCustomAesKey, gChallenge, pCmd->Response);

    if (!bIsLocked)
    {
        bIsLocked = IsBadChallenge(gDefaultAesKey, gChallenge, pCmd->Response);
        if (bIsLocked)
            gTryCount++;
    }

    if (gTryCount < 3)
    {
        if (!bIsLocked)
            gTryCount = 0;
    }
    else
    {
        gTryCount = 3;
        bIsLocked = true;
    }
    
    gIsLocked            = bIsLocked;
    Reply.Data.bIsLocked = bIsLocked;
    Reply.Data.Padding[0] = Reply.Data.Padding[1] = Reply.Data.Padding[2] = 0;

    SendReply(Port, &Reply, sizeof(Reply));
}
#endif

// session init, sends back version info and state
// timestamp is a session id really
// this command also disables dual watch, crossband, 
// DTMF side tones, freq reverse, PTT ID, DTMF decoding, frequency offset
// exits power save, sets main VFO to upper,
static void CMD_052F(uint32_t Port, const uint8_t *pBuffer)
{
    const CMD_052F_t *pCmd = (const CMD_052F_t *)pBuffer;

    gEeprom.DUAL_WATCH                               = DUAL_WATCH_OFF;
    gEeprom.CROSS_BAND_RX_TX                         = CROSS_BAND_OFF;
    gEeprom.RX_VFO                                   = 0;
    gEeprom.DTMF_SIDE_TONE                           = false;
    gEeprom.VfoInfo[0].FrequencyReverse              = false;
    gEeprom.VfoInfo[0].pRX                           = &gEeprom.VfoInfo[0].freq_config_RX;
    gEeprom.VfoInfo[0].pTX                           = &gEeprom.VfoInfo[0].freq_config_TX;
    gEeprom.VfoInfo[0].TX_OFFSET_FREQUENCY_DIRECTION = TX_OFFSET_FREQUENCY_DIRECTION_OFF;
    gEeprom.VfoInfo[0].DTMF_PTT_ID_TX_MODE           = PTT_ID_OFF;
#ifdef ENABLE_DTMF_CALLING
    gEeprom.VfoInfo[0].DTMF_DECODING_ENABLE          = false;
#endif

    #ifdef ENABLE_NOAA
        gIsNoaaMode = false;
    #endif

    if (gCurrentFunction == FUNCTION_POWER_SAVE)
        FUNCTION_Select(FUNCTION_FOREGROUND);

    gSerialConfigCountDown_500ms = 12; // 6 sec

    if(0) {}
#if defined(ENABLE_UART)
    else if (Port == UART_PORT_UART)
    {
        UART_Timestamp = pCmd->Timestamp;
    }
#endif
#if defined(ENABLE_USB)
    else if (Port == UART_PORT_VCP)
    {
        VCP_Timestamp = pCmd->Timestamp;
    }
#endif
#ifdef ENABLE_K10_KPLUG_SERIAL
    else if (Port == UART_PORT_KPLUG)
    {
        VCP_Timestamp = pCmd->Timestamp;
    }
#endif
#ifdef ENABLE_K10_BLE_PORT
    else if (Port == UART_PORT_BLE)
    {
        VCP_Timestamp = pCmd->Timestamp;
    }
#endif

    // Backlight left untouched: a serial session is neutral, so the normal BLTime
    // inactivity countdown keeps running from the last keypress (no forced turn-off).

    SendVersion(Port);
}
#endif

#ifdef ENABLE_UART_RW_BK_REGS
static void CMD_0601_ReadBK4819Reg(uint32_t Port, const uint8_t *pBuffer)
{
    typedef struct  __attribute__((__packed__)) {
        Header_t header;
        uint8_t reg;
    } CMD_0601_t;

    CMD_0601_t *cmd = (CMD_0601_t*) pBuffer;

    struct __attribute__((__packed__)) {
        Header_t header;
        struct __attribute__((__packed__)) {
            uint8_t reg;
            uint16_t value;
        } data;
    } reply;

    reply.header.ID = 0x0601;
    reply.header.Size = sizeof(reply.data);
    reply.data.reg = cmd->reg;
    reply.data.value = BK4819_ReadRegister(cmd->reg);
    SendReply(Port, &reply, sizeof(reply));
}

static void CMD_0602_WriteBK4819Reg(const uint8_t *pBuffer)
{
    typedef struct __attribute__((__packed__)) {
        Header_t header;
        uint8_t reg;
        uint16_t value;
    } CMD_0602_t;

    CMD_0602_t *cmd = (CMD_0602_t*) pBuffer;
    BK4819_WriteRegister(cmd->reg, cmd->value);
}
#endif

#ifdef ENABLE_K10_KPLUG_SERIAL
/* Parse the borrowed K-plug UART directly into VCP_Command, one byte at a
 * time, so no extra frame buffer is needed.  Frames are AB CD | size(u16) |
 * body(size) | crc(u16) | DC BA, XOR-obfuscated from the body onward. */
static bool Kplug_ReadCommand(void)
{
    if (!GPS_SerialIsBorrowed())
    {
        Kplug_State = 0;
        return false;
    }

    uint8_t chunk[64];
    for (;;)
    {
        uint16_t n = GPS_SerialRead(chunk, sizeof(chunk));
        if (!n)
            break;

        for (uint16_t i = 0; i < n; i++)
        {
            const uint8_t b = chunk[i];
            switch (Kplug_State)
            {
            case 0:                         /* seek 0xAB */
                if (b == 0xABu)
                    Kplug_State = 1;
                break;
            case 1:                         /* expect 0xCD */
                if (b == 0xCDu)
                    Kplug_State = 2;
                else if (b != 0xABu)
                    Kplug_State = 0;
                break;
            case 2:                         /* size low */
                Kplug_Size = b;
                Kplug_State = 3;
                break;
            case 3:                         /* size high */
                Kplug_Size |= (uint16_t)((uint16_t)b << 8);
                if (Kplug_Size < sizeof(Header_t) ||
                    Kplug_Size > sizeof(VCP_Command.Buffer) - 2u)
                {
                    Kplug_State = 0;
                }
                else
                {
                    Kplug_Index = 0;
                    Kplug_State = 4;
                }
                break;
            case 4:                         /* body + CRC */
                VCP_Command.Buffer[Kplug_Index++] = b;
                if (Kplug_Index >= (uint16_t)(Kplug_Size + 2u))
                    Kplug_State = 5;
                break;
            case 5:                         /* footer 0xDC */
                Kplug_State = (b == 0xDCu) ? 6 : (b == 0xABu ? 1 : 0);
                break;
            case 6:                         /* footer 0xBA */
                if (b != 0xBAu)
                {
                    Kplug_State = (b == 0xABu) ? 1 : 0;
                    break;
                }
                Kplug_State = 0;

                if (bIsEncrypted)
                {
                    for (unsigned int k = 0; k < (unsigned int)Kplug_Size + 2u; k++)
                        VCP_Command.Buffer[k] ^= Obfuscation[k % 16u];
                }
                const uint16_t crc = (uint16_t)(VCP_Command.Buffer[Kplug_Size] |
                                                (VCP_Command.Buffer[Kplug_Size + 1u] << 8));
                if (CRC_Calculate(VCP_Command.Buffer, Kplug_Size) != crc)
                    break;
                if (VCP_Command.Header.Size > Kplug_Size - sizeof(Header_t))
                    break;
                return true;
            default:
                Kplug_State = 0;
                break;
            }
        }
    }

    return false;
}

#endif

#ifdef ENABLE_K10_BLE_PORT
/* BLE carries only the stock K10 plain frame (CRC-8408). One byte at a time,
 * into the shared VCP_Command buffer. */
static bool Ble_ReadCommand(void)
{
    if (!K10_BLE_IsEnabled())
    {
        Ble_State = 0;
        Ble_PrevOn = false;
        return false;
    }
    if (!Ble_PrevOn)
    {
        Ble_PrevOn = true;
        Ble_State = 0;
        Ble_ReadIndex = 0;
    }

    const uint8_t wr = (uint8_t)K10_BLE_RxPos();
    while (Ble_ReadIndex != wr)
    {
        const uint8_t b = BLE_DMA_Buffer[Ble_ReadIndex];
        Ble_ReadIndex = (uint16_t)((Ble_ReadIndex + 1u) & (sizeof(BLE_DMA_Buffer) - 1u));

        switch (Ble_State)
        {
        case 0:
            if (b == 0xABu)
                Ble_State = 1;
            break;
        case 1:
            if (b == 0xCDu)
                Ble_State = 2;
            else if (b != 0xABu)
                Ble_State = 0;
            break;
        case 2:
            Ble_Size = b;
            Ble_State = 3;
            break;
        case 3:
            Ble_Size |= (uint16_t)((uint16_t)b << 8);
            if (Ble_Size < sizeof(Header_t) ||
                Ble_Size > sizeof(VCP_Command.Buffer) - 2u)
            {
                Ble_State = 0;
            }
            else
            {
                Ble_Index = 0;
                Ble_State = 4;
            }
            break;
        case 4:
            VCP_Command.Buffer[Ble_Index++] = b;
            if (Ble_Index >= (uint16_t)(Ble_Size + 2u))
                Ble_State = 5;
            break;
        case 5:
            Ble_State = (b == 0xDCu) ? 6 : (b == 0xABu ? 1 : 0);
            break;
        case 6:
            if (b != 0xBAu)
            {
                Ble_State = (b == 0xABu) ? 1 : 0;
                break;
            }
            Ble_State = 0;

            {
                const uint16_t crc = (uint16_t)(VCP_Command.Buffer[Ble_Size] |
                                                (VCP_Command.Buffer[Ble_Size + 1u] << 8));

                if (K10_BLE_Crc8408(VCP_Command.Buffer, Ble_Size) != crc)
                    break;
                if (VCP_Command.Header.Size > Ble_Size - sizeof(Header_t))
                    break;
                return true;
            }
        default:
            Ble_State = 0;
            break;
        }
    }

    return false;
}
#endif

bool UART_IsCommandAvailable(uint32_t Port)
{
#ifdef ENABLE_K10_KPLUG_SERIAL
    if (Port == UART_PORT_KPLUG)
        return Kplug_ReadCommand();
#endif
#ifdef ENABLE_K10_BLE_PORT
    if (Port == UART_PORT_BLE)
        return Ble_ReadCommand();
#endif

    uint16_t Index;
    uint16_t TailIndex;
    uint16_t Size;
    uint16_t Crc;
    uint16_t CommandLength;
    uint16_t DmaLength;
    uint8_t *ReadBuf;
    uint16_t ReadBufSize;
    uint16_t *pReadPointer;
    UART_Command_t *pUART_Command;

    if(0){}
#if defined(ENABLE_UART)
    else if (Port == UART_PORT_UART)
    {
        DmaLength = sizeof(UART_DMA_Buffer) - LL_DMA_GetDataLength(DMA1, DMA_CHANNEL);
        ReadBuf = UART_DMA_Buffer;
        ReadBufSize = sizeof(UART_DMA_Buffer);
        pReadPointer = &gUART_WriteIndex;
        pUART_Command = &UART_Command;
    }
#endif
#if defined(ENABLE_USB)
    else if (Port == UART_PORT_VCP)
    {
        DmaLength = VCP_RxBufPointer;
        ReadBuf = VCP_RxBuf;
        ReadBufSize = sizeof(VCP_RxBuf);
        pReadPointer = &VCP_ReadIndex;
        pUART_Command = &VCP_Command;
    }
#endif
    else
    {
        return false;
    }

    /* The ring is filled by DMA (UART) or by the USB ISR (VCP) behind the
     * compiler's back. Read its bytes only after the write position above, and
     * never reuse values from an earlier call (this function also clears the
     * bytes it consumed). Emits no instruction. */
    __COMPILER_BARRIER();

    // Limit iterations to prevent long loops when buffer is full of non-command data
    uint16_t maxIterations = ReadBufSize + 1;

    while (maxIterations--)
    {
        if ((*pReadPointer) == DmaLength)
            return false;

        // Find 0xAB with iteration limit
        uint16_t searchLimit = ReadBufSize;
        while ((*pReadPointer) != DmaLength && ReadBuf[*pReadPointer] != 0xABU && searchLimit--)
            *pReadPointer = DMA_INDEX((*pReadPointer), 1, ReadBufSize);

        if (searchLimit == 0)
        {
            // Too many bytes without finding 0xAB - sync to current position and exit
            *pReadPointer = DmaLength;
            return false;
        }

        if ((*pReadPointer) == DmaLength)
            return false;

        if ((*pReadPointer) < DmaLength)
            CommandLength = DmaLength - (*pReadPointer);
        else
            CommandLength = (DmaLength + ReadBufSize) - (*pReadPointer);

        if (CommandLength < 8)
            return 0;

        if (ReadBuf[DMA_INDEX(*pReadPointer, 1, ReadBufSize)] == 0xCD)
            break;

        *pReadPointer = DMA_INDEX(*pReadPointer, 1, ReadBufSize);
    }

    if (maxIterations == 0)
    {
        // Safety: too many outer loop iterations
        *pReadPointer = DmaLength;
        return false;
    }

    Index = DMA_INDEX(*pReadPointer, 2, ReadBufSize);
    Size  = (ReadBuf[DMA_INDEX(Index, 1, ReadBufSize)] << 8) | ReadBuf[Index];

    if ((Size + 8u) > ReadBufSize ||
        (Size + 2u) > sizeof(pUART_Command->Buffer))
    {
        *pReadPointer = DmaLength;
        return false;
    }

    if (CommandLength < (Size + 8))
        return false;

    Index     = DMA_INDEX(Index, 2, ReadBufSize);
    TailIndex = DMA_INDEX(Index, Size + 2, ReadBufSize);

    if (ReadBuf[TailIndex] != 0xDC || ReadBuf[DMA_INDEX(TailIndex, 1, ReadBufSize)] != 0xBA)
    {
        *pReadPointer = DmaLength;
        return false;
    }

    if (TailIndex < Index)
    {
        const uint16_t ChunkSize = ReadBufSize - Index;
        memcpy(pUART_Command->Buffer, ReadBuf + Index, ChunkSize);
        memcpy(pUART_Command->Buffer + ChunkSize, ReadBuf, TailIndex);
    }
    else
        memcpy(pUART_Command->Buffer, ReadBuf + Index, TailIndex - Index);

    TailIndex = DMA_INDEX(TailIndex, 2, ReadBufSize);
    if (TailIndex < (*pReadPointer))
    {
        memset(ReadBuf + (*pReadPointer), 0, ReadBufSize - (*pReadPointer));
        memset(ReadBuf, 0, TailIndex);
    }
    else
        memset(ReadBuf + (*pReadPointer), 0, TailIndex - (*pReadPointer));

    *pReadPointer = TailIndex;

    /* --
    if (pUART_Command->Header.ID == 0x0514)
        bIsEncrypted = false;

    if (pUART_Command->Header.ID == 0x6902)
        bIsEncrypted = true;
    -- */

    if (bIsEncrypted)
    {
        unsigned int i;
        for (i = 0; i < (Size + 2u); i++)
            pUART_Command->Buffer[i] ^= Obfuscation[i % 16];
    }

    Crc = pUART_Command->Buffer[Size] | (pUART_Command->Buffer[Size + 1] << 8);

    return Size >= sizeof(Header_t) &&
           pUART_Command->Header.Size <= Size - sizeof(Header_t) &&
           CRC_Calculate(pUART_Command->Buffer, Size) == Crc;
}

#ifdef ENABLE_FEAT_F4HWN_MULTIBOOT
/* Timestamp latched by the device-info handshake (0x0514) for this port. Slot
 * writes/erases require it to match, like the EEPROM write command (CMD_051D). */
static uint32_t mb_port_timestamp(uint32_t Port)
{
#if defined(ENABLE_UART)
    if (Port == UART_PORT_UART)
        return UART_Timestamp;
#endif
#if defined(ENABLE_USB)
    if (Port == UART_PORT_VCP)
        return VCP_Timestamp;
#endif
#ifdef ENABLE_K10_KPLUG_SERIAL
    if (Port == UART_PORT_KPLUG)
        return VCP_Timestamp;
#endif
#ifdef ENABLE_K10_BLE_PORT
    if (Port == UART_PORT_BLE)
        return VCP_Timestamp;
#endif
    (void)Port;
    return 0;
}
#endif

#ifdef ENABLE_FEAT_F4HWN_RAL_ASSETS
static uint32_t ral_port_timestamp(uint32_t Port)
{
#if defined(ENABLE_UART)
    if (Port == UART_PORT_UART)
        return UART_Timestamp;
#endif
#if defined(ENABLE_USB)
    if (Port == UART_PORT_VCP)
        return VCP_Timestamp;
#endif
#ifdef ENABLE_K10_KPLUG_SERIAL
    if (Port == UART_PORT_KPLUG)
        return VCP_Timestamp;
#endif
#ifdef ENABLE_K10_BLE_PORT
    if (Port == UART_PORT_BLE)
        return VCP_Timestamp;
#endif
    (void)Port;
    return 0;
}
#endif

#ifdef ENABLE_K10_BLE_PORT
static uint16_t ble_rd16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t ble_rd32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void K10_StockReply(uint16_t id, const void *payload, uint16_t n)
{
    /* BLE and USB are never used together: the VCP reply buffer is free.
     * A command reply replaces any queued module-name/push frame. */
    uint8_t *r = VCP_ReplyBuf;

    if (n > MAX_REPLY_SIZE)
        return;
    K10_BLE_DropPending();
    r[0] = (uint8_t)id; r[1] = (uint8_t)(id >> 8);
    r[2] = (uint8_t)n;  r[3] = (uint8_t)(n >> 8);
    if (n && payload != r + 4)
        memcpy(r + 4, payload, n);
    SendReply(UART_PORT_BLE, r, (uint16_t)(n + 4u));
}

/* Stock UV-K10 Pro commands used by the iOS/Android app over BLE. The app's
 * plain frames carry cmd u16 + body len u16 + body, exactly our Header_t. The
 * K5 command set is handled by the main switch below. */
static bool K10_StockCommand(UART_Command_t *cmd)
{
    const uint8_t *b = cmd->Buffer;
    const uint16_t id = ble_rd16(b);
    const uint16_t bodyLen = ble_rd16(b + 2);
    /* Body scratch: BLE and USB never run together, so the VCP reply buffer
     * is free. K10_StockReply copies from here into the same buffer's header. */
    uint8_t *r = VCP_ReplyBuf + 4;

    if (bodyLen > cmd->Header.Size)
        return true;

    switch (id)
    {
    case 0x02BC:    /* handshake: session, UTC, optional phone position */
        if (bodyLen < 8)
            return true;
        VCP_Timestamp = ble_rd32(b + 4);
        K10_Clock_FromHost(ble_rd32(b + 8));
        gSerialConfigCountDown_500ms = 12;
        SendVersionWithId(UART_PORT_BLE, 0x02BD);
        return true;

    case 0x02CF:    /* RSSI: raw REG_67, noise, glitch */
    {
        const uint16_t rssi = BK4819_ReadRegister(BK4819_REG_67) & 0x01FFu;
        r[0] = (uint8_t)rssi; r[1] = (uint8_t)(rssi >> 8);
        r[2] = (uint8_t)(BK4819_ReadRegister(BK4819_REG_65) & 0x7Fu);
        r[3] = (uint8_t)BK4819_ReadRegister(BK4819_REG_63);
        K10_StockReply(0x02D0, r, 4);
        return true;
    }

    case 0x02D1:    /* battery: raw ADC */
    {
        uint16_t v = 0, c = 0;
        BOARD_ADC_GetBatteryInfo(&v, &c);
        r[0] = (uint8_t)v; r[1] = (uint8_t)(v >> 8);
        r[2] = 0; r[3] = 0;
        K10_StockReply(0x02D2, r, 4);
        return true;
    }

    case 0x02C3:    /* read external flash: addr, size, pad, session */
    {
        if (bodyLen < 16)
            return true;
        const uint32_t addr = ble_rd32(b + 4);
        const uint16_t n = ble_rd16(b + 8);
        if (ble_rd32(b + 12) != VCP_Timestamp || n > 128u ||
            addr >= 0x1FF000u || n > 0x1FF000u - addr)
            return true;

        r[0] = (uint8_t)addr; r[1] = (uint8_t)(addr >> 8);
        r[2] = (uint8_t)(addr >> 16); r[3] = (uint8_t)(addr >> 24);
        r[4] = (uint8_t)n; r[5] = (uint8_t)(n >> 8);
        r[6] = 0; r[7] = 0;
        PY25Q16_ReadBufferPhysical(addr, r + 8, n);
        K10_StockReply(0x02C4, r, (uint16_t)(n + 8u));
        return true;
    }

    case 0x02D5:    /* password check: no password here -> unlocked */
        r[0] = 0; r[1] = 0; r[2] = 0; r[3] = 0;
        K10_StockReply(0x02D6, r, 4);
        return true;

    case 0x02DD:    /* phone APRS TX: no resident AFSK TX */
        if (bodyLen < 4)
            return true;
        r[0] = 1; r[1] = 0; r[2] = 0; r[3] = 0;
        K10_StockReply(0x02DE, r, 4);
        return true;

#if defined(ENABLE_FEAT_F4HWN_LBJ) || defined(ENABLE_FEAT_F4HWN_TDCS)
    case 0x0740:    /* decoded-page poll, same body as the 0x0741 reply */
    {
        const uint8_t len = RX_EVENT_Read(r + 4, 128u);
        uint8_t mode;
        int8_t rssi;
        RAIL_Status(&mode, &rssi);
        r[0] = len;
        r[1] = RX_EVENT_TakeDrops();
        r[2] = mode;
        r[3] = (uint8_t)rssi;
        K10_StockReply(0x0741, r, (uint16_t)(4u + len));
        return true;
    }
#endif

    case 0x05DD:    /* reboot */
#if defined(ENABLE_OVERLAY)
        overlay_FLASH_RebootToBootloader();
#else
        NVIC_SystemReset();
#endif
        return true;

    default:
        return false;
    }
}

#if defined(ENABLE_FEAT_F4HWN_LBJ) || defined(ENABLE_FEAT_F4HWN_TDCS)
/* Unsolicited stock push: the phone app dispatches 0x0744 to its rail page
 * handler. The queue still keeps the record for the 0x0740 poll fallback. */
void RX_EVENT_OnRecord(const uint8_t *rec, uint8_t len)
{
    uint8_t *r = VCP_ReplyBuf + 4;

    if (!K10_BLE_Linked() || K10_BLE_TxBusy())
        return;
    if (len > 128u)
        len = 128u;
    r[0] = len;
    r[1] = 0;                       /* a push carries no drop count */
    r[2] = (rec[0] == RX_EVENT_TDCS) ? 1u : 0u;
    {
        uint8_t mode;
        int8_t rssi;
        RAIL_Status(&mode, &rssi);
        r[3] = (uint8_t)rssi;
    }
    memcpy(r + 4, rec, len);
    K10_StockReply(0x0744, r, (uint16_t)(4u + len));
}
#endif
#endif

void UART_HandleCommand(uint32_t Port)
{
    UART_Command_t *pUART_Command;

    if (0) {}
#if defined(ENABLE_UART)
    else if (Port == UART_PORT_UART)
    {
        pUART_Command = &UART_Command;
    }
#endif
#if defined(ENABLE_USB)
    else if (Port == UART_PORT_VCP)
    {
        pUART_Command = &VCP_Command;
    }
#endif
#ifdef ENABLE_K10_KPLUG_SERIAL
    else if (Port == UART_PORT_KPLUG)
    {
        pUART_Command = &VCP_Command;
    }
#endif
#ifdef ENABLE_K10_BLE_PORT
    else if (Port == UART_PORT_BLE)
    {
        pUART_Command = &VCP_Command;
    }
#endif
    else
    {
        return;
    }

#ifdef ENABLE_K10_BLE_PORT
    if (Port == UART_PORT_BLE)
    {
        (void)K10_StockCommand(pUART_Command);
        return;
    }
#endif

    switch (pUART_Command->Header.ID)
    {
#ifdef ENABLE_AIRCOPY_UART
        case UART_CMD_AIRCOPY:
        {
            const uint8_t words = pUART_Command->Data[0];
            const uint16_t payloadSize = (uint16_t)(2u + words * sizeof(uint16_t));

            if (Port == UART_PORT_UART &&
                words > 0u && words <= AIRCOPY_FRAME_WORDS_MAX &&
                pUART_Command->Header.Size == payloadSize)
            {
                AIRCOPY_StoreUartPacket(&pUART_Command->Data[2], words);
            }
            break;
        }
#endif

        case 0x0514:
            CMD_0514(Port, pUART_Command->Buffer);
            break;

        case 0x051B:
            CMD_051B(Port, pUART_Command->Buffer);
            break;

        case 0x051D:
            CMD_051D(Port, pUART_Command->Buffer);
            break;

        case 0x051F:    // Not implementing non-authentic command
            break;

        case 0x0521:    // Not implementing non-authentic command
            break;

#ifdef ENABLE_EXTRA_UART_CMD
        case 0x0527:
            CMD_0527(Port);
            break;

        case 0x0529:
            CMD_0529(Port);
            break;

        #ifndef ENABLE_FEAT_F4HWN
            case 0x052D:
                CMD_052D(Port, pUART_Command->Buffer);
                break;
        #endif

        case 0x052F:
            CMD_052F(Port, pUART_Command->Buffer);
            break;
#endif

        case 0x05DD: // reset
            #if defined(ENABLE_OVERLAY)
                overlay_FLASH_RebootToBootloader();
            #else
                NVIC_SystemReset();
            #endif
            break;

#ifdef ENABLE_FEAT_F4HWN_MULTIBOOT
#if defined(BOARD_UV_K10_PRO)
        // ---- UV-K10 Pro factory calibration (RFPARA) ---------------------
        // Kept separate from the legacy 512-byte EEPROM commands. Restore is
        // staged, CRC-checked and journalled by mb_flash.c before RFPARA moves.
        case 0x0770: // calibration info
        {
            if (pUART_Command->Header.Size != 4u) break;
            const uint32_t ts = (uint32_t)pUART_Command->Data[0]
                              | ((uint32_t)pUART_Command->Data[1] << 8)
                              | ((uint32_t)pUART_Command->Data[2] << 16)
                              | ((uint32_t)pUART_Command->Data[3] << 24);
            uint32_t crc = 0;
            uint8_t status = (ts != mb_port_timestamp(Port))
                           ? MB_ERR_AUTH : MB_K10CalibrationCrc(&crc);
            struct __attribute__((packed)) {
                Header_t Header;
                uint32_t Magic;
                uint8_t  Protocol;
                uint8_t  Model;
                uint8_t  Format;
                uint8_t  Reserved;
                uint32_t Base;
                uint32_t Size;
                uint32_t SectorSpan;
                uint32_t Crc32;
                uint8_t  Status;
            } Reply;
            Reply.Header.ID   = 0x0771;
            Reply.Header.Size = 25;
            Reply.Magic       = UVSTUDIO_K10_CAL_MAGIC;
            Reply.Protocol    = UVSTUDIO_K10_CAL_PROTOCOL;
            Reply.Model       = UVSTUDIO_HW_MODEL_K10PRO;
            Reply.Format      = UVSTUDIO_CAL_FORMAT_K10_RFPARA;
            Reply.Reserved    = 0;
            Reply.Base        = MB_K10_CAL_BASE;
            Reply.Size        = MB_K10_CAL_SIZE;
            Reply.SectorSpan  = MB_K10_CAL_SECTOR_SPAN;
            Reply.Crc32       = status == MB_OK ? crc : 0;
            Reply.Status      = status;
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }

        case 0x0772: // read calibration payload
        {
            if (pUART_Command->Header.Size != 10u) break;
            gSerialConfigCountDown_500ms = 12;
            const uint32_t offset = (uint32_t)pUART_Command->Data[0]
                                  | ((uint32_t)pUART_Command->Data[1] << 8)
                                  | ((uint32_t)pUART_Command->Data[2] << 16)
                                  | ((uint32_t)pUART_Command->Data[3] << 24);
            const uint16_t len = (uint16_t)pUART_Command->Data[4]
                               | ((uint16_t)pUART_Command->Data[5] << 8);
            const uint32_t ts = (uint32_t)pUART_Command->Data[6]
                              | ((uint32_t)pUART_Command->Data[7] << 8)
                              | ((uint32_t)pUART_Command->Data[8] << 16)
                              | ((uint32_t)pUART_Command->Data[9] << 24);
            struct __attribute__((packed)) {
                Header_t Header;
                uint32_t Offset;
                uint16_t Size;
                uint8_t  Status;
                uint8_t  Data[128];
            } Reply;
            uint8_t status = (ts != mb_port_timestamp(Port))
                           ? MB_ERR_AUTH
                           : MB_K10CalibrationRead(offset, Reply.Data, len);
            Reply.Header.ID   = 0x0773;
            Reply.Offset      = offset;
            Reply.Size        = status == MB_OK ? len : 0;
            Reply.Status      = status;
            Reply.Header.Size = 7 + Reply.Size;
            SendReply(Port, &Reply, 11 + Reply.Size);
            break;
        }

        case 0x0774: // begin staged restore
        {
            if (pUART_Command->Header.Size != 12u) break;
            gSerialConfigCountDown_500ms = 12;
            const uint32_t size = (uint32_t)pUART_Command->Data[0]
                                | ((uint32_t)pUART_Command->Data[1] << 8)
                                | ((uint32_t)pUART_Command->Data[2] << 16)
                                | ((uint32_t)pUART_Command->Data[3] << 24);
            const uint32_t crc = (uint32_t)pUART_Command->Data[4]
                               | ((uint32_t)pUART_Command->Data[5] << 8)
                               | ((uint32_t)pUART_Command->Data[6] << 16)
                               | ((uint32_t)pUART_Command->Data[7] << 24);
            const uint32_t ts = (uint32_t)pUART_Command->Data[8]
                              | ((uint32_t)pUART_Command->Data[9] << 8)
                              | ((uint32_t)pUART_Command->Data[10] << 16)
                              | ((uint32_t)pUART_Command->Data[11] << 24);
            uint8_t status;
            if (ts != mb_port_timestamp(Port)) status = MB_ERR_AUTH;
            else if (size != MB_K10_CAL_SIZE) status = MB_ERR_SIZE;
            else status = MB_K10CalibrationStageBegin();
            struct __attribute__((packed)) {
                Header_t Header;
                uint32_t Crc32;
                uint8_t  Status;
            } Reply;
            Reply.Header.ID   = 0x0775;
            Reply.Header.Size = 5;
            Reply.Crc32       = crc;
            Reply.Status      = status;
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }

        case 0x0776: // write one staged chunk
        {
            if (pUART_Command->Header.Size < 10u) break;
            gSerialConfigCountDown_500ms = 12;
            const uint32_t offset = (uint32_t)pUART_Command->Data[0]
                                  | ((uint32_t)pUART_Command->Data[1] << 8)
                                  | ((uint32_t)pUART_Command->Data[2] << 16)
                                  | ((uint32_t)pUART_Command->Data[3] << 24);
            const uint16_t len = (uint16_t)pUART_Command->Data[4]
                               | ((uint16_t)pUART_Command->Data[5] << 8);
            const uint32_t ts = (uint32_t)pUART_Command->Data[6]
                              | ((uint32_t)pUART_Command->Data[7] << 8)
                              | ((uint32_t)pUART_Command->Data[8] << 16)
                              | ((uint32_t)pUART_Command->Data[9] << 24);
            uint8_t status;
            if (ts != mb_port_timestamp(Port)) status = MB_ERR_AUTH;
            else if (len == 0u || len > 128u ||
                     len != pUART_Command->Header.Size - 10u) status = MB_ERR_SIZE;
            else status = MB_K10CalibrationStageWrite(
                offset, &pUART_Command->Data[10], len);
            struct __attribute__((packed)) {
                Header_t Header;
                uint32_t Offset;
                uint16_t Size;
                uint8_t  Status;
            } Reply;
            Reply.Header.ID   = 0x0777;
            Reply.Header.Size = 7;
            Reply.Offset      = offset;
            Reply.Size        = status == MB_OK ? len : 0;
            Reply.Status      = status;
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }

        case 0x0778: // verify stage and commit with recovery journal
        {
            if (pUART_Command->Header.Size != 8u) break;
            gSerialConfigCountDown_500ms = 20;
            const uint32_t expected = (uint32_t)pUART_Command->Data[0]
                                    | ((uint32_t)pUART_Command->Data[1] << 8)
                                    | ((uint32_t)pUART_Command->Data[2] << 16)
                                    | ((uint32_t)pUART_Command->Data[3] << 24);
            const uint32_t ts = (uint32_t)pUART_Command->Data[4]
                              | ((uint32_t)pUART_Command->Data[5] << 8)
                              | ((uint32_t)pUART_Command->Data[6] << 16)
                              | ((uint32_t)pUART_Command->Data[7] << 24);
            uint32_t actual = 0;
            uint8_t status = (ts != mb_port_timestamp(Port))
                           ? MB_ERR_AUTH
                           : MB_K10CalibrationCommit(expected, &actual);
            struct __attribute__((packed)) {
                Header_t Header;
                uint32_t Crc32;
                uint8_t  Status;
            } Reply;
            Reply.Header.ID   = 0x0779;
            Reply.Header.Size = 5;
            Reply.Crc32       = actual;
            Reply.Status      = status;
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }
#endif

        // ---- M4 slot management ("Firmware Slots") ------------------------
        case 0x0720: // slot info: read the 64-byte header only (fast, no CRC)
        {
            if (pUART_Command->Header.Size < 1u) break;   // needs Data[0] (slot)
            uint8_t slot = pUART_Command->Data[0];
            mb_slot_header_t hdr;
            memset(&hdr, 0, sizeof(hdr));
            uint8_t status = MB_SlotInfo(slot, &hdr);
            struct __attribute__((packed)) {
                Header_t Header;
                uint8_t  Slot;
                uint8_t  Status;
                uint8_t  Hdr[sizeof(mb_slot_header_t)];
            } Reply;
            Reply.Header.ID   = 0x0721;
            Reply.Header.Size = 2 + sizeof(mb_slot_header_t);
            Reply.Slot        = slot;
            Reply.Status      = status;
            memcpy(Reply.Hdr, &hdr, sizeof(hdr));
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }

        case 0x0722: // slot erase: wipe the whole 128 KiB slot region
        {
            if (pUART_Command->Header.Size < 6u) break;   // needs Data[0] slot + Data[2..5] timestamp
            gSerialConfigCountDown_500ms = 12; // keep serial mode alive (6 s)
            uint8_t  slot = pUART_Command->Data[0];
            uint32_t ts   = (uint32_t)pUART_Command->Data[2]
                          | ((uint32_t)pUART_Command->Data[3] << 8)
                          | ((uint32_t)pUART_Command->Data[4] << 16)
                          | ((uint32_t)pUART_Command->Data[5] << 24);
            uint8_t status = (ts != mb_port_timestamp(Port))
                           ? MB_ERR_AUTH : MB_SlotErase(slot);
            struct __attribute__((packed)) {
                Header_t Header;
                uint8_t  Slot;
                uint8_t  Status;
            } Reply;
            Reply.Header.ID   = 0x0723;
            Reply.Header.Size = 2;
            Reply.Slot        = slot;
            Reply.Status      = status;
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }

        case 0x0724: // slot write: program bytes at slot+offset (slot pre-erased)
        {
            if (pUART_Command->Header.Size < 12u)
                break;
            gSerialConfigCountDown_500ms = 12; // keep serial mode alive (6 s)
            uint8_t  slot   = pUART_Command->Data[0];
            uint32_t offset = (uint32_t)pUART_Command->Data[2]
                            | ((uint32_t)pUART_Command->Data[3] << 8)
                            | ((uint32_t)pUART_Command->Data[4] << 16)
                            | ((uint32_t)pUART_Command->Data[5] << 24);
            uint16_t len    = (uint16_t)(pUART_Command->Data[6]
                            | ((uint16_t)pUART_Command->Data[7] << 8));
            uint32_t ts     = (uint32_t)pUART_Command->Data[8]
                            | ((uint32_t)pUART_Command->Data[9] << 8)
                            | ((uint32_t)pUART_Command->Data[10] << 16)
                            | ((uint32_t)pUART_Command->Data[11] << 24);
            uint8_t status;
            if (ts != mb_port_timestamp(Port))
                status = MB_ERR_AUTH;
            else if (len > pUART_Command->Header.Size - 12u)
                status = MB_ERR_SIZE;
            else
                status = MB_SlotWrite(slot, offset, &pUART_Command->Data[12], len);
            struct __attribute__((packed)) {
                Header_t Header;
                uint8_t  Slot;
                uint8_t  Status;
            } Reply;
            Reply.Header.ID   = 0x0725;
            Reply.Header.Size = 2;
            Reply.Slot        = slot;
            Reply.Status      = status;
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }

        case 0x0726: // slot validate: full image CRC-32, no reflash
        {
            if (pUART_Command->Header.Size < 1u) break;   // needs Data[0] (slot)
            gSerialConfigCountDown_500ms = 12; // keep serial mode alive (6 s)
            uint8_t  slot = pUART_Command->Data[0];
            uint32_t crc  = 0;
            uint8_t  status = MB_ValidateSlot(slot, NULL, &crc);
            struct __attribute__((packed)) {
                Header_t Header;
                uint32_t Crc32;   // offset 4: 4-byte aligned, no unaligned store
                uint8_t  Slot;
                uint8_t  Status;
            } Reply;
            Reply.Header.ID   = 0x0727;
            Reply.Header.Size = 6;
            Reply.Crc32       = crc;
            Reply.Slot        = slot;
            Reply.Status      = status;
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }

        case 0x0728: // config reset: wipe the 64 KiB of a config bank (1..4)
        {
            if (pUART_Command->Header.Size < 6u) break;   // needs Data[0] bank + Data[2..5] timestamp
            gSerialConfigCountDown_500ms = 12; // keep serial mode alive (6 s)
            uint8_t  bank = pUART_Command->Data[0];
            uint32_t ts   = (uint32_t)pUART_Command->Data[2]
                          | ((uint32_t)pUART_Command->Data[3] << 8)
                          | ((uint32_t)pUART_Command->Data[4] << 16)
                          | ((uint32_t)pUART_Command->Data[5] << 24);
            uint8_t status = (ts != mb_port_timestamp(Port))
                           ? MB_ERR_AUTH : MB_BankErase(bank);
            struct __attribute__((packed)) {
                Header_t Header;
                uint8_t  Bank;   // echoes the erased bank (same wire layout as slot replies)
                uint8_t  Status;
            } Reply;
            Reply.Header.ID   = 0x0729;
            Reply.Header.Size = 2;
            Reply.Bank        = bank;
            Reply.Status      = status;
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }

#ifdef ENABLE_FEAT_F4HWN_FW_ASSETS
        // ---- firmware assets (fonts, menu texts) of a firmware slot -------
        // Parallels the firmware-slot family (0x072x) on the asset zones.
        // Data[0] = firmware slot, 0xFF = the running one; replies echo the
        // resolved slot. The running slot is checked against this exact build
        // (MB_ERR_MISMATCH otherwise), the others for integrity only.
        case 0x0750: // asset info: validate the zone, return its pack header
        {
            if (pUART_Command->Header.Size < 1u) break;   // needs Data[0] (slot)
            gSerialConfigCountDown_500ms = 12; // keep serial mode alive (6 s)
            const uint8_t running = MB_GetRunningSlot();
            uint8_t slot = pUART_Command->Data[0];
            if (slot == 0xFFu)
                slot = running;
            fw_assets_header_t hdr;
            memset(&hdr, 0, sizeof(hdr));
            uint8_t status = MB_AssetValidate(slot, slot == running ? FW_ASSETS_BuildId() : NULL,
                                              FW_ASSETS_PayloadSize(), &hdr);
            struct __attribute__((packed)) {
                Header_t Header;
                uint8_t  Slot;
                uint8_t  Status;
                uint8_t  RunningSlot;
                uint8_t  Loaded;     // the running firmware draws with its assets
                uint8_t  Hdr[sizeof(fw_assets_header_t)];
                uint8_t  BuildId[FW_ASSETS_BUILD_ID_LEN];   // of the running firmware
            } Reply;
            Reply.Header.ID   = 0x0751;
            Reply.Header.Size = 4 + sizeof(fw_assets_header_t) + FW_ASSETS_BUILD_ID_LEN;
            Reply.Slot        = slot;
            Reply.Status      = status;
            Reply.RunningSlot = running;
            Reply.Loaded      = FW_ASSETS_IsValid();
            memcpy(Reply.Hdr, &hdr, sizeof(hdr));
            memcpy(Reply.BuildId, FW_ASSETS_BuildId(), FW_ASSETS_BUILD_ID_LEN);
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }

        case 0x0752: // asset erase: wipe the 16 KiB asset zone of a slot
        {
            if (pUART_Command->Header.Size < 6u) break;   // needs Data[0] slot + Data[2..5] timestamp
            gSerialConfigCountDown_500ms = 12; // keep serial mode alive (6 s)
            uint8_t  slot = pUART_Command->Data[0];
            uint32_t ts   = (uint32_t)pUART_Command->Data[2]
                          | ((uint32_t)pUART_Command->Data[3] << 8)
                          | ((uint32_t)pUART_Command->Data[4] << 16)
                          | ((uint32_t)pUART_Command->Data[5] << 24);
            if (slot == 0xFFu)
                slot = MB_GetRunningSlot();
            uint8_t status = MB_ERR_AUTH;
            if (ts == mb_port_timestamp(Port))
            {
                // The running firmware stops drawing from a zone being rewritten.
                if (slot == MB_GetRunningSlot())
                    FW_ASSETS_Invalidate();
                status = MB_AssetErase(slot);
            }
            struct __attribute__((packed)) {
                Header_t Header;
                uint8_t  Slot;
                uint8_t  Status;
            } Reply;
            Reply.Header.ID   = 0x0753;
            Reply.Header.Size = 2;
            Reply.Slot        = slot;
            Reply.Status      = status;
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }

        case 0x0754: // asset write: program bytes at zone+offset (zone pre-erased)
        {
            if (pUART_Command->Header.Size < 12u)
                break;
            gSerialConfigCountDown_500ms = 12; // keep serial mode alive (6 s)
            uint8_t  slot   = pUART_Command->Data[0];
            uint32_t offset = (uint32_t)pUART_Command->Data[2]
                            | ((uint32_t)pUART_Command->Data[3] << 8)
                            | ((uint32_t)pUART_Command->Data[4] << 16)
                            | ((uint32_t)pUART_Command->Data[5] << 24);
            uint16_t len    = (uint16_t)(pUART_Command->Data[6]
                            | ((uint16_t)pUART_Command->Data[7] << 8));
            uint32_t ts     = (uint32_t)pUART_Command->Data[8]
                            | ((uint32_t)pUART_Command->Data[9] << 8)
                            | ((uint32_t)pUART_Command->Data[10] << 16)
                            | ((uint32_t)pUART_Command->Data[11] << 24);
            if (slot == 0xFFu)
                slot = MB_GetRunningSlot();
            uint8_t status;
            if (ts != mb_port_timestamp(Port))
                status = MB_ERR_AUTH;
            else if (len > pUART_Command->Header.Size - 12u)
                status = MB_ERR_SIZE;
            else
                status = MB_AssetWrite(slot, offset, &pUART_Command->Data[12], len);
            struct __attribute__((packed)) {
                Header_t Header;
                uint8_t  Slot;
                uint8_t  Status;
            } Reply;
            Reply.Header.ID   = 0x0755;
            Reply.Header.Size = 2;
            Reply.Slot        = slot;
            Reply.Status      = status;
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }

        case 0x0756: // asset validate: check the zone; the running slot reloads it
        {
            if (pUART_Command->Header.Size < 1u) break;   // needs Data[0] (slot)
            gSerialConfigCountDown_500ms = 12; // keep serial mode alive (6 s)
            const uint8_t running = MB_GetRunningSlot();
            uint8_t slot = pUART_Command->Data[0];
            if (slot == 0xFFu)
                slot = running;
            uint8_t status;
            if (slot == running)
            {
                // Redraw everything with the new fonts and texts.
                FW_ASSETS_Init(slot);
                status = FW_ASSETS_IsValid()
                       ? MB_OK
                       : MB_AssetValidate(slot, FW_ASSETS_BuildId(), FW_ASSETS_PayloadSize(), NULL);
                gUpdateStatus  = true;
                gUpdateDisplay = true;
            }
            else
                status = MB_AssetValidate(slot, NULL, 0, NULL);
            struct __attribute__((packed)) {
                Header_t Header;
                uint8_t  Slot;
                uint8_t  Status;
            } Reply;
            Reply.Header.ID   = 0x0757;
            Reply.Header.Size = 2;
            Reply.Slot        = slot;
            Reply.Status      = status;
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }
#endif

#ifdef ENABLE_FEAT_F4HWN_EXT_FLASH_RW
        // ---- full external-flash dump / restore (host: UV Studio) ----------
        // Raw access by physical address, bypassing the config-bank mapping;
        // all four commands are timestamp-authenticated like the slot ops.
        // Restore flow: erase each unprotected 4 KiB sector (0x073A), then
        // program it in chunks (0x073C). The calibration sector is rejected.
        case 0x0738: // read raw external flash by physical address (full-chip dump)
        {
            if (pUART_Command->Header.Size != 10u) break; // addr(4) + len(2) + timestamp(4)
            gSerialConfigCountDown_500ms = 12; // keep serial mode alive (6 s)
            uint32_t addr = (uint32_t)pUART_Command->Data[0]
                          | ((uint32_t)pUART_Command->Data[1] << 8)
                          | ((uint32_t)pUART_Command->Data[2] << 16)
                          | ((uint32_t)pUART_Command->Data[3] << 24);
            uint16_t len  = (uint16_t)(pUART_Command->Data[4]
                          | ((uint16_t)pUART_Command->Data[5] << 8));
            uint32_t ts   = (uint32_t)pUART_Command->Data[6]
                          | ((uint32_t)pUART_Command->Data[7] << 8)
                          | ((uint32_t)pUART_Command->Data[8] << 16)
                          | ((uint32_t)pUART_Command->Data[9] << 24);
            struct __attribute__((packed)) {
                Header_t Header;
                uint32_t Address;   // echoes the requested physical address
                uint16_t Size;      // bytes returned (0 on error)
                uint8_t  Status;    // MB_OK or an MB_ERR_* code
                uint8_t  Data[PY25Q16_RAW_CHUNK_SIZE]; // capped to fit MAX_REPLY_SIZE
            } Reply;
            memset(&Reply, 0, sizeof(Reply));
            uint8_t status;
            if (ts != mb_port_timestamp(Port))
                status = MB_ERR_AUTH;
            else if (len == 0u || len > sizeof(Reply.Data))
                status = MB_ERR_SIZE;
            else if (addr > PY25Q16_TOTAL_SIZE || len > PY25Q16_TOTAL_SIZE - addr)
                status = MB_ERR_SIZE;
            else
            {
                PY25Q16_ReadBufferPhysical(addr, Reply.Data, len);
                status = MB_OK;
            }
            Reply.Header.ID   = 0x0739;
            Reply.Address     = addr;
            Reply.Size        = (status == MB_OK) ? len : 0;
            Reply.Status      = status;
            Reply.Header.Size = 7 + Reply.Size;          // Address(4)+Size(2)+Status(1)+Data
            SendReply(Port, &Reply, 11 + Reply.Size);    // + Header(4)
            break;
        }

        case 0x073A: // erase one 4 KiB external-flash sector by physical address
        {
            if (pUART_Command->Header.Size != 8u) break; // addr(4) + timestamp(4)
            gSerialConfigCountDown_500ms = 12; // keep serial mode alive (6 s)
            uint32_t addr = (uint32_t)pUART_Command->Data[0]
                          | ((uint32_t)pUART_Command->Data[1] << 8)
                          | ((uint32_t)pUART_Command->Data[2] << 16)
                          | ((uint32_t)pUART_Command->Data[3] << 24);
            uint32_t ts   = (uint32_t)pUART_Command->Data[4]
                          | ((uint32_t)pUART_Command->Data[5] << 8)
                          | ((uint32_t)pUART_Command->Data[6] << 16)
                          | ((uint32_t)pUART_Command->Data[7] << 24);
            uint8_t status;
            if (ts != mb_port_timestamp(Port))
                status = MB_ERR_AUTH;
            else if (addr >= PY25Q16_TOTAL_SIZE ||
                     (addr % PY25Q16_SECTOR_SIZE) != 0u)
                status = MB_ERR_SIZE;
            else if (addr < PY25Q16_CALIBRATION_SECTOR_BASE +
                                  PY25Q16_CALIBRATION_SECTOR_SPAN &&
                     addr + PY25Q16_SECTOR_SIZE > PY25Q16_CALIBRATION_SECTOR_BASE)
                status = MB_ERR_PROTECTED;
            else
            {
                PY25Q16_SectorErasePhysical(addr);
                status = MB_OK;
            }
            struct __attribute__((packed)) {
                Header_t Header;
                uint32_t Address;   // echoes the requested physical address
                uint8_t  Status;    // MB_OK or an MB_ERR_* code
            } Reply;
            Reply.Header.ID   = 0x073B;
            Reply.Address     = addr;
            Reply.Status      = status;
            Reply.Header.Size = 5;                 // Address(4)+Status(1)
            SendReply(Port, &Reply, 9);            // + Header(4)
            break;
        }

        case 0x073C: // program bytes into external flash by physical address (sector pre-erased)
        {
            if (pUART_Command->Header.Size < 10u) break;  // fixed fields + data
            gSerialConfigCountDown_500ms = 12; // keep serial mode alive (6 s)
            uint32_t addr = (uint32_t)pUART_Command->Data[0]
                          | ((uint32_t)pUART_Command->Data[1] << 8)
                          | ((uint32_t)pUART_Command->Data[2] << 16)
                          | ((uint32_t)pUART_Command->Data[3] << 24);
            uint16_t len  = (uint16_t)(pUART_Command->Data[4]
                          | ((uint16_t)pUART_Command->Data[5] << 8));
            uint32_t ts   = (uint32_t)pUART_Command->Data[6]
                          | ((uint32_t)pUART_Command->Data[7] << 8)
                          | ((uint32_t)pUART_Command->Data[8] << 16)
                          | ((uint32_t)pUART_Command->Data[9] << 24);
            uint8_t status;
            if (ts != mb_port_timestamp(Port))
                status = MB_ERR_AUTH;
            else if (len == 0u || len > PY25Q16_RAW_CHUNK_SIZE ||
                     len != pUART_Command->Header.Size - 10u)
                status = MB_ERR_SIZE;
            else if (addr > PY25Q16_TOTAL_SIZE || len > PY25Q16_TOTAL_SIZE - addr)
                status = MB_ERR_SIZE;
            else if (addr < PY25Q16_CALIBRATION_SECTOR_BASE +
                                PY25Q16_CALIBRATION_SECTOR_SPAN &&
                     addr + len > PY25Q16_CALIBRATION_SECTOR_BASE)
                status = MB_ERR_PROTECTED;
            else
            {
                PY25Q16_WriteBufferPhysical(addr, &pUART_Command->Data[10], len);
                status = MB_OK;
            }
            struct __attribute__((packed)) {
                Header_t Header;
                uint32_t Address;   // echoes the requested physical address
                uint16_t Size;      // bytes written (0 on error)
                uint8_t  Status;    // MB_OK or an MB_ERR_* code
            } Reply;
            Reply.Header.ID   = 0x073D;
            Reply.Address     = addr;
            Reply.Size        = (status == MB_OK) ? len : 0;
            Reply.Status      = status;
            Reply.Header.Size = 7;                 // Address(4)+Size(2)+Status(1)
            SendReply(Port, &Reply, 11);           // + Header(4)
            break;
        }

        case 0x073E: // CRC-32 of a physical external-flash range
        {
            if (pUART_Command->Header.Size != 12u) break; // addr(4) + len(4) + timestamp(4)
            gSerialConfigCountDown_500ms = 12; // keep serial mode alive (6 s)
            uint32_t addr = (uint32_t)pUART_Command->Data[0]
                          | ((uint32_t)pUART_Command->Data[1] << 8)
                          | ((uint32_t)pUART_Command->Data[2] << 16)
                          | ((uint32_t)pUART_Command->Data[3] << 24);
            uint32_t len  = (uint32_t)pUART_Command->Data[4]
                          | ((uint32_t)pUART_Command->Data[5] << 8)
                          | ((uint32_t)pUART_Command->Data[6] << 16)
                          | ((uint32_t)pUART_Command->Data[7] << 24);
            uint32_t ts   = (uint32_t)pUART_Command->Data[8]
                          | ((uint32_t)pUART_Command->Data[9] << 8)
                          | ((uint32_t)pUART_Command->Data[10] << 16)
                          | ((uint32_t)pUART_Command->Data[11] << 24);
            uint32_t crc = 0;
            uint8_t status;
            if (ts != mb_port_timestamp(Port))
                status = MB_ERR_AUTH;
            else if (len == 0u || len > PY25Q16_SECTOR_SIZE)
                status = MB_ERR_SIZE;
            else
                status = MB_ExternalFlashCrc32(addr, len, &crc);
            struct __attribute__((packed)) {
                Header_t Header;
                uint32_t Address;   // echoes the requested physical address
                uint32_t Size;      // bytes covered by the CRC
                uint32_t Crc32;     // zlib-compatible CRC-32
                uint8_t  Status;    // MB_OK or an MB_ERR_* code
            } Reply;
            Reply.Header.ID   = 0x073F;
            Reply.Address     = addr;
            Reply.Size        = (status == MB_OK) ? len : 0;
            Reply.Crc32       = (status == MB_OK) ? crc : 0;
            Reply.Status      = status;
            Reply.Header.Size = 13;                // Address(4)+Size(4)+CRC32(4)+Status(1)
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }
#endif // ENABLE_FEAT_F4HWN_EXT_FLASH_RW
#endif

#ifdef ENABLE_FEAT_F4HWN_OVERLAY_APPS
        // ---- overlay-app slot management ("Apps") -------------------------
        // Parallels the firmware-slot family (0x072x); targets the external-flash
        // Apps region. External flash only, never brick-critical.
        case 0x0730: // app slot info: header + persistent logical App Index order
        {
            if (pUART_Command->Header.Size < 1u) break;   // needs Data[0] (slot)
            gSerialConfigCountDown_500ms = 12; // keep serial mode alive (6 s)
            uint8_t slot = pUART_Command->Data[0];
            app_header_t hdr;
            memset(&hdr, 0, sizeof(hdr));
            uint8_t status = APP_SlotInfo(slot, &hdr);
            struct __attribute__((packed)) {
                Header_t Header;
                uint8_t  Slot;
                uint8_t  Status;
                uint8_t  Hdr[sizeof(app_header_t)];
                uint8_t  Order;
            } Reply;
            Reply.Header.ID   = 0x0731;
            Reply.Header.Size = 3 + sizeof(app_header_t);
            Reply.Slot        = slot;
            Reply.Status      = status;
            memcpy(Reply.Hdr, &hdr, sizeof(hdr));
            Reply.Order       = APP_SlotOrder(slot);
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }

        case 0x0732: // app slot erase: Data[1] 0 preserves settings, 1 replaces the exact slot,
                     // 2 erases the pages the slot's map lists (written just before)
        {
            if (pUART_Command->Header.Size < 6u) break;   // needs Data[0] slot + Data[2..5] timestamp
            gSerialConfigCountDown_500ms = 12; // keep serial mode alive (6 s)
            uint8_t  slot = pUART_Command->Data[0];
            uint32_t ts   = (uint32_t)pUART_Command->Data[2]
                          | ((uint32_t)pUART_Command->Data[3] << 8)
                          | ((uint32_t)pUART_Command->Data[4] << 16)
                          | ((uint32_t)pUART_Command->Data[5] << 24);
            uint8_t  flags = pUART_Command->Data[1];
            uint8_t status;
            if (ts != mb_port_timestamp(Port))
                status = APP_ERR_AUTH;
            else if (flags > 2u)
                status = APP_ERR_SIZE;
            else if (flags == 2u)
                status = APP_SlotErasePages(slot);
            else
                status = APP_SlotErase(slot, flags == 0u);
            struct __attribute__((packed)) {
                Header_t Header;
                uint8_t  Slot;
                uint8_t  Status;
            } Reply;
            Reply.Header.ID   = 0x0733;
            Reply.Header.Size = 2;
            Reply.Slot        = slot;
            Reply.Status      = status;
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }

        case 0x0734: // app slot write: program bytes at a logical slot offset (pre-erased)
        {
            if (pUART_Command->Header.Size < 12u)
                break;
            gSerialConfigCountDown_500ms = 12; // keep serial mode alive (6 s)
            uint8_t  slot   = pUART_Command->Data[0];
            uint32_t offset = (uint32_t)pUART_Command->Data[2]
                            | ((uint32_t)pUART_Command->Data[3] << 8)
                            | ((uint32_t)pUART_Command->Data[4] << 16)
                            | ((uint32_t)pUART_Command->Data[5] << 24);
            uint16_t len    = (uint16_t)(pUART_Command->Data[6]
                            | ((uint16_t)pUART_Command->Data[7] << 8));
            uint32_t ts     = (uint32_t)pUART_Command->Data[8]
                            | ((uint32_t)pUART_Command->Data[9] << 8)
                            | ((uint32_t)pUART_Command->Data[10] << 16)
                            | ((uint32_t)pUART_Command->Data[11] << 24);
            uint8_t status;
            if (ts != mb_port_timestamp(Port))
                status = APP_ERR_AUTH;
            else if (len > pUART_Command->Header.Size - 12u)
                status = APP_ERR_SIZE;
            else
                status = APP_SlotWrite(slot, offset, &pUART_Command->Data[12], len);
            struct __attribute__((packed)) {
                Header_t Header;
                uint8_t  Slot;
                uint8_t  Status;
            } Reply;
            Reply.Header.ID   = 0x0735;
            Reply.Header.Size = 2;
            Reply.Slot        = slot;
            Reply.Status      = status;
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }

        case 0x0736: // app slot validate: header only (code CRC is checked at launch)
        {
            if (pUART_Command->Header.Size < 1u) break;   // needs Data[0] (slot)
            gSerialConfigCountDown_500ms = 12; // keep serial mode alive (6 s)
            uint8_t  slot = pUART_Command->Data[0];
            uint8_t  status = APP_ValidateSlot(slot, NULL);
            (void)APP_SlotEnsureOrder(slot);
            // Also when refused: an incompatible app is installed and listed all the same.
            APP_NotifySlotChanged();
            struct __attribute__((packed)) {
                Header_t Header;
                uint8_t  Slot;
                uint8_t  Status;
            } Reply;
            Reply.Header.ID   = 0x0737;
            Reply.Header.Size = 2;
            Reply.Slot        = slot;
            Reply.Status      = status;
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }

        case 0x076A: // set one slot's 0-based logical App Index order
        {
            if (pUART_Command->Header.Size != 6u) break;
            gSerialConfigCountDown_500ms = 12;
            const uint8_t slot  = pUART_Command->Data[0];
            const uint8_t order = pUART_Command->Data[1];
            const uint32_t ts = (uint32_t)pUART_Command->Data[2]
                              | ((uint32_t)pUART_Command->Data[3] << 8)
                              | ((uint32_t)pUART_Command->Data[4] << 16)
                              | ((uint32_t)pUART_Command->Data[5] << 24);
            uint8_t status = ts == mb_port_timestamp(Port)
                ? APP_SlotSetOrder(slot, order)
                : APP_ERR_AUTH;
            if (status == APP_OK)
                APP_NotifySlotChanged();
            struct __attribute__((packed)) {
                Header_t Header;
                uint8_t Slot;
                uint8_t Status;
                uint8_t Order;
            } Reply;
            Reply.Header.ID   = 0x076B;
            Reply.Header.Size = 3u;
            Reply.Slot        = slot;
            Reply.Status      = status;
            Reply.Order       = order;
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }

        case 0x0760: // app slot read: logical slot offset, through the slot's page map
        {
            if (pUART_Command->Header.Size != 12u) break;
            gSerialConfigCountDown_500ms = 12; // keep serial mode alive (6 s)
            uint8_t  slot   = pUART_Command->Data[0];
            uint32_t offset = (uint32_t)pUART_Command->Data[2]
                            | ((uint32_t)pUART_Command->Data[3] << 8)
                            | ((uint32_t)pUART_Command->Data[4] << 16)
                            | ((uint32_t)pUART_Command->Data[5] << 24);
            uint16_t len    = (uint16_t)(pUART_Command->Data[6]
                            | ((uint16_t)pUART_Command->Data[7] << 8));
            uint32_t ts     = (uint32_t)pUART_Command->Data[8]
                            | ((uint32_t)pUART_Command->Data[9] << 8)
                            | ((uint32_t)pUART_Command->Data[10] << 16)
                            | ((uint32_t)pUART_Command->Data[11] << 24);
            struct __attribute__((packed)) {
                Header_t Header;
                uint8_t  Slot;
                uint8_t  Status;
                uint16_t Size;
                uint32_t Offset;
                uint8_t  Data[APP_SLOT_READ_MAX];
            } Reply;
            _Static_assert(sizeof(Reply) <= MAX_REPLY_SIZE,
                           "app slot read reply exceeds the serial limit");
            uint8_t status;
            if (ts != mb_port_timestamp(Port))
                status = APP_ERR_AUTH;
            else if (!len || len > sizeof(Reply.Data))
                status = APP_ERR_SIZE;
            else
                status = APP_SlotRead(slot, offset, Reply.Data, len);
            Reply.Header.ID   = 0x0761;
            Reply.Header.Size = 8u + ((status == APP_OK) ? len : 0u);
            Reply.Slot        = slot;
            Reply.Status      = status;
            Reply.Size        = (status == APP_OK) ? len : 0u;
            Reply.Offset      = offset;
            SendReply(Port, &Reply, sizeof(Reply.Header) + Reply.Header.Size);
            break;
        }

#if defined(ENABLE_FEAT_F4HWN_LBJ) || defined(ENABLE_FEAT_F4HWN_TDCS)
        /* ---- RAIL monitor: hand the web page the pages the popup decoded ----
         * The host polls, and the poll both drains one record and arms a 2 s
         * lease during which UART_RailPushTick() pushes each new page as soon
         * as it is queued (no host polls, no unsolicited frames).  Read-only:
         * it does not touch the channel, the squelch or the TX interlock. */
        case 0x0740:
        {
            struct __attribute__((packed)) {
                Header_t Header;
                uint8_t  Len;      // record bytes below, 0 = nothing new
                uint8_t  Drops;    // records lost since the previous poll
                uint8_t  Mode;     // 0 LBJ channel, 1 TDCS channel, 2 other
                int8_t   Rssi;
                uint8_t  Data[RX_EVENT_CAP];
            } Reply;

            Reply.Len   = RX_EVENT_Read(Reply.Data, RX_EVENT_CAP);
            Reply.Drops = RX_EVENT_TakeDrops();
            RAIL_Status(&Reply.Mode, &Reply.Rssi);

#if defined(ENABLE_USB)
            /* The host is listening: allow UART_RailPushTick() to hand the
             * next pages over without waiting for the next poll.  Deliberately
             * not gSerialConfigCountDown_500ms - that would lock TX for 6 s. */
            s_pushLease = RAIL_PUSH_LEASE;
#endif

            Reply.Header.ID   = 0x0741;
            Reply.Header.Size = (uint16_t)(4u + Reply.Len);
            SendReply(Port, &Reply,
                      (uint16_t)(sizeof(Header_t) + 4u + Reply.Len));
            break;
        }
#endif

        // ---- scoped offline GPS-map storage (Fusion + overlay apps) -------
        // Unlike ENABLE_FEAT_F4HWN_EXT_FLASH_RW, these commands can only touch
        // the reserved 0x160000-0x1FFFFF map region.
        case 0x0762: // capabilities / geometry
        {
            if (pUART_Command->Header.Size != 0u) break;
            struct __attribute__((packed)) {
                Header_t Header;
                uint32_t Base;
                uint32_t Size;
                uint16_t SectorSize;
                uint16_t WriteChunk;
                uint16_t Protocol;
            } Reply;
            Reply.Header.ID   = 0x0763;
            Reply.Header.Size = sizeof(Reply) - sizeof(Reply.Header);
            Reply.Base        = GPS_MAP_REGION_BASE;
            Reply.Size        = GPS_MAP_REGION_SIZE;
            Reply.SectorSize  = GPS_MAP_SECTOR_SIZE;
            Reply.WriteChunk  = GPS_MAP_WRITE_CHUNK;
            Reply.Protocol    = GPS_MAP_PROTOCOL_VERSION;
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }

        case 0x0764: // erase one map-region sector: offset(4) + timestamp(4)
        {
            if (pUART_Command->Header.Size != 8u) break;
            gSerialConfigCountDown_500ms = 12;
            const uint32_t offset = (uint32_t)pUART_Command->Data[0]
                                  | ((uint32_t)pUART_Command->Data[1] << 8)
                                  | ((uint32_t)pUART_Command->Data[2] << 16)
                                  | ((uint32_t)pUART_Command->Data[3] << 24);
            const uint32_t ts = (uint32_t)pUART_Command->Data[4]
                              | ((uint32_t)pUART_Command->Data[5] << 8)
                              | ((uint32_t)pUART_Command->Data[6] << 16)
                              | ((uint32_t)pUART_Command->Data[7] << 24);
            uint8_t status;
            if (ts != mb_port_timestamp(Port)) status = MB_ERR_AUTH;
            else if (offset >= GPS_MAP_REGION_SIZE ||
                     (offset % GPS_MAP_SECTOR_SIZE) != 0u) status = MB_ERR_SIZE;
            else {
                PY25Q16_SectorErasePhysical(GPS_MAP_REGION_BASE + offset);
                status = MB_OK;
            }
            struct __attribute__((packed)) {
                Header_t Header;
                uint32_t Offset;
                uint8_t Status;
            } Reply;
            Reply.Header.ID = 0x0765;
            Reply.Header.Size = 5u;
            Reply.Offset = offset;
            Reply.Status = status;
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }

        case 0x0766: // program map bytes: offset(4) + len(2) + timestamp(4) + data
        {
            if (pUART_Command->Header.Size < 10u) break;
            gSerialConfigCountDown_500ms = 12;
            const uint32_t offset = (uint32_t)pUART_Command->Data[0]
                                  | ((uint32_t)pUART_Command->Data[1] << 8)
                                  | ((uint32_t)pUART_Command->Data[2] << 16)
                                  | ((uint32_t)pUART_Command->Data[3] << 24);
            const uint16_t len = (uint16_t)pUART_Command->Data[4]
                               | ((uint16_t)pUART_Command->Data[5] << 8);
            const uint32_t ts = (uint32_t)pUART_Command->Data[6]
                              | ((uint32_t)pUART_Command->Data[7] << 8)
                              | ((uint32_t)pUART_Command->Data[8] << 16)
                              | ((uint32_t)pUART_Command->Data[9] << 24);
            uint8_t status;
            if (ts != mb_port_timestamp(Port)) status = MB_ERR_AUTH;
            else if (!len || len > GPS_MAP_WRITE_CHUNK ||
                     len != pUART_Command->Header.Size - 10u ||
                     offset > GPS_MAP_REGION_SIZE || len > GPS_MAP_REGION_SIZE - offset)
                status = MB_ERR_SIZE;
            else {
                PY25Q16_WriteBufferPhysical(GPS_MAP_REGION_BASE + offset,
                                            &pUART_Command->Data[10], len);
                status = MB_OK;
            }
            struct __attribute__((packed)) {
                Header_t Header;
                uint32_t Offset;
                uint16_t Size;
                uint8_t Status;
            } Reply;
            Reply.Header.ID = 0x0767;
            Reply.Header.Size = 7u;
            Reply.Offset = offset;
            Reply.Size = status == MB_OK ? len : 0u;
            Reply.Status = status;
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }

        case 0x0768: // CRC-32: offset(4) + len(4) + timestamp(4)
        {
            if (pUART_Command->Header.Size != 12u) break;
            gSerialConfigCountDown_500ms = 12;
            const uint32_t offset = (uint32_t)pUART_Command->Data[0]
                                  | ((uint32_t)pUART_Command->Data[1] << 8)
                                  | ((uint32_t)pUART_Command->Data[2] << 16)
                                  | ((uint32_t)pUART_Command->Data[3] << 24);
            const uint32_t len = (uint32_t)pUART_Command->Data[4]
                               | ((uint32_t)pUART_Command->Data[5] << 8)
                               | ((uint32_t)pUART_Command->Data[6] << 16)
                               | ((uint32_t)pUART_Command->Data[7] << 24);
            const uint32_t ts = (uint32_t)pUART_Command->Data[8]
                              | ((uint32_t)pUART_Command->Data[9] << 8)
                              | ((uint32_t)pUART_Command->Data[10] << 16)
                              | ((uint32_t)pUART_Command->Data[11] << 24);
            uint32_t crc = 0u;
            uint8_t status;
            if (ts != mb_port_timestamp(Port)) status = MB_ERR_AUTH;
            else if (!len || len > GPS_MAP_SECTOR_SIZE ||
                     offset > GPS_MAP_REGION_SIZE || len > GPS_MAP_REGION_SIZE - offset)
                status = MB_ERR_SIZE;
            else status = MB_ExternalFlashCrc32(GPS_MAP_REGION_BASE + offset, len, &crc);
            struct __attribute__((packed)) {
                Header_t Header;
                uint32_t Offset;
                uint32_t Size;
                uint32_t Crc32;
                uint8_t Status;
            } Reply;
            Reply.Header.ID = 0x0769;
            Reply.Header.Size = 13u;
            Reply.Offset = offset;
            Reply.Size = status == MB_OK ? len : 0u;
            Reply.Crc32 = status == MB_OK ? crc : 0u;
            Reply.Status = status;
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }

        case 0x076C: // read map bytes: offset(4) + len(2) + timestamp(4)
        {
            if (pUART_Command->Header.Size != 10u) break;
            gSerialConfigCountDown_500ms = 12;
            const uint32_t offset = (uint32_t)pUART_Command->Data[0]
                                  | ((uint32_t)pUART_Command->Data[1] << 8)
                                  | ((uint32_t)pUART_Command->Data[2] << 16)
                                  | ((uint32_t)pUART_Command->Data[3] << 24);
            const uint16_t len = (uint16_t)pUART_Command->Data[4]
                               | ((uint16_t)pUART_Command->Data[5] << 8);
            const uint32_t ts = (uint32_t)pUART_Command->Data[6]
                              | ((uint32_t)pUART_Command->Data[7] << 8)
                              | ((uint32_t)pUART_Command->Data[8] << 16)
                              | ((uint32_t)pUART_Command->Data[9] << 24);
            struct __attribute__((packed)) {
                Header_t Header;
                uint32_t Offset;
                uint16_t Size;
                uint8_t  Status;
                uint8_t  Data[GPS_MAP_READ_CHUNK];
            } Reply;
            _Static_assert(sizeof(Reply) <= MAX_REPLY_SIZE,
                           "GPS map read reply exceeds the serial limit");
            uint8_t status;
            if (ts != mb_port_timestamp(Port)) status = MB_ERR_AUTH;
            else if (!len || len > sizeof(Reply.Data) ||
                     offset > GPS_MAP_REGION_SIZE || len > GPS_MAP_REGION_SIZE - offset)
                status = MB_ERR_SIZE;
            else {
                PY25Q16_ReadBufferPhysical(GPS_MAP_REGION_BASE + offset,
                                           Reply.Data, len);
                status = MB_OK;
            }
            Reply.Header.ID = 0x076D;
            Reply.Header.Size = 7u + (status == MB_OK ? len : 0u);
            Reply.Offset = offset;
            Reply.Size = status == MB_OK ? len : 0u;
            Reply.Status = status;
            SendReply(Port, &Reply, sizeof(Reply.Header) + Reply.Header.Size);
            break;
        }
#endif

#ifdef ENABLE_FEAT_F4HWN_RAL_ASSETS
        // ---- RailRadio external assets: fonts / train tables at 0x160000 ----
        // 0x0742 info; 0x0744 erase sector; 0x0746 write chunk; 0x0748 read.
        // Only the 0x160000..0x1FFFFF region is reachable.
        case 0x0742:
        {
            struct __attribute__((packed)) {
                Header_t Header;
                uint32_t Base;
                uint32_t Size;
                uint16_t SectorSize;
                uint16_t Chunk;
            } Reply;
            Reply.Header.ID   = 0x0743;
            Reply.Header.Size = 12;
            Reply.Base        = 0x00160000u;
            Reply.Size        = 0x000A0000u;
            Reply.SectorSize  = 0x1000u;
            Reply.Chunk       = 128u;
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }
        case 0x0744:
        {
            if (pUART_Command->Header.Size != 8u) break;
            const uint32_t off = (uint32_t)pUART_Command->Data[0]
                               | ((uint32_t)pUART_Command->Data[1] << 8)
                               | ((uint32_t)pUART_Command->Data[2] << 16)
                               | ((uint32_t)pUART_Command->Data[3] << 24);
            const uint32_t ts  = (uint32_t)pUART_Command->Data[4]
                               | ((uint32_t)pUART_Command->Data[5] << 8)
                               | ((uint32_t)pUART_Command->Data[6] << 16)
                               | ((uint32_t)pUART_Command->Data[7] << 24);
            uint8_t status = 0;
            if (ts != ral_port_timestamp(Port))
                status = 1;
            else if ((off & 0xFFFu) != 0u || off >= 0x000A0000u)
                status = 2;
            else
                PY25Q16_SectorErasePhysical(0x00160000u + off);
            struct __attribute__((packed)) {
                Header_t Header;
                uint32_t Offset;
                uint8_t  Status;
            } Reply;
            Reply.Header.ID   = 0x0745;
            Reply.Header.Size = 5;
            Reply.Offset      = off;
            Reply.Status      = status;
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }
        case 0x0746:
        {
            if (pUART_Command->Header.Size < 10u) break;
            const uint32_t off = (uint32_t)pUART_Command->Data[0]
                               | ((uint32_t)pUART_Command->Data[1] << 8)
                               | ((uint32_t)pUART_Command->Data[2] << 16)
                               | ((uint32_t)pUART_Command->Data[3] << 24);
            const uint16_t len = (uint16_t)(pUART_Command->Data[4]
                               | ((uint16_t)pUART_Command->Data[5] << 8));
            const uint32_t ts  = (uint32_t)pUART_Command->Data[6]
                               | ((uint32_t)pUART_Command->Data[7] << 8)
                               | ((uint32_t)pUART_Command->Data[8] << 16)
                               | ((uint32_t)pUART_Command->Data[9] << 24);
            uint8_t status = 0;
            if (ts != ral_port_timestamp(Port))
                status = 1;
            else if (len == 0u || len > 128u ||
                     (uint32_t)len > pUART_Command->Header.Size - 10u ||
                     off >= 0x000A0000u || (uint32_t)len > 0x000A0000u - off)
                status = 2;
            else
                PY25Q16_WriteBufferPhysical(0x00160000u + off,
                                            &pUART_Command->Data[10], len);
            struct __attribute__((packed)) {
                Header_t Header;
                uint32_t Offset;
                uint16_t Size;
                uint8_t  Status;
            } Reply;
            Reply.Header.ID   = 0x0747;
            Reply.Header.Size = 7;
            Reply.Offset      = off;
            Reply.Size        = len;
            Reply.Status      = status;
            SendReply(Port, &Reply, sizeof(Reply));
            break;
        }
        case 0x0748:
        {
            if (pUART_Command->Header.Size != 6u) break;
            const uint32_t off = (uint32_t)pUART_Command->Data[0]
                               | ((uint32_t)pUART_Command->Data[1] << 8)
                               | ((uint32_t)pUART_Command->Data[2] << 16)
                               | ((uint32_t)pUART_Command->Data[3] << 24);
            const uint16_t len = (uint16_t)(pUART_Command->Data[4]
                               | ((uint16_t)pUART_Command->Data[5] << 8));
            struct __attribute__((packed)) {
                Header_t Header;
                uint32_t Offset;
                uint16_t Size;
                uint8_t  Status;
                uint8_t  Data[128];
            } Reply;
            uint8_t status = 0;
            if (len == 0u || len > 128u ||
                off >= 0x000A0000u || (uint32_t)len > 0x000A0000u - off)
                status = 2;
            else
                PY25Q16_ReadBufferPhysical(0x00160000u + off, Reply.Data, len);
            Reply.Header.ID   = 0x0749;
            Reply.Header.Size = 7u + (status == 0 ? len : 0u);
            Reply.Offset      = off;
            Reply.Size        = status == 0 ? len : 0u;
            Reply.Status      = status;
            SendReply(Port, &Reply, sizeof(Reply.Header) + Reply.Header.Size);
            break;
        }
#endif

#ifdef ENABLE_UART_RW_BK_REGS
        case 0x0601:
            CMD_0601_ReadBK4819Reg(Port, pUART_Command->Buffer);
            break;
        
        case 0x0602:
            CMD_0602_WriteBK4819Reg(pUART_Command->Buffer);
            break;
#endif
    } // switch

    #ifdef ENABLE_FEAT_F4HWN_K5VIEWER
        gUART_LockK5Viewer = 20; // lock the K5Viewer stream
    #endif
}

void UART_ServiceCommands(void)
{
#ifdef ENABLE_USB
    if (UART_IsCommandAvailable(UART_PORT_VCP))
        UART_HandleCommand(UART_PORT_VCP);
#endif

#ifdef ENABLE_UART
    if (UART_IsCommandAvailable(UART_PORT_UART))
        UART_HandleCommand(UART_PORT_UART);
#endif
#ifdef ENABLE_K10_KPLUG_SERIAL
    if (UART_IsCommandAvailable(UART_PORT_KPLUG))
        UART_HandleCommand(UART_PORT_KPLUG);
#endif
#ifdef ENABLE_K10_BLE_PORT
    K10_BLE_Service10ms();
    if (UART_IsCommandAvailable(UART_PORT_BLE))
        UART_HandleCommand(UART_PORT_BLE);
#endif
}

#ifdef ENABLE_K10_KPLUG_SERIAL
void UART_KplugTick(void)
{
    static bool residentOwned;

    if (gGps.enabled)
    {
        if (residentOwned && GPS_SerialIsBorrowed())
            GPS_SerialRelease();
        residentOwned = false;
        Kplug_State = 0;
        return;
    }

    if (!GPS_SerialIsBorrowed())
    {
        residentOwned = false;
        if (!GPS_KplugAllowed())
            return;
        if (!GPS_SerialAcquire(38400u))
            return;
        residentOwned = true;
        Kplug_State = 0;
    }
    else if (!residentOwned)
    {
        /* An overlay app currently owns the borrowed K-plug UART. */
        return;
    }

    if (UART_IsCommandAvailable(UART_PORT_KPLUG))
        UART_HandleCommand(UART_PORT_KPLUG);
}
#endif
