/* Copyright 2023 Dual Tachyon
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

#include "app/app.h"
#include "app/chFrScanner.h"
#ifdef ENABLE_FMRADIO_EMBEDDED
    #include "app/fm.h"
#endif
#if defined(ENABLE_FEAT_F4HWN_APRS) && defined(ENABLE_FEAT_F4HWN_OVERLAY_APPS)
    #include "app/aprs.h"
#endif
#include "app/scanner.h"
#ifdef ENABLE_FEAT_K10_GPS
    #include "app/gps.h"
#endif
#include "app/k10_clock.h"
#ifdef ENABLE_FEAT_K10_BLE
    #include "driver/k10_ble.h"
#endif
#include "bitmaps.h"
#ifdef ENABLE_FEAT_F4HWN_MULTIBOOT_HOT_CFG
#include "driver/mb_flash.h"
#endif
#include "driver/keyboard.h"
#include "driver/st7565.h"
#include "external/printf/printf.h"
#include "functions.h"
#include "fw_assets.h"
#include "helper/battery.h"
#include "misc.h"
#include "settings.h"
#include "ui/battery.h"
#include "ui/helper.h"
#ifdef ENABLE_FEAT_F4HWN_MENU_CAT
#include "ui/menu.h"
#endif
#ifdef ENABLE_FEAT_F4HWN_MULTIBOOT_HOT_CFG
#include "ui/multiboot.h"
#endif
#include "ui/ui.h"
#include "ui/status.h"

#ifdef ENABLE_FEAT_K10_GPS
static const uint8_t gpsIcon[2][10] FW_ASSET = {
    // Filled body with a hollow centre: position fix.
    { 0x00, 0x0E, 0x1B, 0x35, 0x6F, 0x35, 0x1B, 0x0E, 0x00, 0x00 },
    // Outline: GPS enabled, without a position fix.
    { 0x00, 0x0E, 0x1B, 0x31, 0x61, 0x31, 0x1B, 0x0E, 0x00, 0x00 },
};
#endif

#ifdef ENABLE_FEAT_F4HWN_RX_TX_TIMER
#ifndef ENABLE_FEAT_F4HWN_DEBUG
static void convertTime(uint8_t *line, uint8_t type) 
{
    uint16_t t = (type == 0) ? (gTxTimerCountdown_500ms / 2) : (3600 - gRxTimerCountdown_500ms / 2);

    uint8_t m = t / 60;
    uint8_t s = t - (m * 60); // Replace modulo with subtraction for efficiency

    char str[6];
    sprintf(str, "%02u:%02u", m, s);
    UI_PrintStringSmallBufferBold(str, line);
}
#endif
#endif

#if defined(ENABLE_FEAT_F4HWN_FOXHUNT) || defined(ENABLE_FEAT_F4HWN_BEACON) || defined(ENABLE_FEAT_F4HWN_OVERLAY_APPS)
void UI_DrawStatusBattery(uint8_t *line, char *str)
#else
static __attribute__((always_inline)) inline void UI_DrawStatusBattery(uint8_t *line, char *str)
#endif
{
    unsigned int x = LCD_WIDTH - sizeof(BITMAP_BatteryLevel1);

    UI_DrawBattery(line + x, gBatteryDisplayLevel, gLowBatteryBlink);

    if (gSetting_battery_text == 1) {
        const uint16_t voltage = MIN(gBatteryVoltageAverage, 999);
        sprintf(str, "%u.%02u", voltage / 100, voltage % 100);
    } else if (gSetting_battery_text == 2) {
        sprintf(str, "%02u%%", BATTERY_VoltsToPercent(gBatteryVoltageAverage));
    } else {
        return;
    }

    x -= 7 * strlen(str);
    UI_PrintStringSmallBufferNormal(str, line + x);
}

void UI_DisplayStatus()
{
    gUpdateStatus = false;

    if (APP_IsScreenSaverDisplayed())
        return;

    UI_StatusClear();

    uint8_t     *line = gStatusLine;
    unsigned int x    = 0;
    unsigned int x1   = 0;

    char str[8] = "";
    char voltage[8] = "";

    if (gSetting_battery_text == 1 || gSetting_battery_text == 3) {
        const uint16_t v = (gBatteryVoltageAverage <= 999) ? gBatteryVoltageAverage : 999;
        sprintf(voltage, "%u.%02uV", v / 100, v % 100);
    }

#if defined(ENABLE_FEAT_F4HWN_RX_TX_TIMER) && !defined(ENABLE_FEAT_F4HWN_DEBUG)
    bool isTransmit = gCurrentFunction == FUNCTION_TRANSMIT;
    if (gSetting_set_tmr && (isTransmit || FUNCTION_IsRx())) {
        convertTime(line, !isTransmit);
        x += 35u;
    } else {
#endif

    {
#if defined(ENABLE_NOAA)
        // NOAA indicator
        if (!(gScanStateDir != SCAN_OFF || SCANNER_IsScanning()) && gIsNoaaMode) { // NOASS SCAN indicator
            FW_ASSETS_COPY(line + x, BITMAP_NOAA);
        }
#elif defined(ENABLE_FEAT_F4HWN_MULTIBOOT_HOT_CFG)
        if (!(gScanStateDir != SCAN_OFF || SCANNER_IsScanning())) {
            const uint8_t bank = MB_GetActiveBank();

            if (bank < MB_BANK_COUNT) {
                FW_ASSETS_COPY(line + x, gFontConfigBank[0]);
                if (bank == 0u) {
                    FW_ASSETS_COPY(line + x + sizeof(gFontConfigBank[0]),
                                   gFontConfigBank[1]);
                } else {
                    str[0] = (char)('0' + bank);
                    str[1] = '\0';
                    UI_PrintStringSmallBufferNormal(str, line + x + 6u);
                }
            }
        }
#else
        /* Power Save (PS) indicator hidden, matching K1. */
#endif
    }
#if defined(ENABLE_NOAA) || defined(ENABLE_FEAT_F4HWN_MULTIBOOT_HOT_CFG)
    x += 8u;
#endif

    x1 = x;

#ifdef ENABLE_DTMF_CALLING
    if (gSetting_KILLED) {
        memset(line + x, 0xFF, 10);
        x1 = x + 10;
    }
    else
#endif
    { // SCAN indicator: no scan-list name text (same as K1)
        if (gScanStateDir != SCAN_OFF || SCANNER_IsScanning()) {
            if (!(IS_MR_CHANNEL(gNextMrChannel) && !SCANNER_IsScanning()))
                FW_ASSETS_COPY(line + x + 1, gFontS);
            x1 = x + 10;
        }
    }
    x += 10u;

    #ifdef ENABLE_FEAT_F4HWN_DEBUG
        // Only for debug
        // Only for debug
        // Only for debug

        sprintf(str, "%d", gDebug);
        UI_PrintStringSmallBufferNormal(str, line + x + 1);
        x += 16;
    #else
        #ifdef ENABLE_VOICE
        // VOICE indicator
        if (gEeprom.VOICE_PROMPT != VOICE_PROMPT_OFF){
            memcpy(line + x, BITMAP_VoicePrompt, sizeof(BITMAP_VoicePrompt));
            x1 = x + sizeof(BITMAP_VoicePrompt);
        }
        x += sizeof(BITMAP_VoicePrompt);
        #endif

        /* RX mode status icon hidden, matching K1. */
        x += 17u;
    #endif

#if defined(ENABLE_FEAT_F4HWN_RX_TX_TIMER) && !defined(ENABLE_FEAT_F4HWN_DEBUG)
    }
#endif

#ifdef ENABLE_VOX
    // VOX indicator
    if (gEeprom.VOX_SWITCH) {
        FW_ASSETS_COPY(line + x, gFontVox);
        x1 = x + sizeof(gFontVox) + 1u;
    }
#ifdef ENABLE_FEAT_K10_GPS
    // Leave two visible blank columns between VX and CL/OP. This moves the
    // PTT marker four columns left and gives the GNSS marker columns 60..69.
    x += sizeof(gFontVox) + 1u;
#else
    x += sizeof(gFontVox) + 5u;
#endif
#endif

    /* PTT mode indicator (CL/OP) hidden, matching K1. */

#ifdef ENABLE_FEAT_K10_BLE
    {
        /* Bluetooth marker, columns 35..43: module on = outline, a phone is
         * connected = 9 px rounded box with the glyph inverted. Nothing when
         * the BLE switch is off. */
        static const uint8_t gBt[5] = { 0x14, 0x08, 0x3E, 0x2A, 0x14 };
        if (K10_BLE_IsEnabled()) {
            const uint8_t st = K10_BLE_Linked() ? 2u : 1u;
            for (uint8_t i = 0; i < 9u; i++) {
                const uint8_t c = (i >= 2u && i <= 6u) ? gBt[i - 2u] : 0u;
                line[35u + i] = (st == 2u)
                    ? (uint8_t)(((i == 0u || i == 8u) ? 0x3Eu : 0x7Fu) ^ c)
                    : c;
            }
        }
    }
#endif

#ifdef ENABLE_FEAT_K10_GPS
    {
        /* Location marker, columns 44..53 (glyph 45..51). The lock/F/mute/
         * light slot starts at 87 (painted from 88). Both forms use rows 0..6
         * only, like the light icon; bit 7 (the bottom row) stays clear. */
        const uint8_t icon = GPS_StatusIcon();
        if (icon != GPS_ICON_NONE)
            FW_ASSETS_Read(gpsIcon[icon - 1u], line + 44u, sizeof(gpsIcon[0]));
    }
#endif

    x = MAX(x1, 87u);

    const void *src = NULL;   // Pointer to the font/bitmap to copy
    size_t size = 0;          // Size of the font/bitmap

    // Determine the source and size based on conditions
    if (gEeprom.KEY_LOCK) {
        src = gFontKeyLock;
        size = sizeof(gFontKeyLock);
    }
    else if (gWasFKeyPressed) {
        src = gFontF;
        size = sizeof(gFontF);
    }
    #ifdef ENABLE_FEAT_F4HWN
        else if (gMute) {
            src = gFontMute;
            size = sizeof(gFontMute);
        }
    #endif
    else if (gBackLight) {
        // Distinguish the manual backlight sub-state: BACKLIGHT_TIME == 0
        // means the light is currently off (hollow bulb), otherwise it is
        // forced on (bulb with filament).

        if (gEeprom.BACKLIGHT_TIME == 0) {
            src = gFontLightOff;
            size = sizeof(gFontLightOff);
        }
        else
        {
            src = gFontLight;
            size = sizeof(gFontLight);     
        }
    }
    #ifdef ENABLE_FEAT_F4HWN_CHARGING_C
    else if (gChargingWithTypeC) {
        src = BITMAP_USB_C;
        size = sizeof(BITMAP_USB_C);
    }
    #endif
    #if defined(ENABLE_FEAT_F4HWN_APRS) && defined(ENABLE_FEAT_F4HWN_OVERLAY_APPS)
    else {
        // APRS frames received since APRS RX was last open and still in the
        // log, last in priority:
        // a capsule as wide as the F icon (x + 1 to x + 9), the count centred
        // in the smallest font (3 px a digit, 1 px between: 3 or 7 px).
        const uint8_t messages = APRS_MessageUnread();
        const uint8_t unread = APRS_Unread();
        if (messages || unread) {
            if (messages)
                strcpy(str, "M");
            else
                sprintf(str, "%u", unread);
            const uint8_t w = (uint8_t)(4u * strlen(str) - 1u);
            GUI_DisplaySmallest(str, (uint8_t)(x + 1u + (9u - w) / 2u), 1, true, true);
            line[x + 1u] ^= 0x3E;
            for (unsigned int i = x + 2u; i < x + 9u; i++)
                line[i] ^= 0x7F;
            line[x + 9u] ^= 0x3E;
        }
    }
    #endif

    // Perform the memcpy if a source was selected
    if (src) {
        FW_ASSETS_Read(src, line + x + 1, size);
    }

    /* Local clock HH:MM from the K10 RTC, after the Bluetooth and GPS
     * markers; "--:--" until the RTC has a valid time. */
    if (K10_Clock_Valid()) {
        k10_tm_t tm;
        K10_Clock_Split(K10_Clock_Local(), &tm);
        sprintf(str, "%02u:%02u", tm.hour, tm.min);
    } else {
        strcpy(str, "--:--");
    }
    UI_PrintStringSmallBufferBold(str, line + 52u);

    /* Top-left voltage and top-right percentage, both bold (same as K1). */
    unsigned int x2 = LCD_WIDTH;
    switch (gSetting_battery_text) {
        case 1:
        case 3:
            UI_PrintStringSmallBufferBold(voltage, line + 0);
            /* UI_PrintStringBuffer() starts at offset 1. Shift the five
             * glyphs one column left so column 34 is a gap before the
             * Bluetooth marker at column 35. */
            for (unsigned int i = 0; i < 34u; i++)
                line[i] = line[i + 1u];
            line[34u] = 0;
            break;
        default:
            break;
    }
    switch (gSetting_battery_text) {
        case 2:
        case 3:
            sprintf(str, "%02u%%", BATTERY_VoltsToPercent(gBatteryVoltageAverage));
            x2 -= (7u * strlen(str));
            UI_PrintStringSmallBufferBold(str, line + x2);
            break;
        default:
            break;
    }

#ifdef ENABLE_FEAT_F4HWN_MENU_CAT
    if (gScreenToDisplay == DISPLAY_MENU) {
        // "MENU" at category level, otherwise the uppercased category name.
        char text[sizeof(CategoryNames[0])];   // longest label ("Channels") + NUL
        uint8_t n = 0;

#ifdef ENABLE_CN_MENU
        /* The 3x5 status capsule has no Chinese glyphs, so keep "MENU" there. */
        strcpy(text, "MENU");
#else
        if (gMenuLevel == MENU_LEVEL_CAT)
            strcpy(text, "MENU");
        else
            FW_ASSETS_STRCPY(text, CategoryNames, gMenuCategory);
#endif

        // & 0xDF uppercases letters (labels are letters only).
        for (; text[n] != '\0'; n++)
            text[n] = (char)(text[n] & 0xDFu);

        // Clear the voltage through the gap before the Bluetooth marker.
        memset(line, 0, 35u);
        GUI_DisplaySmallestInverse(text, 2, 0, true, true, (uint8_t)(2u + n * 4u));
    }
#endif

    // **************

    ST7565_BlitStatusLine();
}
