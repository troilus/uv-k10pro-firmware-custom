/* Copyright 2023 Dual Tachyon
 * https://github.com/DualTachyon
 * Copyright 2026 Johan Denoyer (F4WAT) - https://github.com/jdenoy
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

#include <assert.h>
#include <string.h>

#include "app/action.h"
#include "app/app.h"
#include "app/chFrScanner.h"
#include "app/common.h"
#include "app/dtmf.h"
#include "app/main.h"
#ifdef ENABLE_FMRADIO_EMBEDDED
    #include "app/fm.h"
#endif
#ifdef ENABLE_FEAT_F4HWN_OVERLAY_APPS
    #include "apps/app_overlay.h"
#endif
#include "app/scanner.h"
#ifdef ENABLE_SPECTRUM
    #include "app/spectrum.h"
#endif
#ifdef ENABLE_FEAT_K10_GPS
    #include "app/gps.h"
#endif
#include "audio.h"
#ifdef ENABLE_FMRADIO_EMBEDDED
    #include "driver/bk1080.h"
#endif
#include "driver/bk4819.h"
#include "driver/gpio.h"
#include "driver/backlight.h"
#include "functions.h"
#include "misc.h"
#include "settings.h"
#include "ui/inputbox.h"
#include "ui/main.h"
#include "ui/ui.h"
#ifdef ENABLE_FEAT_F4HWN_BEAM
    #include "app/beam.h"
#endif
#if defined(ENABLE_FEAT_F4HWN_FOXHUNT) || defined(ENABLE_FEAT_F4HWN_BEACON) || defined(ENABLE_FEAT_F4HWN_OVERLAY_APPS)
    #include "app/foxhunt.h"
#endif
#ifdef ENABLE_FEAT_F4HWN_APRS
    #include "app/aprs.h"
#endif
#ifdef ENABLE_FEAT_F4HWN_LBJ
    #include "app/lbj_dual.h"
#endif
#ifdef ENABLE_FEAT_F4HWN_TDCS
    #include "app/tdcs_dual.h"
#endif
#include "app/rx_guard.h"
#ifdef ENABLE_FEAT_F4HWN_ACTION_PICKER
    #include "ui/menu.h"
#endif

#if defined(ENABLE_FEAT_F4HWN_OVERLAY_APPS) && !defined(ENABLE_FEAT_F4HWN_BEAM)
static void ACTION_Beam(void);
#endif

#ifdef ENABLE_FEAT_F4HWN_OVERLAY_APPS
static void ACTION_ToneCall(void);
#ifdef ENABLE_FEAT_F4HWN_RXTX_LOG
static void ACTION_RxTxLog(void);
#endif
#ifdef ENABLE_FEAT_K10_GPS
static void ACTION_GpsInfo(void);
#endif
#endif

#ifdef ENABLE_TX1750
static void ACTION_1750(void);
#endif

#if defined(ENABLE_FEAT_F4HWN_LBJ) && defined(ENABLE_FEAT_F4HWN_TDCS)
void ACTION_Msg(void);
#endif
void ACTION_Band(void);

#ifndef ENABLE_RAIL_SLIM_MENU
inline static void ACTION_ScanRestart() { ACTION_Scan(true); };
#endif

#ifdef ENABLE_FEAT_K10_GPS
// UV-K10 Pro: GNSS on/off from a side key. ACTION_IsAvailable() rejects this
// action on a K10 Basic once the background presence probe has completed.
static void ACTION_Gps(void)
{
    GPS_SetEnabled(!gGps.enabled);
    gUpdateDisplay = true;
}
#endif

void (*const action_opt_table[ACTION_OPT_LEN])(void) = {
    [ACTION_OPT_NONE] = &FUNCTION_NOP,
    [ACTION_OPT_POWER] = &ACTION_Power,
    [ACTION_OPT_MONITOR] = &ACTION_Monitor,
#ifdef ENABLE_RAIL_SLIM_MENU
    [ACTION_OPT_SCAN] = NULL,
#else
    [ACTION_OPT_SCAN] = &ACTION_ScanRestart,
#endif
    [ACTION_OPT_KEYLOCK] = &COMMON_KeypadLockToggle,
    [ACTION_OPT_A_B] = &COMMON_SwitchVFOs,
    [ACTION_OPT_VFO_MR] = &COMMON_SwitchVFOMode,
    [ACTION_OPT_SWITCH_DEMODUL] = &ACTION_SwitchDemodul,

#ifdef ENABLE_FEAT_K10_GPS
    [ACTION_OPT_GPS] = &ACTION_Gps,
#ifdef ENABLE_FEAT_F4HWN_OVERLAY_APPS
    [ACTION_OPT_GPS_INFO] = &ACTION_GpsInfo,   /* the GPS Info app */
#endif
#endif

#ifdef ENABLE_VOX
    [ACTION_OPT_VOX] = &ACTION_Vox,
#endif

#ifdef ENABLE_FMRADIO
    [ACTION_OPT_FM] = &ACTION_FM,
#endif

#ifdef ENABLE_TX1750
    [ACTION_OPT_1750] = &ACTION_1750,
#endif

#ifdef ENABLE_FEAT_F4HWN
    [ACTION_OPT_RXMODE] = &ACTION_RxMode,
    [ACTION_OPT_MAINONLY] = &ACTION_MainOnly,
#ifdef ENABLE_RAIL_SLIM_MENU
    [ACTION_OPT_PTT] = NULL,
#else
    [ACTION_OPT_PTT] = &ACTION_Ptt,
#endif
    [ACTION_OPT_WN] = &ACTION_Wn,
    //#if !defined(ENABLE_SPECTRUM) || !defined(ENABLE_FMRADIO)
        [ACTION_OPT_MUTE] = &ACTION_Mute,
    //#else
    //    [ACTION_OPT_MUTE] = &FUNCTION_NOP,
    //#endif
    #ifdef ENABLE_FEAT_F4HWN_AUDIO
        [ACTION_OPT_RXA] = &ACTION_RxA,
    #endif

    #ifdef ENABLE_FEAT_F4HWN_RESCUE_OPS
        [ACTION_OPT_POWER_HIGH] = &ACTION_Power_High,
        [ACTION_OPT_REMOVE_OFFSET] = &ACTION_Remove_Offset,
    #endif
#endif
#if defined(ENABLE_FEAT_F4HWN_BEAM) || defined(ENABLE_FEAT_F4HWN_OVERLAY_APPS)
    [ACTION_OPT_BEAM] = &ACTION_Beam,
#endif
/* The action opens the RF Log app: none without overlay apps. */
#if defined(ENABLE_FEAT_F4HWN_RXTX_LOG) && defined(ENABLE_FEAT_F4HWN_OVERLAY_APPS)
    [ACTION_OPT_RXTX_LOG] = &ACTION_RxTxLog,
#endif
#if defined(ENABLE_FEAT_F4HWN_FOXHUNT) || defined(ENABLE_FEAT_F4HWN_OVERLAY_APPS)
    [ACTION_OPT_FOXHUNT] = &ACTION_FoxHunt,
#endif
#if defined(ENABLE_FEAT_F4HWN_BEACON) || defined(ENABLE_FEAT_F4HWN_OVERLAY_APPS)
    [ACTION_OPT_BEACON] = &ACTION_Beacon,
#endif
#ifdef ENABLE_FEAT_F4HWN_OVERLAY_APPS
    [ACTION_OPT_TONECALL] = &ACTION_ToneCall,
#endif
/* The action opens the APRS app: none without overlay apps, where
 * the empty entry makes ACTION_IsAvailable() refuse it. */
#if defined(ENABLE_FEAT_F4HWN_APRS) && defined(ENABLE_FEAT_F4HWN_OVERLAY_APPS)
    [ACTION_OPT_APRS] = &ACTION_Aprs,
#endif
#if defined(ENABLE_FEAT_F4HWN_LBJ) && defined(ENABLE_FEAT_F4HWN_TDCS)
    [ACTION_OPT_MSG] = &ACTION_Msg,
#endif
    [ACTION_OPT_BAND] = &ACTION_Band,
};

static_assert(ARRAY_SIZE(action_opt_table) == ACTION_OPT_LEN);
static_assert(ACTION_OPT_RXTX_LOG == 17);
static_assert(ACTION_OPT_BEAM == 18);
static_assert(ACTION_OPT_POWER_HIGH == 19);
static_assert(ACTION_OPT_REMOVE_OFFSET == 20);
static_assert(ACTION_OPT_FOXHUNT == 21);
static_assert(ACTION_OPT_BEACON == 22);
static_assert(ACTION_OPT_TONECALL == 23);
static_assert(ACTION_OPT_GPS == 24);
static_assert(ACTION_OPT_GPS_INFO == 25);
static_assert(ACTION_OPT_APRS == 26);
static_assert(ACTION_OPT_MSG == 27);
static_assert(ACTION_OPT_BAND == 28);
static_assert(ACTION_OPT_LEN == 29);

bool ACTION_IsAvailable(uint8_t action)
{
    if (action >= ACTION_OPT_LEN || action_opt_table[action] == NULL)
        return false;

#ifdef ENABLE_FEAT_K10_GPS
    /* UNKNOWN means the non-blocking probe is still running. The GPS toggle
     * remains selectable until the probe actually proves the module absent. */
    if (action == ACTION_OPT_GPS && GPS_IsAbsent())
        return false;
    if (action == ACTION_OPT_GPS_INFO &&
        (!GPS_IsPresent() || !gGps.enabled))
        return false;
#endif

#ifdef ENABLE_FEAT_F4HWN_OVERLAY_APPS
    /* An action that opens an overlay app is available once an app holds
     * its shortcut: the switch picks the shortcut ID. */
    uint8_t shortcut;
    switch (action) {
#ifndef ENABLE_FEAT_F4HWN_FOXHUNT
        case ACTION_OPT_FOXHUNT:  shortcut = APP_SHORTCUT_FOXHUNT;  break;
#endif
#ifndef ENABLE_FEAT_F4HWN_BEACON
        case ACTION_OPT_BEACON:   shortcut = APP_SHORTCUT_BEACON;   break;
#endif
#ifndef ENABLE_FEAT_F4HWN_BEAM
        case ACTION_OPT_BEAM:     shortcut = APP_SHORTCUT_BEAM;     break;
#endif
        case ACTION_OPT_TONECALL: shortcut = APP_SHORTCUT_TONECALL; break;
#ifdef ENABLE_FEAT_F4HWN_APRS
        case ACTION_OPT_APRS:     shortcut = APP_SHORTCUT_APRS;     break;
#endif
#ifdef ENABLE_FEAT_K10_GPS
        case ACTION_OPT_GPS_INFO: shortcut = APP_SHORTCUT_GPSINFO;  break;
#endif
#ifdef ENABLE_FEAT_F4HWN_RXTX_LOG
        case ACTION_OPT_RXTX_LOG: shortcut = APP_SHORTCUT_RFLOG;    break;
#endif
        default:                  return true;
    }
    return APP_OverlayShortcutInstalled(shortcut);
#endif

    return true;
}

void ACTION_Power(void)
{
    if (++gTxVfo->OUTPUT_POWER > OUTPUT_POWER_HIGH)
        gTxVfo->OUTPUT_POWER = OUTPUT_POWER_LOW1;

    gRequestSaveChannel = 1;

    gRequestDisplayScreen = gScreenToDisplay;

#ifdef ENABLE_VOICE
    gAnotherVoiceID   = VOICE_ID_POWER;
#endif

}

void ACTION_Monitor(void)
{
    if (!gMonitor) { // enable the monitor
        RADIO_SelectVfos();
        gScheduleDualWatch       = false;
        gDualWatchCountdown_10ms = 0;
#ifdef ENABLE_NOAA
        if (IS_NOAA_CHANNEL(gRxVfo->CHANNEL_SAVE) && gIsNoaaMode)
            gNoaaChannel = gRxVfo->CHANNEL_SAVE - NOAA_CHANNEL_FIRST;
#endif
        gMonitor = true;
        RADIO_SetupRegisters(true);
        APP_StartListening(FUNCTION_MONITOR);
        return;
    }

    gMonitor = false;

    if (gScanStateDir != SCAN_OFF) {
        gScanPauseDelayIn_10ms = scan_pause_delay_in_1_10ms;
        gScheduleScanListen    = false;
        gScanPauseMode         = true;
    }

#ifdef ENABLE_NOAA
    if (gEeprom.DUAL_WATCH == DUAL_WATCH_OFF && gIsNoaaMode) {
        gNOAA_Countdown_10ms = NOAA_countdown_10ms;
        gScheduleNOAA        = false;
    }
#endif

    RADIO_SetupRegisters(true);

#ifdef ENABLE_FMRADIO_EMBEDDED
    if (gFmRadioMode) {
        FM_Start();
        gRequestDisplayScreen = DISPLAY_FM;
    }
    else
#endif
        gRequestDisplayScreen = gScreenToDisplay;
}

#ifndef ENABLE_RAIL_SLIM_MENU
void ACTION_Scan(bool bRestart)
{
    (void)bRestart;

    if (SCANNER_IsScanning()) {
        return;
    }

    // not scanning
    gMonitor = false;

#ifndef ENABLE_RAIL_SLIM_MENU
#ifdef ENABLE_DTMF_CALLING
    DTMF_clear_RX();
#endif
    gDTMF_RX_live_timeout = 0;
    DTMF_clear_input_box_memory();
#endif

    RADIO_SelectVfos();

#ifdef ENABLE_NOAA
    if (IS_NOAA_CHANNEL(gRxVfo->CHANNEL_SAVE)) {
        return;
    }
#endif

    GUI_SelectNextDisplay(DISPLAY_MAIN);

    if (gScanStateDir != SCAN_OFF) {
        // already scanning

        if (!IS_MR_CHANNEL(gNextMrChannel)) {
            CHFRSCANNER_Stop();
#ifdef ENABLE_VOICE
            gAnotherVoiceID = VOICE_ID_SCANNING_STOP;
#endif
            return;
        }

        // channel mode. Keep scanning but toggle between scan lists
        RADIO_NextValidList(1);
        UI_MAIN_NotifyScanListChanged();

        #ifdef ENABLE_FEAT_F4HWN_RESUME_STATE
            SETTINGS_WriteCurrentState();
        #endif

        // jump to the next channel
        CHFRSCANNER_ManualResume(gScanStateDir);
    } else {
        #ifdef ENABLE_FEAT_F4HWN_RESUME_STATE
        if(gScanRangeStart == 0) // No ScanRange
        {
            gEeprom.CURRENT_STATE = 1;
        }
        else // ScanRange
        {
            gEeprom.CURRENT_STATE = 2;
        }
        SETTINGS_WriteCurrentState();
        #endif
        // start scanning
        CHFRSCANNER_Start(true, SCAN_FWD);

#ifdef ENABLE_VOICE
        AUDIO_SetVoiceID(0, VOICE_ID_SCANNING_BEGIN);
        AUDIO_PlaySingleVoice(true);
#endif

        // clear the other vfo's rssi level (to hide the antenna symbol)
        gVFO_RSSI_bar_level[(gEeprom.RX_VFO + 1) & 1U] = 0;

        // let the user see DW is not active
        gDualWatchActive = false;
    }

    gUpdateStatus = true;
}
#endif


void ACTION_SwitchDemodul(void)
{
    gRequestSaveChannel = 1;

    gTxVfo->Modulation++;

    if(gTxVfo->Modulation == MODULATION_UKNOWN)
        gTxVfo->Modulation = MODULATION_FM;
}


#ifdef ENABLE_FMRADIO_EMBEDDED
inline static bool ACTION_IsBlockedInFM(uint8_t action)
{
    switch (action) {
        case ACTION_OPT_POWER:
        case ACTION_OPT_MONITOR:
        case ACTION_OPT_A_B:
        case ACTION_OPT_VFO_MR:
        case ACTION_OPT_SWITCH_DEMODUL:
#ifdef ENABLE_VOX
        case ACTION_OPT_VOX:
#endif
#ifdef ENABLE_FEAT_F4HWN
        case ACTION_OPT_RXMODE:
        case ACTION_OPT_MAINONLY:
        case ACTION_OPT_WN:
    #ifdef ENABLE_FEAT_F4HWN_AUDIO
        case ACTION_OPT_RXA:
    #endif
    #ifdef ENABLE_FEAT_F4HWN_RESCUE_OPS
        case ACTION_OPT_POWER_HIGH:
        case ACTION_OPT_REMOVE_OFFSET:
    #endif
#endif
#if defined(ENABLE_FEAT_F4HWN_BEAM) || defined(ENABLE_FEAT_F4HWN_OVERLAY_APPS)
        case ACTION_OPT_BEAM:
#endif
#if defined(ENABLE_FEAT_F4HWN_FOXHUNT) || defined(ENABLE_FEAT_F4HWN_OVERLAY_APPS)
        case ACTION_OPT_FOXHUNT:
#endif
#if defined(ENABLE_FEAT_F4HWN_BEACON) || defined(ENABLE_FEAT_F4HWN_OVERLAY_APPS)
        case ACTION_OPT_BEACON:
#endif
#if defined(ENABLE_FEAT_F4HWN_APRS) && defined(ENABLE_FEAT_F4HWN_OVERLAY_APPS)
        case ACTION_OPT_APRS:
#endif
            return true;

        default:
            return false;
    }
}
#endif

static void ACTION_Execute(uint8_t action)
{
    if (!ACTION_IsAvailable(action)) {
        gBeepToPlay = BEEP_500HZ_60MS_DOUBLE_BEEP_OPTIONAL;
        return;
    }

#ifdef ENABLE_FMRADIO_EMBEDDED
    if (gFmRadioMode && ACTION_IsBlockedInFM(action)) {
        gBeepToPlay = BEEP_500HZ_60MS_DOUBLE_BEEP_OPTIONAL;
        return;
    }
#endif

    gBeepToPlay = BEEP_1KHZ_60MS_OPTIONAL;
    action_opt_table[action]();
}

#ifdef ENABLE_FEAT_F4HWN_ACTION_PICKER
uint8_t gActionPickerKey;
uint8_t gActionPickerSelection[2] = {1, 1};
uint8_t gActionPickerTimeout_500ms;

bool ACTION_PickerProcessKey(KEY_Code_t key, bool isPressed, bool isHeld)
{
    if (gActionPickerKey == 0)
        return false;
    if (isPressed)
        gActionPickerTimeout_500ms = ACTION_PICKER_TIMEOUT_500MS;
    uint8_t *selection = &gActionPickerSelection[gActionPickerKey - 1];

    switch (key) {
        case KEY_UP:
        case KEY_DOWN:
            if (isPressed && !isHeld) {
#ifdef ENABLE_RAIL_SLIM_MENU
                do {
                    if (key == KEY_UP) {
                        if (--*selection == 0)
                            *selection = SIDEFUNCTION_COUNT - 1;
                    }
                    else if (++*selection >= SIDEFUNCTION_COUNT) {
                        *selection = 1;
                    }
                } while (!ACTION_IsAvailable(*selection));
#else
                if (key == KEY_UP) {
                    if (--*selection == 0)
                        *selection = SIDEFUNCTION_COUNT - 1;
                }
                else if (++*selection >= SIDEFUNCTION_COUNT) {
                    *selection = 1;
                }
#endif

                gBeepToPlay = BEEP_1KHZ_60MS_OPTIONAL;
                gUpdateDisplay = true;
            }
            return true;

        case KEY_MENU:
            if (!isPressed && !isHeld) {
                const uint8_t action = *selection;
                gActionPickerKey = 0;
                gUpdateDisplay = true;
                ACTION_Execute(action);
            }
            return true;

        case KEY_EXIT:
        case KEY_F:
            if (!isPressed) {
                gActionPickerKey = 0;
                gUpdateDisplay = true;
            }
            return true;

        case KEY_PTT:
            gActionPickerKey = 0;
            gUpdateDisplay = true;
            return false;

        default:
            return true;
    }
}
#endif

void ACTION_Handle(KEY_Code_t Key, bool bKeyPressed, bool bKeyHeld)
{
    HideFKeyIcon();

#ifndef ENABLE_RAIL_SLIM_MENU
    if (gScreenToDisplay == DISPLAY_MAIN && gDTMF_InputMode){
         // entering DTMF code

        gPttWasReleased = true;

        if (Key != KEY_SIDE1 || bKeyHeld || !bKeyPressed){
            return;
        }

        // side1 btn pressed

        gBeepToPlay = BEEP_1KHZ_60MS_OPTIONAL;
        gRequestDisplayScreen = DISPLAY_MAIN;

        if (gDTMF_InputBox_Index <= 0) {
            // turn off DTMF input box if no codes left
            gDTMF_InputMode = false;
            return;
        }

        // DTMF codes are in the input box
        gDTMF_InputBox[--gDTMF_InputBox_Index] = '-'; // delete one code

#ifdef ENABLE_VOICE
        gAnotherVoiceID   = VOICE_ID_CANCEL;
#endif
        return;
    }
#endif

    enum ACTION_OPT_t func = ACTION_OPT_NONE;
    switch(Key) {
        case KEY_SIDE1:
            if (bKeyHeld)
                func = gEeprom.KEY_1_LONG_PRESS_ACTION;
            else
                func = gEeprom.KEY_1_SHORT_PRESS_ACTION;
            break;
        case KEY_SIDE2:
            if (bKeyHeld)
                func = gEeprom.KEY_2_LONG_PRESS_ACTION;
            else
                func = gEeprom.KEY_2_SHORT_PRESS_ACTION;
            break;
        case KEY_K10_SIDE3:     // UV-K10 Pro blue side key
            if (bKeyHeld)
                func = gK10Key3LongAction;
            else
                func = gK10Key3ShortAction;
            break;
        case KEY_MENU:
            if (bKeyHeld)
                func = gEeprom.KEY_M_LONG_PRESS_ACTION;
            break;
        // UV-K10 Pro dedicated keys: short and long presses share the same action.
        case KEY_K10_AB:
            func = ACTION_OPT_A_B;
            break;
        case KEY_K10_VM:
            func = ACTION_OPT_VFO_MR;
            break;
        case KEY_K10_BAND:
            func = bKeyHeld ? gK10BandLongAction : gK10BandShortAction;
            break;
        default:
            break;
    }

    if (bKeyHeld != bKeyPressed) { // button pushed or released after hold 
                                   // (!bKeyHeld && bKeyPressed) or (bKeyHeld && !bKeyPressed)
        return;
    }

    // held or released after short press
    ACTION_Execute(func);
}

#ifdef ENABLE_FEAT_F4HWN_OVERLAY_APPS
/* Open the overlay app holding a shortcut; double beep when none is installed. */
static void ACTION_LaunchApp(uint8_t shortcut)
{
    const uint8_t rc = APP_LaunchOverlayShortcut(shortcut);
    if (rc != APP_OK && rc != APP_CHAIN_ABORTED)
        gBeepToPlay = BEEP_500HZ_60MS_DOUBLE_BEEP_OPTIONAL;
}
#endif

#if defined(ENABLE_FEAT_F4HWN_OVERLAY_APPS) && !defined(ENABLE_FEAT_F4HWN_BEAM)
static void ACTION_Beam(void)
{
    ACTION_LaunchApp(APP_SHORTCUT_BEAM);
}
#endif

#ifdef ENABLE_FEAT_F4HWN_OVERLAY_APPS
static void ACTION_ToneCall(void)
{
    ACTION_LaunchApp(APP_SHORTCUT_TONECALL);
}

#ifdef ENABLE_FEAT_K10_GPS
/* GPS INFO: the GPS Info app (satellites, position, local time). */
static void ACTION_GpsInfo(void)
{
    ACTION_LaunchApp(APP_SHORTCUT_GPSINFO);
}
#endif

#ifdef ENABLE_FEAT_F4HWN_RXTX_LOG
/* RF LOG: the RF Log app, which shows the log whatever the RfLog setting. */
static void ACTION_RxTxLog(void)
{
    ACTION_LaunchApp(APP_SHORTCUT_RFLOG);
}
#endif
#endif

#if defined(ENABLE_SPECTRUM) || defined(ENABLE_FEAT_F4HWN_OVERLAY_APPS)
void ACTION_Spectrum(void)
{
#ifdef ENABLE_SPECTRUM
    APP_RunSpectrum();
    GUI_SelectNextDisplay(DISPLAY_MAIN);
#else
    ACTION_LaunchApp(APP_SHORTCUT_SPECTRUM);
#endif
}
#endif

#if defined(ENABLE_FEAT_F4HWN_FOXHUNT) || defined(ENABLE_FEAT_F4HWN_OVERLAY_APPS)
void ACTION_FoxHunt(void)
{
#ifdef ENABLE_FEAT_F4HWN_FOXHUNT
    APP_RunFoxHunt();
    GUI_SelectNextDisplay(DISPLAY_MAIN);
#else
    ACTION_LaunchApp(APP_SHORTCUT_FOXHUNT);
#endif
}
#endif

#if defined(ENABLE_FEAT_F4HWN_BEACON) || defined(ENABLE_FEAT_F4HWN_OVERLAY_APPS)
void ACTION_Beacon(void)
{
#ifdef ENABLE_FEAT_F4HWN_BEACON
    APP_RunBeacon();
    GUI_SelectNextDisplay(DISPLAY_MAIN);
#else
    ACTION_LaunchApp(APP_SHORTCUT_BEACON);
#endif
}
#endif

#if defined(ENABLE_FEAT_F4HWN_APRS) && defined(ENABLE_FEAT_F4HWN_OVERLAY_APPS)
void ACTION_Aprs(void)
{
    ACTION_LaunchApp(APP_SHORTCUT_APRS);   /* the APRS app, on APRS RX */
}
#endif


void ACTION_Band(void)
{
    MAIN_K10_NextBand();
}

#if defined(ENABLE_FEAT_F4HWN_LBJ) && defined(ENABLE_FEAT_F4HWN_TDCS)
/* MSGBOX: one key, the two decode windows.  The window on screen decides the
 * next one, so pressing again walks LBJ -> TDCS -> LBJ. */
void ACTION_Msg(void)
{
    if (gCurrentFunction == FUNCTION_TRANSMIT) {
        gBeepToPlay = BEEP_500HZ_60MS_DOUBLE_BEEP_OPTIONAL;
        return;
    }

    if (LBJ_PopupActive()) {
        if (TDCS_OpenPopup()) {
            LBJ_ClosePopup();
            GUI_SelectNextDisplay(DISPLAY_MAIN);
            gBeepToPlay = BEEP_NONE;
        } else {
            gBeepToPlay = BEEP_500HZ_60MS_DOUBLE_BEEP_OPTIONAL;
        }
        return;
    }

    if (TDCS_PopupActive()) {
        if (LBJ_OpenPopup()) {
            TDCS_ClosePopup();
            GUI_SelectNextDisplay(DISPLAY_MAIN);
            gBeepToPlay = BEEP_NONE;
        } else {
            gBeepToPlay = BEEP_500HZ_60MS_DOUBLE_BEEP_OPTIONAL;
        }
        return;
    }

    if (LBJ_OpenPopup() || TDCS_OpenPopup()) {
        GUI_SelectNextDisplay(DISPLAY_MAIN);
        gBeepToPlay = BEEP_NONE;
    } else {
        gBeepToPlay = BEEP_500HZ_60MS_DOUBLE_BEEP_OPTIONAL;
    }
}

bool ACTION_IsMsgKey(KEY_Code_t Key, bool bKeyPressed, bool bKeyHeld)
{
    (void)bKeyPressed;

    enum ACTION_OPT_t func = ACTION_OPT_NONE;

    switch (Key) {
        case KEY_SIDE1:
            func = bKeyHeld ? gEeprom.KEY_1_LONG_PRESS_ACTION
                            : gEeprom.KEY_1_SHORT_PRESS_ACTION;
            break;
        case KEY_SIDE2:
            func = bKeyHeld ? gEeprom.KEY_2_LONG_PRESS_ACTION
                            : gEeprom.KEY_2_SHORT_PRESS_ACTION;
            break;
        case KEY_K10_SIDE3:
            func = bKeyHeld ? gK10Key3LongAction : gK10Key3ShortAction;
            break;
        case KEY_K10_BAND:
            func = bKeyHeld ? gK10BandLongAction : gK10BandShortAction;
            break;
        case KEY_MENU:
            if (bKeyHeld)
                func = gEeprom.KEY_M_LONG_PRESS_ACTION;
            break;
        default:
            break;
    }

    return func == ACTION_OPT_MSG;
}
#endif

#ifdef ENABLE_FMRADIO
void ACTION_FM(void)
{
    if (gCurrentFunction != FUNCTION_TRANSMIT && gCurrentFunction != FUNCTION_MONITOR)
    {
        gInputBoxIndex = 0;

        if (gFmRadioMode) {
            FM_TurnOff();
            gFlagReconfigureVfos  = true;
            gRequestDisplayScreen = DISPLAY_MAIN;

#ifdef ENABLE_VOX
            gVoxResumeCountdown = 80;
#endif
            return;
        }

        // Do not start broadcast FM while a VFO reception is already active.
        // Keeping this check after the block above ensures EXIT can still
        // turn FM off if the UI ever reaches DISPLAY_MAIN with FM mode active.
        if (FUNCTION_IsRx()) {
            gBeepToPlay = BEEP_500HZ_60MS_DOUBLE_BEEP_OPTIONAL;
            return;
        }

        gMonitor = false;

        if (gScanStateDir != SCAN_OFF) {
            // Stop the channel/frequency scan before switching to the FM radio.
            gScanKeepResult = false;
            CHFRSCANNER_Stop();
        }

        RADIO_SelectVfos();
        RADIO_SetupRegisters(true);

        FM_Start();

        gRequestDisplayScreen = DISPLAY_FM;
    }
}

#endif


#ifdef ENABLE_TX1750
static void ACTION_1750(void)
{
    if(gEeprom.KEY_LOCK && (gSetting_set_lck & SET_LCK_PTT))
        return;

    gTx1750Active = true;
    gInputBoxIndex = 0;
    gFlagPrepareTX = true;

    if (gScreenToDisplay != DISPLAY_MENU)     // 1of11 .. don't close the menu
        gRequestDisplayScreen = DISPLAY_MAIN;
}
#endif

#ifdef ENABLE_VOX
void ACTION_Vox(void)
{
    const bool enable = !gEeprom.VOX_SWITCH;
    const bool stopVoxTx = !enable && gVOX_NoiseDetected &&
        gCurrentFunction == FUNCTION_TRANSMIT && !gPttIsPressed;

    gEeprom.VOX_SWITCH = enable;

    g_VOX_Lost = false;
    gVOX_NoiseDetected = false;
    gVoxPauseCountdown = 0;
    gVoxStopCountdown_10ms = 0;
    gVoxResumeCountdown = enable ? 80 : 0;

    if (!enable) {
        BK4819_DisableVox();

        if (stopVoxTx) {
            APP_HandleEndTransmission();
            gUpdateDisplay = true;
        }
    }

    gRequestSaveSettings = true;
    gFlagReconfigureVfos = true;
    gUpdateStatus        = true;

    #ifdef ENABLE_VOICE
        gAnotherVoiceID  = VOICE_ID_VOX;
    #endif
}
#endif

#ifdef ENABLE_FEAT_F4HWN
void ACTION_Update(void)
{
    gDW                  = gEeprom.DUAL_WATCH;
    gCB                  = gEeprom.CROSS_BAND_RX_TX;
    gSaveRxMode          = true;
    gFlagReconfigureVfos = true;
    gUpdateStatus        = true;
    SETTINGS_SaveSettings();
}

#ifdef ENABLE_FEAT_F4HWN_FULL_WATCH
uint8_t ACTION_GetRxMode(void)
{
    if (gEeprom.DUAL_WATCH == DUAL_WATCH_FULL)
        return gEeprom.CROSS_BAND_RX_TX == CROSS_BAND_OFF ? 4 : 5;

    return (gEeprom.DUAL_WATCH != DUAL_WATCH_OFF) +
           (gEeprom.CROSS_BAND_RX_TX != CROSS_BAND_OFF) * 2;
}

void ACTION_SetRxMode(uint8_t mode)
{
    const uint8_t selected = gEeprom.TX_VFO + 1u;
    bool crossBand;
    if (mode >= 4)
    {
        gEeprom.DUAL_WATCH = DUAL_WATCH_FULL;
        crossBand = mode == 5;
    }
    else
    {
        gEeprom.DUAL_WATCH = selected * (mode & 1);
        crossBand = (mode & 2) != 0;
    }
    gEeprom.CROSS_BAND_RX_TX = crossBand ? selected : CROSS_BAND_OFF;
}
#endif

void ACTION_RxMode(void)
{
#ifdef ENABLE_RAIL_SLIM_MENU
    if (gEeprom.DUAL_WATCH != DUAL_WATCH_OFF ||
        gEeprom.CROSS_BAND_RX_TX != CROSS_BAND_OFF) {
        gEeprom.DUAL_WATCH = DUAL_WATCH_OFF;
        gEeprom.CROSS_BAND_RX_TX = CROSS_BAND_OFF;
    } else {
        gEeprom.DUAL_WATCH = gEeprom.TX_VFO + 1;
        gEeprom.CROSS_BAND_RX_TX = gEeprom.TX_VFO + 1;
    }
#elif defined(ENABLE_FEAT_F4HWN_FULL_WATCH)
    uint8_t mode = ACTION_GetRxMode() + 1;
    ACTION_SetRxMode(mode < 6 ? mode : 0);
#else
    static bool cycle = 0;

    if (cycle) {
        gEeprom.CROSS_BAND_RX_TX = !gEeprom.CROSS_BAND_RX_TX;
    } else {
        gEeprom.DUAL_WATCH = !gEeprom.DUAL_WATCH;
    }

    cycle = !cycle;
#endif

    ACTION_Update();
}

void ACTION_MainOnly(void)
{
#ifdef ENABLE_RAIL_SLIM_MENU
    if (gEeprom.DUAL_WATCH == DUAL_WATCH_OFF &&
        gEeprom.CROSS_BAND_RX_TX == CROSS_BAND_OFF) {
        gEeprom.DUAL_WATCH = gEeprom.TX_VFO + 1;
        gEeprom.CROSS_BAND_RX_TX = gEeprom.TX_VFO + 1;
    } else {
        gEeprom.DUAL_WATCH = DUAL_WATCH_OFF;
        gEeprom.CROSS_BAND_RX_TX = CROSS_BAND_OFF;
    }
#else
    static bool cycle = 0;
    static uint8_t dw = 0;
    static uint8_t cb = 0;

    if (cycle) {
        gEeprom.DUAL_WATCH = dw;
        gEeprom.CROSS_BAND_RX_TX = cb;
    } else {
        dw = gEeprom.DUAL_WATCH;
        cb = gEeprom.CROSS_BAND_RX_TX;

        gEeprom.DUAL_WATCH = 0;
        gEeprom.CROSS_BAND_RX_TX = 0;
    }

    cycle = !cycle;
#endif
    ACTION_Update();
}

#ifdef ENABLE_FEAT_F4HWN_AUDIO
void ACTION_RxA(void)
{
    if(gRxVfo->Modulation == MODULATION_AM)
        gSetting_set_audio_am = (gSetting_set_audio_am + 1) % 3;
    else if (gRxVfo->Modulation == MODULATION_FM)
        gSetting_set_audio_fm = (gSetting_set_audio_fm + 1) % 5;

    RADIO_SetModulation(gRxVfo->Modulation);
}
#endif

#ifndef ENABLE_RAIL_SLIM_MENU
void ACTION_Ptt(void)
{
    gSetting_set_ptt_session = !gSetting_set_ptt_session;

    ACTION_Update();
}
#endif

void ACTION_Wn(void)
{
    RX_StopSamplers();

    const bool isRx = FUNCTION_IsRx();
    VFO_Info_t *pVfo = isRx ? gRxVfo : gTxVfo;

    pVfo->CHANNEL_BANDWIDTH = !pVfo->CHANNEL_BANDWIDTH;

    if (pVfo->Modulation == MODULATION_AM)
    {
        BK4819_SetFilterBandwidth(RADIO_GetAMFilterBandwidth(pVfo), true);
        return;
    }

    uint8_t bw = pVfo->CHANNEL_BANDWIDTH;

    #ifdef ENABLE_FEAT_F4HWN_NARROWER
        if (isRx && bw == BANDWIDTH_NARROW && gSetting_set_nfm == 1)
        {
            bw++; 
        }
    #endif

    BK4819_SetFilterBandwidth(bw, false);
}

void ACTION_BackLight(void)
{
    if(gBackLight)
    {
        gEeprom.BACKLIGHT_TIME = gBacklightTimeOriginal;
    }
    gBackLight = false;
    BACKLIGHT_TurnOn();
}

void ACTION_BackLightOnDemand(void)
{
    if(gBackLight == false)
    {
        gBacklightTimeOriginal = gEeprom.BACKLIGHT_TIME;
        gEeprom.BACKLIGHT_TIME = 61;
        gBackLight = true;
    }
    else
    {
        /* Instead of turning off, restore the normal backlight strategy. */
        ACTION_BackLight();
    }

    BACKLIGHT_TurnOn();
}

void ACTION_Mute(void)
{
    // Toggle mute state
    gMute = !gMute;

    // Update the registers
    #ifdef ENABLE_FMRADIO_EMBEDDED
        BK1080_WriteRegister(BK1080_REG_05_SYSTEM_CONFIGURATION2, gMute ? 0x0A10 : 0x0A1F);
    #endif
    gEeprom.VOLUME_GAIN = gMute ? 0 : gEeprom.VOLUME_GAIN_BACKUP;
    BK4819_SetRxAudioGain();

    gUpdateStatus = true;
}

#ifdef ENABLE_FEAT_F4HWN_RESCUE_OPS
void ACTION_ToggleVfoSetting(bool *setting) {
    *setting = !(*setting);
    gVfoConfigureMode = VFO_CONFIGURE_RELOAD;
}

void ACTION_Power_High(void)
{
    ACTION_ToggleVfoSetting(&gPowerHigh);
}

void ACTION_Remove_Offset(void)
{
    ACTION_ToggleVfoSetting(&gRemoveOffset);
}
#endif
#endif
