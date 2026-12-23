/* Copyright 2023 Dual Tachyon
 * https://github.com/DualTachyon
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifdef ENABLE_FMRADIO

#include "app/action.h"
#include "app/fm.h"
#include "app/generic.h"
#include "audio.h"
#include "driver/backlight.h"
#include "driver/bk1080.h"
#include "driver/bk4819.h"
#include "functions.h"
#include "misc.h"
#include "settings.h"
#include "ui/inputbox.h"
#include "ui/ui.h"

/* Resident broadcast FM: listen only.
 *
 * Enter/exit, direct frequency entry, step tuning, the backlight keys and the
 * long MENU press are all that is left. Scanning, the 48-channel memory, MR
 * mode and the band switch are gone.
 *
 * gFM_Channels[] and SETTINGS_SaveFM() have to stay: the overlay FM app reads
 * the array through A->fm_channels and saves through A->fm_commit.
 * The band is fixed to the Chinese 87.5-108 MHz one (band 0); see
 * SETTINGS_InitEEPROM() in settings.c.
 */

#define FM_BAND_FIXED 0u

uint16_t          gFM_Channels[FM_CHANNELS_MAX];
bool              gFmRadioMode;
uint8_t           gFmRadioCountdown_500ms;
uint16_t          gFM_RestoreCountdown_10ms;


const uint8_t BUTTON_STATE_PRESSED = 1 << 0;
const uint8_t BUTTON_STATE_HELD = 1 << 1;

const uint8_t BUTTON_EVENT_PRESSED = BUTTON_STATE_PRESSED;
const uint8_t BUTTON_EVENT_HELD = BUTTON_STATE_PRESSED | BUTTON_STATE_HELD;
const uint8_t BUTTON_EVENT_SHORT =  0;
const uint8_t BUTTON_EVENT_LONG =  BUTTON_STATE_HELD;


static void Key_FUNC(KEY_Code_t Key, uint8_t state);

static void FM_ApplyFrequency(uint16_t Frequency)
{
    const uint16_t FreqLoLimit = BK1080_GetFreqLoLimit(FM_BAND_FIXED);
    const uint16_t FreqHiLimit = BK1080_GetFreqHiLimit(FM_BAND_FIXED);

    if (Frequency < FreqLoLimit)
        Frequency = FreqHiLimit;
    else if (Frequency > FreqHiLimit)
        Frequency = FreqLoLimit;

    gEeprom.FM_SelectedFrequency = Frequency;
    gEeprom.FM_FrequencyPlaying  = Frequency;
    gEeprom.FM_Band              = FM_BAND_FIXED;

    BK1080_SetFrequency(Frequency, FM_BAND_FIXED);

    gRequestSaveFM = true;
}

void FM_TurnOff(void)
{
    gFmRadioMode              = false;
    gFM_RestoreCountdown_10ms = 0;

    AUDIO_AudioPathOff();
    gEnableSpeaker = false;

    BK1080_Init0();

    // Enable relevant LNA based on VFO frequency
    BK4819_PickRXFilterPathBasedOnFrequency(gRxVfo->freq_config_RX.Frequency);


    gUpdateStatus  = true;

    #ifdef ENABLE_FEAT_F4HWN_RESUME_STATE
        gEeprom.CURRENT_STATE = 0;
        SETTINGS_WriteCurrentState();
    #endif
}

int FM_CheckFrequencyLock(uint16_t Frequency, uint16_t LowerLimit)
{
    const uint16_t Test2     = BK1080_ReadRegister(BK1080_REG_07);
    const uint16_t Deviation = BK1080_REG_07_GET_FREQD(Test2);

    // Helper macro to update globals and return
    #define RETURN(val) \
        do { \
            BK1080_FrequencyDeviation = Deviation; \
            BK1080_BaseFrequency      = Frequency; \
            return (val); \
        } while (0)

    if (BK1080_REG_07_GET_SNR(Test2) <= 2)
        RETURN(-1);

    const uint16_t Status = BK1080_ReadRegister(BK1080_REG_10);
    if ((Status & BK1080_REG_10_MASK_AFCRL) != BK1080_REG_10_AFCRL_NOT_RAILED ||
        BK1080_REG_10_GET_RSSI(Status) < 10)
        RETURN(-1);

    if (Deviation >= 280 && Deviation <= 3815)
        RETURN(-1);

    // Scanning upward: previous deviation was negative (bit 11 set) or near zero
    if (Frequency > LowerLimit && (Frequency - BK1080_BaseFrequency) == 1) {
        if (BK1080_FrequencyDeviation & 0x800 || BK1080_FrequencyDeviation < 20)
            RETURN(-1);
    }

    // Scanning downward: previous deviation was positive or saturated high
    if (Frequency >= LowerLimit && (BK1080_BaseFrequency - Frequency) == 1) {
        if ((BK1080_FrequencyDeviation & 0x800) == 0 || BK1080_FrequencyDeviation > 4075)
            RETURN(-1);
    }

    #undef RETURN

    BK1080_FrequencyDeviation = Deviation;
    BK1080_BaseFrequency      = Frequency;
    return 0;
}

static void Key_DIGITS(KEY_Code_t Key, uint8_t state)
{
    if (state != BUTTON_EVENT_SHORT || gWasFKeyPressed) {
        Key_FUNC(Key, state);
        return;
    }

    INPUTBOX_Append(Key);
    gKeyInputCountdown = key_input_timeout_500ms;

    gRequestDisplayScreen = DISPLAY_FM;

    if (gInputBoxIndex == 1) {
        if (gInputBox[0] > 1) {
            gInputBox[1] = gInputBox[0];
            gInputBox[0] = 0;
            gInputBoxIndex = 2;
        }
    }
    else if (gInputBoxIndex > 3) {
        uint32_t Frequency;

        gInputBoxIndex = 0;
        gKeyInputCountdown = 1;

        Frequency = StrToUL(INPUTBOX_GetAscii());

        if (Frequency < BK1080_GetFreqLoLimit(FM_BAND_FIXED) || BK1080_GetFreqHiLimit(FM_BAND_FIXED) < Frequency) {
            gRequestDisplayScreen = DISPLAY_FM;
            return;
        }

        FM_ApplyFrequency((uint16_t)Frequency);

#ifdef ENABLE_VOICE
        gAnotherVoiceID = (VOICE_ID_t)Key;
#endif
    }
}

static void Key_FUNC(KEY_Code_t Key, uint8_t state)
{
    if (state != BUTTON_EVENT_SHORT && state != BUTTON_EVENT_HELD)
        return;

    HideFKeyIcon();
    gRequestDisplayScreen = DISPLAY_FM;

    switch (Key) {
        case KEY_8:
            ACTION_BackLightOnDemand();
            break;

        case KEY_9:
            ACTION_BackLight();
            break;

        default:
            break;
    }
}

static void Key_EXIT(uint8_t state)
{
    if (gInputBoxIndex) {
        if (state != BUTTON_EVENT_SHORT)
            return;

        gInputBox[--gInputBoxIndex] = 10;
        gKeyInputCountdown = key_input_timeout_500ms;

        if (gInputBoxIndex) {
            if (gInputBoxIndex != 1) {
                gRequestDisplayScreen = DISPLAY_FM;
                return;
            }

            if (gInputBox[0] != 0) {
                gRequestDisplayScreen = DISPLAY_FM;
                return;
            }
        }
        gInputBoxIndex = 0;

#ifdef ENABLE_VOICE
        gAnotherVoiceID = VOICE_ID_CANCEL;
#endif
        gRequestDisplayScreen = DISPLAY_FM;
        return;
    }

    if (state != BUTTON_EVENT_PRESSED)
        return;

#ifdef ENABLE_VOICE
    gAnotherVoiceID = VOICE_ID_CANCEL;
#endif
    ACTION_FM();
}

static void Key_MENU(uint8_t state)
{
    if (state == BUTTON_EVENT_HELD) {
        ACTION_Handle(KEY_MENU, true, true);
        return;
    }

    if (state != BUTTON_EVENT_SHORT)
        return;

    HideFKeyIcon();

    // No scan and no channel memory any more, so a short press only drops
    // whatever was typed.
    if (gInputBoxIndex) {
        gInputBoxIndex        = 0;
        gKeyInputCountdown    = 1;
        gRequestDisplayScreen = DISPLAY_FM;
    }
}

static void Key_UP_DOWN(uint8_t state, int8_t Step)
{
    HideFKeyIcon();

    if (state == BUTTON_EVENT_PRESSED) {
        if (gInputBoxIndex)
            return;
    } else if (gInputBoxIndex || state != BUTTON_EVENT_HELD) {
        return;
    }

    Step = -Step;  // fixed UV-K1 LEFT/RIGHT navigation

    FM_ApplyFrequency(gEeprom.FM_SelectedFrequency + Step);

    gRequestDisplayScreen = DISPLAY_FM;
}

void FM_ProcessKeys(KEY_Code_t Key, bool bKeyPressed, bool bKeyHeld)
{
    uint8_t state = bKeyPressed + 2 * bKeyHeld;

    switch (Key) {
        case KEY_0...KEY_9:
            Key_DIGITS(Key, state);
            break;
        case KEY_MENU:
            Key_MENU(state);
            break;
        case KEY_UP:
        case KEY_DOWN:
            Key_UP_DOWN(state, Key == KEY_UP ? 1 : -1);
            break;
        case KEY_EXIT:
            Key_EXIT(state);
            break;
        case KEY_F:
            GENERIC_Key_F(bKeyPressed, bKeyHeld);
            break;
        case KEY_PTT:
            GENERIC_Key_PTT(bKeyPressed);
            break;
        default:
            break;
    }
}

void FM_Start(void)
{
    gDualWatchActive          = false;
    gFmRadioMode              = true;
    gFM_RestoreCountdown_10ms = 0;
    gEeprom.FM_Band           = FM_BAND_FIXED;

    BK1080_Init(gEeprom.FM_FrequencyPlaying, FM_BAND_FIXED);
    // Disable UHF LNA, enable VHF LNA
    BK4819_PickRXFilterPathBasedOnFrequency(10320000); // 103.2 MHz < 280 MHz

    BACKLIGHT_TurnOn();
    AUDIO_AudioPathOn();
    gEnableSpeaker = true;

    gUpdateStatus        = true;

    #ifdef ENABLE_FEAT_F4HWN_RESUME_STATE
        gEeprom.CURRENT_STATE = 3;
        SETTINGS_WriteCurrentState();
    #endif
}

#endif
