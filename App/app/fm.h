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

#ifndef APP_FM_H
#define APP_FM_H

#ifdef ENABLE_FMRADIO

#include "driver/keyboard.h"
#include "misc.h"

/* gFM_Channels[] is read and written by the overlay FM app, not by the
 * resident radio any more; SETTINGS_InitEEPROM() still loads it at boot. */
extern uint16_t          gFM_Channels[FM_CHANNELS_MAX];
extern bool              gFmRadioMode;
extern uint8_t           gFmRadioCountdown_500ms;
extern uint16_t          gFM_RestoreCountdown_10ms;

void    FM_TurnOff(void);
int     FM_CheckFrequencyLock(uint16_t Frequency, uint16_t LowerLimit);

void    FM_ProcessKeys(KEY_Code_t Key, bool bKeyPressed, bool bKeyHeld);

void    FM_Start(void);

#endif

#ifndef ENABLE_FMRADIO
/* FM radio not compiled (see ENABLE_FMRADIO in CMakePresets.json). Some
 * resident code still runs "if (gFmRadioMode) ..." outside an #ifdef; a
 * compile-time 0 removes the branch and needs no symbol from fm.c. */
#define gFmRadioMode 0
#endif

#endif
