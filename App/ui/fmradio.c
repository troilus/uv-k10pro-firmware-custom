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

#include "app/fm.h"
#include "driver/st7565.h"
#include "external/printf/printf.h"
#include "misc.h"
#include "settings.h"
#include "ui/fmradio.h"
#include "ui/helper.h"
#include "ui/inputbox.h"
#include "ui/ui.h"

void UI_DisplayFM(void)
{
    char String[16] = {0};

    UI_DisplayClear();

#ifdef ENABLE_FEAT_F4HWN
    UI_DisplayUnlockKeyboard(5);
#endif

    UI_PrintString("FM", 2, 0, 0, 8);

    // Fixed to the Chinese 87.5-108 MHz band (band 0)
    UI_PrintStringSmallNormal("87.5-108M", 1, 0, 6);

    UI_PrintString("VFO", 0, 127, 3, 10);

    if (gInputBoxIndex == 0) {
        sprintf(String, "%3d.%d", gEeprom.FM_FrequencyPlaying / 10, gEeprom.FM_FrequencyPlaying % 10);
    } else {
        const char *ascii = INPUTBOX_GetAscii();
        sprintf(String, "%.3s.%.1s", ascii, ascii + 3);
    }

    UI_DisplayFrequency(String, 36, 1, gInputBoxIndex == 0);  // frequency

    ST7565_BlitFullScreen();
}

#endif
