/* The announcement a decoded report makes - see rx_alert.h.
 *
 * Three groups of three short beeps, the way a pager sounds: the firmware
 * already has that one group as BEEP_880HZ_60MS_TRIPLE_BEEP (880 Hz, 60 ms,
 * 20 ms apart), so the sequencer only has to space three of them out.
 *
 * It cannot play the beep at the moment the frame decodes. AUDIO_PlayBeep()
 * returns immediately while the radio is receiving or monitoring, and it takes
 * the audio path over - the PA4 sampler taps the same signal, so a beep during
 * the burst would feed the decoder the tone instead of the air. The sequencer
 * therefore waits for the squelch to close and the radio to leave RECEIVE, and
 * gives up after ten seconds so a channel that never goes quiet cannot leave
 * an announcement queued forever.
 */
#include "rx_alert.h"

#include "audio.h"
#include "functions.h"
#include "misc.h"
#include "radio.h"
#include "settings.h"

#define ALERT_GROUPS      3u      /* three groups ...                       */
#define ALERT_GAP_TICKS  30u      /* ... 300 ms apart                       */
#define ALERT_WAIT_TICKS 1000u    /* drop it after 10 s of continuous RX    */

static uint8_t  sndGroups;        /* groups left to play, 0 = idle          */
static uint16_t sndGap;           /* 10 ms ticks until the next group       */
static uint16_t sndWait;          /* 10 ms ticks spent waiting for quiet    */

void RX_Alert_Sound(void)
{
    if (sndGroups)
        return;                   /* already queued or playing: one beep per report */

    sndGroups = ALERT_GROUPS;
    sndGap    = 0u;
    sndWait   = 0u;
}

void RX_Alert_Tick(void)
{
    if (!sndGroups)
        return;

    if (++sndWait >= ALERT_WAIT_TICKS) {
        sndGroups = 0u;           /* the channel never went quiet: drop it */
        return;
    }

    /* Still on air, or the radio is in a state where the beep would be
     * refused or would cut into the receive path. Wait. */
    if (g_SquelchLost)
        return;
    if (gCurrentFunction == FUNCTION_RECEIVE ||
        gCurrentFunction == FUNCTION_MONITOR ||
        gCurrentFunction == FUNCTION_TRANSMIT ||
        gCurrentFunction == FUNCTION_POWER_SAVE)
        return;

    if (sndGap) {
        sndGap--;
        return;
    }

    AUDIO_PlayBeep(BEEP_880HZ_60MS_TRIPLE_BEEP);
    sndGroups--;
    sndGap  = ALERT_GAP_TICKS;
    sndWait = 0u;                 /* the next group gets its own budget */
}

bool RX_Alert_Muted(FUNCTION_Type_t function)
{
    if (!gRxVfo)
        return false;

    /* Forced monitor and SQL 0 are the operator's explicit "let me hear it"
     * choices: they override the channel's MUTE item. gMonitor is checked too,
     * because the first call from ACTION_Monitor() happens before
     * FUNCTION_Select() has set it. */
    if (function == FUNCTION_MONITOR || gMonitor)
        return false;
    if (gEeprom.SQUELCH_LEVEL == 0u)
        return false;

    switch (gRxVfo->Modulation) {
#ifdef ENABLE_FEAT_F4HWN_LBJ
        case MODULATION_LBJ:  return gRalMute != 0u;
#endif
#ifdef ENABLE_FEAT_F4HWN_TDCS
        case MODULATION_TDCS: return gRalMute != 0u;
#ifdef ENABLE_FEAT_F4HWN_KLW
        case MODULATION_KLW:  return gEeprom.KLW_MUTE != 0u;
#endif
#endif
#ifdef ENABLE_FEAT_F4HWN_TCC
        case MODULATION_TCC:  return gEeprom.TCC_MUTE != 0u;
#endif
        default:              return false;
    }
}
