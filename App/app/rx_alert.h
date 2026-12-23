/* The announcement a decoded report makes - see rx_alert.c.
 *
 * The LBJ, TDCS and KLW decode windows each have an ALT item (OFF / LED /
 * SOUND / S+LED) and a MUTE item. The LED half is the blink the window has
 * always made; the sound half is a pager-style three-by-three beep. MUTE keeps
 * the speaker shut while the channel is receiving, without touching the decode
 * or the announcement.
 */
#ifndef APP_RX_ALERT_H
#define APP_RX_ALERT_H

#include <stdbool.h>

#include "functions.h"

/* Queue the announcement. A second call while one is still playing is
 * ignored, so a train's two blocks or a repeat frame beeps once. */
void RX_Alert_Sound(void);

/* 10 ms step, from the main loop. Plays one group at a time and only once the
 * burst is over: the beep needs the audio path and would sit on top of the
 * PA4 sampler. */
void RX_Alert_Tick(void);

/* True when the selected RX VFO is an LBJ/TDCS/KLW channel whose MUTE item is
 * on. APP_StartListening() then leaves the speaker amplifier off. Forced
 * monitor and SQL 0 are the operator's explicit "let me hear it" choices and
 * override the item, so the function in progress is passed in: ACTION_Monitor()
 * calls APP_StartListening(FUNCTION_MONITOR) before gMonitor is set. */
bool RX_Alert_Muted(FUNCTION_Type_t function);

#endif /* APP_RX_ALERT_H */
