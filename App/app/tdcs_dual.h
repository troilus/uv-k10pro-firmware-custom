/* TDCS receive mode (resident firmware feature).
 *
 * A channel whose modulation is set to TDCS is a receive-only mode for the
 * 450 MHz train-number check system (TB/T 3325-2013, A-class encoder frame).
 * The receiver uses the same PA4/TIM3 sampler as LBJ; this module demodulates
 * the FFSK audio (1200 baud, 1200/1800 Hz), checks the A-class frame, parses
 * the 32-byte information field and opens a scrollable decode window.
 *
 * Guarded by ENABLE_FEAT_F4HWN_TDCS so stock builds are unaffected.
 */
#ifndef APP_TDCS_DUAL_H
#define APP_TDCS_DUAL_H

#include <stdbool.h>
#include <stdint.h>

/* True when the selected RX VFO is in TDCS mode. */
bool TDCS_RxVfoIsTdcs(void);

/* Called from the 10 ms tick: runs the framer, starts/stops the sampler from
 * the FM squelch state and refreshes the decode window. */
void TDCS_Tick(void);

/* True while the sampler is running (dual-watch is held off then). */
bool TDCS_Active(void);

/* Stop the sampler now (PTT, mode change, overlay app launch). */
void TDCS_StopSampler(void);

/* Decode window state. */
bool TDCS_PopupActive(void);
/* The map QR page is up: its top rows are drawn over the status line, so the
 * status bar must not repaint while it is showing. */
bool TDCS_QrActive(void);
void TDCS_ClosePopup(void);
void TDCS_DrawPopup(void);

/* Open the decode window by hand (the TDCMSG menu item and the side key / M
 * Long shortcut): shows the newest report and stays up until EXIT or PTT -
 * TDCPOP does not apply to it.  Returns false when there is nothing decoded
 * yet, so the caller can double beep and stay where it was. */
bool TDCS_OpenPopup(void);
#ifdef ENABLE_FEAT_F4HWN_APRS
/* The newest APRS frame, in the same shared window.  Opened by the MSGBOX
 * shortcut; false when no frame has been decoded yet. */
bool APRS_PopupActive(void);
bool APRS_OpenPopup(void);
#endif

#ifdef ENABLE_FEAT_F4HWN_TCC
/* The dispatch-command window: the same shared window, positioned on the
 * newest TCC command. False when none has been decoded yet. */
bool TCC_OpenPopup(void);
#endif

#ifdef ENABLE_FEAT_F4HWN_TDCS_ACK
/* The confirmation/sign-off window: the same shared window, positioned on the
 * newest table 7 report. False when none has been decoded yet. */
bool ACK_OpenPopup(void);
#endif

#ifdef ENABLE_FEAT_F4HWN_KLW
/* The same for the end-of-train reports: the shared window, positioned on the
 * newest KLW one.  TDCS and KLW keep separate histories, so paging never
 * crosses from one protocol into the other.  The KLW window has two pages:
 * the decoded fields and the raw information field as received.  False when
 * none has been decoded yet. */
bool KLW_OpenPopup(void);
#endif

/* Which protocol the open window shows: 0 = TDCS, 1 = KLW, 2 = TCC. */
uint8_t TDCS_PopupKind(void);

/* Key hook: while the window is up every key event is swallowed.  Only a fresh
 * press acts - UP/DOWN step through that protocol's history, 6/9 page the
 * field list, EXIT closes the window.  PTT closes the window but is left to
 * the normal transmit path.  Returns true when the key was used. */
bool TDCS_HandleKey(uint8_t key, bool pressed, bool held);

#endif /* APP_TDCS_DUAL_H */
