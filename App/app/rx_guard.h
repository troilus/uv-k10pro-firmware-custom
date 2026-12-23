/* Stop the shared PA4 sampler before the receiver is touched.
 *
 * LBJ and TDCS/KLW/TCC use one PA4 sampler (pa4_sampler.c).  It owns the ADC
 * channel and holds PA4/DAC state while running, so any code that reconfigures
 * the front end or ADC while it is active can be interrupted mid-transaction
 * or have the old state restored on top of the new configuration.  The result
 * is a stutter, or a hang when the chip ends up half configured.
 *
 * Both stop functions are idempotent, so call sites need not know which mode
 * owns the sampler.
 */
#ifndef APP_RX_GUARD_H
#define APP_RX_GUARD_H

#ifdef ENABLE_FEAT_F4HWN_LBJ
#include "app/lbj_dual.h"
#endif
#ifdef ENABLE_FEAT_F4HWN_TDCS
#include "app/tdcs_dual.h"
#endif

static inline void RX_StopSamplers(void)
{
#ifdef ENABLE_FEAT_F4HWN_LBJ
    LBJ_StopSampler();
#endif
#ifdef ENABLE_FEAT_F4HWN_TDCS
    TDCS_StopSampler();
#endif
}

#endif /* APP_RX_GUARD_H */
