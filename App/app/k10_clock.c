/* UV-K10 Pro RTC clock on the 32.768 kHz LSE crystal, prescaler 32767 = 1 Hz
 * counting UTC Unix seconds. The K10 power-off enters STOP mode, so the
 * backup domain keeps running while the battery is in. Set from the GPS RMC
 * date/time and from the host handshakes (0x0514 timestamp, stock 0x02BC UTC).
 * Local time uses the existing GpsTZ setting (gGps.tz). */

#include <stdbool.h>
#include <stdint.h>

#include "app/k10_clock.h"
#ifdef ENABLE_FEAT_K10_GPS
#include "app/gps.h"
#endif
#include "misc.h"
#include "settings.h"

#include "py32f071_ll_bus.h"
#include "py32f071_ll_pwr.h"
#include "py32f071_ll_rcc.h"
#include "py32f071_ll_rtc.h"

#define EPOCH_MIN 1704067200u   /* 2024-01-01: anything earlier = not set */

static bool gRtcOk;

/* ---------------------------------------------------------- date maths */
static uint32_t days_from_civil(int32_t y, uint32_t m, uint32_t d)
{
    y -= m <= 2;
    const int32_t era = (y >= 0 ? y : y - 399) / 400;
    const uint32_t yoe = (uint32_t)(y - era * 400);
    const uint32_t doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const uint32_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return (uint32_t)(era * 146097 + (int32_t)doe - 719468);
}

void K10_Clock_Split(uint32_t t, k10_tm_t *tm)
{
    const uint32_t days = t / 86400u, s = t % 86400u;
    tm->hour = (uint8_t)(s / 3600u);
    tm->min  = (uint8_t)((s / 60u) % 60u);
    tm->sec  = (uint8_t)(s % 60u);
    const uint32_t z = days + 719468u;
    const uint32_t era = z / 146097u, doe = z - era * 146097u;
    const uint32_t yoe = (doe - doe / 1460u + doe / 36524u - doe / 146096u) / 365u;
    const uint32_t doy = doe - (365u * yoe + yoe / 4u - yoe / 100u);
    const uint32_t mp = (5u * doy + 2u) / 153u;
    tm->day   = (uint8_t)(doy - (153u * mp + 2u) / 5u + 1u);
    tm->month = (uint8_t)(mp < 10u ? mp + 3u : mp - 9u);
    tm->year  = (uint16_t)(yoe + era * 400u + (tm->month <= 2u));
}

static int32_t tz_seconds(void)
{
#ifdef ENABLE_FEAT_K10_GPS
    return (int32_t)GPS_TzMinutes() * 60;
#else
    return (int32_t)SETTINGS_GpsTzMinutes(GPS_TZ_DEFAULT) * 60;
#endif
}

/* ------------------------------------------------------------- RTC */
void K10_Clock_Init(void)
{
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_PWR);
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_RTC);
    LL_PWR_EnableBkUpAccess();

    if (LL_RCC_IsEnabledRTC() && LL_RCC_GetRTCClockSource() == LL_RCC_RTC_CLKSOURCE_LSE && LL_RCC_LSE_IsReady()) {
        gRtcOk = true;                  /* kept running through power-off / reset */
        return;
    }
    LL_RCC_ForceBackupDomainReset();
    LL_RCC_ReleaseBackupDomainReset();
    LL_RCC_LSE_Enable();
    for (uint32_t n = 0; !LL_RCC_LSE_IsReady(); n++)
        if (n > 3000000u)               /* ~2 s: no crystal, give up */
            return;
    LL_RCC_SetRTCClockSource(LL_RCC_RTC_CLKSOURCE_LSE);
    LL_RCC_EnableRTC();
    while (!LL_RTC_IsActiveFlag_RTOF(RTC)) {}
    LL_RTC_DisableWriteProtection(RTC);
    LL_RTC_SetAsynchPrescaler(RTC, 32767u);
    LL_RTC_TIME_Set(RTC, 0);
    LL_RTC_EnableWriteProtection(RTC);
    while (!LL_RTC_IsActiveFlag_RTOF(RTC)) {}
    gRtcOk = true;
}

uint32_t K10_Clock_Utc(void)
{
    if (!gRtcOk)
        return 0;
    uint32_t a, b;
    do { a = LL_RTC_TIME_Get(RTC); b = LL_RTC_TIME_Get(RTC); } while (a != b);
    return a;
}

bool K10_Clock_Valid(void)
{
    return K10_Clock_Utc() >= EPOCH_MIN;
}

uint32_t K10_Clock_Local(void)
{
    return (uint32_t)((int32_t)K10_Clock_Utc() + tz_seconds());
}

void K10_Clock_SetUtc(uint32_t t)
{
    if (!gRtcOk)
        return;
    while (!LL_RTC_IsActiveFlag_RTOF(RTC)) {}
    LL_RTC_DisableWriteProtection(RTC);
    LL_RTC_TIME_Set(RTC, t);
    LL_RTC_EnableWriteProtection(RTC);
    while (!LL_RTC_IsActiveFlag_RTOF(RTC)) {}
}

void K10_Clock_FromHost(uint32_t t)
{
    if (t >= EPOCH_MIN && t < 0xF0000000u)
        K10_Clock_SetUtc(t);
}

#ifdef ENABLE_FEAT_K10_GPS
static uint32_t gps_epoch(void)
{
    if (!gGps.timeValid || gGps.year < 2000 || gGps.month < 1 || gGps.month > 12 ||
        gGps.day < 1 || gGps.day > 31 || gGps.hour > 23 || gGps.min > 59 || gGps.sec > 60)
        return 0;
    const uint32_t days = days_from_civil((int32_t)gGps.year, gGps.month, gGps.day);
    return days * 86400u + (uint32_t)gGps.hour * 3600u + (uint32_t)gGps.min * 60u + gGps.sec;
}
#endif

void K10_Clock_Tick500ms(void)
{
    static uint32_t shown = 0xFFFFFFFFu;

#ifdef ENABLE_FEAT_K10_GPS
    if (gGps.timeValid) {
        const uint32_t g = gps_epoch();
        const uint32_t r = K10_Clock_Utc();
        if (g && (r + 2u < g || g + 2u < r))
            K10_Clock_SetUtc(g);
    }
#endif

    /* Redraw the status bar only when the displayed local minute changes. */
    const uint32_t cur = K10_Clock_Valid() ? (K10_Clock_Local() / 60u) : 0xFFFFFFFFu;
    if (cur != shown) {
        shown = cur;
        gUpdateStatus = true;
    }
}
