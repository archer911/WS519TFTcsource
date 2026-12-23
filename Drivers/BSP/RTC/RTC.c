/**
  ******************************************************************************
  * @file    RTC.c
  * @brief   STM32F103 internal RTC calendar (LSE 32.768 kHz) and periodic alarm
  *          wake-up. Interval configurable 1..60 minutes.
  *
  *          F1 RTC alarm is one-shot: the next alarm is re-armed inside the
  *          alarm callback after each wake-up.
  *
  * @note    VBAT is tied to VDD in this design (no coin cell); on power loss
  *          the calendar is lost and re-seeded to the default date on next boot.
  ******************************************************************************
  */

#include "RTC.h"

RTC_HandleTypeDef g_rtc_handle;

static uint16_t s_interval_min  = RTC_INTERVAL_MIN_DEFAULT;
static volatile uint8_t s_alarm_flag = 0U;
static uint8_t s_short_alarm = 0U;   /* 1 = Alarm A is used as a short sleep-chunk timer */

/* -------------------------------------------------------------------------- */
/*  Local helpers                                                              */
/* -------------------------------------------------------------------------- */

static uint16_t rtc_clamp_min(uint16_t v)
{
  /* 0 is legal: recording disabled, no alarm and no wake-up */
  if (v > RTC_INTERVAL_MIN_MAX)
  {
    return RTC_INTERVAL_MIN_MAX;
  }
  return v;
}

/* F1 RTC hardware is a 32-bit seconds counter only: the date part lives in
   RAM (hrtc->DateToUpdate) and HAL_RTC_Init() resets it to 2000-01-01. After
   any MCU reset the time is therefore still right while the date is lost.
   Keep a copy of the date in the backup registers and restore it at boot.

   BKP layout: DR1 = RTC_VALID_MAGIC (calendar was set at least once)
               DR2 = year (0..99)
               DR3 = month << 8 | date
               DR4 = weekday                                              */
#define RTC_BKP_YEAR     (BKP->DR2)
#define RTC_BKP_MONTHDAY (BKP->DR3)
#define RTC_BKP_WEEKDAY  (BKP->DR4)

static uint8_t rtc_days_in_month(uint8_t year, uint8_t month)
{
  static const uint8_t dm[12] = {31U, 28U, 31U, 30U, 31U, 30U,
                                 31U, 31U, 30U, 31U, 30U, 31U};
  if ((month < 1U) || (month > 12U))
  {
    return 0U;
  }
  if ((month == 2U) && ((year % 4U) == 0U))
  {
    return 29U;                     /* 2000..2099: y % 4 == 0 is a leap year */
  }
  return dm[month - 1U];
}

static void rtc_date_store(const RTC_DateTypeDef *d)
{
  RTC_BKP_YEAR     = d->Year;
  RTC_BKP_MONTHDAY = (uint16_t)(((uint16_t)d->Month << 8) | d->Date);
  RTC_BKP_WEEKDAY  = d->WeekDay;
}

static uint8_t rtc_date_recall(RTC_DateTypeDef *d)
{
  uint16_t y  = RTC_BKP_YEAR;
  uint16_t md = RTC_BKP_MONTHDAY;
  uint8_t  m  = (uint8_t)(md >> 8);
  uint8_t  dd = (uint8_t)(md & 0xFFU);
  uint8_t  wd = (uint8_t)RTC_BKP_WEEKDAY;

  if ((y > 99U) || (m < 1U) || (m > 12U) || (dd < 1U) ||
      (dd > rtc_days_in_month((uint8_t)y, m)))
  {
    return 0U;
  }
  d->Year    = (uint8_t)y;
  d->Month   = m;
  d->Date    = dd;
  d->WeekDay = (wd <= 6U) ? wd : RTC_WEEKDAY_MONDAY;
  return 1U;
}

/* Called on every calendar read: keeps the backup copy in step with the
   midnight roll-over done by the HAL, so a later reset can restore it. */
static void rtc_date_sync_bkp(const RTC_DateTypeDef *d)
{
  uint16_t md = (uint16_t)(((uint16_t)d->Month << 8) | d->Date);

  if ((RTC_BKP_YEAR != d->Year) || (RTC_BKP_MONTHDAY != md) ||
      (RTC_BKP_WEEKDAY != d->WeekDay))
  {
    rtc_date_store(d);
  }
}

/* Load Alarm A at (now + offset_sec), wrapping past midnight.
   F1 has a single alarm, so the STOP scheduler borrows it as a chunk timer. */
static void rtc_arm_alarm_sec(uint32_t offset_sec)
{
  RTC_TimeTypeDef t;
  RTC_AlarmTypeDef a;
  uint32_t sec, h, m, s;

  if (HAL_RTC_GetTime(&g_rtc_handle, &t, RTC_FORMAT_BIN) != HAL_OK)
  {
    return;
  }

  sec = (uint32_t)t.Hours * 3600U + (uint32_t)t.Minutes * 60U + t.Seconds;
  sec += offset_sec;
  sec %= 86400U;                       /* wrap at 24 h */
  h = sec / 3600U;
  m = (sec % 3600U) / 60U;
  s = sec % 60U;

  a.AlarmTime.Hours   = (uint8_t)h;
  a.AlarmTime.Minutes = (uint8_t)m;
  a.AlarmTime.Seconds = (uint8_t)s;
  a.Alarm             = RTC_ALARM_A;

  HAL_RTC_SetAlarm_IT(&g_rtc_handle, &a, RTC_FORMAT_BIN);
}

/* Load alarm for (minutes) from the current time, wrapping past midnight. */
static void rtc_arm_alarm(uint16_t minutes)
{
  if (minutes == 0U)                        /* disabled: drop the alarm */
  {
    (void)HAL_RTC_DeactivateAlarm(&g_rtc_handle, RTC_ALARM_A);
    return;
  }
  rtc_arm_alarm_sec((uint32_t)minutes * 60U);
}

/* -------------------------------------------------------------------------- */
/*  RTC MSP: clock, backup-domain access, LSE source                           */
/* -------------------------------------------------------------------------- */

void HAL_RTC_MspInit(RTC_HandleTypeDef *hrtc)
{
  UNUSED(hrtc);

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_RCC_BKP_CLK_ENABLE();

  /* Allow access to backup domain */
  PWR->CR |= PWR_CR_DBP;

  /* Select LSE as RTC clock source */
  if (__HAL_RCC_GET_RTC_SOURCE() != RCC_RTCCLKSOURCE_LSE)
  {
    __HAL_RCC_LSE_CONFIG(RCC_LSE_ON);

    uint32_t t0 = HAL_GetTick();
    while (__HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY) == RESET)
    {
      if ((HAL_GetTick() - t0) > LSE_STARTUP_TIMEOUT)
      {
        break;
      }
    }

    __HAL_RCC_RTC_CONFIG(RCC_RTCCLKSOURCE_LSE);
  }

  __HAL_RCC_RTC_ENABLE();
}

/* -------------------------------------------------------------------------- */
/*  Public API                                                                 */
/* -------------------------------------------------------------------------- */

void rtc_init(uint16_t interval_min)
{
  uint16_t valid;
  RTC_TimeTypeDef t;
  RTC_DateTypeDef d;

  g_rtc_handle.Instance          = RTC;
  g_rtc_handle.Init.AsynchPrediv = 32767U;   /* LSE 32768 Hz -> 1 s tick */
  g_rtc_handle.Init.OutPut       = RTC_OUTPUTSOURCE_NONE;

  (void)HAL_RTC_Init(&g_rtc_handle);

  /* Seed default calendar when RTC has not been initialized yet */
  valid = (uint16_t)BKP->DR1;
  if (valid != RTC_VALID_MAGIC)
  {
    t.Hours   = 0U;
    t.Minutes = 0U;
    t.Seconds = 0U;

    d.WeekDay = RTC_WEEKDAY_MONDAY;
    d.Month   = RTC_MONTH_JANUARY;
    d.Date    = 1U;
    d.Year    = 26U;                         /* 2026, year = 26 */

    (void)HAL_RTC_SetTime(&g_rtc_handle, &t, RTC_FORMAT_BIN);
    (void)HAL_RTC_SetDate(&g_rtc_handle, &d, RTC_FORMAT_BIN);

    BKP->DR1 = RTC_VALID_MAGIC;
    rtc_date_store(&d);                      /* first init: keep a date copy */
  }
  else if (rtc_date_recall(&d))
  {
    /* HAL_RTC_Init() cleared the RAM date to 2000-01-01 during this reset;
       put the real date back from the backup registers. The time is not
       touched, the hardware counter kept running in the backup domain. */
    (void)HAL_RTC_SetDate(&g_rtc_handle, &d, RTC_FORMAT_BIN);
  }

  s_interval_min = rtc_clamp_min(interval_min);

  /* RTC Alarm through EXTI line 17 */
  HAL_NVIC_SetPriority(RTC_Alarm_IRQn, 0x0FU, 0U);
  HAL_NVIC_EnableIRQ(RTC_Alarm_IRQn);

  rtc_arm_alarm(s_interval_min);
}

void rtc_set_interval_min(uint16_t minutes)
{
  s_short_alarm  = 0U;              /* back to the record schedule */
  s_interval_min = rtc_clamp_min(minutes);
  rtc_arm_alarm(s_interval_min);
}

/* Low-power sleep chunk: Alarm A used as a one-shot timer of N seconds.
   rtc_set_interval_min() restores the normal record schedule. */
void rtc_set_short_alarm_sec(uint16_t seconds)
{
  s_short_alarm = 1U;
  if (seconds == 0U)
  {
    (void)HAL_RTC_DeactivateAlarm(&g_rtc_handle, RTC_ALARM_A);
    return;
  }
  rtc_arm_alarm_sec((uint32_t)seconds);
}

uint16_t rtc_get_interval_min(void)
{
  return s_interval_min;
}

uint8_t rtc_get_alarm_flag(void)
{
  return s_alarm_flag;
}

void rtc_clear_alarm_flag(void)
{
  s_alarm_flag = 0U;
}

HAL_StatusTypeDef rtc_get_calendar(RTC_TimeTypeDef *t, RTC_DateTypeDef *d)
{
  HAL_StatusTypeDef st;

  st = HAL_RTC_GetTime(&g_rtc_handle, t, RTC_FORMAT_BIN);
  if (st != HAL_OK)
  {
    return st;
  }
  st = HAL_RTC_GetDate(&g_rtc_handle, d, RTC_FORMAT_BIN);
  if (st == HAL_OK)
  {
    rtc_date_sync_bkp(d);                    /* follow the midnight roll-over */
  }
  return st;
}

HAL_StatusTypeDef rtc_set_calendar(const RTC_TimeTypeDef *t, const RTC_DateTypeDef *d)
{
  HAL_StatusTypeDef st;

  st = HAL_RTC_SetTime(&g_rtc_handle, (RTC_TimeTypeDef *)t, RTC_FORMAT_BIN);
  if (st != HAL_OK)
  {
    return st;
  }
  st = HAL_RTC_SetDate(&g_rtc_handle, (RTC_DateTypeDef *)d, RTC_FORMAT_BIN);
  if (st == HAL_OK)
  {
    rtc_date_store(d);                       /* back up the date right away */
    BKP->DR1 = RTC_VALID_MAGIC;
  }
  return st;
}

/* Check calendar field ranges. Weekday 0=Sun .. 6=Sat, same as .NET DayOfWeek. */
uint8_t rtc_calendar_is_valid(const RTC_TimeTypeDef *t, const RTC_DateTypeDef *d)
{
  if (t == 0 || d == 0)
  {
    return 0U;
  }
  if (d->Year > 99U)        { return 0U; }
  if ((d->Month < 1U) || (d->Month > 12U)) { return 0U; }
  if ((d->Date  < 1U) || (d->Date  > 31U)) { return 0U; }
  if (d->Date > rtc_days_in_month(d->Year, d->Month)) { return 0U; }
  if (d->WeekDay > 6U)      { return 0U; }
  if (t->Hours   > 23U)     { return 0U; }
  if (t->Minutes > 59U)      { return 0U; }
  if (t->Seconds > 59U)      { return 0U; }
  return 1U;
}


/* -------------------------------------------------------------------------- */
/*  HAL callback: alarm A event                                                */
/* -------------------------------------------------------------------------- */

void HAL_RTC_AlarmAEventCallback(RTC_HandleTypeDef *hrtc)
{
  UNUSED(hrtc);

  s_alarm_flag = 1U;

  /* In STOP chunk mode the main loop re-arms the next chunk itself */
  if (s_short_alarm != 0U)
  {
    return;
  }

  /* Re-arm the next periodic alarm (F1 alarm is one-shot) */
  rtc_arm_alarm(s_interval_min);
}
