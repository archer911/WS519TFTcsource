#ifndef __RTC_H
#define __RTC_H

#include "stm32f1xx_hal.h"

/* Record / wake-up interval limits, in minutes */
#define RTC_INTERVAL_MIN_MIN        0U       /* 0 = recording disabled */
#define RTC_INTERVAL_MIN_MAX        1440U    /* 1440 min = one record per day */
#define RTC_INTERVAL_MIN_DEFAULT    60U

/* Magic stored in BKP_DR1 to mark RTC calendar initialized */
#define RTC_VALID_MAGIC             0xA55AU

void     rtc_init(uint16_t interval_min);
void     rtc_set_interval_min(uint16_t minutes);
void     rtc_set_short_alarm_sec(uint16_t seconds);   /* STOP ∑÷∆¨ªΩ–—£∫ΩË”√ Alarm A */
uint16_t rtc_get_interval_min(void);
uint8_t  rtc_get_alarm_flag(void);
void     rtc_clear_alarm_flag(void);

HAL_StatusTypeDef rtc_get_calendar(RTC_TimeTypeDef *t, RTC_DateTypeDef *d);
HAL_StatusTypeDef rtc_set_calendar(const RTC_TimeTypeDef *t, const RTC_DateTypeDef *d);
uint8_t rtc_calendar_is_valid(const RTC_TimeTypeDef *t, const RTC_DateTypeDef *d);

extern RTC_HandleTypeDef g_rtc_handle;






#endif
