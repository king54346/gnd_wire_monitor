/**
 * Copyright (c) 2010-2024, Hangzhou Puan technology co.,LTD.
 *
 * \file app_def.h
 * 
 * Change Logs:
 * Date           Author       Notes
 * 2024-11-5      Caolei    first version
 */
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define KEY_PIN_NUM         GPIO_NUM_15
#define M780RST_PIN_NUM     GPIO_NUM_18
#define M780PWR_PIN_NUM     GPIO_NUM_19
#define BEEP_PIN_NUM        GPIO_NUM_20

/* 时间相关参数 */
struct ap_time {
    uint32_t msec;                              /* mS */
    uint32_t sec;                               /* S */
    uint16_t min;                               /* 分 */
    uint32_t intvl_tt;                          /* 以秒为单位 */
    uint16_t cali_tt;                           /* 电流校准计时 */
    uint16_t take_down_tt;                      /* 电流突变为0, 此后30秒以内的按键视为拆机 */
};

extern struct ap_time run_time;

#ifdef __cplusplus
}
#endif