/**
 * Copyright (c) 2010-2024, Hangzhou Puan technology co.,LTD.
 *
 * \file ad7685.h
 * 
 * Change Logs:
 * Date           Author       Notes
 * 2024-11-5      Caolei    first version
 */

#pragma once

#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "sdkconfig.h"
#include "soc/gpio_num.h"

#define CURR_STA_LOW        0 
#define CURR_STA_FALLING    1
#define CURR_STA_RISING     2
#define CURR_STA_HIGH       3

#define CURR_STA_NORMAL     0
#define CURR_STA_THRESH     1
#define CURR_STA_EXCEPT     2

#define PIN_NUM_MISO        GPIO_NUM_2
#define PIN_NUM_MOSI        GPIO_NUM_7
#define PIN_NUM_CLK         GPIO_NUM_6
#define PIN_NUM_CS          GPIO_NUM_10

#define PI                  3.141592653589f         /* π = 2 * arcsin(1) 这里暂时用纯数字, 待把CLAmath.h搞清楚后再用表达式替代 */
#define SAMPLE_POINT        2048U                   /* 采样缓冲区  */
#define CURR_COEF           100.0f                  //176.7766952966f
#define ACT_FS              25600                   /* 由于滤波, 实际采样频率为25600 */
#define RFS                 0.0000390625f           /* RFS = 1 / 25600 */
#define PWR_FREQ            50.0f                   /* 工频频率, 中国大陆为50Hz, 中国台湾为60Hz */
#define FREQ_FILTER_COEF    0.3f                    /* 频率滤波系数 */
#define RMS_FILTER_COEF     0.8f                    /* 有效值滤系数 */

/* 计算用采样点 */
struct  comp_point {
    float  nf;                      /* 采样点数(带小数) */
    float  d;                       /* 采样点数(小数部分) */
    float  rn;                      /* 采样点数(带小数)的倒数 reciprocal of number(float) */
    float  dp;                      /* 每个采样点表示的弧度 delta phi, △φ = 2π / nf */
    uint16_t ni;                    /* 采样点数(整数部分) */
};

/* 波形特征 */
struct wave_char {
    float one_pd_pts;               /* 一个周期的波形点数 */
    float sec_a;                    /* 系数1/cos(a) = sec(a), a为1/4周采样点数的小数部分占1周的角度 */
    float tan_a;                    /* 系数tan(a), a为1/4周采样点数的小数部分占1周的角度 */
    struct comp_point qtr_pd_pts;   /* 1/4 (quater) 周波采样点  */
    struct comp_point all_pd_pts;   /* 整个采样缓冲区有效周期(N)采样点 */
    uint16_t zcp1_pos;              /* 第1个过零点的位置 */
};

struct samp_curr {
    int16_t dbuf[2][SAMPLE_POINT];
    uint8_t  sid;           /* sampling data buffer id */
    uint8_t  cid;           /* calcuate data buffer id */
    uint16_t idx;           /* current data id */
    float    rms;
    float    freq;
};
typedef struct samp_curr *samp_curr_t;

extern uint8_t curr_cal;
extern uint16_t curr_sta;

esp_err_t ad7685_init(void);
void curr_sample_task(void *arg);
float curr_rms_read(void);
