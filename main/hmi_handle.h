/**
 * Copyright (c) 2010-2024, Hangzhou Puan technology co.,LTD.
 *
 * \file hmi_handle.h
 * 
 * Change Logs:
 * Date           Author       Notes
 * 2024-11-5      Caolei    first version
 */

#pragma once

#include <stdint.h>

#define TXD0_PIN GPIO_NUM_16
#define RXD0_PIN GPIO_NUM_17

/* Macro Define */
#define SWAP_16(x)  (((x >> 8) & 0xff) | ((x << 8) & 0xff00))
#define SWAP_32(x)  ( (x >> 24) | ((x << 8) & 0x00FF0000) \
                    | ((x >> 8) & 0x0000FF00) | ((x << 24) & 0xFF000000) ) 
#if 0
#define BCD2BIN(n)      (((((n) >> 4) & 0x0F) * 10) + ((n) & 0x0F))
#define BIN2BCD(n)      ((((n) / 10) << 4) | ((n) % 10))



/**
 * \brief 闹钟 
 */
struct alarm_s {
    uint8_t hour;
    uint8_t min;
    uint8_t sta;
};

/**
 * \brief event information
 */
struct event_s {
    uint8_t warn_state;                         /* warning state */
    uint8_t second;                             /* second */
    uint8_t minute;                             /* minute */
    uint8_t hour;                               /* hour */
    uint8_t day;                                /* day */
    uint8_t week;                               /* week */
    uint8_t month;                              /* month */
    uint8_t year;                               /* year */
};

/**
 * \brief 设置参数 
 */
struct set_para {
    float curr_coef;                            /* 电流修正系数 */
    float curr_thres_max;                       /* 电流阈值上限 */
    float curr_thres_min;                       /* 电流阈值下限 */
    float acc_thres;                            /* 加速度阈值 */
    
    uint32_t secret_key;                        /* 密钥 */
    uint32_t upld_intvl_set;                    /* 上传间隔设置 单位min 默认20分钟 */

    uint16_t dev_sn;                            /* 设备号 */
    
    uint8_t work_mode;                          /* 工作模式 */
    uint8_t upld_start_time;                    /* 上传起始时间 */
    uint8_t upld_stop_time;                     /* 上传结束时间 */
    uint8_t phase;                              /* 相位 */
    
    uint8_t event_idx;                          /* 事件记录指针 */
    
    uint8_t ip_addr[15];                        /* IP地址 */
    uint8_t ip_port[6];                         /* IP端口 */
    uint8_t empno[8];                           /* 员工工号 */
    struct alarm_s alarm[5];                    /* 闹钟 */
    struct event_s event[10];                   /* Event */
};
typedef struct set_para set_para_t;

extern struct set_para para;

void nvs_para_read(void);
void nvs_para_save(void);
#endif

/**
 * @brief time
 */
typedef struct {
    uint8_t hour;      /* Hour (0-23) */
    uint8_t minute;    /* Minute (0-59) */
    uint8_t second;    /* Second (0-59) */
    uint8_t month;     /* Month (1-12) */
    uint8_t day;       /* Day (1-31) */
    uint16_t year;     /* Year (2000-2100) */
    uint16_t thousand; /* thousand */
} htime_t;

float calc_batt_life(void);
uint8_t calc_batt_cap(void);

void hmi_recv_parse_task(void *param);
