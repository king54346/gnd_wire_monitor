/**
 * Copyright (c) 2010-2025, Hangzhou Puan technology co.,LTD.
 *
 * \file para_handle.h
 * 
 * Change Logs:
 * Date           Author       Notes
 * 2024-11-5      Caolei    first version
 */

#include <stdint.h>

#define BCD2BIN(n)      (((((n) >> 4) & 0x0F) * 10) + ((n) & 0x0F))
#define BIN2BCD(n)      ((((n) / 10) << 4) | ((n) % 10))

#define WORK_MODE_ALARM     0
#define WORK_MODE_INTERVAL  1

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
    uint8_t warn_state;         /* warning state */
    uint8_t second;             /* second */
    uint8_t minute;             /* minute */
    uint8_t hour;               /* hour */
    uint8_t day;                /* day */
    uint8_t week;               /* week */
    uint8_t month;              /* month */
    uint8_t year;               /* year */
};

/**
 * \brief 设置参数 
 */
struct workmode_s {
    uint8_t work_mode;          /* 工作模式 */
    uint8_t upld_start_time;    /* 上传起始时间 */
    uint8_t upld_stop_time;     /* 上传结束时间 */
    struct alarm_s alarm[7];    /* 闹钟 */
    uint32_t upld_intvl_set;    /* 上传间隔设置 单位min 默认20分钟 */
};

/**
 * \brief IP 端口 
 */
struct ip_port_s {
    uint8_t ip_addr[16];        /* IP地址 */
    uint8_t ip_port[6];         /* IP端口 */
};

/**
 * \brief 设置参数 
 */
struct set_para {
    float curr_coef;            /* 电流修正系数 */
    float curr_thres_max;       /* 电流阈值上限 */
    float curr_thres_min;       /* 电流阈值下限 */
    float acc_thres;            /* 加速度阈值 */
    
    uint32_t secret_key;        /* 密钥 */
    
    uint16_t dev_sn;            /* 设备号 */

    uint8_t ip_addr[16];        /* IP地址 */
    uint8_t ip_port[6];         /* IP端口 */
    uint8_t empno[8];           /* 员工工号 */

    uint8_t work_mode;          /* 工作模式 */
    uint8_t upld_start_time;    /* 上传起始时间 */
    uint8_t upld_stop_time;     /* 上传结束时间 */
    struct alarm_s alarm[7];    /* 闹钟 */
    uint32_t upld_intvl_set;    /* 上传间隔设置 单位min 默认20分钟 */

    struct event_s event[10];   /* Event */
    uint8_t event_idx;          /* 事件记录指针 */

    uint8_t phase;              /* 相位 */

    char ble_name[20];
};
typedef struct set_para set_para_t;

extern struct set_para para;
extern const char *nvs_para;

void nvs_para_save(void);
void nvs_para_read(void);
void param_init(struct set_para *ps);
