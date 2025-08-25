/**
 * Copyright (c) 2010-2025, Hangzhou Puan technology co.,LTD.
 *
 * \file para_handle.c
 * 
 * Change Logs:
 * Date           Author       Notes
 * 2024-11-5      Caolei    first version
 */
#include <stdio.h>
#include <string.h>
#include <stddef.h> 

#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "para_handle.h"

#define WORK_MODE_ALARM     0
#define WORK_MODE_INTERVAL  1

#define PHASE_A             0x01
#define PHASE_B             0x02
#define PHASE_C             0x03

const char *nvs_para = "nvs_para"; 

struct set_para para;

/**
 * \brief 保存NVS参数
 */
void nvs_para_save(void)
{
    nvs_handle handle;
    uint32_t len = sizeof(struct set_para);

    ESP_ERROR_CHECK(nvs_open(nvs_para, NVS_READWRITE, &handle));
    ESP_ERROR_CHECK(nvs_set_blob(handle, nvs_para, &para, len));
    ESP_ERROR_CHECK(nvs_commit(handle));
    
    nvs_close(handle);
}

/**
 * \brief 读取NVS参数
 */
void nvs_para_read(void)
{
    esp_err_t err;
    nvs_handle handle;
    uint32_t len = sizeof(struct set_para);

    err = nvs_open(nvs_para, NVS_READWRITE, &handle);
    // err = nvs_open_from_partition(nvs_para, nvs_para, NVS_READWRITE, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        nvs_para_save();

        nvs_open(nvs_para, NVS_READWRITE, &handle);
        // nvs_open_from_partition(nvs_para, nvs_para, NVS_READWRITE, &handle);
        nvs_get_blob(handle, nvs_para, &para, (size_t *)&len);
    }
    nvs_get_blob(handle, nvs_para, &para, (size_t *)&len);

    nvs_close(handle);
}

/**
 * \brief 参数读取
 */
void param_init(struct set_para *ps) 
{
    uint8_t i;
    char *ipaddr = "218.29.188.13";
    char *iport = "3300";
    char *no = "NW10000";
    char *ble_name = "GWIRE";

    ps->curr_coef = 1.0;
    ps->curr_thres_max = 0.1;
    ps->curr_thres_min = 0.01;
    ps->acc_thres = 9.8;

    ps->secret_key = 33002025;
    ps->upld_intvl_set = 5;

    ps->dev_sn = 1000;

    ps->work_mode = WORK_MODE_INTERVAL;
    ps->upld_start_time = BIN2BCD(7);
    ps->upld_stop_time  = BIN2BCD(19);
    ps->phase = PHASE_A;

    ps->event_idx = 0;

    for (i = 0; i < 14; i++) 
        ps->ip_addr[i] = ipaddr[i];
    
    for (i = 0; i < 5; i++) 
        ps->ip_port[i] = iport[i];

    for (i = 0; i < 8; i++) 
        ps->empno[i] = no[i];

    for (i = 0; i < 5; i++) {
        // if (ps->alarm[i].hour > 0x24)
            ps->alarm[i].hour = BIN2BCD(7 + i * 3);

        // if (ps->alarm[i].min > 0x59)
            ps->alarm[i].min = BIN2BCD(i * 10);

        if (ps->alarm[i].sta > 1)
            ps->alarm[i].sta = 0;
    }

    for (i = 0; i < 5; i++) {
        ps->ble_name[i] = ble_name[i];
    }
}
