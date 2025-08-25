/**
 * Copyright (c) 2010-2024, Hangzhou Puan technology co.,LTD.
 *
 * \file hmi_handle.c
 * 
 * Change Logs:
 * Date           Author       Notes
 * 2024-11-5      Caolei    first version
 */
#include <stdio.h>
#include <string.h>
#include <stddef.h> 
#include <math.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "hal/uart_types.h"

#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "app_def.h"
#include "para_handle.h"
#include "hmi_handle.h"
#include "ad7685.h"
#include "batt_volt.h"
#include "m780.h"

#define WORK_MODE_ALARM     0
#define WORK_MODE_INTERVAL  1

#define PHASE_A             0x01
#define PHASE_B             0x02
#define PHASE_C             0x03

// static const char *nvs_para = "nvs para data"; 

htime_t hmi_time;

// struct set_para para;

static uint8_t t_hour[2] = {'0', '0'};
static uint8_t t_min[2] = {'0', '0'};

#if 0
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
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        nvs_para_save();

        nvs_open(nvs_para, NVS_READWRITE, &handle);
        nvs_get_blob(handle, nvs_para, &para, (size_t *)&len);
    }
    nvs_get_blob(handle, nvs_para, &para, (size_t *)&len);

    nvs_close(handle);
}
#endif

/**
 * \brief 十进制数转字符串
 */
static void num2str(char *c, int i)
{
    c[0] = i / 10 + '0';
    c[1] = i % 10 + '0';
}

/**
 * \brief BCD码数转字符串
 */
static void bcd2str(char *c, int i)
{
    c[0] = i / 16 + '0';
    c[1] = i % 16 + '0';
}

/**
 * \brief 字符串转2位BCD码数
 */
static uint8_t str2bcd2(char *c)
{
    uint8_t tmp = ((c[0] - '0') * 16 | (c[1] - '0'));
    return tmp;
}

/**
 * \brief 字符串转十进制数
 */
static uint8_t str2num2(char *c)
{
    uint8_t tmp = ((c[0] - '0') * 10 | (c[1] - '0'));
    return tmp;
}

/**
 * \brief 计算续航时长
 */
float calc_batt_life(void)
{
    float f = 0.0;
    float delta_volt = 12.6 - 10.6;
    float batt_cap = 6000 * 0.8;
    float batt_volt = batt_volt_read();

    if (para.work_mode == WORK_MODE_ALARM) {
        /* 闹钟模式续航时长计算方法 */
        if (batt_volt > 10.6) {
            f = (batt_volt - 10.6) / delta_volt * batt_cap \
               / ((100.0 * 2 * 5 / 60) + 8 * (24 - 2.0 * 5 / 60));
        } else {
            f = 0.1;
        }
    } else if (para.work_mode == WORK_MODE_INTERVAL) {
        /* 间隔模式续航时长计算方法 */
        if (batt_volt > 10.6) {
            f = (batt_volt - 10.6) / delta_volt * batt_cap \
               / ((100 * 2 * 24 / para.upld_intvl_set) + 8 * (24 - 2 * 24 / para.upld_intvl_set));
        } else {
            f = 0.1;
        }
    }

    if (f > 99.9)
        f = 99.9;

    return f;
}

/**
 * \brief Calculate the battery capacity from the 
 */
uint8_t calc_batt_cap(void)
{
    uint8_t batt_cap = 0;
    float batt_volt = batt_volt_read();
    float delta_volt = 12.6 - 10.6;

    batt_cap = 100 * (batt_volt - 10.6) / delta_volt;

    if (batt_cap > 100)
        batt_cap = 100;

    return batt_cap;
}

/**
 * \brief 计算并发送续航时长
 * \note can use in screen id4 then and (rx_buf[0] == 0xEE && rx_buf[1] == 0xB1 && rx_buf[4] == 0x04)
 */
static void batt_life_update(void)
{
    float batt_life = calc_batt_life();

    uint8_t buf[17] = {
        0xEE, 0xB1, 0x10, 0x00, 0x04, 0x00, 
        0x1A, 0x31, 0x31,0x2E, 0x31, 0xC8, 
        0xD5, 0xFF, 0xFC, 0xFF, 0xFF
    };
    sprintf((char *)&buf[7], "%4.1f", batt_life);
    buf[11] = 0xC8;
    uart_write_bytes(UART_NUM_0, buf, 17);
}


/**
 * \brief 上传密钥, Secret key
 */
static void get_secret_key(uint8_t *rx_buf)
{
    assert(rx_buf);

    /* 上传密钥 */
    if (rx_buf[0] == 0xEE && rx_buf[1] == 0xB1 && rx_buf[4] == 0x00 \
     && rx_buf[6] == 0x09 && rx_buf[7] == 0x10 && rx_buf[9] == 0x00 \
     && rx_buf[11] == 0xFC) {

        uint8_t sbuf[25] = {
            0xEE, 0xB1, 0x10, 0x00, 0x01, 0x00, 
            0x0B, 0xC3, 0xD8, 0xD4, 0xBF, 0xA3, 
            0xBA, 0x33, 0x30, 0x30, 0x30, 0x32, 
            0x30, 0x32, 0x33, 0xFF, 0xFC, 0xFF, 
            0xFF
        };
        sprintf((char *)&sbuf[13], "%8d", (int)para.secret_key);
        sbuf[21] = 0xFF;
        uart_write_bytes(UART_NUM_0, sbuf, 25);
    }
}

/**
 * \brief 设置RTC时间, in screen id1
 */
static void set_rtc_time(uint8_t *rx_buf, htime_t *t)
{   
    assert(rx_buf);
    assert(t);

    if (rx_buf[0] == 0xEE && rx_buf[1] == 0xF7 && rx_buf[2] == 0xFC) {
        t->year   = rx_buf[2];
        t->month  = rx_buf[3];
        t->day    = rx_buf[4];
        t->hour   = rx_buf[5];
        t->minute = rx_buf[6];
        t->second = rx_buf[7];
    }
}

/**
 * \brief 上传事件, in screen id1
 */
static void get_event_item(uint8_t *rx_buf)
{
    assert(rx_buf);

    if ((rx_buf[0] == 0xEE) && (rx_buf[1] == 0xB1) && (rx_buf[3] == 0x00) \
     && (rx_buf[4] == 0x01) && (rx_buf[5] == 0x00) && (rx_buf[6] == 0x02) \
     && (rx_buf[7] == 0x10) && (rx_buf[9] == 0x01)) {
        // nvs_para_read();
        for (uint8_t i = 0; i < 10; i++) {
            uint8_t event_buf[20] = {
                0xEE, 0xB1, 0x50, 0x00, 0x03, 0x00, 
                0x02, 0x00, 0x00, 0x31, 0x45, 0x20, 
                0x31, 0x00, 0x07, 0x22, 0xFF, 0xFC, 
                0xFF, 0xFF
            };

            // uint8_t ieve = (i + para.event_idx) % 10; 
            // stm32_flash_read(FLASH_ADDR_EVENT + ieve * 8, &event_buf[8], 8);
            memcpy(&event_buf[8], &para.event[i], 8);
            if (event_buf[15] != 0xFF)
                uart_write_bytes(UART_NUM_0, event_buf, 20);

        }
    }
}

/**
 * \brief 基本设置 , in screen id1
 */
static void get_basic_setting(uint8_t *rx_buf)
{
    assert(rx_buf);

    if ((rx_buf[4] == 0x01 && rx_buf[6] == 0x03 && rx_buf[9] == 0x01) \
     || (rx_buf[4] == 0x07 && rx_buf[6] == 0x17 && rx_buf[9] == 0x01) \
     || (rx_buf[4] == 0x08 && rx_buf[6] == 0x17 && rx_buf[9] == 0x01)) {
        
        if (para.work_mode == WORK_MODE_ALARM) {        
            uint8_t alarm_buf[23] = {
                0xEE, 0xB1, 0x10, 0x00, 0x04, 0x00, 
                0x17, 0xC4, 0xD6, 0xD6, 0xD3, 0xB6,
                0xA8, 0xCA, 0xB1, 0xC9, 0xCF, 0xB4, 
                0xAB, 0xFF, 0xFC, 0xFF, 0xFF
            };
            uart_write_bytes(UART_NUM_0, alarm_buf, 23);
        } else if (para.work_mode == WORK_MODE_INTERVAL) { 
            uint8_t interval_buf[23] = {
                0xEE, 0xB1, 0x10, 0x00, 0x04, 0x00, 
                0x17, 0xBC, 0xE4, 0xB8, 0xF4, 0xCA,
                0xB1, 0xBC, 0xE4, 0xC9, 0xCF, 0xB4, 
                0xAB, 0xFF, 0xFC, 0xFF, 0xFF
            };
            uart_write_bytes(UART_NUM_0, interval_buf, 23);
        }

        /* 上传时间 */
        uint8_t time_buf[6] = {
            0xEE, 0x82, 0xFF, 0xFC, 0xFF, 0xFF
        };
        uart_write_bytes(UART_NUM_0, time_buf, 6);

        /* 上传续航时间 */
        batt_life_update();

        /* 上传设备编号 */
        uint8_t dev_buf[16] = {
            0xEE, 0xB1, 0x10, 0x00, 0x04, 0x00, 
            0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 
            0xFF, 0xFC, 0xFF, 0xFF
        };
        sprintf((char *)&dev_buf[7], "%5d", para.dev_sn);
        dev_buf[12] = 0xFF;
        uart_write_bytes(UART_NUM_0, dev_buf, 16);

        uint8_t phase_buf[12] = {
            0xEE, 0xB1, 0x10, 0x00, 0x04, 0x00, 
            0x0C, 0x41, 0xFF, 0xFC, 0xFF, 0xFF
        };
        phase_buf[7] = para.phase + '@';
        uart_write_bytes(UART_NUM_0, phase_buf, 12);
    }
}

/**
 * \brief 主菜单, in screen id1
 */
static void get_major_para(uint8_t *rx_buf)
{
    float irms;
    float batt_volt;
    uint8_t batt_cap;
    assert(rx_buf);

    if (rx_buf[0] == 0xEE && rx_buf[1] == 0xB1 && rx_buf[2] == 0x11) {
        if (rx_buf[3] == 0x00 && rx_buf[4] == 0x00 && rx_buf[5] == 0x00 \
         && rx_buf[6] == 0x09 && rx_buf[7] == 0x10) {
            /* 主菜单 */
            
            uint8_t menu_buf[9] = {
                0xEE, 0xB1, 0x00, 0x00, 0x01, 0xFF, 
                0xFC, 0xFF, 0xFF
            };
            uart_write_bytes(UART_NUM_0, menu_buf, 9);

            uint8_t time_buf[13] = {
                0xEE, 0x81, 0x05, 0x01, 0x11, 0x05, 
                0x05, 0x08, 0x22, 0xFF,0xFC, 0xFF, 
                0xFF
            };

            // HAL_RTC_GetTime(&hrtc, &get_time, RTC_FORMAT_BCD); 
            // HAL_RTC_GetDate(&hrtc, &get_date, RTC_FORMAT_BCD);

            time_buf[2] = dtu_gps.time.second;
            time_buf[3] = dtu_gps.time.minute;
            time_buf[4] = dtu_gps.time.hour;
            time_buf[5] = dtu_gps.time.day;
            time_buf[7] = dtu_gps.time.month;
            time_buf[8] = dtu_gps.time.year;
            uart_write_bytes(UART_NUM_0, time_buf, 13);
        } else if (rx_buf[3] == 0x00 && rx_buf[4] == 0x01 && rx_buf[5] == 0x00 \
                && rx_buf[6] == 0x01 && rx_buf[7] == 0x10 && rx_buf[9] == 0x01) {
            /* 进入了实时界面 */
            /* 上传时间 */
            uint8_t timbuf[6] = {
                0xEE, 0x82, 0xFF, 0xFC, 0xFF, 0xFF
            };
            uart_write_bytes(UART_NUM_0, timbuf, 23);

            if (dtu_gps.gps_fix) {
                if (dtu_gps.longitude != 0 && dtu_gps.latitude != 0) {
                    dtu_gps.dist = sqrt(pow(10000 * (dtu_gps.longitude - dtu_gps.longitude_abs), 2) + \
                    pow(10000 * (dtu_gps.latitude - dtu_gps.latitude_abs), 2)) * 107 / 9.34369;
                }
            }

            if (dtu_gps.gps_fix == 0) {
                uint8_t errbuf[20] = {
                    0xEE, 0xB1, 0x10, 0x00, 0x02, 0x00, 
                    0x05, 0xB6, 0xA8, 0xCE, 0xBB, 0xCA, 
                    0xA7, 0xB0, 0xDC, 0xFF, 0xFF, 0xFC, 
                    0xFF, 0xFF
                };
                uart_write_bytes(UART_NUM_0, errbuf, 20);
            } else if (dtu_gps.dist > 100) {
                uint8_t expbuf[22] = {
                    0xEE, 0xB1, 0x10, 0x00, 0x02, 0x00, 
                    0x05, 0xCE, 0xB4, 0xD4, 0xDA, 0xC7, 
                    0xF8, 0xD3, 0xF2, 0xC4, 0xDA, 0xFF, 
                    0xFF, 0xFC, 0xFF, 0xFF
                };
                uart_write_bytes(UART_NUM_0, expbuf, 22);
            } else if (dtu_gps.dist <= 100) {
                uint8_t norbuf[22] = {
                    0xEE, 0xB1, 0x10, 0x00, 0x02, 0x00, 
                    0x05, 0xB9, 0xA4, 0xD7, 0xF7, 0xB7, 
                    0xB6, 0xCE, 0xA7, 0xC4, 0xDA, 0xFF, 
                    0xFF, 0xFC, 0xFF, 0xFF
                };
                uart_write_bytes(UART_NUM_0, norbuf, 22);
            }
            
            irms = curr_rms_read();   /* get current value */
            if (irms < 100) {
                uint8_t ibuf[17] = {
                    0xEE, 0xB1, 0x10, 0x00, 0x02, 0x00, 
                    0x02, 0x31, 0x39,0x2E, 0x31, 0x32, 
                    0x33, 0xFF, 0xFC, 0xFF, 0xFF
                };
                sprintf((char *)&ibuf[7], "%6.3f", irms);
                ibuf[13] = 0xff;
                uart_write_bytes(UART_NUM_0, ibuf, 17);
            } else {
                /* 超量程 */
                uint8_t ibuf[17] = {
                    0xEE, 0xB1, 0x10, 0x00, 0x02, 0x00, 
                    0x02, 0xB3, 0xAC, 0xC1, 0xBF, 0xB3, 
                    0xCC, 0xFF, 0xFC, 0xFF, 0xFF
                };
                uart_write_bytes(UART_NUM_0, ibuf, 17);
            }

            /* 电池电压 */
            batt_volt = batt_volt_read(); /* read battery voltage */
            if (batt_volt > 0) {
                uint8_t bbuf[17] = {
                    0xEE, 0xB1, 0x10, 0x00, 0x02, 0x00, 
                    0x06, 0x31, 0x31, 0x2E, 0x31, 0x32, 
                    0x33, 0xFF, 0xFC, 0xFF, 0xFF
                };

                sprintf((char *)&bbuf[7], "%6.3f", batt_volt);
                bbuf[13] = 0xFF;

                uart_write_bytes(UART_NUM_0, bbuf, 17);
            }
            
            /* 电池电量 */
            batt_cap = calc_batt_cap();
            if (batt_cap >= 10) {
                uint8_t bc_buf[15] = {
                    0xEE, 0xB1, 0x10, 0x00, 0x02, 0x00, 
                    0x04, 0x31, 0x30, 0x30, 0x25, 0xFF, 
                    0xFC, 0xFF, 0xFF
                };
                sprintf((char *)&bc_buf[7], "%3d", batt_cap);
                bc_buf[10] = '%';
                uart_write_bytes(UART_NUM_0, bc_buf, 15);
                
                uint8_t gn_buf[13] = {
                    0xEE, 0xB1, 0x19, 0x00, 0x02, 0x00, 
                    0x04, 0x34, 0xCC, 0xFF, 0xFC, 0xFF, 
                    0xFF
                };
                uart_write_bytes(UART_NUM_0, gn_buf, 13);
            } else {
                uint8_t bc_buf[13] = {
                    0xEE, 0xB1, 0x10, 0x00, 0x02, 0x00, 
                    0x04, 0x39, 0x25, 0xFF, 0xFC, 0xFF, 
                    0xFF
                };
                bc_buf[7] = batt_cap % 10 + 0x30;
                uart_write_bytes(UART_NUM_0, bc_buf, 13);
                uint8_t gn_buf[13] = {
                    0xEE, 0xB1, 0x19, 0x00, 0x02, 0x00, 
                    0x04, 0xF8, 0x00, 0xFF, 0xFC, 0xFF, 
                    0xFF
                };
                uart_write_bytes(UART_NUM_0, gn_buf, 13);
            }

            /* 经度 */
            if (0 <= dtu_gps.longitude) {
                uint8_t lon_buf[20] = {
                    0xEE, 0xB1, 0x10, 0x00, 0x02, 0x00, 
                    0x07, 0x31, 0x31, 0x31, 0x2E, 0x31, 
                    0x31, 0x31, 0x31, 0x31, 0xFF, 0xFC, 
                    0xFF, 0xFF
                };
                sprintf((char *)&lon_buf[7], "%9.5f", dtu_gps.longitude);
                lon_buf[16] = 0xff;
                uart_write_bytes(UART_NUM_0, lon_buf, 20);
            }
            /* 纬度 */
            if (0 <= dtu_gps.latitude) {
                uint8_t lat_buf[20] = {
                    0xEE, 0xB1, 0x10, 0x00, 0x02, 0x00, 
                    0x08, 0x31, 0x31, 0x31, 0x2E, 0x31, 
                    0x31, 0x31, 0x31, 0x31, 0xFF, 0xFC, 
                    0xFF, 0xFF
                };
                sprintf((char *)&lat_buf[7], "%9.5f", dtu_gps.latitude);
                lat_buf[16] = 0xff;
                uart_write_bytes(UART_NUM_0, lat_buf, 20);
            }
        }
    }
}

/**
 * \brief set the work mode, in screen id4
 * \note  and the (rx_buf[0] == 0xEE && rx_buf[1] == 0xB1 && rx_buf[4] == 0x04)
 */
static void set_work_mode(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[6] == 0x17 && rx_buf[7] == 0x11 \
     && rx_buf[9] == 0xD6 && rx_buf[11] == 0xD3) { 
        /* 闹钟定时上传 */

        para.work_mode = WORK_MODE_ALARM;
        // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para)); 
        // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
        // FLASH_Write(FLASH_ADDR_Update_Mode, &para.work_mode, 1);  /* 需调用flash写函数 */
        nvs_para_save();
    } else if (rx_buf[6] == 0x17 && rx_buf[7] == 0x11 \
            && rx_buf[9] == 0xE4 && rx_buf[11] == 0xF4) { 
        /* 间隔上传模式 */

        para.work_mode = WORK_MODE_INTERVAL; 
        ESP_LOGI("HMI", "Work mode is %d", para.work_mode);
        // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
        // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
        // FLASH_Write(FLASH_ADDR_Update_Mode, &para.work_mode, 1);  /* 需调用flash写函数 */
        nvs_para_save();
    }
}

/**
 * \brief get the work mode details infomation, in screen id4
 * \note  and the (rx_buf[0] == 0xEE && rx_buf[1] == 0xB1 && rx_buf[4] == 0x04)
 */
static void get_work_mode_details(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[6] == 0x1C && rx_buf[7] == 0x10 && rx_buf[9] == 0x01) {
        /* 如果处于闹钟模式，点击详情进入画面7 */
        if (para.work_mode == WORK_MODE_ALARM) {  
            uint8_t sc7_buf[9] = {
                0xEE, 0xB1, 0x00, 0x00, 0x07, 0xFF, 
                0xFC, 0xFF, 0xFF
            };
            uart_write_bytes(UART_NUM_0, sc7_buf, 9);
            
            uint8_t alarm_buf[13] = {
                0xEE, 0xB1, 0x10, 0x00, 0x07, 0x00, 
                0x0C, 0x30, 0x31, 0xFF, 0xFC, 0xFF, 
                0xFF
            };

            uint8_t con_buf[] = {
                0x0C, 0x06, 0x0B, 0x0F, 0x15, 0x1A, 
                0x20, 0x23, 0x29, 0x2C
            };

            uint8_t sta_buf[12] = {
                0xEE, 0xB1, 0x03, 0x00, 0x07, 0x00, 
                0x08, 0x00, 0xFF, 0xFC, 0xFF, 0xFF
            };

            uint8_t cons_buf[] = {
                0x08, 0x09, 0x12, 0x13, 0x1D, 0x1E, 
                0x26, 0x27, 0x2F, 0x30
            };

            for (uint8_t i = 0; i < 5; i++) {
                /* 闹钟 时 */
                alarm_buf[6] = con_buf[i * 2];
                bcd2str((char *)&alarm_buf[7], para.alarm[i].hour);
                uart_write_bytes(UART_NUM_0,  alarm_buf, 13);
                
                /* 闹钟 分 */
                alarm_buf[6] = con_buf[i * 2 + 1];
                bcd2str((char *)&alarm_buf[7], para.alarm[i].min);
                uart_write_bytes(UART_NUM_0,  alarm_buf, 13);

                if (para.alarm[i].sta) {   /* TURN ON */
                    sta_buf[6] = cons_buf[i * 2];
                    uart_write_bytes(UART_NUM_0,  sta_buf, 12);
                } else {        /* TURN OFF */
                    sta_buf[6] = cons_buf[i * 2 + 1];
                    uart_write_bytes(UART_NUM_0,  sta_buf, 12);
                }
            }
        } else if (para.work_mode == WORK_MODE_INTERVAL) {  
            /* 如果处于间隔上传模式，点击详情进入画面8 */
            uint8_t sc8_buf[9] = {
                0xEE, 0xB1, 0x00, 0x00, 0x08, 0xFF, 
                0xFC, 0xFF, 0xFF
            };
            uart_write_bytes(UART_NUM_0,  sc8_buf, 9);

            /* 间隔时间-时 */
            uint8_t gap_buf[13] = {
                0xEE, 0xB1, 0x10, 0x00, 0x08, 0x00, 
                0x02, 0x30, 0x31, 0xFF, 0xFC, 0xFF, 
                0xFF
            };
            gap_buf[6] = 0x02;
            num2str((char *)&gap_buf[7], para.upld_intvl_set / 60);
            uart_write_bytes(UART_NUM_0,  gap_buf, 13);

            /* 间隔时间-分 */
            gap_buf[6] = 0x06;
            num2str((char *)&gap_buf[7], para.upld_intvl_set % 60);
            uart_write_bytes(UART_NUM_0,  gap_buf, 13);

            /* 上传时间段-早 */
            gap_buf[6] = 0x09;
            bcd2str((char *)&gap_buf[7], para.upld_start_time);
            uart_write_bytes(UART_NUM_0,  gap_buf, 13);

            /* 上传时间段-晚 */
            gap_buf[6] = 0x0C;
            bcd2str((char *)&gap_buf[7], para.upld_stop_time);
            uart_write_bytes(UART_NUM_0,  gap_buf, 13);
        }
    }
}

/**
 * \brief set device serial number, in screen id4
 * \note  and the (rx_buf[0] == 0xEE && rx_buf[1] == 0xB1 && rx_buf[4] == 0x04)
 */
static void set_dev_sn(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[6] == 0x02 && rx_buf[7] == 0x11) {
        uint16_t sn = atoi((char *)&rx_buf[8]);
        if (sn > 0 && sn <= 65000) {
            uint8_t sn_buf[17] = {
                0xEE, 0xB1, 0x10, 0x00, 0x04, 0x00, 
                0x05, 0xB1, 0xE0,0xBA, 0xC5, 0x4F, 
                0x4B, 0xFF, 0xFC, 0xFF, 0xFF
            };
            uart_write_bytes(UART_NUM_0, sn_buf, 17);
            // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
            // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
            // FLASH_Write(FLASH_ADDR_bianhao, &sn, 1);
            para.dev_sn = sn;
            nvs_para_save();
        } else {
            uint8_t err_buf[23] = {
                0xEE, 0xB1, 0x10, 0x00, 0x04, 0x00, 
                0x05, 0xB1, 0xE0, 0xBA, 0xC5, 0xC9, 
                0xE8, 0xD6, 0xC3, 0xB4, 0xED, 0xCE, 
                0xF3, 0xFF, 0xFC, 0xFF, 0xFF
            };
            uart_write_bytes(UART_NUM_0, err_buf, 23);
        }
    }
}

/**
 * \brief set device phase id, in screen id4
 * \note  and the (rx_buf[0] == 0xEE && rx_buf[1] == 0xB1 && rx_buf[4] == 0x04)
 */
static void set_dev_phase(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[6] == 0x0C && rx_buf[7] == 0x11) {
        uint8_t ph;
        uint8_t ph_buf[19] = {
            0xEE, 0xB1, 0x10, 0x00, 0x04, 0x00, 
            0x0D, 0x41,0xCF, 0xE0, 0x4F, 0x4B, 
            0xFF, 0xFC, 0xFF, 0xFF,0xFC, 0xFF, 
            0xFF
        };

        if (rx_buf[11] == 0xFC) {
            if (rx_buf[8] == 'a' || rx_buf[8] == 'b' || rx_buf[8] == 'c') {
                ph = rx_buf[8] - 0x60;
                ph_buf[7] = rx_buf[8] - 0x20;
            } else if (rx_buf[8] == 'A' || rx_buf[8] == 'B' || rx_buf[8] == 'C') {
                ph = rx_buf[8] - 0x40;
                ph_buf[7] = rx_buf[8];
            } else 
                ph = 0xff;
        } else 
            ph = 0xff;

        if (ph >= PHASE_A && ph <= PHASE_C) {
            uart_write_bytes(UART_NUM_0, ph_buf, 16);
            para.phase = ph;
            // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
            // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
            // FLASH_Write(FLASH_ADDR_Phase, &para.phase, 1);
            nvs_para_save();
        } else {
            *((uint32_t *)&ph_buf[7]) = SWAP_32(0xCFE0CEBB);
            *((uint32_t *)&ph_buf[11]) = SWAP_32(0xB4EDCEF3);
            uart_write_bytes(UART_NUM_0, ph_buf, 19);
        }
    }
}

/**
 * \brief 高级设置 get advanced para, in screen id4
 * \note  and the (rx_buf[0] == 0xEE && rx_buf[1] == 0xB1 && rx_buf[4] == 0x04)
 */
static void get_advanced_para(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[6] == 0x04 && rx_buf[7] == 0x10 \
     && rx_buf[8] == 0x00 && rx_buf[9] == 0x00)  {

        uint8_t clr_buf[11] = {
            0xEE, 0xB1, 0x10, 0x00, 0x05, 0x00, 
            0x0E, 0xFF, 0xFC, 0xFF, 0xFF
        };

        uint8_t tmp_buf[] = {
            0x0E, 0x06, 0x07, 0x09, 0x0B, 0x0D, 
            0x0F, 0x10, 0x11, 0x12
        };

        for (uint8_t i = 0; i < 10; i++) {
            clr_buf[6] = tmp_buf[i];
            uart_write_bytes(UART_NUM_0, clr_buf, 11);
        } 
        
        /* 告警上限 */
        if (para.curr_thres_max < 100) {
            uint8_t imax_buf[17] = {
                0xEE, 0xB1, 0x10, 0x00, 0x05, 0x00, 
                0x06, 0x31, 0x31,0x2E, 0x31, 0x31, 
                0x31, 0xFF, 0xFC, 0xFF, 0xFF
            };
            sprintf((char *)&imax_buf[7], "%6.3f", para.curr_thres_max);
            imax_buf[13] = 0xFF;
            uart_write_bytes(UART_NUM_0,  imax_buf, 17);
        }

        /* 告警下限 */
        if (para.curr_thres_min < 100) {
            uint8_t imin_buf[17] = {
                0xEE, 0xB1, 0x10, 0x00, 0x05, 0x00, 
                0x07, 0x31, 0x31,0x2E, 0x31, 0x31, 
                0x31, 0xFF, 0xFC, 0xFF, 0xFF
            };
            sprintf((char *)&imin_buf[7], "%6.3f", para.curr_thres_min);
            imin_buf[13] = 0xFF;
            uart_write_bytes(UART_NUM_0,  imin_buf, 17);
        }

        /* IP地址 */
        uint8_t ipaddr_buf[26] = {
            0xEE, 0xB1, 0x10, 0x00, 0x05, 0x00, 
            0x0B, 0x31, 0x31,0x31, 0x2E, 0x31, 
            0x31, 0x31, 0x2E, 0x31, 0x31, 0x31,
            0x2E, 0x31, 0x31, 0x31, 0xFF, 0xFC, 
            0xFF, 0xFF
        };

        uint8_t i = 0;
        
        for (i = 0; (('0' <= para.ip_addr[i] && para.ip_addr[i] <= '9')  \
          || para.ip_addr[i] == '.') && (i < 16); i++) {

            ipaddr_buf[7 + i] = para.ip_addr[i];
        }
        
        *((uint32_t *)&ipaddr_buf[7 + i]) = SWAP_32(0xFFFCFFFF);
        uart_write_bytes(UART_NUM_0,  ipaddr_buf, i + 11);

        /* 端口号 */
        uint8_t iport_buf[16] = {
            0xEE, 0xB1, 0x10, 0x00, 0x05, 0x00,
            0x0D, 0x31,0x32, 0x33, 0x34, 0x35,
            0xFF, 0xFC, 0xFF, 0xFF
        };

        for (i = 0; (para.ip_port[i] >= '0' && para.ip_port[i] <= '9' && i < 5); i++) {
            iport_buf[7 + i] = para.ip_port[i];
        }
        *((uint32_t *)&iport_buf[7 + i]) = SWAP_32(0xFFFCFFFF);
        uart_write_bytes(UART_NUM_0,  iport_buf, i + 11);

        /* 工号 */
        uint8_t id_buf[18] = {
            0xEE, 0xB1, 0x10, 0x00, 0x05, 0x00, 
            0x09, 0x47, 0x57, 0x30, 0x30, 0x30, 
            0x30, 0x31, 0xFF, 0xFC, 0xFF, 0xFF
        };
        memcpy(id_buf + 7, para.empno, 7);
        uart_write_bytes(UART_NUM_0,  id_buf, 18);
    }
}

/**
 * \brief 刷新 get para refresh, in screen id4
 * \note  and the (rx_buf[0] == 0xEE && rx_buf[1] == 0xB1 && rx_buf[4] == 0x04)
 */
static void get_para_refresh(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[6] == 0x07 && rx_buf[7] == 0x10 \
     && rx_buf[8] == 0x02 && rx_buf[9] == 0x0D) {
        
        uint8_t clr_buf[11] = {
            0xEE, 0xB1, 0x10, 0x00, 0x04, 0x00, 
            0x05, 0xFF, 0xFC, 0xFF, 0xFF
        };

        uint8_t tmp_buf[] = {
            0x05, 0x0D, 0x0F, 0x02, 0x0C, 0x0E
        };

        for (uint8_t i = 0; i < 6; i++) {
            clr_buf[6] = tmp_buf[i];
            uart_write_bytes(UART_NUM_0, clr_buf, 11);
        }

        uint8_t no_buf[16] = {
            0xEE, 0xB1, 0x10, 0x00, 0x04, 0x00, 
            0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 
            0xFF, 0xFC, 0xFF, 0xFF
        };
        sprintf((char *)&no_buf[7], "%5d", para.dev_sn);
        no_buf[12] = 0xff;
        uart_write_bytes(UART_NUM_0,  no_buf, 16);

        uint8_t ph_buf[12] = {
            0xEE, 0xB1, 0x10, 0x00, 0x04, 0x00, 
            0x0C, 0x41, 0xFF, 0xFC, 0xFF, 0xFF
        };
        ph_buf[7] = para.phase + '@';
        uart_write_bytes(UART_NUM_0,  ph_buf, 12);

        if (para.work_mode == WORK_MODE_ALARM) {
            uint8_t md_buf[23] = {
                0xEE, 0xB1, 0x10, 0x00, 0x04, 0x00, 
                0x17, 0xC4, 0xD6, 0xD6, 0xD3, 0xB6,
                0xA8, 0xCA, 0xB1, 0xC9, 0xCF, 0xB4, 
                0xAB, 0xFF, 0xFC, 0xFF, 0xFF
            };
            uart_write_bytes(UART_NUM_0,  md_buf, 23);
        } else if (para.work_mode == WORK_MODE_INTERVAL) {
            uint8_t md_buf[23] = {
                0xEE, 0xB1, 0x10, 0x00, 0x04, 0x00, 
                0x17, 0xBC, 0xE4, 0xB8, 0xF4, 0xCA,
                0xB1, 0xBC, 0xE4, 0xC9, 0xCF, 0xB4, 
                0xAB, 0xFF, 0xFC, 0xFF, 0xFF
            };
            uart_write_bytes(UART_NUM_0,  md_buf, 23);
        }
    }
}

/**
 * \brief set the maxium current threshold value, in screen id5
 * \note  and the (rx_buf[4] == 0x05)
 */
static void set_curr_thres_max(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[6] == 0x06 && rx_buf[7] == 0x11) {
        uint8_t ok_buf[15] = {
            0xEE, 0xB1, 0x10, 0x00, 0x05, 0x00, 
            0x0E, 0xB3,0xC9, 0xB9, 0xA6, 0xFF, 
            0xFC, 0xFF, 0xFF
        };

        uint8_t fail_buf[15] = {
            0xEE, 0xB1, 0x10, 0x00, 0x05, 0x00, 
            0x0E, 0xB4,0xED, 0xCE, 0xF3, 0xFF, 
            0xFC, 0xFF, 0xFF
        };

        if (rx_buf[15] == 0xFC || rx_buf[16] == 0xFC) {
            para.curr_thres_max = atof((char *)&rx_buf[8]);
            uart_write_bytes(UART_NUM_0, ok_buf, 15);
        } else {
            uart_write_bytes(UART_NUM_0, fail_buf, 15);
        } 

        if (para.curr_thres_max < para.curr_thres_min) {
            para.curr_thres_min = 0.0;
            uart_write_bytes(UART_NUM_0, fail_buf, 15);
        }

        // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para)); 
        // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
        // FLASH_Write(FLASH_ADDR_IO_Threshold_MAX, &para.curr_thres_max, 2);
        nvs_para_save();
    }
}

/**
 * \brief set the minium current threshold value, in screen id5
 * \note  and the (rx_buf[4] == 0x05)
 */
static void set_curr_thres_min(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[6] == 0x07 && rx_buf[7] == 0x11) {
        uint8_t ok_buf[15] = {
            0xEE, 0xB1, 0x10, 0x00, 0x05, 0x00,
            0x0F, 0xB3,0xC9, 0xB9, 0xA6, 0xFF, 
            0xFC, 0xFF, 0xFF
        };

        uint8_t fail_buf[15] = {
            0xEE, 0xB1, 0x10, 0x00, 0x05, 0x00, 
            0x0F, 0xB4,0xED, 0xCE, 0xF3, 0xFF, 
            0xFC, 0xFF, 0xFF
        };

        if (rx_buf[15] == 0xFC || rx_buf[16] == 0xFC) {
            para.curr_thres_min = atof((char *)&rx_buf[8]);
            uart_write_bytes(UART_NUM_0, ok_buf, 15);
        } else {
            uart_write_bytes(UART_NUM_0, fail_buf, 15);
        } 

        if (para.curr_thres_min >= para.curr_thres_max) {
            para.curr_thres_min = 0.0;
            uart_write_bytes(UART_NUM_0, fail_buf, 15);
        }

        // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
        // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
        // FLASH_Write(FLASH_ADDR_IO_Threshold_MAX, &para.curr_thres_max, 2);
        nvs_para_save();
    }
}

/**
 * \brief set ip address, in screen id5
 * \note  and the (rx_buf[4] == 0x05)
 */
static void set_ip_addr(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[6] == 0x0B && rx_buf[7] == 0x11) {
        /* 4G IP地址 */
        uint8_t ok_buf[15] = {
            0xEE, 0xB1, 0x10, 0x00, 0x05, 0x00, 
            0x11, 0xB3, 0xC9, 0xB9, 0xA6, 0xFF, 
            0xFC, 0xFF, 0xFF
        };
        uint8_t fail_buf[15] = {
            0xEE, 0xB1, 0x10, 0x00, 0x05, 0x00, 
            0x11, 0xB4,0xED, 0xCE, 0xF3, 0xFF, 
            0xFC, 0xFF, 0xFF
        };
        
        uint8_t dot_nbr = 0;
        for (uint8_t i = 8; i < 23; i++) {
            if (('0' <= rx_buf[i] && rx_buf[i] <= '9') || rx_buf[i] == '.') {
                para.ip_addr[i - 8] = rx_buf[i];
                if (rx_buf[i] == '.')
                    dot_nbr++;
            } else 
                para.ip_addr[i - 8] = 0x00;
        }

        if (dot_nbr == 3) {
            uart_write_bytes(UART_NUM_0, ok_buf, 15);
            // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para)); 
            // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
            nvs_para_save();

            /* 申请重启4G模块 */
            if (xEventGroupGetBits(m4g_state_handle) & M4G_ST_POWER) {
                xEventGroupClearBits(m4g_state_handle, M4G_ST_POWER);
                xEventGroupSetBits(m4g_state_handle, M4G_ST_SET_PWRON | M4G_ST_RD_CSQ | M4G_ST_RD_GPS \
                    | M4G_ST_TX_MSG_HRT | M4G_ST_TX_MSG_CHK | M4G_ST_TX_MSG_STA);
            }
        } else
            uart_write_bytes(UART_NUM_0, fail_buf, 15);
    }
}

/**
 * \brief set ip port, in screen id5
 * \note  and the (rx_buf[4] == 0x05)
 */
static void set_ip_port(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[6] == 0x0D && rx_buf[7] == 0x11) {
        /* 端口号 */
        uint8_t ok_buf[15] = {
            0xEE, 0xB1, 0x10, 0x00, 0x05, 0x00, 
            0x12, 0xB3,0xC9, 0xB9, 0xA6, 0xFF, 
            0xFC, 0xFF, 0xFF
        };

        for (uint8_t i = 8; i < 13; i++) {
            if ('0' <= rx_buf[i] && rx_buf[i] <= '9')
                para.ip_port[i - 8] = rx_buf[i];
            else
                para.ip_port[i - 8] = 0x00;
        }
        // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
        // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
        nvs_para_save();

        uart_write_bytes(UART_NUM_0, ok_buf, 15);

        /* 申请重启4G模块 */
        if (xEventGroupGetBits(m4g_state_handle) & M4G_ST_POWER) {
            xEventGroupClearBits(m4g_state_handle, M4G_ST_POWER);
            xEventGroupSetBits(m4g_state_handle, M4G_ST_SET_PWRON | M4G_ST_RD_CSQ | M4G_ST_RD_GPS \
                | M4G_ST_TX_MSG_HRT | M4G_ST_TX_MSG_CHK | M4G_ST_TX_MSG_STA);
        }
    }
}

/**
 * \brief 工号设置 set the number of employee, in screen id5
 * \note  and the (rx_buf[4] == 0x05)
 */
static void set_employee_num(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[6] == 0x09 && rx_buf[7] == 0x11) {
        /* 工号设置 */
        if (rx_buf[17] == 0xFC) {
            for (uint8_t i = 0; i < 8; i++) {
                para.empno[i] = rx_buf[8 + i];
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                // FLASH_Write(FLASH_ADDR_WorkerName + 2 * i, &para.empno[i], 1);
                nvs_para_save();
            }
            
            uint8_t ok_buf[15] = {
                0xEE, 0xB1, 0x10, 0x00, 0x05, 0x00, 0x10, 0xB3,
                0xC9, 0xB9, 0xA6, 0xFF, 0xFC, 0xFF, 0xFF
            };
            uart_write_bytes(UART_NUM_0, ok_buf, 15);
        } else {
            uint8_t buf_Error[15] = {
                0xEE, 0xB1, 0x10, 0x00, 0x05, 0x00, 0x10, 0xB4,
                0xED, 0xCE, 0xF3, 0xFF, 0xFC, 0xFF, 0xFF
            };
            uart_write_bytes(UART_NUM_0, buf_Error, 15);
        }
    }
}

/**
 * \brief 刷新 get para echo, in screen id5
 * \note  and the (rx_buf[4] == 0x05)
 */
static void get_para_echo(uint8_t *rx_buf)
{
    uint8_t i;

    assert(rx_buf);

    if ((rx_buf[6] == 0x15 && rx_buf[7] == 0x10 && rx_buf[8] == 0x02 && rx_buf[9] == 0x0D) \
     || (rx_buf[6] == 0x04 && rx_buf[7] == 0x10 && rx_buf[8] == 0x00 && rx_buf[9] == 0x01)) {
        /* 刷新 */
        uint8_t clr_buf[11] = {
            0xEE, 0xB1, 0x10, 0x00, 0x05, 0x00, 
            0x0E, 0xFF, 0xFC, 0xFF, 0xFF
        };
        uint8_t tmp_buf[] = {
            0x0E, 0x06, 0x07, 0x09, 0x0B, 0x0D, 
            0x0F, 0x10, 0x11, 0x12
        };

        for (uint8_t i = 0; i < 10; i++) {
            clr_buf[6] = tmp_buf[i];
            uart_write_bytes(UART_NUM_0, clr_buf, 11);
        } 

        /* 告警上限 */
        if (para.curr_thres_max < 100) { 
            uint8_t imax_buf[17] = {
                0xEE, 0xB1, 0x10, 0x00, 0x05, 0x00, 
                0x06, 0x31, 0x31, 0x2E, 0x31, 0x31, 
                0x31, 0xFF, 0xFC, 0xFF, 0xFF
            };
            sprintf((char *)&imax_buf[7], "%6.3f", para.curr_thres_max);
            imax_buf[13] = 0xff;
            uart_write_bytes(UART_NUM_0, imax_buf, 17);
        } 

        /* 告警下限 */
        if (para.curr_thres_min < 100) {
            uint8_t imin_buf[17] = {
                0xEE, 0xB1, 0x10, 0x00, 0x05, 0x00, 
                0x07, 0x31, 0x31, 0x2E, 0x31, 0x31, 
                0x31, 0xFF, 0xFC, 0xFF, 0xFF
            };
            sprintf((char *)&imin_buf[7], "%6.3f", para.curr_thres_min);
            imin_buf[13] = 0xff;
            uart_write_bytes(UART_NUM_0, imin_buf, 17);
        }

        /* IP地址 */
        uint8_t ipaddr_buf[26] = {
            0xEE, 0xB1, 0x10, 0x00, 0x05, 0x00, 
            0x0B, 0x31, 0x31, 0x31, 0x2E, 0x31, 
            0x31, 0x31, 0x2E, 0x31, 0x31, 0x31,
            0x2E, 0x31, 0x31, 0x31, 0xFF, 0xFC, 
            0xFF, 0xFF
        };
        for (i = 0; (('0' <= para.ip_addr[i] && para.ip_addr[i] <= '9') \
                  || (para.ip_addr[i] == '.')) && (i < 16); i++) {
            ipaddr_buf[7 + i] = para.ip_addr[i];
        }
        *((uint32_t *)&ipaddr_buf[7 + i]) = SWAP_32(0xFFFCFFFF);
        uart_write_bytes(UART_NUM_0, ipaddr_buf, i + 11);
        
        /* 端口号 */
        uint8_t iport_buf[16] = {
            0xEE, 0xB1, 0x10, 0x00, 0x05, 0x00, 
            0x0D, 0x31, 0x32, 0x33, 0x34, 0x35, 
            0xFF, 0xFC, 0xFF, 0xFF
        };
        for (i = 0; para.ip_port[i] >= '0' && para.ip_port[i] <= '9' && i < 5; i++) {
            iport_buf[7 + i] = para.ip_port[i];
        }
        *((uint32_t *)&iport_buf[7 + i]) = SWAP_32(0xFFFCFFFF);
        uart_write_bytes(UART_NUM_0, iport_buf, i + 11);

        /* 工号 */
        uint8_t empno_buf[18] = {
            0xEE, 0xB1, 0x10, 0x00, 0x05, 0x00, 
            0x09, 0x47, 0x57, 0x30, 0x30, 0x30, 
            0x30, 0x31, 0xFF, 0xFC, 0xFF, 0xFF
        };
        memcpy(empno_buf + 7, para.empno, 7);
        uart_write_bytes(UART_NUM_0, empno_buf, 18);

        /* GPS经度 */
        if (0 < dtu_gps.longitude_abs && dtu_gps.longitude_abs < 100) {
            uint8_t gps_buf[20] = {
                0xEE, 0xB1, 0x10, 0x00, 0x05, 0x00, 
                0x10, 0x31, 0x31, 0x2E, 0x31, 0x31, 
                0x31, 0x31, 0x31, 0x31, 0xFF, 0xFC, 
                0xFF, 0xFF
            };
            sprintf((char *)&gps_buf[7], "%9.6f", dtu_gps.longitude_abs);
            gps_buf[16] = 0xff;
            uart_write_bytes(UART_NUM_0, gps_buf, 20);
        }
    }
}

/**
 * \brief 校正, in screen id6
 */
static void set_corr_process(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[0] == 0xEE && rx_buf[1] == 0xB1 && rx_buf[4] == 0x06 \
     && rx_buf[6] == 0x03 && rx_buf[8] == 0x02 && rx_buf[9] == 0x0D) {
        curr_cal = 1;               /* 开始校正 */
        run_time.cali_tt = 40;      /* 倒计时40s */

        /* 设置定时器为40s */
        uint8_t t40s_buf[15] = {
            0xEE, 0xB1, 0x40, 0x00, 0x06, 0x00, 
            0x05, 0x00, 0x00,  0x00, 0x28, 0xFF, 
            0xFC, 0xFF, 0xFF
        };
        uart_write_bytes(UART_NUM_0, t40s_buf, 15);
        
        /* 开始倒计时 */
        uint8_t tsta_buf[11] = {
            0xEE, 0xB1, 0x41, 0x00, 0x06, 0x00, 
            0x05, 0xFF, 0xFC, 0xFF, 0xFF
        };
        uart_write_bytes(UART_NUM_0, tsta_buf, 11);
    }
}

#if 0
/**
 * \brief 闹钟1时, in screen id7
 */
static void set_alarm_hour1(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[4] == 0x07 && rx_buf[6] == 0x0C) {
        /* 闹钟1时 */
        if (rx_buf[11] == 0xFC) {
            if (rx_buf[8] >= '0' && rx_buf[8] <= '9') {
                para.alarm[0].hour = rx_buf[8] - 0x30;
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                // FLASH_Write(FLASH_Alarm1_Hour, &para.alarm[0].hour, 1);
                nvs_para_save();
            }
        } else if (rx_buf[12] == 0xFC) {
            if (rx_buf[8] >= '0' && rx_buf[8] <= '9' \
             && rx_buf[9] >= '0' && rx_buf[9] <= '9') {
                para.alarm[0].hour = str2bcd2((char *)&rx_buf[8]);
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                // FLASH_Write(FLASH_Alarm1_Hour, &para.alarm[0].hour, 1);
                nvs_para_save();
            }
        }
    }
}

/**
 * \brief 闹钟1分, in screen id7
 */
static void set_alarm_min1(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[4] == 0x07 && rx_buf[6] == 0x06) {
        /* 闹钟1分 */
        if (rx_buf[11] == 0xFC) {
            if ((rx_buf[8] >= '0') && (rx_buf[8] <= '9')) {
                para.alarm[0].min = rx_buf[8] - 0x30;
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                // FLASH_Write(FLASH_Alarm1_Min, &para.alarm[0].min, 1);
                nvs_para_save();
            }
        } else if (rx_buf[12] == 0xFC) {
            if ((rx_buf[8] >= '0') && (rx_buf[8] <= '9') \
             && (rx_buf[9] >= '0') && (rx_buf[9] <= '9')) {
                para.alarm[0].min = str2bcd2((char *)&rx_buf[8]);
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                // FLASH_Write(FLASH_Alarm1_Min, &para.alarm[0].min, 1);
                nvs_para_save();
            }
        }
    }
}

/**
 * \brief 闹钟2时, in screen id7
 */
static void set_alarm_hour2(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[4] == 0x07 && rx_buf[6] == 0x0B) {
        /* 闹钟2时 */
        if (rx_buf[11] == 0xFC) {
            if ((rx_buf[8] >= '0') && (rx_buf[8] <= '9')) {
                para.alarm[1].hour = rx_buf[8] - 0x30;
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para)); 
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                // FLASH_Write(FLASH_Alarm2_Hour, &para.alarm[1].hour, 1);
                nvs_para_save();
            }
        } else if (rx_buf[12] == 0xFC) {
            if ((rx_buf[8] >= '0') && (rx_buf[8] <= '9') \
             && (rx_buf[9] >= '0') && (rx_buf[9] <= '9')) {
                para.alarm[1].hour = str2bcd2((char *)&rx_buf[8]);
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                // FLASH_Write(FLASH_Alarm2_Hour, &para.alarm[1].hour, 1);
                nvs_para_save();
            }
        }
    }
}

/**
 * \brief 闹钟2分, in screen id7
 */
static void set_alarm_min2(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[4] == 0x07 && rx_buf[6] == 0x0F) {
        /* 闹钟2分 */
        if (rx_buf[11] == 0xFC) {
            if ((rx_buf[8] >= '0') && (rx_buf[8] <= '9')) {
                para.alarm[1].min = rx_buf[8] - 0x30;
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                // FLASH_Write(FLASH_Alarm2_Min, &para.alarm[1].min, 1);
                nvs_para_save();
            }
        } else if (rx_buf[12] == 0xFC) {
            if ((rx_buf[8] >= '0') && (rx_buf[8] <= '9') \
             && (rx_buf[9] >= '0') && (rx_buf[9] <= '9')) {
                para.alarm[1].min = str2bcd2((char *)&rx_buf[8]);
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                // FLASH_Write(FLASH_Alarm2_Min, &para.alarm[1].min, 1);
                nvs_para_save();
            }
        }
    }
}

/**
 * \brief 闹钟3时, in screen id7
 */
static void set_alarm_hour3(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[4] == 0x07 && rx_buf[6] == 0x15) {
        /* 闹钟3时 */
        if (rx_buf[11] == 0xFC) {
            if ((rx_buf[8] >= '0') && (rx_buf[8] <= '9')) {
                para.alarm[2].hour = rx_buf[8] - 0x30;
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                // FLASH_Write(FLASH_Alarm3_Hour, &para.alarm[2].hour, 1);
                nvs_para_save();
            }
        } else if (rx_buf[12] == 0xFC) {
            if ((rx_buf[8] >= '0') && (rx_buf[8] <= '9') \
             && (rx_buf[9] >= '0') && (rx_buf[9] <= '9')) {
                para.alarm[2].hour = str2bcd2((char *)&rx_buf[8]);
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                // FLASH_Write(FLASH_Alarm3_Hour, &para.alarm[2].hour, 1);
                nvs_para_save();
            }
        }
    }
}

/**
 * \brief 闹钟3分, in screen id7
 */
static void set_alarm_min3(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[4] == 0x07 && rx_buf[6] == 0x1A) {
        /* 闹钟3分 */
        if (rx_buf[11] == 0xFC) {
            if ((rx_buf[8] >= '0') && (rx_buf[8] <= '9')) {
                para.alarm[2].min = rx_buf[8] - 0x30;
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                // FLASH_Write(FLASH_Alarm3_Min, &para.alarm[2].min, 1);
                nvs_para_save();
            }
        } else if (rx_buf[12] == 0xFC) {
            if ((rx_buf[8] >= '0') && (rx_buf[8] <= '9') \
             && (rx_buf[9] >= '0') && (rx_buf[9] <= '9')) {
                para.alarm[2].min = str2bcd2((char *)&rx_buf[8]);
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                // FLASH_Write(FLASH_Alarm3_Min, &para.alarm[2].min, 1);
                nvs_para_save();
            }
        }
    }
}

/**
 * \brief 闹钟4时, in screen id7
 */
static void set_alarm_hour4(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[4] == 0x07 && rx_buf[6] == 0x20) {
        /* 闹钟4时 */
        if (rx_buf[11] == 0xFC) {
            if ((rx_buf[8] >= '0') && (rx_buf[8] <= '9')) {
                para.alarm[3].hour = rx_buf[8] - 0x30;
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                // FLASH_Write(FLASH_Alarm4_Hour, &para.alarm[3].hour, 1);
                nvs_para_save();
            }
        } else if (rx_buf[12] == 0xFC) {
            if ((rx_buf[8] >= '0') && (rx_buf[8] <= '9') \
             && (rx_buf[9] >= '0') && (rx_buf[9] <= '9')) {
                para.alarm[3].hour = str2bcd2((char *)&rx_buf[8]);
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                // FLASH_Write(FLASH_Alarm4_Hour, &para.alarm[3].hour, 1);
                nvs_para_save();
            }
        }
    }
}

/**
 * \brief 闹钟4分, in screen id7
 */
static void set_alarm_min4(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[4] == 0x07 && rx_buf[6] == 0x23) {
        /* 闹钟4分 */
        if (rx_buf[11] == 0xFC) {
            if ((rx_buf[8] > '0') && (rx_buf[8] <= '9')) {
                para.alarm[3].min = rx_buf[8] - 0x30;
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                // FLASH_Write(FLASH_Alarm4_Min, &para.alarm[3].min, 1);
                nvs_para_save();
            }
        } else if (rx_buf[12] == 0xFC) {
            if ((rx_buf[8] > '0') && (rx_buf[8] <= '9') \
             && (rx_buf[9] >= '0') && (rx_buf[9] <= '9')) {
                para.alarm[3].min = str2bcd2((char *)&rx_buf[8]);
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                // FLASH_Write(FLASH_Alarm4_Min, &para.alarm[3].min, 1);
                nvs_para_save();
            }
        }
    }
}

/**
 * \brief 闹钟5时, in screen id7
 */
static void set_alarm_hour5(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[4] == 0x07 && rx_buf[6] == 0x29) {
        /* 闹钟5时 */
        if (rx_buf[11] == 0xFC) {
            if ((rx_buf[8] >= '0') && (rx_buf[8] <= '9')) {
                para.alarm[4].hour = rx_buf[8] - 0x30;
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                // FLASH_Write(FLASH_Alarm5_Hour, &para.alarm[4].hour, 1);
                nvs_para_save();
            }
        } else if (rx_buf[12] == 0xFC) {
            if ((rx_buf[8] >= '0') && (rx_buf[8] <= '9') \
             && (rx_buf[9] >= '0') && (rx_buf[9] <= '9')) {
                para.alarm[4].hour = str2bcd2((char *)&rx_buf[8]);
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                // FLASH_Write(FLASH_Alarm5_Hour, &para.alarm[4].hour, 1);
                nvs_para_save();
            }
        }
    }
}

/**
 * \brief 闹钟5分, in screen id7
 */
static void set_alarm_min5(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[4] == 0x07 && rx_buf[6] == 0x2C) {
        /* 闹钟5分 */
        if (rx_buf[11] == 0xFC) {
            if ((rx_buf[8] >= '0') && (rx_buf[8] <= '9')) {
                para.alarm[4].min = rx_buf[8] - 0x30;
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                // FLASH_Write(FLASH_Alarm5_Min, &para.alarm[4].min, 1);
                nvs_para_save();
            }
        } else if (rx_buf[12] == 0xFC) {
            if ((rx_buf[8] >= '0') && (rx_buf[8] <= '9') \
             && (rx_buf[9] >= '0') && (rx_buf[9] <= '9')) {
                para.alarm[4].min = str2bcd2((char *)&rx_buf[8]);
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                // FLASH_Write(FLASH_Alarm5_Min, &para.alarm[4].min, 1);
                nvs_para_save();
            }
        }
    }
}



/**
 * \brief 闹钟1开关, in screen id7
 */
static void set_alarm_sta1(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[4] == 0x07 && rx_buf[6] == 0x02 && rx_buf[8] == 0x01) {
        /* 闹钟1开关 */
        if (rx_buf[9] == 0x00 || rx_buf[9] == 0x01) {
            para.alarm[0].sta = rx_buf[9];
        
            // FLASH_Write(FLASH_Alarm1_State, &para.alarm[0].sta, 1); 
            // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
            // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
            nvs_para_save();
        }
    }
}

/**
 * \brief 闹钟2开关, in screen id7
 */
static void set_alarm_sta2(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[4] == 0x07 && rx_buf[6] == 0x14 && rx_buf[8] == 0x01) {
        /* 闹钟2开关 */
        if (rx_buf[9] == 0x00 || rx_buf[9] == 0x01) {
            para.alarm[1].sta = rx_buf[9];
            // FLASH_Write(FLASH_Alarm1_State, &para.alarm[0].sta, 1);
            // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para)); 
            // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
            nvs_para_save();
        }
        
    }
}

/**
 * \brief 闹钟3开关, in screen id7
 */
static void set_alarm_sta3(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[4] == 0x07 && rx_buf[6] == 0x1f && rx_buf[8] == 0x01) {
        /* 闹钟3开关 */
        if (rx_buf[9] == 0x00 || rx_buf[9] == 0x01) {
            para.alarm[2].sta = rx_buf[9];
        
            // FLASH_Write(FLASH_Alarm1_State, &para.alarm[0].sta, 1);
            // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
            // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
            nvs_para_save();
        }
    }
}

/**
 * \brief 闹钟4开关, in screen id7
 */
static void set_alarm_sta4(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[4] == 0x07 && rx_buf[6] == 0x28 && rx_buf[8] == 0x01) {
        /* 闹钟1开关 */
        if (rx_buf[9] == 0x00 || rx_buf[9] == 0x01) {
            para.alarm[3].sta = rx_buf[9];
        
            // FLASH_Write(FLASH_Alarm1_State, &para.alarm[0].sta, 1);
            // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
            // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
            nvs_para_save();
        }
    }
}

/**
 * \brief 闹钟5开关, in screen id7
 */
static void set_alarm_sta5(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[4] == 0x07 && rx_buf[6] == 0x31 && rx_buf[8] == 0x01) {
        /* 闹钟5开关 */
        if (rx_buf[9] == 0x00 || rx_buf[9] == 0x01) {
            para.alarm[4].sta = rx_buf[9];
        
            // FLASH_Write(FLASH_Alarm1_State, &para.alarm[0].sta, 1);
            // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
            // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
            nvs_para_save();
        }
    }
}
#endif 

/**
 * \brief 闹钟时间, in screen id7
 */
static void set_alarm_info(uint8_t *rx_buf)
{
    const uint8_t hour_sign[5] = {0x0C, 0x0B, 0x15, 0x20, 0x29};
    const uint8_t min_sign[5] = {0x06, 0x0F, 0x1A, 0x23, 0x2C};
    const uint8_t sta_sign[5] = {0x02, 0x14, 0x1F, 0x28, 0x31};
    assert(rx_buf);

    for (uint8_t i = 0; i < 5; i++) {
        if (rx_buf[4] == 0x07 && rx_buf[6] == hour_sign[i]) {
            if (rx_buf[11] == 0xFC) {
                if ((rx_buf[8] >= '0') && (rx_buf[8] <= '9')) {
                    para.alarm[i].hour = rx_buf[8] - 0x30;
                    // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                    // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                    // FLASH_Write(FLASH_Alarm5_Hour, &para.alarm[4].hour, 1);
                    nvs_para_save();
                }
            } else if (rx_buf[12] == 0xFC) {
                if ((rx_buf[8] >= '0') && (rx_buf[8] <= '9') \
                 && (rx_buf[9] >= '0') && (rx_buf[9] <= '9')) {
                    para.alarm[i].hour = str2bcd2((char *)&rx_buf[8]);
                    // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                    // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                    // FLASH_Write(FLASH_Alarm5_Hour, &para.alarm[4].hour, 1);
                    nvs_para_save();
                }
            }
        } else if (rx_buf[4] == 0x07 && rx_buf[6] == min_sign[i]) {
            if (rx_buf[11] == 0xFC) {
                if ((rx_buf[8] >= '0') && (rx_buf[8] <= '9')) {
                    para.alarm[i].min = rx_buf[8] - 0x30;
                    // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                    // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                    // FLASH_Write(FLASH_Alarm5_Min, &para.alarm[4].min, 1);
                    nvs_para_save();
                }
            } else if (rx_buf[12] == 0xFC) {
                if ((rx_buf[8] >= '0') && (rx_buf[8] <= '9') \
                 && (rx_buf[9] >= '0') && (rx_buf[9] <= '9')) {
                    para.alarm[i].min = str2bcd2((char *)&rx_buf[8]);
                    // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                    // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                    // FLASH_Write(FLASH_Alarm5_Min, &para.alarm[4].min, 1);
                    nvs_para_save();
                }
            }
        } else if (rx_buf[4] == 0x07 && rx_buf[6] == sta_sign[i] \
                && rx_buf[8] == 0x01) {

            if (rx_buf[9] == 0x00 || rx_buf[9] == 0x01) {
                para.alarm[i].sta = rx_buf[9];
            
                // FLASH_Write(FLASH_Alarm1_State, &para.alarm[0].sta, 1); 
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                nvs_para_save();
            }
        }
    }
}

/**
 * \brief 设置时间间隔-时, in screen id8
 */
static void set_intvl_hour(uint8_t *rx_buf)
{
    
    assert(rx_buf);

    if (rx_buf[4] == 0x08 && rx_buf[6] == 0x02) {       
        /* 设置时间间隔-时 */
        if (rx_buf[11] == 0xFC) {
            if (rx_buf[8] >= '0' && rx_buf[8] <= '9') {
                t_hour[0] = 0x30;
                t_hour[1] = rx_buf[8];

                para.upld_intvl_set = str2num2((char *)t_hour) * 60 + str2num2((char *)t_min);
                // FLASH_Write(FLASH_ADDR_jiange_Hour, &para.upld_intvl_set, 1);
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                nvs_para_save();
            }
        } else if (rx_buf[12] == 0xFC) {
            if (rx_buf[8] >= '0' && rx_buf[8] <= '9' && rx_buf[9] >= '0' && rx_buf[9] <= '9') {
                t_hour[0] = rx_buf[8];
                t_hour[1] = rx_buf[9];
                para.upld_intvl_set = str2num2((char *)t_hour) * 60 + str2num2((char *)t_min);
                // FLASH_Write(FLASH_ADDR_jiange_Hour, &jiange_Hour_fbuf, 1);
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                nvs_para_save();
            }
        }
        batt_life_update();
    }
}

/**
 * \brief 设置时间间隔-分, in screen id8
 */
static void set_intvl_min(uint8_t *rx_buf)
{
    
    assert(rx_buf);

    if (rx_buf[4] == 0x08 && rx_buf[6] == 0x06) { 
        /* 设置时间间隔-分 */
        if (rx_buf[11] == 0xFC) {
            if ((rx_buf[8] > '0') && (rx_buf[8] <= '9')) {
                t_min[0] = 0x30;
                t_min[1] = rx_buf[8];
                para.upld_intvl_set = str2num2((char *)t_hour) * 60 + str2num2((char *)t_min);
                // FLASH_Write(FLASH_ADDR_jiange_Min, &para.upld_intvl_set, 1);
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                nvs_para_save();
            }
        } else if (rx_buf[12] == 0xFC) {
            if (rx_buf[8] > '0' && rx_buf[8] <= '9' && rx_buf[9] >= '0' && rx_buf[9] <= '9') {
                t_min[0] = rx_buf[8];
                t_min[1] = rx_buf[9];
                uint8_t gap_buf[15] = {
                    0xEE, 0xB1, 0x10, 0x00, 0x04, 0x00, 0x0F, 0xB3,
                    0xC9, 0xB9, 0xA6, 0xFF, 0xFC, 0xFF, 0xFF
                };
                uart_write_bytes(UART_NUM_0, gap_buf, 15);
                para.upld_intvl_set = str2num2((char *)t_hour) * 60 + str2num2((char *)t_min);
                // FLASH_Write(FLASH_ADDR_jiange_Min, &para.upld_intvl_set, 1);
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                nvs_para_save();
            }
        }
        batt_life_update();
    }
}

/**
 * \brief 设置时间段-Start, in screen id8
 */
static void set_upld_start_time(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[4] == 0x08 && rx_buf[6] == 0x09) {                    
        /* 上传时间段 */
        if (rx_buf[11] == 0xFC) {
            if (rx_buf[8] > '0' && rx_buf[8] <= '9') {
                t_hour[0] = 0x30;
                t_hour[1] = rx_buf[8];
                para.upld_start_time = str2bcd2((char *)t_hour);
                // FLASH_Write(FLASH_ADDR_Update_EarlyTim, &para.upld_start_time, 1);
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                nvs_para_save();
            }
        } else if (rx_buf[12] == 0xFC) {
            if (rx_buf[8] > '0' && rx_buf[8] <= '9' \
             && rx_buf[9] >= '0' && rx_buf[9] <= '9') {
                t_hour[0] = rx_buf[8];
                t_hour[1] = rx_buf[9];
                para.upld_start_time = str2bcd2((char *)t_hour);
                // FLASH_Write(FLASH_ADDR_Update_EarlyTim, &para.upld_start_time, 1);
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                nvs_para_save();
            }
        } 
    }
}

/**
 * \brief 设置时间段-Stop, in screen id8
 */
static void set_upld_stop_time(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[4] == 0x08 && rx_buf[6] == 0x0C) {
        if (rx_buf[11] == 0xFC) {
            if (rx_buf[8] > '0' && rx_buf[8] <= '9') {
                t_hour[0] = 0x30;
                t_hour[1] = rx_buf[8];
                para.upld_stop_time = str2bcd2((char *)t_hour);
                // FLASH_Write(FLASH_ADDR_Update_LatelyTim, &para.upld_stop_time, 1);
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                nvs_para_save();
            }
        } else if (rx_buf[12] == 0xFC) {
            if (rx_buf[8] > '0' && rx_buf[8] <= '9' && 
                rx_buf[9] >= '0' && rx_buf[9] <= '9') {
                t_hour[0] = rx_buf[8];
                t_hour[1] = rx_buf[9];
                para.upld_stop_time = str2bcd2((char *)t_hour);
                // FLASH_Write(FLASH_ADDR_Update_LatelyTim, &para.upld_stop_time, 1);
                // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                nvs_para_save();
            }
        }
    }
}

/**
 * \brief 刷新时间间隔设置, in screen id8
 */
static void get_intvl_setting(uint8_t *rx_buf)
{
    assert(rx_buf);

    if (rx_buf[4] == 0x08 && rx_buf[6] == 0x15) {
        uint8_t hour_buf[13] = {
            0xEE, 0xB1, 0x10, 0x00, 0x08, 0x00, 
            0x02, 0x30, 0x31, 0xFF, 0xFC, 0xFF, 
            0xFF
        };
        num2str((char *)&hour_buf[7], (para.upld_intvl_set / 60));
        uart_write_bytes(UART_NUM_0, hour_buf, 13);

        uint8_t min_buf[13] = {
            0xEE, 0xB1, 0x10, 0x00, 0x08, 0x00, 
            0x06, 0x30, 0x31, 0xFF, 0xFC, 0xFF, 
            0xFF
        };
        num2str((char *)&min_buf[7], (para.upld_intvl_set % 60));
        uart_write_bytes(UART_NUM_0, min_buf, 13);

        uint8_t start_buf[13] = {
            0xEE, 0xB1, 0x10, 0x00, 0x08, 0x00, 
            0x09, 0x30, 0x31, 0xFF, 0xFC, 0xFF, 
            0xFF
        };
        bcd2str((char *)&start_buf[7], para.upld_start_time);
        uart_write_bytes(UART_NUM_0, start_buf, 13);

        uint8_t stop_buf[13] = {
            0xEE, 0xB1, 0x10, 0x00, 0x08, 0x00, 
            0x0C, 0x30, 0x31, 0xFF, 0xFC, 0xFF, 
            0xFF
        };
        bcd2str((char *)&stop_buf[7], para.upld_stop_time);
        uart_write_bytes(UART_NUM_0, stop_buf, 13);
    }
}

/**
 * \brief HMI接收分析线程
 */
void hmi_recv_parse_task(void *param)
{
    esp_err_t ret;
    uint8_t rx_buf[256];

    /* Install UART ; */
    uart_config_t uart_config = {
        .baud_rate  = 115200,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    if (uart_driver_install(UART_NUM_0, 
            256, 
            0,
            0 /* recv_queue_size */, 
            NULL /* event_queue */, 
            0) != ESP_OK) {

        ESP_LOGE("HMI", "Install uart driver failed");
        ret = -RT_ENOMEM;
    }

    if (uart_param_config(UART_NUM_0,&uart_config) != ESP_OK) {
        ESP_LOGE("HMI", "Configure uart parameter failed");
        ret = -RT_EINVAL;
    }

    if (uart_set_pin(UART_NUM_0, TXD0_PIN, RXD0_PIN, 
          UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        ESP_LOGE("HMI", "Set UART pin failed");
        ret = -RT_EINVAL;
    }

    while (1) {
        /* 从串口读取数据 */
        ret = uart_read_bytes(UART_NUM_0, rx_buf, 256, 30 / portTICK_PERIOD_MS);
        if (ret > 0) {
            ESP_LOGI("HMI", "Received %d bytes from UART0", ret);
            esp_log_buffer_hex(" ", rx_buf, ret);
            get_secret_key(rx_buf);                 /* get the secret key */

            set_rtc_time(rx_buf, &hmi_time);     /* 设置RTC时间 */
            get_event_item(rx_buf);                 /* get event item */
            get_basic_setting(rx_buf);              /* get the basic setting */
            get_major_para(rx_buf);                 /* get the major parameter */

            if (rx_buf[0] == 0xEE && rx_buf[1] == 0xB1 && rx_buf[4] == 0x04) {
                set_work_mode(rx_buf);              /* set work mode */
                get_work_mode_details(rx_buf);      /* get the work mode details */
                batt_life_update();
                set_dev_sn(rx_buf);                 /* set the device number */
                set_dev_phase(rx_buf);              /* set the device phase */
                get_advanced_para(rx_buf);          /* get the parameters */
                get_para_refresh(rx_buf);           /* get para refresh */
                get_para_echo(rx_buf);              /* get the echo message */
            }
            
            if (rx_buf[4] == 0x05) {
                set_curr_thres_max(rx_buf);         /* set the maxium threshold current */
                set_curr_thres_min(rx_buf);         /* set the minium threshold current */
                set_ip_addr(rx_buf);                /* set the ip address */
                set_ip_port(rx_buf);                /* set the ip port */
                set_employee_num(rx_buf);           /* set the employee number */
                get_para_echo(rx_buf);              /* get the echo message */
            }

            set_corr_process(rx_buf);               /* set the corr process */
            set_alarm_info(rx_buf);                 /* set the alarm info */
#if 0
            set_alarm_hour1(rx_buf);                /* set the alarm hour 1 */
            set_alarm_min1(rx_buf);                 /* set the alarm minute 1 */
            set_alarm_sta1(rx_buf);                 /* set the alarm status 1 */
            set_alarm_hour2(rx_buf);                /* set the alarm hour 2 */
            set_alarm_min2(rx_buf);                 /* set the alarm minute 2 */
            set_alarm_sta2(rx_buf);                 /* set the alarm status 2 */
            set_alarm_hour3(rx_buf);                /* set the alarm hour 3 */
            set_alarm_min3(rx_buf);                 /* set the alarm minute 3 */
            set_alarm_sta3(rx_buf);                 /* set the alarm status 3 */
            set_alarm_hour4(rx_buf);                /* set the alarm hour 4 */
            set_alarm_min4(rx_buf);                 /* set the alarm minute 4 */
            set_alarm_sta4(rx_buf);                 /* set the alarm status 4 */
            set_alarm_hour5(rx_buf);                /* set the alarm hour 5 */
            set_alarm_min5(rx_buf);                 /* set the alarm minute 5 */
            set_alarm_sta5(rx_buf);                 /* set the alarm status 5 */
#endif
            set_intvl_hour(rx_buf);                 /* set the upload interval hour */
            set_intvl_min(rx_buf);                  /* set the upload interval min */
            set_upld_start_time(rx_buf);            /* set the upload interval start time */
            set_upld_stop_time(rx_buf);             /* set the upload interval stop time */
            get_intvl_setting(rx_buf);              /* get the interval setting */
        }
    }
}

