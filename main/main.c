/**
 * Copyright (c) 2010-2025, Hangzhou Puan technology co.,LTD.
 *
 * Change Logs:
 * Date           Author       Notes
 * 2024-11-5      Caolei    first version
 */
#include <stdio.h>   
#include <stdarg.h>
#include <stddef.h> 
#include <stdlib.h>
#include <string.h>
#include <sys/_intsup.h>

#include <time.h>
#include <sys/time.h>

#include "FreeRTOSConfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "hal/gpio_types.h"
#include "portmacro.h"
#include "soc/gpio_num.h"

#include "nvs_flash.h"
#include "nvs.h"

#include "esp_intr_alloc.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "sdkconfig.h"

#include "app_def.h"
// #include "qmi8658c.h"

#include "para_handle.h"
#include "batt_volt.h"
#include "ad7685.h"
#include "ble_service.h"
#include "hmi_handle.h"
#include "m780.h"

/**
 * Global variable
 */
static const char *TAG = "GWM";

SemaphoreHandle_t sec_sem;
gptimer_handle_t  sec_timer = NULL;
struct ap_time run_time;

/**
 * Function Prototype
 */
static void beep_pin_conf(void);
static void key_pin_conf(void);
static void m780_pwr_pin_conf(void);
static void m780_rst_pin_conf(void);

/**
 * \brief Configures the pin that
 */
static void IRAM_ATTR key_isr_handler(void* arg)
{
    gpio_num_t io_num = (gpio_num_t)arg;
    // float irms = curr_rms_read();

    if (curr_sta == CURR_STA_LOW /* irms < para.curr_thres_max - 0.05 */
     && !gpio_get_level(io_num) ) {

        /* 此时的按键被视为拆机 */
        take_down = 1;
        if (!(xEventGroupGetBitsFromISR(m4g_state_handle) & M4G_ST_POWER)) {
            
            xEventGroupSetBitsFromISR(m4g_state_handle, M4G_ST_SET_PWRON | M4G_ST_RD_CSQ | M4G_ST_RD_GPS 
                | M4G_ST_TX_MSG_HRT | M4G_ST_TX_MSG_CHK | M4G_ST_TX_MSG_STA, NULL);
        } else {
            if (para.work_mode == WORK_MODE_INTERVAL) {
                run_time.intvl_tt = 15;
                xEventGroupSetBitsFromISR(m4g_state_handle, M4G_ST_TX_MSG_HRT | M4G_ST_TX_MSG_CHK | M4G_ST_TX_MSG_STA, NULL);
            }
        }
    }
}

/**
 * \brief sec_timer alarm callback function
 */
static bool IRAM_ATTR sec_tmr_cb(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *user_ctx)
{
    BaseType_t xHigherPriorityTaskWoken = pdTRUE;
    xSemaphoreGiveFromISR(sec_sem, &xHigherPriorityTaskWoken);
    return true;
}

/**
 * \brief main function
 */
void app_main(void)
{
    uint8_t   i = 0;
    uint32_t  intvl_set;
    float     irms;
    time_t    now;
    struct tm local_tm;
    EventBits_t m4g_st_bits;

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || \
        err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        /* NVS partition was truncated and needs to be erased */
        
        /* Retry nvs_flash_init */
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    err = nvs_flash_init_partition(nvs_para);
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || \
        err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        /* NVS partition was truncated and needs to be erased */
        
        /* Retry nvs_flash_init */
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init_partition(nvs_para);
    }
    ESP_ERROR_CHECK(err);

    nvs_para_read();        /* Read setting parameter from NVS */
    if (para.secret_key == 0xffffffff       \
     || para.secret_key == 0                \
     || (para.work_mode != WORK_MODE_ALARM  \
     && para.work_mode != WORK_MODE_INTERVAL)) {
        param_init(&para);
    }

    m4g_state_handle = xEventGroupCreate();
    xEventGroupClearBits(m4g_state_handle, M4G_ST_BITS_ALL);
    xEventGroupSetBits(m4g_state_handle, M4G_ST_SET_PWRON | M4G_ST_RD_CSQ \
                     | M4G_ST_RD_GPS | M4G_ST_TX_MSG_HRT | M4G_ST_TX_MSG_CHK | M4G_ST_TX_MSG_STA);

    run_time.min = 0;
    run_time.sec = 0;
    run_time.msec = 0;
    intvl_set = (para.upld_intvl_set > 0) ? para.upld_intvl_set : 1;
    run_time.intvl_tt = intvl_set * 60;
    run_time.cali_tt = 0;

    beep_pin_conf();
    key_pin_conf();
    m780_pwr_pin_conf();
    m780_rst_pin_conf();

    // ESP_ERROR_CHECK(qmi8658c_init());
    // ESP_LOGI(QMI_TAG, "qmi8658c initializated successfully");
    
    m780_at = m780_parser_init(512, 512, 32);
    if (m780_at == NULL) {
        ESP_LOGE(TAG, "m780_parser_init failed");
    }
    
    resp = at_create_resp(128, 0, 1000 / portTICK_PERIOD_MS);
    if (resp == NULL) {
        ESP_LOGE(TAG, "at_create_resp failed");
    }

    ble_service_init();
    xTaskCreate(batt_volt_task, "batt_volt_task", 1024 * 4, NULL, configMAX_PRIORITIES - 3, NULL);
    xTaskCreate(curr_sample_task, "curr_sample_task", 1024 * 10, NULL, configMAX_PRIORITIES - 4, NULL);
    xTaskCreate(hmi_recv_parse_task, "hmi_recv_task", 1024 * 4, NULL, configMAX_PRIORITIES - 5, NULL);
    xTaskCreate(m4g_ctrl_tx_task, "m4g_tx_task", 1024 * 4, NULL, configMAX_PRIORITIES - 6, NULL);

    sec_sem = xSemaphoreCreateBinary();

    /* Configure and create a sec_timer,  */
    gptimer_config_t tmr_cfg = { 
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 16 * 1000 * 1000,  /* 16MHz */
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&tmr_cfg, &sec_timer));

    gptimer_event_callbacks_t cbs = {
        .on_alarm = sec_tmr_cb,
    };
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(sec_timer, &cbs, NULL));
    ESP_ERROR_CHECK(gptimer_enable(sec_timer));

    /* Set up Alarm Action */
    gptimer_alarm_config_t alarm_cfg = { 
        .alarm_count = 16000000,            /* 1Hz */
        .reload_count = 0,
        .flags.auto_reload_on_alarm = true,
    };
    ESP_ERROR_CHECK(gptimer_set_alarm_action(sec_timer, &alarm_cfg));

    /* Start the timer */
    ESP_ERROR_CHECK(gptimer_start(sec_timer));

    while (1) {
        if (xSemaphoreTake(sec_sem, portMAX_DELAY) == pdTRUE) {
            m4g_st_bits = xEventGroupGetBits(m4g_state_handle);
            time(&now);
            localtime_r(&now, &local_tm);
#ifdef __DEBUG
            ESP_LOGI(TAG, "Current time: %d-%d-%d,%d:%d:%d, m4g_st_bits = %016llX, para.upld_stop_time = %d", local_tm.tm_year, 
                local_tm.tm_mon + 1, local_tm.tm_mday, local_tm.tm_hour, 
                local_tm.tm_min, local_tm.tm_sec, (uint64_t)m4g_st_bits, BCD2BIN(para.upld_stop_time));
#endif
            if (++run_time.sec > 4200000000) {
                run_time.sec = 0;
            }

            /* 电流校准时, 上报电流信息 */
            if (run_time.cali_tt > 0) {
                if (run_time.cali_tt % 2 == 0) {
                    irms = curr_rms_read();   /* get current value */
                    /* 开始倒计时 */
                    uint8_t tsta_buf[11] = {
                        0xEE, 0xB1, 0x41, 0x00, 0x06, 0x00, 
                        0x05, 0xFF, 0xFC, 0xFF, 0xFF
                    };

                    uint8_t irms_buf[17] = {
                        0xEE, 0xB1, 0x10, 0x00, 0x06, 0x00, 0x04, 0x31, 0x39,
                        0x2E, 0x31, 0x32, 0x33, 0xFF, 0xFC, 0xFF, 0xFF
                    };

                    if (irms < 100) {
                        /* 100A以内 */

                        uart_write_bytes(UART_NUM_0, tsta_buf, 11);
                        
                        sprintf((char *)&irms_buf[7], "%6.3f", irms);

                        /* 上传电流信息 */
                        uart_write_bytes(UART_NUM_0, 
                                        irms_buf,
                                        17);
                        // esp_log_buffer_hex(" ", irms_buf, 17);
                    } else {
                        uart_write_bytes(UART_NUM_0, tsta_buf, 11);
                        
                        /* 超量程 */
                        uint8_t txtbuf[6] = {
                            0xB3, 0xAC,0xC1, 0xBF, 0xB3, 0xCC
                        };
                        memcpy(&irms_buf[7], txtbuf, 6);

                        uart_write_bytes(UART_NUM_0, 
                                        irms_buf,
                                        17);
                        // esp_log_buffer_hex(" ", irms_buf, 17);
                    }
                }
                run_time.cali_tt--;
            }
            
#ifdef __DEBUG            
            // if (run_time.sec % 60 == 0) {
            //     run_time.min++;
            // }
            // if ((m4g_st_bits & M4G_ST_POWER) == 0)
            //     continue;
            if (!(m4g_st_bits & M4G_ST_TIME)) {
                /* 非法时间, 跳过该次上报 */

                if (m4g_st_bits & M4G_ST_POWER) {
                    xEventGroupSetBits(m4g_state_handle, M4G_ST_RD_GPS);
                } else {
                    // xEventGroupSetBits(m4g_state_handle, M4G_ST_SET_PWRON |  M4G_ST_RD_GPS);
                }
                // continue;
            }
#endif
            if (run_time.intvl_tt > 0 /* && 
                (m4g_st_bits & M4G_ST_POWER) */) {
                run_time.intvl_tt--;
            }

            if (para.work_mode == WORK_MODE_ALARM) {
                for (i = 0; i < 5; i++) {
                    if (para.alarm[i].sta                      \
                     && BCD2BIN(para.alarm[i].hour) == local_tm.tm_hour \
                     && BCD2BIN(para.alarm[i].min)  == local_tm.tm_min /* && local_tm.tm_sec > 30 */) {
                        /* 闹钟时间到, 将模块上电~发送状态报文 */
                        if (!(m4g_st_bits & M4G_ST_POWER)) {
                            xEventGroupSetBits(m4g_state_handle, M4G_ST_SET_PWRON | M4G_ST_RD_CSQ \
                                | M4G_ST_RD_GPS);
                        } else if (!(m4g_st_bits & (M4G_ST_TX_MSG_HRT | M4G_ST_TX_MSG_CHK | M4G_ST_TX_MSG_STA))) {
                            xEventGroupSetBits(m4g_state_handle, M4G_ST_TX_MSG_HRT | M4G_ST_TX_MSG_CHK \
                                | M4G_ST_TX_MSG_STA);
                        }

                        /* 执行完成关闭4G模块电源 */
                        break;
                    }
                }

                /* 闹钟时间均未到 */
                if (i >= 5 && (m4g_st_bits & M4G_ST_POWER) && !(m4g_st_bits & (M4G_ST_RD_CSQ | M4G_ST_RD_GPS  
                   | M4G_ST_TX_MSG_HRT | M4G_ST_TX_MSG_CHK | M4G_ST_TX_MSG_STA))) {
                    /* 关闭4G模块电源 */                 
                    xEventGroupSetBits(m4g_state_handle, M4G_ST_SET_PWROFF);
                }
            } else if (para.work_mode == WORK_MODE_INTERVAL) {
                if (local_tm.tm_hour < BCD2BIN(para.upld_start_time) \
                 || local_tm.tm_hour >= BCD2BIN(para.upld_stop_time)) {
                    /* 非工作时段 */

                    if ((m4g_st_bits & M4G_ST_POWER) && !(m4g_st_bits & (M4G_ST_RD_CSQ | M4G_ST_RD_GPS
                       | M4G_ST_TX_MSG_HRT | M4G_ST_TX_MSG_CHK | M4G_ST_TX_MSG_STA))) {
                        /* 关闭4G模块电源 */
                        xEventGroupSetBits(m4g_state_handle, M4G_ST_SET_PWROFF);
                        ESP_LOGI(TAG, "outoff upload time, set M4G_ST_SET_PWROFF");
                    }
                } else if (para.upld_intvl_set >= 5) {
                    if (run_time.intvl_tt == 0) {
                        if (!(m4g_st_bits & M4G_ST_POWER)) {
                            xEventGroupSetBits(m4g_state_handle, M4G_ST_SET_PWRON | M4G_ST_RD_CSQ \
                                | M4G_ST_RD_GPS | M4G_ST_TX_MSG_HRT | M4G_ST_TX_MSG_CHK | M4G_ST_TX_MSG_STA);
                        } else if (!(m4g_st_bits & (M4G_ST_TX_MSG_HRT | M4G_ST_TX_MSG_CHK | M4G_ST_TX_MSG_STA))) {
                            xEventGroupSetBits(m4g_state_handle, M4G_ST_TX_MSG_HRT | M4G_ST_TX_MSG_CHK \
                                | M4G_ST_TX_MSG_STA);
                            ESP_LOGI(TAG, "set M4G_ST_TX_MSG_HRT/CHK/STA");
                        }
                        
                        /* 待状态报文发送完成, 将发送间隔赋为设置值 */
                        intvl_set = (para.upld_intvl_set > 0) ? para.upld_intvl_set : 1;
                        run_time.intvl_tt = intvl_set * 60;
                    } else if (run_time.intvl_tt < 100) {
                        /* 接近到间隔期结束, 将模块上电~循环获取信号强度、获取GPS定位信息 */

                        if (!(m4g_st_bits & M4G_ST_POWER)) {
                            xEventGroupSetBits(m4g_state_handle, M4G_ST_SET_PWRON);
                            ESP_LOGI(TAG, "set M4G_ST_SET_PWRON");
                        } else if (!(m4g_st_bits & (M4G_ST_RD_CSQ | M4G_ST_RD_GPS))) {
                            xEventGroupSetBits(m4g_state_handle, M4G_ST_RD_CSQ | M4G_ST_RD_GPS);
                            ESP_LOGI(TAG, "set M4G_ST_RD_CSQ/M4G_ST_RD_GPS");
                        }
                    } else {
                        /* 在有效间隔期内, 理论上要关闭4G模块电源及其所有通信 */
                        if ((m4g_st_bits & M4G_ST_POWER) && !(m4g_st_bits & (M4G_ST_RD_CSQ | M4G_ST_RD_GPS | M4G_ST_TX_MSG_HRT \
                            | M4G_ST_TX_MSG_CHK | M4G_ST_TX_MSG_STA))) {
                            
                            /* 关闭4G模块电源 */
                            xEventGroupSetBits(m4g_state_handle, M4G_ST_SET_PWROFF);
                            ESP_LOGI(TAG, "out off interval time, set M4G_ST_SET_PWROFF");
                        }
                    }
                } else if (para.upld_intvl_set < 5) {
                    /* 间隔小于5分钟 */
                    
                    if (run_time.intvl_tt == 0) {
                        if (!(m4g_st_bits & (M4G_ST_TX_MSG_HRT | M4G_ST_TX_MSG_CHK | M4G_ST_TX_MSG_STA))) {
                            xEventGroupSetBits(m4g_state_handle, M4G_ST_TX_MSG_HRT | M4G_ST_TX_MSG_CHK \
                                | M4G_ST_TX_MSG_STA);
                        }
                    
                        /* 待状态报文发送完成, 将发送间隔赋为设置值 */
                        intvl_set = (para.upld_intvl_set > 0) ? para.upld_intvl_set : 1;
                        run_time.intvl_tt = intvl_set * 60;
                    } else if (run_time.intvl_tt < (intvl_set * 60 - 40)) {
                        if (!(m4g_st_bits & M4G_ST_POWER)) {
                            xEventGroupSetBits(m4g_state_handle, M4G_ST_SET_PWRON);
                        } else if (!(m4g_st_bits & (M4G_ST_RD_CSQ | M4G_ST_RD_GPS))) {
                            xEventGroupSetBits(m4g_state_handle, M4G_ST_RD_CSQ | M4G_ST_RD_GPS);
                        }
                    }
                }
            }

            // qmi8658c_calculate_angle(&imu_data);
            // ESP_LOGI(TAG, "angle_x = %.1f; angle_y = %.1f; angle_z = %.1f", 
            //     imu_data.angle_x, imu_data.angle_y, imu_data.angle_z);
        }
#ifdef __DEBUG
        // at_client_send((char *)test_buf, 82);
        vTaskDelay(1050 / portTICK_PERIOD_MS);
        cmd_enter_at_handle(resp);     /* Enter AT commond mode */
        vTaskDelay(1000 / portTICK_PERIOD_MS);
        cmd_at_cgnsinf_handle(resp);   /* Read the GPS information */
        vTaskDelay(1000 / portTICK_PERIOD_MS);
        cmd_ato_handle(resp);          /* Exit AT commond mode */
        vTaskDelay(1000 / portTICK_PERIOD_MS);
#endif 
        
    }
}


/**
 * \brief Configure the beep function
 */
static void beep_pin_conf(void)
{
    ESP_LOGI(TAG, "Example configured to be toggled BEEP!");
    gpio_reset_pin(BEEP_PIN_NUM);
    gpio_set_direction(BEEP_PIN_NUM, GPIO_MODE_OUTPUT);

    gpio_set_level(BEEP_PIN_NUM, 0);
}

/**
 * \brief Configure the beep function
 */
static void key_pin_conf(void)
{
    gpio_config_t io_cfg = {
        .intr_type    = GPIO_INTR_NEGEDGE,
        .pin_bit_mask = (1ULL << KEY_PIN_NUM),
        .mode         = GPIO_MODE_INPUT,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
    };
    gpio_config(&io_cfg);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(KEY_PIN_NUM, key_isr_handler, (void*)KEY_PIN_NUM);
}

/**
 * \brief Configures the pin that control the power supply of M780 module
 */
static void m780_pwr_pin_conf(void)
{
    ESP_LOGI(TAG, "M780 power pin configured as output");
    gpio_reset_pin(M780PWR_PIN_NUM);
    gpio_set_direction(M780PWR_PIN_NUM, GPIO_MODE_OUTPUT);

    gpio_set_level(M780PWR_PIN_NUM, 0);
}

/**
 * \brief Configures the pin that control the reset of M780 module
 */
static void m780_rst_pin_conf(void)
{
    ESP_LOGI(TAG, "M780 reset pin configured as output");
    gpio_reset_pin(M780RST_PIN_NUM);
    gpio_set_direction(M780RST_PIN_NUM, GPIO_MODE_OUTPUT_OD);

    gpio_set_level(M780RST_PIN_NUM, 0);
}

