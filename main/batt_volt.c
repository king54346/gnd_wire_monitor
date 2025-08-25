/**
 * Copyright (c) 2010-2024, Hangzhou Puan technology co.,LTD.
 *
 * \file batt_volt.c
 * 
 * Change Logs:
 * Date           Author       Notes
 * 2024-11-5      Caolei    first version
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/param.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/adc_types.h"
#include "soc/soc_caps.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

#include "batt_volt.h"

static const char *TAG = "BATT_VOLT";

#define ADC_CHANNEL ADC_CHANNEL_3
#define ADC_ATTEN   ADC_ATTEN_DB_12

#define SAMP_BUFSZ   16

static int adc_raw[SAMP_BUFSZ];
static int volt[SAMP_BUFSZ];
adc_oneshot_unit_handle_t adc1_handle;
adc_cali_handle_t cali_handle = NULL;
bool do_cali_chan = false;

float batt_volt;

static bool adc_cali_init(adc_unit_t unit, adc_channel_t channel, adc_atten_t atten, adc_cali_handle_t *out_handle);
static void adc_cali_deinit(adc_cali_handle_t handle);

/**
 * @brief Battery Voltage ADC initialization
 */
void batt_volt_adc_init(void)
{
    /* adc1 init */
    adc_oneshot_unit_init_cfg_t adc1_cfg = {
        .unit_id = ADC_UNIT_1,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&adc1_cfg, &adc1_handle));

    /* adc1 config */
    adc_oneshot_chan_cfg_t config = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten    = ADC_ATTEN,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL, &config));
    /* adc1 calibration */
    do_cali_chan = adc_cali_init(ADC_UNIT_1, ADC_CHANNEL, ADC_ATTEN, &cali_handle);
}

/**
 * @brief ADC calibration initialization
 * @param unit ADC unit
 * @param channel ADC channel
 */
static bool adc_cali_init(adc_unit_t unit, adc_channel_t channel, adc_atten_t atten, adc_cali_handle_t *out_handle)
{
    adc_cali_handle_t cali_hdl = NULL;
    esp_err_t ret = ESP_FAIL;
    bool is_cali = false;

    if (!is_cali) {
        ESP_LOGI(TAG, "calibration scheme version is %s", "Curve Fitting");
        adc_cali_curve_fitting_config_t cali_cfg = {
            .unit_id  = unit,
            .chan     = channel,
            .atten    = atten,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };

        ret = adc_cali_create_scheme_curve_fitting(&cali_cfg, &cali_hdl);
        if (ret == ESP_OK) {
            is_cali = true;
        }
    }
    *out_handle = cali_hdl;

    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "Calibration Success");
    } else if (ret == ESP_ERR_NOT_SUPPORTED || !is_cali) {
        ESP_LOGW(TAG, "eFuse not burnt, skip software calibration");
    } else {
        ESP_LOGE(TAG, "Invalid arg or no memory");
    }

    return is_cali;
}

/**
 * @brief ADC calibration deinitialization
 * @param handle calibration handle
 */
static void adc_cali_deinit(adc_cali_handle_t handle)
{
    ESP_LOGI(TAG, "deregister %s calibration scheme", "Curve Fitting");
    ESP_ERROR_CHECK(adc_cali_delete_scheme_curve_fitting(handle));
}

/**
 * @brief 中值平均滤波算法
 */
static float medav_filter(int *buf, uint8_t len)
{
    uint8_t i, j;
    int sum = 0;
    int temp = 0;
    int tmp_buf[SAMP_BUFSZ];
    float medav = 0.0;

    /* 把数组中的值放在临时数组 */
    for(i = 0; i < len; i++) {
        tmp_buf[i] = buf[i];
    }

    /* 采用冒泡法对临时数组进行排序 */
    for (j = 0; j < len - 1; j++) { 
        /* 冒泡法排序 */
    
        for (i = 0; i < len - j - 1; i++) {
            if (tmp_buf[i] > tmp_buf[i + 1]) {
                temp = tmp_buf[i];
                tmp_buf[i] = tmp_buf[i + 1];
                tmp_buf[i + 1] = temp;
            }
        }
    }

    /* 去掉最大值和最小值 */
    for(i = 1; i < len - 1; i++) {
        sum += tmp_buf[i];            
    }
    medav = (float)sum / (len - 2);   

    return medav;
}

/**
 * @brief Battery voltage 
 */
void batt_volt_task(void *arg)
{
    static uint8_t idx = 0;
    (void) arg;
    batt_volt_adc_init();

    while (1) {
        ESP_ERROR_CHECK(adc_oneshot_read(adc1_handle, ADC_CHANNEL, &adc_raw[0]));
        // ESP_LOGI(TAG, "ADC%d Channel[%d] Raw Data: %d", ADC_UNIT_1 + 1, ADC_CHANNEL, adc_raw[0]);
        
        if (do_cali_chan) {
            ESP_ERROR_CHECK(adc_cali_raw_to_voltage(cali_handle, adc_raw[0], &volt[idx]));
            // ESP_LOGI(TAG, "ADC%d Channel[%d] Cali Voltage: %d mV", ADC_UNIT_1 + 1, ADC_CHANNEL, volt[0]);
            
            if (++idx >= SAMP_BUFSZ) {
                idx %= SAMP_BUFSZ;
            }

            batt_volt = medav_filter(volt, SAMP_BUFSZ) * VOLT_COEF / 1000 + 0.28;
            // ESP_LOGI(TAG, "Battery Voltage: %fV", batt_volt);
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    
    ESP_ERROR_CHECK(adc_oneshot_del_unit(adc1_handle));
    if (do_cali_chan) {
        adc_cali_deinit(cali_handle);
    }
}

/**
 * @brief The API for getting the battery voltage
 */
float batt_volt_read(void)
{
    return batt_volt;
}
