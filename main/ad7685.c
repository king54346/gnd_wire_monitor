/**
 * Copyright (c) 2010-2024, Hangzhou Puan technology co.,LTD.
 *
 * \file ad7685.c
 * 
 * Change Logs:
 * Date           Author       Notes
 * 2024-11-5      Caolei    first version
 */
#include <math.h>
#include "driver/spi_common.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "driver/gptimer.h"

#include <time.h>
#include <sys/time.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_sys.h"

#include "para_handle.h"
#include "hmi_handle.h"
#include "m780.h"
#include "ad7685.h"

SemaphoreHandle_t samp_sem;
spi_device_handle_t spi;
gptimer_handle_t samp_timer;

struct wave_char wave_char;

uint16_t curr_sta;              /* 电流状态 */
uint16_t curr_sta_filter;       /* 电流状态滤波 */
uint8_t curr_cal = 0;           /* 校准控制,设置Cali=1时，开启校准 */
float curr_coef = 1;            /* 校正因数 */
float cal_t = 0;                /* 校准过程系数 */
float irms;

/**
 * @brief ad7685 initialization function
 */
esp_err_t ad7685_init(void)
{
    esp_err_t ret;

    spi_bus_config_t buscfg = {
        .miso_io_num = PIN_NUM_MISO,
        .mosi_io_num = PIN_NUM_MOSI, /* not used / -1 */
        .sclk_io_num = PIN_NUM_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = SOC_SPI_MAXIMUM_BUFFER_SIZE,
    };
    /* Initialize the SPI bus */
    ret = spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO);
    ESP_ERROR_CHECK(ret);

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 10000000,     /* Clock out at 10MHz */
        .mode = 0,                      /* SPI mode 0 */
        .spics_io_num = PIN_NUM_CS,     /* CS pin / -1 not used */
        .queue_size = 1,
        // .pre_cb = ad7685_spi_pre_transfer_callback, /* Specify pre-transfer callback to handle CNV line */
    };
    /* Attach the AD7685 to the SPI bus */
    ret = spi_bus_add_device(SPI2_HOST, &devcfg, &spi);
    ESP_ERROR_CHECK(ret);

    gpio_set_direction(PIN_NUM_MOSI, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_NUM_MOSI, 1);    /* set SDI to 1 */

    return ret;
}

uint16_t ad7685_read_word(void)
{
    uint16_t rd_data = 0xffff;

    spi_transaction_t ctx = {
        .length = 16,
        .flags = SPI_TRANS_USE_RXDATA,
    };

    /* 在SDI处于高电平的条件下，CNV上升沿开启转换 */
    gpio_set_level(PIN_NUM_MOSI, 1);    /* set SDI to 1 */
    gpio_set_level(PIN_NUM_CS, 0);      /* set CNV to 0 */
    gpio_set_level(PIN_NUM_CS, 1);      /* set CNV to 1 */

    /* 适当延时，等待转换完成(3us可以完成转换) */
    esp_rom_delay_us(3);
    gpio_set_level(PIN_NUM_CS, 0);      /* set CNV to 0 */

    /* 读取数据 */
    spi_device_polling_transmit(spi, &ctx);
    rd_data = (uint16_t)ctx.rx_data[0] << 8 | (uint16_t)ctx.rx_data[1];

    return rd_data;
}

/**
 * @brief samp_timer alarm callback function
 * @param timer
 * @param edata
 */
static bool IRAM_ATTR samp_tmr_cb(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *user_ctx)
{
    samp_curr_t ps = NULL; 
    uint8_t sid = 0;
    BaseType_t xHigherPriorityTaskWoken = pdTRUE;
    
    if (user_ctx == NULL)
        return false;

    ps = (samp_curr_t)user_ctx;
    sid  = ps->sid;
    ps->dbuf[sid][ps->idx] = (ad7685_read_word() - 32768);
   
    if (++ps->idx >= SAMPLE_POINT) {
        ps->idx = 0;
        ps->sid = (sid + 1) % 2;
        ps->cid = sid;

        xSemaphoreGiveFromISR(samp_sem, &xHigherPriorityTaskWoken);
    }

    return true;
}

/**
 * @brief   : 查找缓冲区当中最大值
 * @para    : * pbegin 起始地址
 * @para    : * pend 结束地址
 * @retval  : * pmax 最大值的地址
 */
uint16_t i16_max(int16_t *pbegin, int16_t *pend)
{
    int16_t *p = pbegin;
    int16_t *pmax = pbegin;

    for (p = p + 1; p != pend; p++) {
        if (*p >  *pmax) {
            pmax = p;
        }
    }

    return *pmax;
}

/**
 * @brief   : 初始化波形特征
 * @para    : *pwa
 */
void wave_char_init(struct wave_char *pwa)
{
    pwa->one_pd_pts      = 0;
    pwa->qtr_pd_pts.nf  = 128.0;
    pwa->qtr_pd_pts.ni = 128;
    pwa->qtr_pd_pts.d  = 0.0;
    pwa->sec_a = 1.0;
    pwa->tan_a = 0.0;
    pwa->all_pd_pts.nf  = 2048.0;
    pwa->all_pd_pts.ni = 2048;
    pwa->all_pd_pts.d  = 0.0;
    pwa->zcp1_pos = 0;
}

/**
 * @brief   : 提取波形表中的过零点/1/4周波数/1周波采样点数等特征
 * @para    : *pbegin 波形缓冲区起始地址
 * @para    : *pwa    波形特征结构体指针
 */
void wave_char_extract(int16_t *pbegin, struct wave_char *pwa)
{
    int16_t *p = (int16_t *)0;
    uint16_t zcp1_pos;                                  /* 第1个过零点 zero crossing point 位置 */
    float zcp1_b;                                       /* 第1个过零点前一个采样点的值 */
    float zcp1_f;                                       /* 第1个过零点后一个采样点的值 */

    uint16_t zcpn_pos = 1;                              /* 最后1个过零点位置 */
    float zcpn_b = 1;                                   /* 最后1个过零点前一个采样点的值 */
    float zcpn_f = 1;                                   /* 最后1个过零点后一个采样点的值 */

    uint16_t pd_num;                                    /* 有效的周期数 */
    uint16_t i = 1;
    uint16_t flt = 15;
    float s = 1;

    if (pbegin == (int16_t *)0  \
     || pwa == (struct wave_char *)0)
        return;

    p = pbegin;

    if (*p < 0)                                         /* 若起始点为负数, 标志反向判断 */
        s = -1;

    for (p += 1; p != (pbegin + SAMPLE_POINT); p++, i++) {
        if (((*p) * s) <= 0)                            /* 遇第1个过零点跳出,  */
            break;
    }
    zcp1_pos = i;                                       /* 记录第1个过零点位置 */
    pwa->zcp1_pos = zcp1_pos;
    zcp1_b = *(p-1);                                    /* 第1个过零点的前一值 */
    zcp1_f = *p;                                        /* 第1个过零点值 */

    pd_num = 0;                                         /* 周期数清零 */
    do {
        for (; i < SAMPLE_POINT; i++, p++) {
            if (((*p) * s) > 0)
                break;
        }
        if (i >= SAMPLE_POINT)
            break;
        flt = 15;
        for (; i < SAMPLE_POINT; i++, p++) {
            if (flt)
                flt--;
            if (((*p) * s) <= 0) {
                if (flt > 0)                            /* 距上次过零点15个点以内再次有过零点, 认为波形有抖动 */
                    break;
                pd_num++;                               /* 周期数累加 */
                zcpn_pos = i;                           /* 第n个过零点的位置(寻找结束后，为最后过零点位置) */
                zcpn_b = *(p-1);                        /* 第n个过零点的前一值 */
                zcpn_f = *p;                            /* 第n个过零点值 */
                break;
            }
        }
    } while(i < SAMPLE_POINT);

    zcpn_b -= zcpn_f;                                   /* 由于过零点前后两个采样点的正负标识相反, 因此此处相减相当于 (a + b) */
    zcpn_f /= zcpn_b;                                   /* 最后一个过零点前一值占采样周期的比例 ＝> f / (b + f) */

    zcp1_b -= zcp1_f;
    zcp1_f /= zcp1_b;                                   /* 第一个过零点前一值占采样周期的比例 ＝> f / (b + f) */

    zcp1_f -= zcpn_f;                                   /* 求出N周波采样点的小数部分 */
    zcp1_b = zcpn_pos - zcp1_pos;                       /* 求出N周波采样点的整数部分 */
    zcp1_b += zcp1_f;                                   /* 求出N周波共有多少采样点(有小数哟) */
    
    if (pd_num == 0) {
        wave_char_init(&wave_char);
        return;
    }

    pwa->one_pd_pts = zcp1_b / pd_num;                  /* 一周波采样点数(有小数) */
    pwa->qtr_pd_pts.nf = pwa->one_pd_pts / 4;          /* 1/4周波的采样点数 */
    pwa->qtr_pd_pts.ni = pwa->qtr_pd_pts.nf;         /* 1/4周波的采样点数整数部分 */
    s = pwa->qtr_pd_pts.nf - pwa->qtr_pd_pts.ni;     /* 1/4周波采样点数小数部分(设为a) */
    pwa->qtr_pd_pts.d = s;
    s = 2 * PI * pwa->qtr_pd_pts.d;                   /* (a * 2π) */
    s /= pwa->one_pd_pts;                               /* (a * 2π/T) 将小数部分占周期比例转换为弧度 */
    pwa->sec_a = 1 / cos(s);                            /* 1/cos(a) = sec(a) 移相90度小数部分系数值 */
    pwa->tan_a = tan(s);                                /* tan(a) 移相90度小数部分系数值    // x2、x3是准备的两个移小角度的系数值 */

    i = SAMPLE_POINT - 1 - pd_num;
    i /= pwa->one_pd_pts;
    pwa->all_pd_pts.nf = pwa->one_pd_pts * i;          /* 整个采样缓冲区包含N周波的采样点数 */
    pwa->all_pd_pts.ni = pwa->all_pd_pts.nf;         /* 整数部分 */
    pwa->all_pd_pts.d = pwa->all_pd_pts.nf -
        pwa->all_pd_pts.ni;                           /* 小数(余数) */
}

/**
 * @brief   : 一阶滞后滤波算法
 * @para    : fcur  参与滤波的新数据
 * @para    : fprev 参与滤波的上一数据
 * @para    : a     滤波系数
 * @retval  : 返回滤波后的数据
 */
float one_order_filter(float fcur, float fprev, float a)
{
    float b = 1.0 - a;
    float t;

    t = (fprev * b);
    b = (fcur * a);
    t += b;
    return t;
}

/**
 * @brief   : 有效值计算
 * @para    : *pbegin 缓冲区起始地址
 * @para    : *pwa   波形分析结果
 * @retval  : 返回计算得有效值
 * @note    : 所得有效值没有开方, 也没有进行归一化
 */
float compute_rms(int16_t *pbegin, struct wave_char *pwa, float foffset)
{
    uint16_t i;
    int16_t *p;
    float f;
    float tsum = 0.0;
    float t = 0;

    if (pbegin == (int16_t *)0)
        return t;
    p = pbegin;

    for (i = 0; i < pwa->all_pd_pts.ni; i++,p++) {
        f = (*p);
        f = f * 2.5 / 65535 - foffset;
        t = f * f; // ((*p) * (*p));
        tsum += t;
    }

    f = (*p);
    f = f * 2.5 / 65535 - foffset;
    t = f * f; // ((*p) * (*p));
    t *= pwa->all_pd_pts.d;
    tsum += t;
    t = tsum / pwa->all_pd_pts.nf;
    return t;
}


/**
 * \brief 电流告警记录/解除
 * \param warn 0 电流告警
 *             1 解除电流告警
 */
void curr_warning_proc(uint8_t warn) 
{
    uint8_t   idx;
    time_t    now;
    struct tm local_tm;

    time(&now);
    localtime_r(&now, &local_tm);

    /* 如果没有从服务器获取时间信息, 则不要保存电流变化事件 */
    // if (m4gops.pwron_sta == 0)
    //     return;
    if (local_tm.tm_year < 124 || local_tm.tm_year > 224 || local_tm.tm_mon < 0 
     || local_tm.tm_mon  > 11  || local_tm.tm_mday <= 0  || local_tm.tm_mday > 31
     || local_tm.tm_hour < 0   || local_tm.tm_hour  > 23 || local_tm.tm_min < 0
     || local_tm.tm_min  > 59  || local_tm.tm_sec < 0   || local_tm.tm_sec  > 59) {
        /* 非法时间, 跳过该次上报 */
        return;
    }

    // HAL_RTC_GetTime(&hrtc, &get_time, RTC_FORMAT_BCD);
    // HAL_RTC_GetDate(&hrtc, &get_date, RTC_FORMAT_BCD);
    idx = para.event_idx;
    para.event[idx].warn_state = (warn > 0) ? 1 : 0;
    para.event[idx].second = BIN2BCD(local_tm.tm_sec);
    para.event[idx].minute = BIN2BCD(local_tm.tm_min);
    para.event[idx].hour   = BIN2BCD(local_tm.tm_hour);
    para.event[idx].day    = BIN2BCD(local_tm.tm_mday);
    para.event[idx].week   = BIN2BCD(local_tm.tm_wday);
    para.event[idx].month  = BIN2BCD(local_tm.tm_mon + 1);
    para.event[idx].year   = BIN2BCD(local_tm.tm_year - 100);
    para.event_idx = (idx + 1) % 10;
    
    // stm32_flash_erase(FLASH_ADDR_EVENT + para.event_idx * 8, 8);
    // stm32_flash_write(FLASH_ADDR_EVENT + para.event_idx * 8, curr_event, 8);
    /* 保存当前指针 */
    // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
    // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
    nvs_para_save();
#ifdef RELEASE
    /* 电流告警 */
    // m4g_insert_msg(&run_time.intvl_tt, 15, 7);
    if (!(xEventGroupGetBitsFromISR(m4g_state_handle) & M4G_ST_POWER)) {
        
        xEventGroupSetBitsFromISR(m4g_state_handle, M4G_ST_SET_PWRON | M4G_ST_RD_CSQ | M4G_ST_RD_GPS \
            | M4G_ST_TX_MSG_HRT | M4G_ST_TX_MSG_CHK | M4G_ST_TX_MSG_STA, NULL);
    } else {
        if (para.work_mode == WORK_MODE_INTERVAL) {
            // run_time.intvl_tt = 15;
            xEventGroupSetBitsFromISR(m4g_state_handle, M4G_ST_TX_MSG_HRT | M4G_ST_TX_MSG_CHK | M4G_ST_TX_MSG_STA, NULL);
        }
    }
#endif
}


/**
 * @brief Current sample and handle task
 * @param arg
 */
void curr_sample_task(void *arg)
{
    samp_curr_t curr_samp;
    int32_t sum;
    float foffset = 0.0;
    // float f1 = 0.0;
    // float f2 = 0.0;
    // float fsum = 0.0;
    float trms = 0;         /* 临时保存电流有效值 */
    uint16_t i;
    uint8_t cid;

    float max_val;
    float fr_value = 512;

    curr_samp = (samp_curr_t)calloc(1, sizeof(struct samp_curr));

    ESP_ERROR_CHECK(ad7685_init());
    ESP_LOGI("AD7685", "ad7685 initializated successfully");

    samp_sem = xSemaphoreCreateBinary();

    /* Configure and create a samp_timer,  */
    gptimer_config_t tmr_cfg = { 
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 16 * 1000 * 1000,  /* 16MHz */
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&tmr_cfg, &samp_timer));

    gptimer_event_callbacks_t cbs = {
        .on_alarm = samp_tmr_cb,
    };
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(samp_timer, &cbs, curr_samp));

    /* Set up Alarm Action */
    gptimer_alarm_config_t alarm_cfg = { 
        .alarm_count = 625,                 /* 25.6KHz */
        .reload_count = 0,
        .flags.auto_reload_on_alarm = true,
    };
    ESP_ERROR_CHECK(gptimer_enable(samp_timer));
    ESP_ERROR_CHECK(gptimer_set_alarm_action(samp_timer, &alarm_cfg));    
    ESP_ERROR_CHECK(gptimer_start(samp_timer));     /* Start the timer */

    while (1) {
        if (xSemaphoreTake(samp_sem, portMAX_DELAY) == pdTRUE) {
            sum = 0;
            // fsum = 0.0;
            cid = curr_samp->cid;

            for (i = 0; i < SAMPLE_POINT; i++) {
                sum += curr_samp->dbuf[cid][i];
            }
            foffset = (float)sum * 2.5 / 65535 / SAMPLE_POINT;

            // for (i = 0; i < SAMPLE_POINT; i++) {
            //     f1 = (float)curr_samp->dbuf[cid][i] * 2.5 / 65535;
            //     f2 = (f1 - foffset);
            //     fsum += f2 * f2;
            // }
            // trms = sqrt(fsum / SAMPLE_POINT) * CURR_COEF;
            max_val = i16_max(curr_samp->dbuf[cid], curr_samp->dbuf[cid] + SAMPLE_POINT);
            /* 如果采集的最在数据超过满度值的2% (65535 * 2%), 则查找波表中
             * 过零点并进行分析; 否则初始化分析数据
             */
            if (max_val > 1310) 
                /* 提取波表中过零点/有效周波数/1/4周波数/1周波采样点数等波形特征 */
                wave_char_extract(curr_samp->dbuf[cid], &wave_char);
            else
                /* 初始化波形特征数据 */
                wave_char_init(&wave_char);
            
            if (wave_char.one_pd_pts < 0) 
                wave_char.one_pd_pts = 0;

            /* 对每周波采样点数进行一阶滤波计算 */
            fr_value = one_order_filter(wave_char.one_pd_pts, fr_value, FREQ_FILTER_COEF);

            curr_samp->freq = ACT_FS / fr_value;

            if (curr_samp->freq < 39.9)
                curr_samp->freq = 39.9;
            else if ((curr_samp->freq > 70.1) && (curr_samp->freq < PWR_FREQ * 2))
                curr_samp->freq = 70.1;
            else if (curr_samp->freq > PWR_FREQ * 10)
                curr_samp->freq = PWR_FREQ;

            /* 计算所有相电压电流的有效值 归一化处理 */
            trms = compute_rms(curr_samp->dbuf[cid], &wave_char, foffset);
            trms = sqrt(trms);
            trms = trms * CURR_COEF;
            // f *= 1.2798312781656968767436097051671e-5;  /* √rms * √2 / (27625 * 4) */
            trms = one_order_filter(trms, curr_samp->rms, RMS_FILTER_COEF);

            /* 需要校准 */
            if (curr_cal > 0) {
                cal_t += (float)10 / trms;
                curr_cal++;
                if (curr_cal > 25) {
                    cal_t = cal_t / 25;
                    if (cal_t > 1.1 || cal_t  < 0.9) {
                        /* 不执行 */
                    } else {
                        curr_coef = cal_t;
                        para.curr_coef = curr_coef;
                        /* 保存到Flash，上电的时候读取curr_coef */
                        // stm32_flash_erase(FLASH_ADDR_PARA, sizeof(struct set_para));
                        // stm32_flash_write(FLASH_ADDR_PARA, (uint8_t *)&para, sizeof(struct set_para));
                        nvs_para_save();
                    }
                    curr_cal = 0;
                    cal_t = 0;
                }
            }
            curr_samp->rms = trms * para.curr_coef; /* 乘上校准因数 */
            irms = curr_samp->rms;
            // ESP_LOGI("ad7685", "Current rms: %f\n", irms);

            /* 互感器感应到电流或检测到按键按下不需要报警 */
            if (curr_samp->rms > para.curr_thres_max) {
                if (curr_sta == CURR_STA_RISING) {
                    curr_sta_filter++;
                    if (curr_sta_filter > 10) {
                        curr_sta_filter = 0;
                        curr_sta = CURR_STA_HIGH;

                        /* 记录电流告警解除 */
                        curr_warning_proc(1);
                        ESP_LOGI("ad7685", "The current becomes normal!\r\n");
                    }
                } else if (curr_sta != CURR_STA_HIGH) {
                    curr_sta = CURR_STA_RISING;
                    curr_sta_filter = 0;
                }

                /* 告警状态0 检测到有电流，正常 */
                // curr_sta = CURR_STA_NORMAL;
            } else if (curr_samp->rms >= para.curr_thres_min  
                    && curr_samp->rms <= para.curr_thres_max) {
                // curr_sta = CURR_STA_THRESH;
            } else if (curr_samp->rms < para.curr_thres_min) {
                /* 互感器未感应到电流，且按键未按下 */
                if (curr_sta == CURR_STA_FALLING) {
                    curr_sta_filter++;
                    if (curr_sta_filter > 10) {
                        curr_sta_filter = 0;
                        curr_sta = CURR_STA_LOW;
                        
                        /* 记录电流告警 */
                        curr_warning_proc(0);
                        ESP_LOGI("ad7685", "The current becomes exception!\r\n");
                    }
                } else if (curr_sta != CURR_STA_LOW) {
                    curr_sta = CURR_STA_FALLING;
                    curr_sta_filter = 0;
                }

                /* 告警状态1：电流异常 */
                // curr_sta = CURR_STA_EXCEPT;
            }
 
            vTaskDelay(1000 / portTICK_PERIOD_MS);
        }
    }
}

/**
 * @brief The API for getting the root mean square value (RMS) of current 
 */
float curr_rms_read(void)
{
    return irms;
}
