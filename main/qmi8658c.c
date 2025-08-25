/**
 * Copyright (c) 2010-2024, Hangzhou Puan technology co.,LTD.
 *
 * \file qmi8658c.c
 * 
 * Change Logs:
 * Date           Author       Notes
 * 2024-11-5      Caolei    first version
 */
#include <string.h>
#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_types.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_err.h"
// #include "driver/i2c.h"
#include "driver/i2c_master.h"
#include "driver/i2c_types.h"
        
#include "qmi8658c.h"
// #include "soc/clk_tree_defs.h"

static const char *TAG = "qmi8658c";

i2c_master_dev_handle_t qmi_hdl;
imu_data_t imu_data;
/**
 * @brief write data to register of qmi8658c
 */
esp_err_t qmi8658c_write_byte(uint8_t reg_addr, uint8_t data)
{
    uint8_t wr_buf[2] = {reg_addr, data};

    ESP_ERROR_CHECK(i2c_master_transmit(qmi_hdl, wr_buf, 2, -1));
    return ESP_OK;
}

/**
 * @brief read registers from qmi8658c
 */
esp_err_t qmi8658c_read(uint8_t reg_addr, uint8_t *data, size_t len)
{
    ESP_ERROR_CHECK(i2c_master_transmit_receive(qmi_hdl, &reg_addr, 1, data, len, -1));
    return ESP_OK;
}

/**
 * @brief read IMU data from qmi8658c
 */
static void qmi8658c_read_imu_data(imu_data_t *p)
{
    uint8_t status, data_ready = 0;
    int16_t buf[6];

    qmi8658c_read(QMI8658C_STATUS0, &status, 1);    /* Read status register */
    if (status & 0x03) {
        data_ready = 1;
    }

    if (data_ready == 1) {
        data_ready = 0;

        qmi8658c_read(QMI8658C_AX_L, (uint8_t *)buf, 12);
        p->acc_x = buf[0];
        p->acc_y = buf[1];
        p->acc_z = buf[2];
        p->gyro_x = buf[3];
        p->gyro_y = buf[4];
        p->gyro_z = buf[5];
    }
}

/**
 * @brief qmi8658c calculate angle data from IMU data
 */
void qmi8658c_calculate_angle(imu_data_t *p)
{
    float temp;

    qmi8658c_read_imu_data(p);

    temp = (float)p->acc_x / sqrt(((float)p->acc_y * (float)p->acc_y + (float)p->acc_z * (float)p->acc_z));
    p->angle_x = atan(temp) *57.3f;
    temp = (float)p->acc_y / sqrt(((float)p->acc_x * (float)p->acc_x + (float)p->acc_z * (float)p->acc_z));
    p->angle_y = atan(temp) *57.3f;
    temp = (float)p->acc_z / sqrt(((float)p->acc_y * (float)p->acc_y + (float)p->acc_x * (float)p->acc_x));
    p->angle_z = atan(temp) *57.3f;
}

/**
 * @brief qmi8658c initialization function
 */
esp_err_t qmi8658c_init(void)
{
    uint8_t id = 0;

    i2c_master_bus_config_t i2c_mst_conf = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_MASTER_NUM,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .flags.enable_internal_pullup = false,
        .glitch_ignore_cnt = 7,
    };
    i2c_master_bus_handle_t bus_handle;
    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_mst_conf, &bus_handle));
    
    i2c_device_config_t i2c_dev_conf = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .scl_speed_hz    = I2C_MASTER_FREQ_HZ,
        .device_address  = QMI8658C_ADDRESS,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &i2c_dev_conf, &qmi_hdl));

    qmi8658c_read(QMI8658C_WHO_AM_I, &id, 1);
    while (id != 0x05) {
        vTaskDelay(1000 / portTICK_PERIOD_MS);
        qmi8658c_read(QMI8658C_WHO_AM_I, &id, 1);
        ESP_LOGI(TAG, "qmi8658c ID: 0x%02x OK!", id);
    }
    
    qmi8658c_write_byte(QMI8658C_RESET, 0xb0);/* Reset qmi8658c chip */

    vTaskDelay(10 / portTICK_PERIOD_MS);

    qmi8658c_write_byte(QMI8658C_CTRL1, 0x40);/* Set the access address auto increase */
    qmi8658c_write_byte(QMI8658C_CTRL7, 0x03);/* Allows acceleration and gyroscope */
    qmi8658c_write_byte(QMI8658C_CTRL2, 0x95);/* Set ACC 4g 250Hz */
    qmi8658c_write_byte(QMI8658C_CTRL3, 0xd5);/* Set GRY 512dps 250Hz */

    return ESP_OK;
}