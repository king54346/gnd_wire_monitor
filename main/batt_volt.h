/**
 * Copyright (c) 2010-2024, Hangzhou Puan technology co.,LTD.
 *
 * \file batt_volt.h
 * 
 * Change Logs:
 * Date           Author       Notes
 * 2024-11-5      Caolei    first version
 */

#pragma once

#define VOLT_COEF 11.56651560f

void batt_volt_task(void *arg);
float batt_volt_read(void);
