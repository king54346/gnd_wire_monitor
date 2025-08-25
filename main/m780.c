/**
 * Copyright (c) 2010-2024, Hangzhou Puan technology co.,LTD.
 *
 * \file m780.c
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
#include <ctype.h>
#include <math.h>
#include <sys/_timeval.h>
#include <time.h>
#include <sys/time.h>

#include "batt_volt.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/projdefs.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_log.h"
#include "driver/uart.h"
#include "hal/uart_types.h"
#include "portmacro.h"
#include "driver/gpio.h"
#include "soc/clk_tree_defs.h"

#include "app_def.h"
#include "para_handle.h"
#include "m780.h"
#include "hmi_handle.h"
#include "ad7685.h"

/**
 * @brief M780 Parser runtime buffer size
 */
#define M780_RECV_LINE_BUFF_SIZE        (256)
#define M780_PARSER_RING_BUFF_SIZE      (1024)
#define M780_EVENT_LOOP_QUEUE_SIZE      (16)

/**
 * @brief The global variable
 */
dtu_gps_t dtu_gps;
m780_at_t *m780_at;
at_response_t resp;
EventGroupHandle_t m4g_state_handle;
struct gwm_cp *gwmcp_ptr;   /* 通信协议 */

/** 
 * \brief UTC时间转换为任意时区时间，如果是转换为北京时间，tz_off传8即可
 */
static void utc_to_local_time(struct tm *utc_time, int8_t tz_off, struct tm *local_time)
{
	int year,month,day,hour;
	int lastday = 0;			    /* last day of this month 本月天数 */
	int lastlastday = 0;		    /* last day of last month 上个月天数 */

	year	 = utc_time->tm_year;	/* utc time */
	month  	 = utc_time->tm_mon + 1;/* base on 0 */
	day 	 = utc_time->tm_mday;
	hour 	 = utc_time->tm_hour + tz_off; 
	
	/* 1月大，2月小，3月大，4月小，5月大，6月小，7月大，8月大，9月小，10月大，11月小，12月大 */
	if (month == 1 || month == 3 || month == 5 || month == 7 || month == 8 || month == 10 || month == 12) {
		lastday     = 31;   /* 本月天数 */
		lastlastday = 30;   /* 这里应该补上上个月的天数 */
		
		if(month == 3) {
            /* if this is lunar year */
			if((year%400 == 0) || (year%4 == 0 && year%100 != 0)) 
				lastlastday = 29;
			else
				lastlastday = 28;
		}
		/* 这里应该是8月和1月，因为8月和1月的上一个月（7月和12月）的天数是31天的 */
		if(month == 8 || month == 1)
			lastlastday = 31;
	} else if(month == 4 || month == 6 || month == 9 || month == 11) {
		lastday = 30;
		lastlastday = 31;
	} else {
		lastlastday = 31;
		
		if((year % 400 == 0) || (year % 4 == 0 && year % 100 != 0))
			lastday = 29;
		else
			lastday = 28;
	}

	if(hour >= 24) {
        /* if >24, day+1 */
						
		hour -= 24;
		day += 1; 
		if(day > lastday) {
            /* next month, day-lastday of this month */
		 	
			day -= lastday;
			month += 1;
			if(month > 12) {
			    /* next year, month-12 */
				month -= 12;
				year += 1;
			}
		}
	}
	
	if(hour < 0) {
        /* if <0, day-1 */
	
		hour += 24;
		day -= 1;
		if(day < 1) {
            /* month-1, day=last day of last month */
		
			day = lastlastday;
			month -= 1;
			if(month < 1) {
                /* last year, month=12 */
			
				month = 12;
				year -= 1;
			}
		}
	}
	
  	/* transfer value to local_time */
	local_time->tm_year  = year;
	local_time->tm_mon   = month - 1;
	local_time->tm_mday  = day;
	local_time->tm_hour  = hour;
	local_time->tm_min	 = utc_time->tm_min;
	local_time->tm_sec	 = utc_time->tm_sec;
}

static void urc_nitz_func(struct m780_at *m780_at, const char *data, uint16_t len)
{
    ESP_LOGI("M780", "Current time: %s", data);
}

static void urc_connect_success_func(struct m780_at *m780_at, const char *data, uint16_t len)
{
    ESP_LOGI("M780", "Connect to the server");
    xEventGroupClearBits(m4g_state_handle, M4G_ST_SET_SOCK | M4G_ST_ATEX);
}

// static void urc_enter_at_cmd_func(struct m780_at *m780_at, const char *data, uint16_t len)
// {
//     if (xEventGroupGetBits(m4g_state_handle) & M4G_ST_SET_ENAT) {
//         xEventGroupClearBits(m4g_state_handle, M4G_ST_SET_ENAT);
//         xEventGroupSetBits(m4g_state_handle, M4G_ST_ATEX);
//         ESP_LOGI("M780", "Enter at command mode");
//     }
// }

static struct at_urc urc_table[] = {
    { "+NITZ", "\r\n", urc_nitz_func},
    {"CONNECT", "\r\n", urc_connect_success_func},
    {"ALREADY CONNECT", "\r\n", urc_connect_success_func},
    // {"NO CARRIER", "\r\n", urc_connect_failure_func},

    /* Add more URCs here */
};

/**
 * \brief Set the local time
 */
void set_local_time(struct tm *ptim, int8_t tz_off)
{
    time_t set_now, local_now;
    struct timeval tv;
    struct tm loc_t, set_t;
    
    utc_to_local_time(ptim, tz_off, &set_t);
    if (set_t.tm_year >= 124 && set_t.tm_year <= 224 && set_t.tm_mon >= 0 
     && set_t.tm_mon  <= 11  && set_t.tm_mday >= 1   && set_t.tm_mday <= 31 
     && set_t.tm_hour >= 0   && set_t.tm_hour <= 23  && set_t.tm_min >= 0 
     && set_t.tm_min  <= 59  && set_t.tm_sec  >= 0   && set_t.tm_sec <= 59) {
        
        set_now = mktime(&set_t);
        time(&local_now);
        
        if (set_now - local_now > 20 || local_now - set_now > 20) {
            tv.tv_sec = set_now;
            settimeofday(&tv, NULL);

            time(&local_now);
            localtime_r(&local_now, &loc_t);
            ESP_LOGI("set_local_time", "%d-%d-%d, %d:%d:%d", 
                loc_t.tm_year, loc_t.tm_mon + 1, loc_t.tm_mday, loc_t.tm_hour, 
                loc_t.tm_min, loc_t.tm_sec);
        }
    }
}

/**
 * Create response object.
 *
 * @param buf_size the maximum response buffer size
 * @param line_num the number of setting response lines
 *         = 0: the response data will auto return when received 'OK' or 'ERROR'
 *        != 0: the response data will return when received setting lines number data
 * @param timeout the maximum response time
 *
 * @return != NULL: response object
 *          = NULL: no memory
 */
at_response_t at_create_resp(uint16_t buf_size, uint16_t line_num, uint32_t timeout)
{
    at_response_t resp = NULL;

    if ((resp = (at_response_t)calloc(1, sizeof(struct at_response))) == NULL) {
        ESP_LOGI("M780", "Create response object failed!");
        return NULL;
    }
    memset(resp, 0, sizeof(struct at_response));

    if ((resp->buf = calloc(1, buf_size)) == NULL) {
        ESP_LOGI("M780", "Create response buffer failed!");
        free(resp);
        return NULL;
    }

    resp->buf_size = buf_size;
    resp->line_num = line_num;
    resp->timeout  = timeout;
    resp->line_counts  = 0;

    return resp;
}

/**
 * Delete and free response object.
 *
 * @param resp response object
 */
void at_delete_resp(at_response_t resp)
{
    if (resp && resp->buf) {
        free(resp->buf);
    }

    if (resp) {
        free(resp);
        resp = NULL;
    }
}

/**
 * Set response object information
 *
 * @param resp response object
 * @param buf_size the maximum response buffer size
 * @param line_num the number of setting response lines
 *         = 0: the response data will auto return when received 'OK' or 'ERROR'
 *        != 0: the response data will return when received setting lines number data
 * @param timeout the maximum response time
 *
 * @return  != NULL: response object
 *           = NULL: no memory
 */
at_response_t at_resp_set_info(at_response_t resp, int buf_size, int line_num, uint32_t timeout)
{
    char *p_tmp = NULL;
    assert(resp);

    if (resp->buf_size != buf_size) {
        resp->buf_size = buf_size;

        p_tmp = (char *)realloc(resp->buf, buf_size);
        if (p_tmp == NULL) {
            ESP_LOGI("M780", "Create response buffer failed!");
            return NULL;
        } else {
            resp->buf = p_tmp;
            memset(resp->buf, 0, buf_size);
        }
    }

    resp->line_num = line_num;
    resp->timeout  = timeout;

    return resp;
}

/**
 * Get one line AT response buffer by line number.
 *
 * @param resp response object
 * @param resp_line line number, start from '1'
 *
 * @return != NULL: response line buffer
 *          = NULL: input response line error
 */
const char *at_resp_get_line(at_response_t resp, int resp_line)
{
    char *resp_buf = resp->buf;
    uint16_t line_num = 1;

    assert(resp);

    if (resp_line > resp->line_counts || resp_line <= 0) {
        ESP_LOGE("M780", "AT response get line failed! Input response line(%d) error!", resp_line);
        return NULL;
    }

    for (line_num = 1; line_num <= resp->line_counts; line_num++) {
        if (resp_line == line_num) {            
            return resp_buf;
        }
        resp_buf += strlen(resp_buf) + 1;
    }

    return NULL;
}

/**
 * Get one line AT response buffer by keyword
 *
 * @param resp response object
 * @param keyword query keyword
 *
 * @return != NULL: response line buffer
 *          = NULL: no matching data
 */
const char *at_resp_get_line_by_kw(at_response_t resp, const char *keyword)
{
    char *resp_buf = resp->buf;
    int line_num = 1;

    assert(resp);
    assert(keyword);

    for (line_num = 1; line_num <= resp->line_counts; line_num++) {
        if (strstr(resp_buf, keyword)) {
            return resp_buf;
        }

        resp_buf += strlen(resp_buf) + 1;
    }

    return NULL;
}

/**
 * Get and parse AT response buffer arguments by line number.
 *
 * @param resp response object
 * @param resp_line line number, start from '1'
 * @param resp_expr response buffer expression
 *
 * @return -1 : input response line number error or get line buffer error
 *          0 : parsed without match
 *         >0 : the number of arguments successfully parsed
 */
int at_resp_parse_line_args(at_response_t resp, int resp_line, const char *resp_expr, ...)
{
    va_list args;
    int resp_args_num = 0;
    const char *resp_line_buf = NULL;

    // char  tokenstring[] = "+CGNSINF: 1,1,20241125080402,34.799032,113.595270,94.099,0.19,0.00,3,,2.08,5.69,4.00,,13,7,,,43,,";

    assert(resp);
    assert(resp_expr);

    if ((resp_line_buf = at_resp_get_line(resp, resp_line)) == NULL) {
        return -1;
    }

    va_start(args, resp_expr);

    resp_args_num = vsscanf(resp_line_buf, resp_expr, args);
    // resp_args_num = vsscanf(tokenstring, resp_expr, args);

    va_end(args);

    return resp_args_num;
}

/**
 * Get and parse AT response buffer arguments by keyword.
 *
 * @param resp response object
 * @param keyword query keyword
 * @param resp_expr response buffer expression
 *
 * @return -1 : input keyword error or get line buffer error
 *          0 : parsed without match
 *         >0 : the number of arguments successfully parsed
 */
int at_resp_parse_line_args_by_kw(at_response_t resp, const char *keyword, const char *resp_expr, ...)
{
    va_list args;
    int resp_args_num = 0;
    const char *resp_line_buf = NULL;

    assert(resp);
    assert(resp_expr);

    if ((resp_line_buf = at_resp_get_line_by_kw(resp, keyword)) == NULL) {
        return -1;
    }

    va_start(args, resp_expr);

    resp_args_num = vsscanf(resp_line_buf, resp_expr, args);

    va_end(args);

    return resp_args_num;
}

/**
 * Send commands to AT server and wait response.
 *
 * @param m780_at current AT client object
 * @param resp AT response object, using NULL when you don't care response
 * @param cmd_expr AT commands expression
 *
 * @return 0 : success
 *        -1 : response status error
 *        -2 : wait timeout
 *        -7 : enter AT CLI mode
 * result = at_exec_cmd(resp, "AT+CIFSR");
 */
int at_obj_exec_cmd(m780_at_t *m780_at, at_response_t resp, const char *cmd_expr, ...)
{
    va_list args;
    int ret = ESP_OK;
    int len = 0;

    if (m780_at == NULL) {
        ESP_LOGE("M780", "Input AT Client object is NULL");
        return ESP_FAIL;
    }

    /* check AT CLI mode */
    if (m780_at->status == AT_STATUS_CLI && resp) {
        return -RT_EBUSY;
    }

    xSemaphoreTake(m780_at->lock, portMAX_DELAY);

    m780_at->resp_status = AT_RESP_OK;
    
    if (resp != NULL) {
        resp->buf_len = 0;
        resp->line_counts = 0;
    }
    
    m780_at->resp = resp;

    /* clear the uart receive queue */
    // array_queue_clear(client->recv_q);
    // xQueueReset(m780_at->event_queue);
    
    /* clear the current received one line data buffer, Ignore dirty data before transmission */
    memset(m780_at->recv_line_buf, 0x00, m780_at->recv_bufsz);
    m780_at->recv_line_len = 0;

    /* send data */
    va_start(args, cmd_expr);
    if ((len = vsnprintf(m780_at->send_buf, m780_at->send_bufsz - 2, cmd_expr, args)) > 0) {
        m780_at->send_buf[len++] = '\r';
        m780_at->send_buf[len++] = '\n';
        len = uart_write_bytes(m780_at->uart_port, m780_at->send_buf, len);
        if (len == -1) {
            ESP_LOGE("M780", "write data to UART failed");
            len = 0;
        }
    }
    if (len > 2) {
        len -= 2;       /* "\r\n" */
    }
    m780_at->last_cmd_len = len;

    va_end(args);

    /* wait for response */
    if (resp != NULL) {
        if (xSemaphoreTake(m780_at->resp_notice, resp->timeout) != pdTRUE) {
            ESP_LOGW("M780", "execute command (%.*s) timeout (%d ticks)!", m780_at->last_cmd_len, m780_at->send_buf, (int)resp->timeout);
            m780_at->resp_status = AT_RESP_TIMEOUT;
            // ret = -RT_ETIMEOUT;
        } else if (m780_at->resp_status != AT_RESP_OK) {
            ESP_LOGW("M780", "execute command (%.*s) failed!", m780_at->last_cmd_len, m780_at->send_buf);
            // ret = -RT_ERROR;
        }
        ret = m780_at->resp_status;
    }

    m780_at->resp = NULL;

    xSemaphoreGive(m780_at->lock);

    return ret;
}

/**
 * Send data to AT server, send data don't have end sign(eg: \r\n).
 *
 * @param m780_at current AT client object
 * @param buf   send data buffer
 * @param size  send fixed data size
 *
 * @return >0: send data size
 *         =0: send failed
 */
int at_client_obj_send(m780_at_t *m780_at, char *buf, int size)
{
    int len = 0;
    assert(buf);

    if (m780_at == NULL) {
        ESP_LOGI("M780", "input AT Client object is NULL, please create or get AT Client object!");
        return 0;
    }

    xSemaphoreTake(m780_at->lock, portMAX_DELAY);

#if 1
    int ret = ESP_OK;
    m780_at->resp_status = AT_RESP_OK;
    
    if (resp != NULL) {
        resp->buf_len = 0;
        resp->line_counts = 0;
    }
    
    m780_at->resp = resp;
    
    /* clear the current received one line data buffer, Ignore dirty data before transmission */
    memset(m780_at->recv_line_buf, 0x00, m780_at->recv_bufsz);
    m780_at->recv_line_len = 0;
#endif
    len = uart_write_bytes(m780_at->uart_port, (unsigned char *)buf, size);
    if (len == -1) {
        len = 0;
        ESP_LOGE("M780", "write data to UART failed");
    }

#if 1
    m780_at->last_cmd_len = len;

    /* wait for response */
    if (resp != NULL) {
        if (xSemaphoreTake(m780_at->resp_notice, resp->timeout) != pdTRUE) {
            ESP_LOGW("M780", "execute command (%.*s) timeout (%d ticks)!", m780_at->last_cmd_len, m780_at->send_buf, (int)resp->timeout);
            m780_at->resp_status = AT_RESP_TIMEOUT;
            // ret = -RT_ETIMEOUT;
        } else if (m780_at->resp_status != AT_RESP_OK) {
            ESP_LOGW("M780", "execute command (%.*s) failed!", m780_at->last_cmd_len, m780_at->send_buf);
            // ret = -RT_ERROR;
        }
        ret = m780_at->resp_status;
    }

    m780_at->resp = NULL;
#endif    
    xSemaphoreGive(m780_at->lock);
    
    return ret; // return len;
}

static int at_client_getchar(m780_at_t *m780_at, char *ch, uint32_t timeout)
{
    if (uart_read_bytes(m780_at->uart_port, ch, 1, timeout) == -1) {
        ESP_LOGE("M780", "read data timeout");
        return -RT_ETIMEOUT;
    }

    return RT_EOK;
}

/**
 * AT client receive fixed-length data.
 *
 * @param m780_at current AT client object
 * @param buf   receive data buffer
 * @param size  receive fixed data size
 * @param timeout  receive data timeout (ms)
 *
 * @note this function can only be used in execution function of URC data
 *
 * @return >0: receive data size
 *         =0: receive failed
 */
int at_client_obj_recv(m780_at_t *m780_at, char *buf, int size, uint32_t timeout)
{
    int read_len = 0;
    int len = 0;

    assert(buf);

    if (m780_at == NULL) {
        ESP_LOGE("M780", "input AT Client object is NULL, please create or get AT Client object!");
        return 0;
    }

    while (size) {
        read_len = uart_read_bytes(m780_at->uart_port, buf + len, size, timeout);
        if (read_len > 0) {
            len += read_len;
            size -= read_len;
        } else {
            ESP_LOGI("M780", "AT Client receive failed, uart device get data error(%d)", read_len);
            break;
        }
    }

    return len;
}

/**
 *  AT client set end sign.
 *
 * @param m780_at current AT client object
 * @param ch the end sign, can not be used when it is '\0'
 */
void at_obj_set_end_sign(m780_at_t *m780_at, char ch)
{
    if (m780_at == NULL) {
        ESP_LOGE("M780", "input AT Client object is NULL, please create or get AT Client object!");
        return;
    }

    m780_at->end_sign = ch;
}

/**
 * set URC(Unsolicited Result Code) table
 *
 * @param m780_at current AT client object
 * @param table URC table
 * @param size table size
 */
int at_obj_set_urc_table(m780_at_t *m780_at, const struct at_urc *urc_table, int table_sz)
{
    uint16_t idx;

    if (m780_at == NULL) {
        ESP_LOGI("M780", "input AT Client object is NULL, please create or get AT Client object!");
        return -RT_ERROR;
    }

    for (idx = 0; idx < table_sz; idx++) {
        assert(urc_table[idx].cmd_prefix);
        assert(urc_table[idx].cmd_suffix);
    }

    if (m780_at->urc_table_size == 0) {
        m780_at->urc_table = (struct at_urc_table *) calloc(1, sizeof(struct at_urc_table));
        if (m780_at->urc_table == NULL) {
            return -RT_ENOMEM;
        }

        memset(m780_at->urc_table, 0, 1 * sizeof(struct at_urc_table));
        m780_at->urc_table[0].urc = urc_table;
        m780_at->urc_table[0].urc_size = table_sz;
        m780_at->urc_table_size++;
    } else {
        struct at_urc_table *new_urc_table = NULL;

        /* realloc urc table space */
        new_urc_table = (struct at_urc_table *) realloc(m780_at->urc_table, m780_at->urc_table_size * sizeof(struct at_urc_table) + sizeof(struct at_urc_table));
        if (new_urc_table == NULL) {
            return -RT_ENOMEM;
        }
        m780_at->urc_table = new_urc_table;
        m780_at->urc_table[m780_at->urc_table_size].urc = urc_table;
        m780_at->urc_table[m780_at->urc_table_size].urc_size = table_sz;
        m780_at->urc_table_size++;
    }

    return RT_EOK;
}

/**
 * @brief Get the URC(Unsolicited Result Code) object
 * @param m780_at The m780 module handle
 */
static const struct at_urc *get_urc_obj(m780_at_t *m780_at)
{
    int i, j, prefix_len, suffix_len;
    int bufsz;
    char *buffer = NULL;
    const struct at_urc *urc = NULL;
    struct at_urc_table *urc_table = NULL;

    if (m780_at->urc_table == NULL) {
        return NULL;
    }

    buffer = (char *)m780_at->recv_line_buf;
    bufsz  = m780_at->recv_line_len;

    for (i = 0; i < m780_at->urc_table_size; i++) {
        for (j = 0; j < m780_at->urc_table[i].urc_size; j++) {
            urc_table = m780_at->urc_table + i;
            urc = urc_table->urc + j;

            prefix_len = strlen(urc->cmd_prefix);
            suffix_len = strlen(urc->cmd_suffix);
            if (bufsz < prefix_len + suffix_len) {
                continue;
            }
            
            if ((prefix_len ? !strncmp(buffer, urc->cmd_prefix, prefix_len) : 1) &&
                (suffix_len ? !strncmp(buffer + bufsz - suffix_len, urc->cmd_suffix, suffix_len) : 1)) {
                return urc;
            }
        }
    }

    return NULL;
}

static int at_recv_readline(m780_at_t *m780_at)
{
    char ch = 0, last_ch = 0;
    char is_full = 0;
    struct tm net_t;

    memset(m780_at->recv_line_buf, 0x00, m780_at->recv_bufsz);
    m780_at->recv_line_len = 0;

    while (1) {    
        /* getchar */
        at_client_getchar(m780_at, &ch, portMAX_DELAY);

        if (m780_at->recv_line_len < m780_at->recv_bufsz) {
            m780_at->recv_line_buf[m780_at->recv_line_len++] = ch;
        } else {
            is_full = 1;
        }

        if (m780_at->recv_line_buf[0] == 0xAB \
         && m780_at->recv_line_buf[1] == 0xCD \
         && last_ch == 0xFF && ch == 0xDC) {

            gwmcp_ptr = (struct gwm_cp *)(m780_at->recv_line_buf);
            switch (gwmcp_ptr->func_code) {
            case GWMCP_FUNCODE_HEART - '0':     /* 心跳报文 */
                if (gwmcp_ptr->hdr == SWAP_16(0xABCD)         \
              /* && gwmcp_ptr->len == SWAP_16(10)             \ */
                 && gwmcp_ptr->dev_sn == SWAP_16(para.dev_sn) \
                 && *((uint16_t *)&m780_at->recv_line_buf[12]) == SWAP_16(0xFFDC)) {

                    xEventGroupClearBits(m4g_state_handle, M4G_ST_TX_MSG_HRT);
                    ESP_LOGI("m780_parser_task", "received from server heart message");
                }
                break;

            case GWMCP_FUNCODE_CHKTIME - '0':   /* 校时报文 */
                if (gwmcp_ptr->hdr == SWAP_16(0xABCD)         \
              /* && gwmcp_ptr->len == SWAP_16(16)             \ */
                 && gwmcp_ptr->dev_sn == SWAP_16(para.dev_sn) \
                 && *((uint16_t *)&m780_at->recv_line_buf[18]) == SWAP_16(0xFFDC)) {
                    
                    net_t.tm_year = m780_at->recv_line_buf[10] + 100;
                    net_t.tm_mon  = m780_at->recv_line_buf[11] - 1;     // 0-based month
                    net_t.tm_mday = m780_at->recv_line_buf[12];
                    net_t.tm_hour = m780_at->recv_line_buf[13];
                    net_t.tm_min  = m780_at->recv_line_buf[14];
                    net_t.tm_sec  = m780_at->recv_line_buf[15];

                    set_local_time(&net_t, 0);

                    xEventGroupClearBits(m4g_state_handle, M4G_ST_TX_MSG_CHK);
                    ESP_LOGI("m780_parser_task", "received from server check time message");
                    // rt_kprintf(" Receive RTC Time: 20%2d-%d-%d,%d:%d:%d\r\n", 
                    //     t.tm_year, t.tm_mon, t.tm_mday, t.tm_hour, t.tm_min, t.tm_sec);
                }
                break;

            case GWMCP_FUNCODE_STAT - '0':      /* 状态报文 */
                if (gwmcp_ptr->hdr == SWAP_16(0xABCD)          \
              /* && gwmcp_ptr->len == SWAP_16(10)              \ */
                 && gwmcp_ptr->dev_sn == SWAP_16(para.dev_sn)  \
                 && *((uint16_t *)&m780_at->recv_line_buf[12]) == SWAP_16(0xFFDC)) {
                    xEventGroupClearBits(m4g_state_handle, M4G_ST_TX_MSG_STA);
                    ESP_LOGI("m780_parser_task", "received from state message");
                }
                break;

            default:
                break;
            } 
            // memset(m780_at->recv_line_buf, 0x00, m780_at->recv_bufsz);
            // m780_at->recv_line_len = 0;
            return -RT_EINVAL;
        } else if ((m780_at->urc = get_urc_obj(m780_at)) != NULL  \
                || (ch == '\n' && last_ch == '\r')                \
                || (m780_at->end_sign != 0 && ch == m780_at->end_sign)) {
            /* is newline */

            if (is_full) {
                ESP_LOGE("M780", "read line failed. The line data length is out of buffer size(%d)!", m780_at->recv_bufsz);
                memset(m780_at->recv_line_buf, 0x00, m780_at->recv_bufsz);
                m780_at->recv_line_len = 0;

                /* 申请重启4G模块 2025.1.4 add */
                if (xEventGroupGetBits(m4g_state_handle) & M4G_ST_POWER) {
                    xEventGroupClearBits(m4g_state_handle, M4G_ST_POWER);
                    xEventGroupSetBits(m4g_state_handle, M4G_ST_SET_PWRON);
                }

                return -RT_EFULL;
            }
            break;
        }
        last_ch = ch;
    }

    return m780_at->recv_line_len;
}

/**
 * @brief M780 parser task
 * @param arg
 */
void m780_parser_task(void *arg)
{
    m780_at_t *m780_at = (m780_at_t *)arg;
    esp_err_t ret;

    while (1) {
        ret = at_recv_readline(m780_at);
        if (ret > 0) {
            if (m780_at->urc != NULL) {
                /* current receive is request, try to execute related operations */
                if (m780_at->urc->func != NULL) {
                    m780_at->urc->func(m780_at, (const char *)m780_at->recv_line_buf, m780_at->recv_line_len);
                }
                m780_at->urc = NULL;
            } else if (m780_at->resp != NULL) {
                at_response_t resp = m780_at->resp;
                char end_ch = m780_at->recv_line_buf[m780_at->recv_line_len - 1];
                
                /* current receive is response */
                m780_at->recv_line_buf[m780_at->recv_line_len - 1] = '\0';
                if (resp->buf_len + m780_at->recv_line_len < resp->buf_size) {
                    /* copy response lines, separated by '\0' */
                    memcpy(resp->buf + resp->buf_len, m780_at->recv_line_buf, m780_at->recv_line_len);

                    /* update the current response information */
                    resp->buf_len += m780_at->recv_line_len;
                    resp->line_counts++;
                } else {
                    m780_at->resp_status = AT_RESP_BUFF_FULL;
                    ESP_LOGE("M780","Read response buffer failed. The Response buffer size is out of buffer size(%d)!", resp->buf_size);
                }
                
                /* check response result */
                if ((m780_at->end_sign != 0)       \
                 && (end_ch == m780_at->end_sign)  \
                 && (resp->line_num == 0)) {
                    
                    /* get the end sign, return response state END_OK.*/
                    m780_at->resp_status = AT_RESP_OK;
                } else if (memcmp(m780_at->recv_line_buf, AT_RESP_END_OK, strlen(AT_RESP_END_OK)) == 0 \
                        && resp->line_num == 0) {
                    
                    /* get the end data by response result, return response state END_OK. */
                    m780_at->resp_status = AT_RESP_OK;
                } else if (memcmp(m780_at->recv_line_buf, AT_RESP_END_CONNECT, strlen(AT_RESP_END_CONNECT)) == 0 \
                        && resp->line_num == 0) {
                    
                    /* get the end data by response result, return response state END_OK. */
                    m780_at->resp_status = AT_RESP_CONNECT;
                } else if (strstr((const char *)m780_at->recv_line_buf, AT_RESP_END_NOCARRIER) \
                        || memcmp(m780_at->recv_line_buf, AT_RESP_END_NOCARRIER, strlen(AT_RESP_END_NOCARRIER)) == 0) { 
                    
                    /* get the end data by response result, return response state END_OK. */
                    m780_at->resp_status = AT_RESP_ERROR;
                } else if (strstr((const char *)m780_at->recv_line_buf, AT_RESP_END_ERROR) \
                        || memcmp(m780_at->recv_line_buf, AT_RESP_END_ERROR, strlen(AT_RESP_END_ERROR)) == 0) { 
                    
                    /* get the end data by response result, return response state END_OK. */
                    m780_at->resp_status = AT_RESP_ERROR;
                } else if (resp->line_counts == resp->line_num && resp->line_num) {
                    
                    /* get the end data by response line, return response state END_OK.*/
                    m780_at->resp_status = AT_RESP_OK;
                } else {
                    continue;
                }
                
                m780_at->resp = NULL;
                xSemaphoreGive(m780_at->resp_notice);
            }             
        } 
    }
    vTaskDelete(NULL);
}

/**
 * @brief Init M780 parser
 * 
 * @param config Configuration of M780 parser
 * @return m780_parser_handle_t handle of m780_parser
 */
m780_at_t *m780_parser_init(int recv_bufsz, int send_bufsz, int recv_queue_size)
{
    esp_err_t ret = ESP_OK;

    assert(recv_bufsz > 0);
    assert(send_bufsz > 0);
    // assert(recv_queue_size > 0);

    m780_at_t *m780_at = calloc(1, sizeof(m780_at_t));
    if (!m780_at) {
        ESP_LOGE("M780", "Failed to allocate memory for m780_at");
        ret = -RT_ENOMEM;
        goto _exit;
    }
    m780_at->recv_bufsz = recv_bufsz;
    m780_at->send_bufsz = send_bufsz;

    m780_at->status = AT_STATUS_UNINITIALIZED;
    
    /* m780_at->recv_line_buf */
    m780_at->recv_line_len = 0;
    
    m780_at->recv_line_buf = calloc(1, m780_at->recv_bufsz);
    if (!m780_at->recv_line_buf) {
        ESP_LOGE("M780", "Failed to allocate memory for buffer");
        ret = -RT_ENOMEM;
        goto _exit;
    }
    memset(m780_at->recv_line_buf, 0, m780_at->recv_bufsz);

    /* m780_at->send_buf */
    m780_at->last_cmd_len = 0;
    m780_at->send_buf = calloc(1, m780_at->send_bufsz);
    if (!m780_at->send_buf) {
        ESP_LOGE("M780", "Failed to allocate memory for buffer");
        ret = -RT_ENOMEM;
        goto _exit;
    }

    /* m780_at->lock */
    m780_at->lock = xSemaphoreCreateMutex();
    if (!m780_at->lock) {
        ESP_LOGE("M780", "Failed to create lock");
        ret = -RT_ENOMEM;
        goto _exit;
    }

    /* m780_at->resp_notice */
    m780_at->resp_notice = xSemaphoreCreateBinary();
    if (!m780_at->resp_notice) {
        ESP_LOGE("M780", "Failed to create resp_notice");
        ret = -RT_ENOMEM;
        goto _exit;
    }

    /* m780_at->urc_table initlization */
    m780_at->urc_table = NULL;
    m780_at->urc_table_size = 0;

    /* Set attributes */ 
    m780_at->uart_port = UART_NUM_1;

    /* Install UART ; */
    uart_config_t uart_config = {
        .baud_rate  = 115200,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    if (uart_driver_install(m780_at->uart_port, 
            M780_PARSER_RING_BUFF_SIZE, 
            0,
            0 /* recv_queue_size */, 
            NULL /* &m780_at->event_queue */, 
            0) != ESP_OK) {

        ESP_LOGE("M780", "Install uart driver failed");
        ret = -RT_ENOMEM;
        goto _exit;
    }

    if (uart_param_config(m780_at->uart_port,&uart_config) != ESP_OK) {
        ESP_LOGE("M780", "Configure uart parameter failed");
        ret = -RT_EINVAL;
        goto _exit;
    }

    if (uart_set_pin(m780_at->uart_port, TXD1_PIN, RXD1_PIN, 
          UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        ESP_LOGE("M780", "Set UART pin failed");
        ret = -RT_EINVAL;
        goto _exit;
    }

    /* Create M780 Parser task */
    m780_at->tsk_hdl = NULL;
    BaseType_t err = xTaskCreate(
            m780_parser_task, 
            "m780_rx_task", 
            1024 * 4, 
            m780_at, 
            configMAX_PRIORITIES - 1, 
            &m780_at->tsk_hdl);
    if (err != pdTRUE) {
        ESP_LOGE("M780", "Create event loop task failed");
        ret = -RT_ENOMEM;
        goto _exit;
    }
    
    at_set_urc_table(urc_table, sizeof(urc_table) / sizeof(urc_table[0]));

    m780_at->status = AT_STATUS_INITIALIZED;
    return m780_at;

_exit:
    if (ret != ESP_OK) {
        uart_driver_delete(m780_at->uart_port);
        if (m780_at->resp_notice) vSemaphoreDelete(m780_at->resp_notice);
        if (m780_at->lock) vSemaphoreDelete(m780_at->lock);
        if (m780_at->send_buf) free(m780_at->send_buf);
        if (m780_at->recv_line_buf) free(m780_at->recv_line_buf);
        if (m780_at) free(m780_at);
    }
    return NULL;
}

/**
 * @brief Deinit M780 Parser
 *
 * @param m780_hdl handle of M780 parser
 * @return esp_err_t ESP_OK on success,ESP_FAIL on error
 */
esp_err_t m780_parser_deinit(m780_at_t *m780_hdl)
{
    m780_at_t *m780_at = (m780_at_t *)m780_hdl;

    vTaskDelete(m780_at->tsk_hdl);
    esp_err_t err = uart_driver_delete(m780_at->uart_port);
    if (m780_at->resp_notice) vSemaphoreDelete(m780_at->resp_notice);
    if (m780_at->lock) vSemaphoreDelete(m780_at->lock);
    if (m780_at->send_buf) free(m780_at->send_buf);
    if (m780_at->recv_line_buf) free(m780_at->recv_line_buf);
    if (m780_at) free(m780_at);

    return err;
}

/***********************************************************************************/
/**
 * \brief 4G模块通信
 */
static uint8_t tbuf[128];
static uint16_t sent_cnt;
uint8_t take_down;       /* 拆机状态 */

/**
 * \brief AT\r, Detect the 4G/GPS module whether is turn on.
 */
esp_err_t cmd_at_handle(at_response_t resp)
{
    esp_err_t ret = AT_RESP_OK;

    ret = at_exec_cmd(resp, "AT");
    return ret;
}

/**
 * \brief ATE0\r, Turn off the echo from the 4G/GPS module
 * \note  Try to execute the command 10 times
 */
esp_err_t cmd_ate0_handle(at_response_t resp)
{
    uint8_t try_cnt = 0;
    esp_err_t ret = AT_RESP_ERROR;
    
    do {
        ret = at_exec_cmd(resp, "ATE0");
        try_cnt++;
    } while (ret != AT_RESP_OK && try_cnt <= 10);
    
    return ret;
}

/**
 * \brief AT+ICCID\r, Read the ICCID of the SIM card
 * \note  Try to execute the command 10 times
 */
esp_err_t cmd_at_iccid_handle(at_response_t resp)
{
    uint8_t try_cnt = 0;
    esp_err_t ret = AT_RESP_ERROR;
    
    do {
        /* Delay 2 seconds for watting */
        vTaskDelay(2000 / portTICK_PERIOD_MS);
        ret = at_exec_cmd(resp, "AT+ICCID");
        try_cnt++;
    } while (ret != AT_RESP_OK && try_cnt <= 10);

    return ret;
}

/**
 * \brief AT+CGATT?\r, Detect the 4G/GPS module whether attach to the network
 * \note  Try to execute the command 40 times
 */
esp_err_t cmd_at_cgatt_handle(at_response_t resp)
{
    uint8_t try_cnt = 0;
    uint8_t state;
    esp_err_t ret = AT_RESP_ERROR;
    
    do {
        /* Delay 2 seconds for waitting */
        vTaskDelay(2000 / portTICK_PERIOD_MS);
        ret = at_exec_cmd(resp, "AT+CGATT?");
        try_cnt++;

        if (ret == AT_RESP_OK) {
            at_resp_parse_line_args(resp, 2, "%*[^:]:%d", &state);
            
            if (state != 1) {
                ret = AT_RESP_ERROR;
                ESP_LOGE("AT CGATT:", "response 0");
            }
        }
    } while (ret != AT_RESP_OK && try_cnt <= 40);

    return ret;
}

/**
 * \brief AT+CIPMUX=0\r, Set single TCP link (default)
 */
esp_err_t cmd_at_cipmux_handle(at_response_t resp)
{
    esp_err_t ret  = at_exec_cmd(resp, "AT+CIPMUX=0");
    return ret;
}

/**
 * \brief AT+CIPMODE=1\r, Set the TCP transmission to be transparent mode
 */
esp_err_t cmd_at_cipmode_handle(at_response_t resp)
{
    esp_err_t ret  = at_exec_cmd(resp, "AT+CIPMODE=1");
    return ret;
}

/**
 * \brief AT+CSTT="","",""\r, Set the APN(Access Point Name) / username / password
 */
esp_err_t cmd_at_cstt_handle(at_response_t resp)
{
    esp_err_t ret  = at_exec_cmd(resp, "AT+CSTT=\"\",\"\",\"\"");
    return ret;
}

/**
 * \brief AT+CIICR\r, Active the wireless connect
 */
esp_err_t cmd_at_ciicr_handle(at_response_t resp)
{
    esp_err_t ret  = at_exec_cmd(resp, "AT+CIICR");
    return ret;
}

/**
 * \brief AT+CIFSR\r, Query the IP Address
 */
esp_err_t cmd_at_cifsr_handle(at_response_t resp)
{
    esp_err_t ret = AT_RESP_ERROR;

    ret = at_exec_cmd(resp, "AT+CIFSR");
    return ret;
}

/**
 * \brief AT+CGNSPWR=1\r, Open the GPS
 */
esp_err_t cmd_at_cgnspwr_handle(at_response_t resp)
{
    esp_err_t ret  = at_exec_cmd(resp, "AT+CGNSPWR=1");
    return ret;
}

/**
 * \brief AT+CGNSAID=1,1,1,1\r, Open the AGPS
 */
esp_err_t cmd_at_cgnsaid_handle(at_response_t resp)
{
    esp_err_t ret  = at_exec_cmd(resp, "AT+CGNSAID=31,1,1,1");
    return ret;
}

/**
 * \brief AT+CIPSTART=\r, Connect to the server
 */
esp_err_t cmd_at_cipstart_handle(at_response_t resp)
{
    esp_err_t ret = at_exec_cmd(resp, \
                      "AT+CIPSTART=\"TCP\",\"%s\",%s", \
                      para.ip_addr, \
                      para.ip_port);

    /* Parse the response */
    const char *line_buffer = NULL;
    ESP_LOGI("AT+CIPSTART", "Response buffer");

    for (uint16_t i = 1; i <= resp->line_counts; i++) {
        if ((line_buffer = at_resp_get_line(resp, i)) != NULL) {
            ESP_LOGW("AT+CIPSTART", "line %d buffer :%s", i, line_buffer);
        } else {
            ESP_LOGE("AT+CIPSTART", "Parse line buffer error");
        }
    }

    return ret;
}

/**
 * \brief +++, Enter AT commond mode
 */
esp_err_t cmd_enter_at_handle(at_response_t resp)
{
    esp_err_t ret = AT_RESP_OK;

    vTaskDelay(1050 / portTICK_PERIOD_MS);
    // ret = at_exec_cmd(resp, "+++");
    ret = at_client_send((char *)"+++", 3);
    vTaskDelay(550 / portTICK_PERIOD_MS);

    return ret;
}

/**
 * \brief ATO\r, Exit AT commond mode
 */
esp_err_t cmd_ato_handle(at_response_t resp)
{
    esp_err_t ret = at_exec_cmd(resp, "ATO");
    return ret;
}

/**
 * \brief AT+CGNSINF\r, Read the GPS information
 */
esp_err_t cmd_at_cgnsinf_handle(at_response_t resp)
{
    struct tm gps_t = {0};
    long long utc_time;
    uint8_t gnss_run;
    float lat, lon;
    uint8_t fix;

    esp_err_t ret = AT_RESP_OK;
    ret = at_exec_cmd(resp, "AT+CGNSINF");
    
#ifdef __DEBUG
    /* Parse the response */
    const char *line_buffer = NULL;
    ESP_LOGI("cmd_at_cgnsinf_handle", "Response buffer");

    for (uint16_t i = 1; i <= resp->line_counts; i++) {
        if ((line_buffer = at_resp_get_line(resp, i)) != NULL) {
            ESP_LOGW("cmd_at_cgnsinf_handle", "line %d buffer :%s", i, line_buffer);
        } else {
            ESP_LOGE("cmd_at_cgnsinf_handle", "Parse line buffer error");
        }
    }
#endif
    at_resp_parse_line_args(resp, 2,"%*[^:]:%d,%d,%lld,%f,%f", &gnss_run, &fix, 
        &utc_time, &lat, &lon);

    if (gnss_run == 1 && fix == 1) {
        gps_t.tm_sec  =  utc_time % 100;
        gps_t.tm_min  = (utc_time % 10000) / 100;
        gps_t.tm_hour = (utc_time % 1000000) / 10000;   /* + TIME_ZONE*/
        gps_t.tm_mday = (utc_time % 100000000) / 1000000;
        gps_t.tm_mon  = (utc_time % 10000000000ll) / 100000000 - 1; /* 0-based month */
        gps_t.tm_year = (utc_time / 10000000000ll) - 1900;
        ESP_LOGI("CGNSINF", "GPS time: %d-%d-%d, %d:%d:%d",
                gps_t.tm_year, gps_t.tm_mon + 1, gps_t.tm_mday, 
                gps_t.tm_hour, gps_t.tm_min, gps_t.tm_sec);

        set_local_time(&gps_t, TIME_ZONE);

        dtu_gps.gps_fix   = fix;
        dtu_gps.latitude  = lat;
        dtu_gps.longitude = lon;
        if (dtu_gps.latitude_abs == 0) {
            dtu_gps.latitude_abs = lat;
        }

        if (dtu_gps.longitude_abs == 0) {
            dtu_gps.longitude_abs = lon;
        }
    }

    if (!gnss_run || !fix) {
        ret = AT_RESP_EXEC_FAIL;
    }

    return ret;
}

/**
 * \brief AT+CSQ\r, Query the quality of signal
 */
esp_err_t cmd_at_csq_handle(at_response_t resp)
{
    uint8_t ber = 99;

    esp_err_t ret = AT_RESP_OK;

    ret = at_exec_cmd(resp, "AT+CSQ");

    if (ret != AT_RESP_OK)
        return ret;

    /* Parse the response */
    at_resp_parse_line_args(resp, 2,"%*[^:]:%d,%d", &dtu_gps.csq, &ber);

    return ret;
}

/**
 * \brief AT+CIPSTATUS\r, Query the status of the network connection
 */
esp_err_t cmd_at_cipstatus_handle(at_response_t resp)
{
    esp_err_t ret = AT_RESP_OK;

    ret = at_exec_cmd(resp, "AT+CIPSTATUS");
    return ret;
}

/**
 * \brief 关闭4G模块电源
 */
void m4g_pwr_off(void)
{
    // gpio_set_direction(TXD1_PIN, GPIO_MODE_INPUT);
    // gpio_set_pull_mode(TXD1_PIN, GPIO_FLOATING);    /* 串口引脚设置为开漏输出, 防止由此引脚灌入4G模块 */
    // gpio_set_direction(RXD1_PIN, GPIO_MODE_INPUT);
    // gpio_set_pull_mode(RXD1_PIN, GPIO_FLOATING);    /* 串口引脚设置为开漏输出, 防止由此引脚灌入4G模块 */

    gpio_set_level(M780PWR_PIN_NUM, 0); /* 关闭4G模块电源 */
}

/**
 * \brief 打开4g模块电源
 */
void m4g_pwr_on(void)
{
    /* 打开4G模块电源操作 */
    gpio_set_level(M780PWR_PIN_NUM, 1);                   /* 打开4G模块电源 */
    vTaskDelay(100 / portTICK_PERIOD_MS);
    // gpio_set_level(M780RST_PIN_NUM, 0);                   /* 拉高4G模块复位引脚 */
    // if (uart_set_pin(UART_NUM_1, TXD1_PIN, RXD1_PIN, 
    //     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
    //     ESP_LOGE("M780", "Set UART pin failed");
    // }
}

/**
 * \brief Initialize communication for the 4G Module(DTU GPS)
 */
void m4g_reinit(void)
{
M4G_PWRUP:
    /* 拉低4G模块复位引脚 */
    gpio_set_level(M780RST_PIN_NUM, 1);
    vTaskDelay(550 / portTICK_PERIOD_MS);
    /* 拉高4G模块复位引脚 */
    gpio_set_level(M780RST_PIN_NUM, 0);
    vTaskDelay(2000 / portTICK_PERIOD_MS);
    
    /* Detect the 4G/GPS module whether is turn on. */
    cmd_at_handle(resp);
    vTaskDelay(500 / portTICK_PERIOD_MS);

    /* Turn off the echo from the 4G/GPS module */
    if (cmd_ate0_handle(resp) != AT_RESP_OK) {
        goto M4G_PWRUP;
    }

    /* Read the ICCID of the SIM card */
    if (cmd_at_iccid_handle(resp) != AT_RESP_OK) {
        goto M4G_PWRUP;
    }

    /* Detect the 4G/GPS module whether attach to the network */
    if (cmd_at_cgatt_handle(resp) != AT_RESP_OK) {
        goto M4G_PWRUP;
    }

    vTaskDelay(500 / portTICK_PERIOD_MS);
    /* Set single TCP link (default) */
    if (cmd_at_cipmux_handle(resp) != AT_RESP_OK) {
        goto M4G_PWRUP;
    }

    vTaskDelay(500 / portTICK_PERIOD_MS);
    /* Set the TCP transmission to be transparent mode */
    if (cmd_at_cipmode_handle(resp) != AT_RESP_OK) {
        goto M4G_PWRUP;
    }

    vTaskDelay(500 / portTICK_PERIOD_MS);
    /* Set the APN(Access Point Name) / username / password */
    if (cmd_at_cstt_handle(resp) != AT_RESP_OK) {
        goto M4G_PWRUP;
    }

    vTaskDelay(500 / portTICK_PERIOD_MS);
    /* Active the wireless connect */
    if (cmd_at_ciicr_handle(resp) != AT_RESP_OK) {
        goto M4G_PWRUP;
    }

    vTaskDelay(500 / portTICK_PERIOD_MS);
    cmd_at_cifsr_handle(resp);         /* Query the IP Address */
    vTaskDelay(500 / portTICK_PERIOD_MS);
    at_exec_cmd(resp, "AT+CTZU=0"); /* TODO: 设置禁用自动时区更新 */
    vTaskDelay(500 / portTICK_PERIOD_MS);
    cmd_at_cgnspwr_handle(resp);       /* Open the GPS */
    vTaskDelay(500 / portTICK_PERIOD_MS);
    cmd_at_cgnsaid_handle(resp);       /* Open the AGPS */
}

/**
 * \brief 发送心跳报文
*/
void m4g_tx_msg_hrt(void)
{
    /* 发送心跳报文 */
    gwmcp_ptr = (struct gwm_cp *)tbuf;
    gwmcp_ptr->hdr = SWAP_16(0xABCD);
    gwmcp_ptr->len = SWAP_16(0x000A);
    gwmcp_ptr->pkg_nbr = 0x01;
    gwmcp_ptr->pkg_idx = 0x01;
    gwmcp_ptr->dev_sn = SWAP_16(para.dev_sn);
    gwmcp_ptr->dev_type = GWMCP_DEVTYP_GWM;
    gwmcp_ptr->func_code = GWMCP_FUNCODE_HEART;
    *((uint16_t *)(&tbuf[10])) = SWAP_16(0x0155);
    *((uint16_t *)(&tbuf[12])) = SWAP_16(0xFFDC);
    uart_write_bytes(UART_NUM_1, tbuf, 14);
}

/**
 * \brief 发送校时报文
*/
void m4g_tx_msg_chk(void)
{
    /* 发送校时报文 */
    gwmcp_ptr = (struct gwm_cp *)tbuf;
    gwmcp_ptr->hdr = SWAP_16(0xABCD);
    gwmcp_ptr->len = SWAP_16(0x000A);
    gwmcp_ptr->pkg_nbr = 0x01;
    gwmcp_ptr->pkg_idx = 0x01;
    gwmcp_ptr->dev_sn = SWAP_16(para.dev_sn);
    gwmcp_ptr->dev_type = GWMCP_DEVTYP_GWM;
    gwmcp_ptr->func_code = GWMCP_FUNCODE_CHKTIME;
    *((uint16_t *)(&tbuf[10])) = SWAP_16(0x0155);
    *((uint16_t *)(&tbuf[12])) = SWAP_16(0xFFDC);
    uart_write_bytes(UART_NUM_1, tbuf, 14);
}

/**
 * \brief 发送状态报文
*/
void m4g_tx_msg_sta(void)
{
    /* 发送状态报文 */
    gwmcp_ptr = (struct gwm_cp *)tbuf;
    gwmcp_ptr->hdr = SWAP_16(0xABCD);
    gwmcp_ptr->len = SWAP_16(0x004E);
    gwmcp_ptr->pkg_nbr = 0x01;
    gwmcp_ptr->pkg_idx = 0x01;
    gwmcp_ptr->dev_sn = SWAP_16(para.dev_sn);
    gwmcp_ptr->dev_type = GWMCP_DEVTYP_GWM;
    gwmcp_ptr->func_code = GWMCP_FUNCODE_STAT;
    gwmcp_ptr->longitude = dtu_gps.longitude;
    gwmcp_ptr->latitude = dtu_gps.latitude;
    gwmcp_ptr->phase = para.phase;
    gwmcp_ptr->batt_cap = calc_batt_cap();
    gwmcp_ptr->gnd_sta = GND_STA_NORMAL;
    gwmcp_ptr->pos_sta = POS_STA_NORMAL;
    gwmcp_ptr->distance = 0.0;
    gwmcp_ptr->irms = curr_rms_read();
    gwmcp_ptr->batt_volt = batt_volt_read();
    gwmcp_ptr->csq = dtu_gps.csq;
    gwmcp_ptr->secret_key = SWAP_32(para.secret_key);
    gwmcp_ptr->atmos = 0.0;
    gwmcp_ptr->temp = 0.0;
    gwmcp_ptr->acc = 0.0;
    gwmcp_ptr->work_mode = para.work_mode;
    gwmcp_ptr->start_time = BCD2BIN(para.upld_start_time); 
    gwmcp_ptr->stop_time = BCD2BIN(para.upld_stop_time);
    gwmcp_ptr->interval = SWAP_32(para.upld_intvl_set);
    gwmcp_ptr->batt_life = calc_batt_life();
    sent_cnt++;
    gwmcp_ptr->send_times = SWAP_16(sent_cnt);
    if (take_down > 0) {
        gwmcp_ptr->event_flag = SWAP_32(0x80000000);
        take_down = 0;
    } else {
        gwmcp_ptr->event_flag = 0;
    }
    strcpy((char *)gwmcp_ptr->empno, (char *)para.empno);
    gwmcp_ptr->crc = SWAP_16(0x0155);
    gwmcp_ptr->tail = SWAP_16(0xFFDC);
    
    uart_write_bytes(UART_NUM_1, tbuf, 82);
}

/**
 * \brief 4G模块控制发送线程
 */
void m4g_ctrl_tx_task(void *param)
{
    esp_err_t ret;
    uint8_t try_cnt = 0;
    EventBits_t m4g_st_bits;

    while (1) {
        m4g_st_bits = xEventGroupWaitBits(m4g_state_handle,  /* 事件标志组句柄 */
                                     M4G_ST_WAIT_BITS_ALL,/* 等待bit_set被设置 */
                                     pdFALSE,               /* 设置为pdTRUE表示退出前bit_set被清除 */
                                     pdFALSE,            /* 设置为pdTRUE表示等待bit_set都被设置 */
                                     100);                  /* 等待延迟时间1S */

        if (m4g_st_bits & M4G_ST_SET_PWROFF) {
            /* 关闭4G模块电源操作 */
            m4g_pwr_off();
            xEventGroupClearBits(m4g_state_handle, M4G_ST_WAIT_BITS_ALL | M4G_ST_POWER);
        } else if (m4g_st_bits & M4G_ST_SET_PWRON) {
            /* 打开4G模块电源操作 */
            m4g_pwr_on();
            xEventGroupSetBits(m4g_state_handle, M4G_ST_POWER);
            m4g_reinit();
            xEventGroupClearBits(m4g_state_handle, M4G_ST_SET_PWRON);
            xEventGroupSetBits(m4g_state_handle, M4G_ST_ATEX | M4G_ST_SET_SOCK);
        } else if (m4g_st_bits & M4G_ST_ATEX) {
            /* 处于AT指令模式 */

            if (m4g_st_bits & M4G_ST_RD_CSQ) {
                /* 读取信号强度 */
                if (cmd_at_csq_handle(resp) == AT_RESP_OK) {
                    xEventGroupClearBits(m4g_state_handle, M4G_ST_RD_CSQ);
                }
            } else if (m4g_st_bits & M4G_ST_RD_GPS) {
                /* 读取GPS数据 */
                ret = cmd_at_cgnsinf_handle(resp);
                if (ret == AT_RESP_OK) {
                    xEventGroupClearBits(m4g_state_handle, M4G_ST_RD_GPS);
                } else if (++try_cnt > 10) {
                    xEventGroupClearBits(m4g_state_handle, M4G_ST_RD_GPS);
                    try_cnt = 0;
                    ESP_LOGI("m4g_ctrl_tx_task", "Tried to read gps infomation over 10 times");
                }
                vTaskDelay(1000 / portTICK_PERIOD_MS);
            } else if (m4g_st_bits & (M4G_ST_TX_MSG_HRT | M4G_ST_TX_MSG_CHK | M4G_ST_TX_MSG_STA)) {
                if (m4g_st_bits & M4G_ST_SET_SOCK) {
                    /* 建立TCP/IP连接 */
                    if (cmd_at_cipstart_handle(resp) == AT_RESP_OK) {
                        vTaskDelay(1000 / portTICK_PERIOD_MS);
                    } 
                } else if (m4g_st_bits & M4G_ST_ATEX) {
                    ret = cmd_ato_handle(resp);
                    if (ret == AT_RESP_CONNECT) {
                        xEventGroupClearBits(m4g_state_handle, M4G_ST_ATEX);
                    } else if (++try_cnt > 5) {
                        /* Reset the 4G module */
                        xEventGroupSetBits(m4g_state_handle, M4G_ST_SET_PWRON);
                        try_cnt = 0;
                    }
                }
            }
        } else if (!(m4g_st_bits & M4G_ST_ATEX)) {
            /* 处于透传模式 */
            if (m4g_st_bits & M4G_ST_TX_MSG_HRT) {
                /* 心跳数据发送 */
                m4g_tx_msg_hrt();
                vTaskDelay(1000 / portTICK_PERIOD_MS);
                if (++try_cnt > 3) {
                    /* Abort sending heartbeat message */
                    xEventGroupClearBits(m4g_state_handle, M4G_ST_TX_MSG_HRT);
                    try_cnt = 0;
                }
            } else if (m4g_st_bits & M4G_ST_TX_MSG_CHK) {
                /* 通用数据发送 */
                m4g_tx_msg_chk();
                vTaskDelay(1000 / portTICK_PERIOD_MS);
                if (++try_cnt > 5) {
                    /* Abort sending check time message */
                    xEventGroupClearBits(m4g_state_handle, M4G_ST_TX_MSG_CHK);
                    try_cnt = 0;
                }
            } else if (m4g_st_bits & M4G_ST_TX_MSG_STA) {
                /* 状态数据发送 */
                m4g_tx_msg_sta();
                vTaskDelay(1000 / portTICK_PERIOD_MS);
                if (++try_cnt > 20) {
                    xEventGroupClearBits(m4g_state_handle, M4G_ST_TX_MSG_STA);
                    xEventGroupSetBits(m4g_state_handle, M4G_ST_SET_PWRON);
                    try_cnt = 0;
                }
            } else if (m4g_st_bits & (M4G_ST_RD_CSQ | M4G_ST_RD_GPS | M4G_ST_SET_SOCK)) {
                /* Enter AT commond mode */
                if (cmd_enter_at_handle(resp) == AT_RESP_OK) {
                    xEventGroupSetBits(m4g_state_handle, M4G_ST_ATEX);
                } else if (++try_cnt > 5) {
                    try_cnt = 0;
                    xEventGroupSetBits(m4g_state_handle, M4G_ST_SET_PWRON);
                }
            }
        }
    }
}
