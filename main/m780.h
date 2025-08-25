/**
 * Copyright (c) 2010-2024, Hangzhou Puan technology co.,LTD.
 *
 * \file m780.h
 * 
 * Change Logs:
 * Date           Author       Notes
 * 2024-11-5      Caolei    first version
 */
#pragma once

#include "freertos/idf_additions.h"
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_types.h"
#include "esp_event.h"
#include "esp_err.h"
#include "driver/uart.h"

#define TIME_ZONE (+8)      /* Beijing Time */
#define YEAR_BASE (2000)    /* date in GPS starts from 2000 */

/* Redefine the uart interface pins */
#define TXD1_PIN GPIO_NUM_5
#define RXD1_PIN GPIO_NUM_4

/* Define the maximum len of AT CMD */
#define AT_CMD_MAX_LEN  256

#define AT_RESP_END_OK          "OK"
#define AT_RESP_END_CONNECT     "CONNECT"
#define AT_RESP_END_NOCARRIER   "NO CARRIER"
#define AT_RESP_END_ERROR       "ERROR"
#define AT_END_CR_LF            "\r\n"

/* RT-Thread error code definitions */
#define RT_EOK                      0               /**< There is no error */
#define RT_ERROR                    1               /**< A generic error happens */
#define RT_ETIMEOUT                 2               /**< Timed out */
#define RT_EFULL                    3               /**< The resource is full */
#define RT_EEMPTY                   4               /**< The resource is empty */
#define RT_ENOMEM                   5               /**< No memory */
#define RT_ENOSYS                   6               /**< No system */
#define RT_EBUSY                    7               /**< Busy */
#define RT_EIO                      8               /**< IO error */
#define RT_EINTR                    9               /**< Interrupted system call */
#define RT_EINVAL                   10              /**< Invalid argument */

#define M4G_COMM_MODE_SERIANET      0               /* 透传模式 */
#define M4G_COMM_MODE_AT_REQ        1               /* AT指令请求模式 */
#define M4G_COMM_MODE_AT            2               /* AT指令模式 */
#define M4G_COMM_MODE_SERIANET_REQ  3               /* 透传请求模式 */
     
#define M4G_LINK_STA_INT            0               /* 与服务器未连接 */
#define M4G_LINK_STA_CNT_CHK        1               /* 与服务器连接查询 */
#define M4G_LINK_STA_CNT            2               /* 与服务器已连接 */

/**
 * @brief GPS fix status
 */
typedef enum {
    GPS_FIX_FAILED,     /* Fixed position failed  */
    GPS_FIX_SUCCESS,    /* Fixed position success */ 
} gps_fix_status_t;

/**
 * @brief GPS fix mode
 */
typedef enum {
    GPS_MODE_INVALID,    /* Not fixed */
    GPS_MODE_2D,         /* 2D GPS */ 
    GPS_MODE_3D,         /* 3D GPS */
} gps_fix_mode_t;

/**
 * @brief GPS satellite information
 */
typedef struct {
    uint8_t num;         /* Satellite number */
    uint8_t elevation;   /* Elevation in degrees */
    uint8_t azimuth;     /* Azimuth in degrees */
    uint8_t snr;         /* Signal-to-noise ratio in dB */
} gps_satellite_t;

/**
 * @brief GPS time
 */
typedef struct {
    uint8_t hour;      /* Hour (0-23) */
    uint8_t minute;    /* Minute (0-59) */
    uint8_t second;    /* Second (0-59) */
    uint8_t month;     /* Month (1-12) */
    uint8_t day;       /* Day (1-31) */
    uint16_t year;     /* Year (2000-2100) */
    uint16_t thousand; /* thousand */
} gps_time_t;

/**
 * \brief DTU数据
 */
typedef struct {
    uint8_t gps_fix;
    gps_time_t time;        /* GPS时间 */
    float latitude;         /* 纬度 */
    float longitude;        /* 经度 */
    float latitude_abs;     /* 纬度 */
    float longitude_abs;    /* 经度 */
    float dist; 
    float altitude;         /* 高度 */
    uint8_t satellites;     /* 星数 */
    uint8_t csq;            /* 信号强度 */
#define DTU_STA_INITIAL 0   /* IP INITIAL */
#define DTU_STA_START   1   /* IP START */
#define DTU_STA_CONFIG  2   /* IP STOP */
#define DTU_STA_GPRSACT 3   /* IP GPRSACT */
#define DTU_STA_STATUS  4   /* IP STATUS */
#define DTU_STA_CONNECTING 5/* TCP/UDP CONNECTING / SERVER LISTENING */
#define DTU_STA_CONNECTED  6/* CONNECT OK */
#define DTU_STA_CLOSING 7   /* TCP/UDP CLOSING */
#define DTU_STA_CLOSED  8   /* TCP/UDP CLOSING */
#define DTU_STA_DEACT   9   /* PDP DEACT */
    uint8_t state;          /* 状态机 */
} dtu_gps_t;

typedef enum {
    AT_STATUS_UNINITIALIZED = 0,
    AT_STATUS_INITIALIZED,
    AT_STATUS_CLI,
} at_status_t;

typedef enum {
    AT_RESP_CONNECT = 1,    /* AT response end is CONNECT */
    AT_RESP_OK = 0,         /* AT response end is OK */  
    AT_RESP_ERROR = -1,     /* AT response end is error */
    AT_RESP_TIMEOUT = -2,   /* AT response is timeout */
    AT_RESP_BUFF_FULL = -3, /* AT response buffer is full */
    AT_RESP_EXEC_FAIL = -4, /* AT response is exec failure */
} at_resp_status_t;

struct at_response {
    char *buf;              /* Response buffer */
    uint16_t buf_size;      /* The maximum response buffer size, it set by 'at_create_resp()' function */
    uint16_t buf_len;       /* The length of current response buffer */
    uint16_t line_num;      /* The number of settings response lines, it set by 'at_create_resp()' function 
                             * == 0: the response data will auto return when received 'OK' or 'ERROR' 
                             * != 0: the response data will return when received setting lines number data */
    uint16_t line_counts;   /* The count of received response lines */
    uint32_t timeout;       /* The timeout of the response */
};
typedef struct at_response *at_response_t;

struct m780_at;

/* URC(Unsolicited Result Code) object, such as: 'RING', 'READY' request by AT server */
struct at_urc {
    const char *cmd_prefix;
    const char *cmd_suffix;
    void (*func)(struct m780_at *client, const char *data, uint16_t size);
};
typedef struct at_urc *at_urc_t;

struct at_urc_table {
    size_t urc_size;
    const struct at_urc *urc;
};
typedef struct at_urc_table *at_urc_table_t;

/**
 * @brief M780 Parser library runtime structure
 */
struct m780_at {
    at_status_t status;
    char end_sign;

    char *send_buf;
    uint16_t send_bufsz;                    /* The maximum supported send cmd length */
    uint16_t last_cmd_len;                  /* The length of the last cmd */

    uint8_t *recv_line_buf;                 /* the current received one line data buffer */
    uint16_t recv_line_len;                 /* The length of the currently received one line data */
    uint16_t recv_bufsz;                    /* The maximum supported receive data length */
    SemaphoreHandle_t rx_notice;
    SemaphoreHandle_t lock;

    at_response_t resp;
    SemaphoreHandle_t resp_notice;
    at_resp_status_t resp_status;

    struct at_urc_table *urc_table;
    uint16_t urc_table_size;
    const struct at_urc *urc;

    uart_port_t uart_port;                  /* Uart port number */
    QueueHandle_t event_queue;              /* UART event queue handle */

    TaskHandle_t tsk_hdl;                   /* M780 Parser task handle */
    // esp_event_loop_handle_t event_loop_hdl; /* Event loop handle */

    gps_time_t tim;
};
typedef struct m780_at m780_at_t;

/* 接地线(ground wire monitor communication protocol)通信协议格式 */
struct gwm_cp {
    uint16_t hdr;                               /* 数据帧头 2字节, 固定为 0xAB 0xCD */
    uint16_t len;                               /* 数据长度 2字节, 表示从“数据长度”字节位置后的第一个字节开始直到数据帧尾的长度 */
    uint8_t pkg_nbr;                            /* 总包数 */
    uint8_t pkg_idx;                            /* 包序号 */
    uint16_t dev_sn;                            /* 设备号 */
#define GWMCP_DEVTYP_MP         0x01            /* 气象设备 */
#define GWMCP_DEVTYP_DM         0x02            /* 测距设备 */
#define GWMCP_DEVTYP_GWM        0x03            /* 接地线设备 */
    uint8_t dev_type;                           /* 设备类型 */
#define GWMCP_FUNCODE_HEART     0x31            /* 心跳报文 */
#define GWMCP_FUNCODE_STAT      0x38            /* 状态报文 */
#define GWMCP_FUNCODE_CHKTIME   0x39            /* 校时报文 */
    uint8_t func_code;                          /* 功能码 */
    float longitude;                            /* 经度 */
    float latitude;                             /* 纬度 */
#define PHASE_A                 0x01
#define PHASE_B                 0x02
#define PHASE_C                 0x03    
    uint8_t phase;                              /* 相位 */
    uint8_t batt_cap;                           /* 电池容量 */
#define GND_STA_NORMAL          0x00
#define GND_STA_CRITICAL        0x01
#define GND_STA_EXCEPTION       0x02
    uint8_t gnd_sta;                            /* 接地状态 */
#define POS_STA_NORMAL          0x00
#define POS_STA_EXCEPTION       0x01
    uint8_t pos_sta;                            /* 位置状态 */
    float distance;                             /* 与设定位置距离 */
    float irms;                                 /* 电流有效值 */
    float batt_volt;                            /* 电池电压 */
    uint8_t csq;                                /* 信号强度 */
    uint32_t secret_key;                        /* 密钥 */
    float atmos;                                /* 大气压 */
    float temp;                                 /* 温度 */
    float acc;                                  /* 加速度 */
#define WORK_MODE_ALARM     0
#define WORK_MODE_INTERVAL  1
    uint8_t work_mode;                          /* 工作模式 */
    uint8_t start_time;                         /* 起始时间 */
    uint8_t stop_time;                          /* 结束时间 */
    uint32_t interval;                          /* 间隔时间 */
    float batt_life;                            /* 续航时间 */
    uint8_t empno[7];                           /* 员工工号 */
    uint16_t send_times;                        /* 发送次数 */
    uint32_t event_flag;                        /* 事件标志 */
    uint8_t resv[3];                            /* 保留 */
    uint16_t crc;                               /* CRC校验 */
    uint16_t tail;                              /* 2字节, 固定为 0xFF 0xDC */
} __attribute__((packed));

/* 4G模块的状态管理 */
#define M4G_ST_SET_PWROFF   BIT0
#define M4G_ST_SET_PWRON    BIT1
#define M4G_ST_POWER        BIT2
#define M4G_ST_SET_SOCK     BIT3
#define M4G_ST_ATEX         BIT4    /* 0 exit at, 1 enter at */
#define M4G_ST_RD_CSQ       BIT5
#define M4G_ST_RD_GPS       BIT6
#define M4G_ST_SET_ENAT     BIT7
#define M4G_ST_TX_MSG_HRT   BIT8
#define M4G_ST_TX_MSG_CHK   BIT9
#define M4G_ST_TX_MSG_STA   BIT10

#define M4G_ST_WAIT_BITS_ALL (M4G_ST_SET_PWROFF | M4G_ST_SET_PWRON | M4G_ST_RD_CSQ | M4G_ST_RD_GPS \
                            | M4G_ST_TX_MSG_HRT | M4G_ST_TX_MSG_CHK | M4G_ST_TX_MSG_STA)

#define M4G_ST_BITS_ALL     (M4G_ST_SET_PWROFF | M4G_ST_SET_PWRON | M4G_ST_POWER | M4G_ST_SET_SOCK \
                           | M4G_ST_ATEX | M4G_ST_RD_CSQ | M4G_ST_RD_GPS | M4G_ST_SET_ENAT \
                           | M4G_ST_TX_MSG_HRT | M4G_ST_TX_MSG_CHK | M4G_ST_TX_MSG_STA)


extern dtu_gps_t dtu_gps;
extern m780_at_t *m780_at;
extern at_response_t resp;
extern uint8_t take_down;       /* 拆机状态 */
extern EventGroupHandle_t m4g_state_handle;

const char *at_resp_get_line(at_response_t resp, int resp_line);
m780_at_t *m780_parser_init(int recv_bufsz, int send_bufsz, int recv_queue_size);
at_response_t at_create_resp(uint16_t buf_size, uint16_t line_num, uint32_t timeout);
int at_obj_exec_cmd(m780_at_t *m780_at, at_response_t resp, const char *cmd_expr, ...);
int at_client_obj_send(m780_at_t *m780_at, char *buf, int size);
int at_resp_parse_line_args(at_response_t resp, int resp_line, const char *resp_expr, ...);

/* ========================== single AT client function ============================ */
/**
 * NOTE: These functions can be used directly when there is only one AT client.
 * If there are multiple AT Client in the program, these functions can operate on the first initialized AT client.
 */
#define at_exec_cmd(resp, ...)                   at_obj_exec_cmd(m780_at, resp, __VA_ARGS__)
#define at_client_wait_connect(timeout)          at_client_obj_wait_connect(m780_at, timeout)
#define at_client_send(buf, size)                at_client_obj_send(m780_at, buf, size)
#define at_client_recv(buf, size, timeout)       at_client_obj_recv(m780_at, buf, size, timeout)
#define at_set_end_sign(ch)                      at_obj_set_end_sign(m780_at, ch)
#define at_set_urc_table(urc_table, table_sz)    at_obj_set_urc_table(m780_at, urc_table, table_sz)


/* ========================== AT command handler ============================ */
esp_err_t cmd_at_handle(at_response_t resp);
esp_err_t cmd_ate0_handle(at_response_t resp);
esp_err_t cmd_at_iccid_handle(at_response_t resp);
esp_err_t cmd_at_cgatt_handle(at_response_t resp);
esp_err_t cmd_at_cipmux_handle(at_response_t resp);
esp_err_t cmd_at_cipmode_handle(at_response_t resp);
esp_err_t cmd_at_cstt_handle(at_response_t resp);
esp_err_t cmd_at_ciicr_handle(at_response_t resp);
esp_err_t cmd_at_cifsr_handle(at_response_t resp);
esp_err_t cmd_at_cgnspwr_handle(at_response_t resp);
esp_err_t cmd_at_cgnsaid_handle(at_response_t resp);
esp_err_t cmd_at_cipstart_handle(at_response_t resp);
esp_err_t cmd_enter_at_handle(at_response_t resp);
esp_err_t cmd_ato_handle(at_response_t resp);
esp_err_t cmd_at_cgnsinf_handle(at_response_t resp);
esp_err_t cmd_at_csq_handle(at_response_t resp);

void m4g_reinit(void);
void m4g_tx_msg_hrt(void);
void m4g_tx_msg_chk(void);
void m4g_tx_msg_sta(void);

void m4g_insert_msg_in_pd (uint8_t msg_flag);
void m4g_pwroff_req(uint8_t force_flag);

void m4g_ctrl_tx_task(void *param);

#ifdef __cplusplus
}
#endif
