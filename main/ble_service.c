/*
 * SPDX-FileCopyrightText: 2021-2023 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

/****************************************************************************
*
* This demo showcases creating a GATT database using a predefined attribute table.
* It acts as a GATT server and can send adv data, be connected by client.
* Run the gatt_client demo, the client demo will automatically connect to the gatt_server_service_table demo.
* Client demo will enable GATT server's notify after connection. The two devices will then exchange
* data.
*
****************************************************************************/


#include "esp_bt_defs.h"
#include "esp_gatt_defs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_bt.h"

#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#include "ble_service.h"
#include "esp_gatt_common_api.h"

#include "esp_ota_ops.h"

#include "para_handle.h"
#include "ad7685.h"
#include "m780.h"

#define BLE_TAG "BLE"

#define PROFILE_NUM                 1
#define PROFILE_APP_IDX             0
#define ESP_APP_ID                  0x55
// #define SAMPLE_DEVICE_NAME          "GWIRE"
#define SVC_INST_ID                 0

/* The max length of characteristic value. When the GATT client performs a write or prepare write operation,
 * the data length must be less than GATTS_DEMO_CHAR_VAL_LEN_MAX.
 */
#define GATTS_DEMO_CHAR_VAL_LEN_MAX 500
#define PREPARE_BUF_MAX_SIZE        1024
#define CHAR_DECLARATION_SIZE       (sizeof(uint8_t))

#define ADV_CONFIG_FLAG             (1 << 0)
#define SCAN_RSP_CONFIG_FLAG        (1 << 1)

static uint8_t adv_config_done       = 0;

/* The handle table of attibute */
uint16_t mesh_conf_handle_table[MESH_IDX_NB];

typedef struct {
    uint8_t *prepare_buf;
    int     prepare_len;
} prepare_type_env_t;

static prepare_type_env_t prepare_write_env;

// #define CONFIG_SET_RAW_ADV_DATA
#ifdef CONFIG_SET_RAW_ADV_DATA
static uint8_t raw_adv_data[23] = {
        /* flags */
        0x02, 0x01, 0x06,
        /* tx power*/
        0x02, 0x0a, 0xeb,
        /* service uuid */
        0x03, 0x03, 0xFF, 0x00,
        /* device name */
        0x06, 0x09, 'G', 'W', 'I', 'R', 'E'
};
static uint8_t raw_scan_rsp_data[23] = {
        /* flags */
        0x02, 0x01, 0x06,
        /* tx power */
        0x02, 0x0a, 0xeb,
        /* service uuid */
        0x03, 0x03, 0xFF,0x00
};

#else
static uint8_t service_uuid[16] = {
    /* LSB <--------------------------------------------------------------------------------> MSB */
    //first uuid, 16bit, [12],[13] is the value
    0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00, 0xFF, 0x00, 0x00, 0x00,
};

/* The length of adv data must be less than 31 bytes */
static esp_ble_adv_data_t adv_data = {
    .set_scan_rsp        = false,
    .include_name        = true,
    .include_txpower     = true,
    .min_interval        = 0x0006, //slave connection min interval, Time = min_interval * 1.25 msec
    .max_interval        = 0x0010, //slave connection max interval, Time = max_interval * 1.25 msec
    .appearance          = 0x00,
    .manufacturer_len    = 0,    //TEST_MANUFACTURER_DATA_LEN,
    .p_manufacturer_data = NULL, //test_manufacturer,
    .service_data_len    = 0,
    .p_service_data      = NULL,
    .service_uuid_len    = sizeof(service_uuid),
    .p_service_uuid      = service_uuid,
    .flag = (ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT),
};

// scan response data
static esp_ble_adv_data_t scan_rsp_data = {
    .set_scan_rsp        = true,
    .include_name        = true,
    .include_txpower     = true,
    .min_interval        = 0x0006,
    .max_interval        = 0x0010,
    .appearance          = 0x00,
    .manufacturer_len    = 0, //TEST_MANUFACTURER_DATA_LEN,
    .p_manufacturer_data = NULL, //&test_manufacturer[0],
    .service_data_len    = 0,
    .p_service_data      = NULL,
    .service_uuid_len    = sizeof(service_uuid),
    .p_service_uuid      = service_uuid,
    .flag = (ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT),
};
#endif /* CONFIG_SET_RAW_ADV_DATA */

static esp_ble_adv_params_t adv_params = {
    .adv_int_min         = 0x20,
    .adv_int_max         = 0x40,
    .adv_type            = ADV_TYPE_IND,
    .own_addr_type       = BLE_ADDR_TYPE_PUBLIC,
    .channel_map         = ADV_CHNL_ALL,
    .adv_filter_policy   = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

struct gatts_profile_inst {
    esp_gatts_cb_t gatts_cb;
    uint16_t gatts_if;
    uint16_t app_id;
    uint16_t conn_id;
    uint16_t service_handle;
    esp_gatt_srvc_id_t service_id;
    uint16_t char_handle;
    esp_bt_uuid_t char_uuid;
    esp_gatt_perm_t perm;
    esp_gatt_char_prop_t property;
    uint16_t descr_handle;
    esp_bt_uuid_t descr_uuid;
};

static void gatts_profile_event_handler(esp_gatts_cb_event_t event,
			        esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param);

/* One gatt-based profile one app_id and one gatts_if, this array will store the gatts_if returned by ESP_GATTS_REG_EVT */
static struct gatts_profile_inst heart_rate_profile_tab[PROFILE_NUM] = {
    [PROFILE_APP_IDX] = {
        .gatts_cb = gatts_profile_event_handler,
        .gatts_if = ESP_GATT_IF_NONE,       /* Not get the gatt_if, so initial is ESP_GATT_IF_NONE */
    },
};

/* Service */
// static const uint16_t GATTS_SERVICE_UUID_EP_CFG    = 0x1827;    /* Endpoint configure */
static const uint16_t GATTS_CHAR_UUID_WORKMODE     = 0x2B21;    /* Work mode */
static const uint16_t GATTS_CHAR_UUID_IPADDR       = 0x2B22;    /* IP Address */
static const uint16_t GATTS_CHAR_UUID_ALARM        = 0x2B23;    /* Alarm */
static const uint16_t GATTS_CHAR_UUID_CURRENT      = 0x2B24;    /* Current */
static const uint16_t GATTS_CHAR_UUID_GNSS         = 0x2B25;    /* GNSS */
static const uint16_t GATTS_CHAR_UUID_ALARM_HYST   = 0x2B26;    /* Alarm hysteresis */
static const uint16_t GATTS_CHAR_UUID_CURR_CALI    = 0x2B27;    /* Current calibration */
static const uint16_t GATTS_CHAR_UUID_OTA          = 0x2B28;    /* OTA */
static const uint16_t GATTS_CHAR_UUID_ROLE_MODE    = 0x2A4E;    /* Role mode */
static const uint16_t GATTS_CHAR_UUID_BLE_NAME     = 0x2A00;    /* BLE name */
/*
 * Type: com.silabs.service.ota
 * UUID: 1D14D6EE-FD63-4FA1-BFA4-8F47B42119F0
 */
static uint8_t ota_service_uuid[16] = {
    /* LSB <--------------------------------------------------------------------------------> MSB */
    // first uuid, 16bit, [12],[13] is the value
    0xf0, 0x19, 0x21, 0xb4, 0x47, 0x8f, 0xa4, 0xbf, 0xa1, 0x4f, 0x63, 0xfd, 0xee, 0xd6, 0x14, 0x1d,
};

/*
 * Type: com.silabs.characteristic.ota_control
 * UUID: F7BF3564-FB6D-4E53-88A4-5E37E0326063
 * Silicon Labs OTA Control.
 * Property requirements: 
 *     Notify - Excluded
 *     Read - Excluded
 *     Write Without Response - Excluded
 *     Write - Mandatory
 *     Reliable write - Excluded
 *     Indicate - Excluded
 */
static uint8_t char_ota_control_uuid[16] = {
    /* LSB <--------------------------------------------------------------------------------> MSB */
    // first uuid, 16bit, [12],[13] is the value
    0x63, 0x60, 0x32, 0xe0, 0x37, 0x5e, 0xa4, 0x88, 0x53, 0x4e, 0x6d, 0xfb, 0x64, 0x35, 0xbf, 0xf7,
};

/*
 * Type: com.silabs.characteristic.ota_data
 * UUID: 984227F3-34FC-4045-A5D0-2C581F81A153
 * Silicon Labs OTA Data.
 * Property requirements: 
 *     Notify - Excluded
 *     Read - Excluded
 *     Write Without Response - Mandatory
 *     Write - Mandatory
 *     Reliable write - Excluded
 *     Indicate - Excluded
 */
static uint8_t char_ota_data_uuid[16] = {
    /* LSB <--------------------------------------------------------------------------------> MSB */
    //first uuid, 16bit, [12],[13] is the value
    0x53, 0xa1, 0x81, 0x1f, 0x58, 0x2c, 0xd0, 0xa5, 0x45, 0x40, 0xfc, 0x34, 0xf3, 0x27, 0x42, 0x98,
};

static const uint16_t primary_service_uuid         = ESP_GATT_UUID_PRI_SERVICE;
static const uint16_t character_declaration_uuid   = ESP_GATT_UUID_CHAR_DECLARE;
static const uint16_t character_client_config_uuid = ESP_GATT_UUID_CHAR_CLIENT_CONFIG;
static const uint8_t char_prop_read                =  ESP_GATT_CHAR_PROP_BIT_READ;
static const uint8_t char_prop_write               = ESP_GATT_CHAR_PROP_BIT_WRITE;
// static const uint8_t char_prop_read_write_notify   = ESP_GATT_CHAR_PROP_BIT_WRITE | ESP_GATT_CHAR_PROP_BIT_READ | ESP_GATT_CHAR_PROP_BIT_NOTIFY;
static const uint8_t char_prop_read_write          = ESP_GATT_CHAR_PROP_BIT_READ | ESP_GATT_CHAR_PROP_BIT_WRITE;
static const uint8_t char_prop_write_writenorsp    = ESP_GATT_CHAR_PROP_BIT_WRITE | ESP_GATT_CHAR_PROP_BIT_WRITE_NR;
// static const uint8_t heart_measurement_ccc[2]      = {0x00, 0x00};
static const uint8_t char_value[4]                 = {0x11, 0x22, 0x33, 0x44};

static struct workmode_s g_workmode = {
    .work_mode = WORK_MODE_INTERVAL, .upld_start_time = 0x07, .upld_stop_time = 0x19, 
    .alarm[0] = {0x07, 0x10, 0x01},
    .alarm[1] = {0x10, 0x20, 0x01},
    .alarm[2] = {0x13, 0x30, 0x01},
    .alarm[3] = {0x16, 0x40, 0x01},
    .alarm[4] = {0x19, 0x50, 0x01},
    .upld_intvl_set = 0x00000014,
};
static const uint8_t client_cfg_workmode[2] = {0x00, 0x00};

static struct ip_port_s g_ipport = {
    {"111.231.156.108"},
    {"5000"},
};

/* Full Database Description - Used to add attributes into the database */
static const esp_gatts_attr_db_t gatt_db[MESH_IDX_NB] = {
    /* Service Declaration */
    // [IDX_SVC]           = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&primary_service_uuid, ESP_GATT_PERM_READ,
    //   sizeof(uint16_t), sizeof(GATTS_SERVICE_UUID_EP_CFG), (uint8_t *)&GATTS_SERVICE_UUID_EP_CFG}
    // },
    /* Service Declaration */
    [IDX_SVC]           = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&primary_service_uuid, ESP_GATT_PERM_READ,
      sizeof(ota_service_uuid), sizeof(ota_service_uuid), (uint8_t *)ota_service_uuid}
    },

    /* Characteristic Declaration: Device work mode */
    [IDX_CHAR_WORKMODE] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_declaration_uuid, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
      CHAR_DECLARATION_SIZE, CHAR_DECLARATION_SIZE, (uint8_t *)&char_prop_read_write}
    },
    /* Characteristic Value: Device work mode */
    [IDX_CHAR_VAL_WORKMODE] = {{ESP_GATT_RSP_BY_APP}, {ESP_UUID_LEN_16, (uint8_t *)&GATTS_CHAR_UUID_WORKMODE, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
      GATTS_DEMO_CHAR_VAL_LEN_MAX, sizeof(g_workmode), (uint8_t *)&g_workmode}
    },
    /* Client Characteristic Configuration Descriptor: Device work mode */
    [IDX_CHAR_CFG_WORKMODE]  = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_client_config_uuid, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
      sizeof(uint16_t), sizeof(client_cfg_workmode), (uint8_t *)client_cfg_workmode}
    },

    /* Characteristic Declaration: IP address and port */
    [IDX_CHAR_IPADDR] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_declaration_uuid, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
      CHAR_DECLARATION_SIZE, CHAR_DECLARATION_SIZE, (uint8_t *)&char_prop_read_write}
    },
    /* Characteristic Value: IP address and port */
    [IDX_CHAR_VAL_IPADDR] = {{ESP_GATT_RSP_BY_APP}, {ESP_UUID_LEN_16, (uint8_t *)&GATTS_CHAR_UUID_IPADDR, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
      GATTS_DEMO_CHAR_VAL_LEN_MAX, sizeof(g_workmode), (uint8_t *)&g_workmode}
    },
    /* Client Characteristic Configuration Descriptor: IP address and port */
    [IDX_CHAR_CFG_IPADDR]  = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_client_config_uuid, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
      sizeof(uint16_t), sizeof(client_cfg_workmode), (uint8_t *)client_cfg_workmode}
    },

    /* Characteristic Declaration: Alarm event infomation */
    [IDX_CHAR_ALARM] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_declaration_uuid, ESP_GATT_PERM_READ,
      CHAR_DECLARATION_SIZE, CHAR_DECLARATION_SIZE, (uint8_t *)&char_prop_read}
    },
    /* Characteristic Value: Alarm event infomation */
    [IDX_CHAR_VAL_ALARM] = {{ESP_GATT_RSP_BY_APP}, {ESP_UUID_LEN_16, (uint8_t *)&GATTS_CHAR_UUID_ALARM, ESP_GATT_PERM_READ,
      GATTS_DEMO_CHAR_VAL_LEN_MAX, sizeof(g_workmode), (uint8_t *)&g_workmode}
    },
    /* Client Characteristic Configuration Descriptor: Alarm event infomation */
    [IDX_CHAR_CFG_ALARM]  = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_client_config_uuid, ESP_GATT_PERM_READ,
      sizeof(uint16_t), sizeof(client_cfg_workmode), (uint8_t *)client_cfg_workmode}
    },

    /* Characteristic Declaration: Current value infomation */
    [IDX_CHAR_CURRENT] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_declaration_uuid, ESP_GATT_PERM_READ,
      CHAR_DECLARATION_SIZE, CHAR_DECLARATION_SIZE, (uint8_t *)&char_prop_read}
    },
    /* Characteristic Value: Current value infomation */
    [IDX_CHAR_VAL_CURRENT] = {{ESP_GATT_RSP_BY_APP}, {ESP_UUID_LEN_16, (uint8_t *)&GATTS_CHAR_UUID_CURRENT, ESP_GATT_PERM_READ,
      GATTS_DEMO_CHAR_VAL_LEN_MAX, sizeof(g_workmode), (uint8_t *)&g_workmode}
    },
    /* Client Characteristic Configuration Descriptor: Current value infomation */
    [IDX_CHAR_CFG_CURRENT]  = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_client_config_uuid, ESP_GATT_PERM_READ,
      sizeof(uint16_t), sizeof(client_cfg_workmode), (uint8_t *)client_cfg_workmode}
    },

    /* Characteristic Declaration: GNSS data infomation */
    [IDX_CHAR_GNSS] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_declaration_uuid, ESP_GATT_PERM_READ,
      CHAR_DECLARATION_SIZE, CHAR_DECLARATION_SIZE, (uint8_t *)&char_prop_read}
    },
    /* Characteristic Value: GNSS data infomation */
    [IDX_CHAR_VAL_GNSS] = {{ESP_GATT_RSP_BY_APP}, {ESP_UUID_LEN_16, (uint8_t *)&GATTS_CHAR_UUID_GNSS, ESP_GATT_PERM_READ,
      GATTS_DEMO_CHAR_VAL_LEN_MAX, sizeof(g_workmode), (uint8_t *)&g_workmode}
    },
    /* Client Characteristic Configuration Descriptor: GNSS data infomation */
    [IDX_CHAR_CFG_GNSS]  = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_client_config_uuid, ESP_GATT_PERM_READ,
      sizeof(uint16_t), sizeof(client_cfg_workmode), (uint8_t *)client_cfg_workmode}
    },

    /* Characteristic Declaration: Alarm hysteresis threshold */
    [IDX_CHAR_ALARM_HYST] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_declaration_uuid, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
      CHAR_DECLARATION_SIZE, CHAR_DECLARATION_SIZE, (uint8_t *)&char_prop_read_write}
    },
    /* Characteristic Value: Alarm hysteresis threshold */
    [IDX_CHAR_VAL_ALARM_HYST] = {{ESP_GATT_RSP_BY_APP}, {ESP_UUID_LEN_16, (uint8_t *)&GATTS_CHAR_UUID_ALARM_HYST, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
      GATTS_DEMO_CHAR_VAL_LEN_MAX, sizeof(g_workmode), (uint8_t *)&g_workmode}
    },
    /* Client Characteristic Configuration Descriptor: Alarm hysteresis threshold */
    [IDX_CHAR_CFG_ALARM_HYST]  = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_client_config_uuid, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
      sizeof(uint16_t), sizeof(client_cfg_workmode), (uint8_t *)client_cfg_workmode}
    },

    /* Characteristic Declaration: Current calibration */
    [IDX_CHAR_CURR_CALI] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_declaration_uuid, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
      CHAR_DECLARATION_SIZE, CHAR_DECLARATION_SIZE, (uint8_t *)&char_prop_read_write}
    },
    /* Characteristic Value: Current calibration */
    [IDX_CHAR_VAL_CURR_CALI] = {{ESP_GATT_RSP_BY_APP}, {ESP_UUID_LEN_16, (uint8_t *)&GATTS_CHAR_UUID_CURR_CALI, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
      GATTS_DEMO_CHAR_VAL_LEN_MAX, sizeof(g_workmode), (uint8_t *)&g_workmode}
    },
    /* Client Characteristic Configuration Descriptor: Current calibration */
    [IDX_CHAR_CFG_CURR_CALI]  = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_client_config_uuid, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
      sizeof(uint16_t), sizeof(client_cfg_workmode), (uint8_t *)client_cfg_workmode}
    },

    /* Characteristic Declaration: OTA */
    [IDX_CHAR_OTA] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_declaration_uuid, ESP_GATT_PERM_WRITE,
      CHAR_DECLARATION_SIZE, CHAR_DECLARATION_SIZE, (uint8_t *)&char_prop_write}
    },
    /* Characteristic Value: OTA */
    [IDX_CHAR_VAL_OTA] = {{ESP_GATT_RSP_BY_APP}, {ESP_UUID_LEN_16, (uint8_t *)&GATTS_CHAR_UUID_OTA, ESP_GATT_PERM_WRITE,
      GATTS_DEMO_CHAR_VAL_LEN_MAX, sizeof(g_workmode), (uint8_t *)&g_workmode}
    },
    /* Client Characteristic Configuration Descriptor: OTA */
    [IDX_CHAR_CFG_OTA]  = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_client_config_uuid, ESP_GATT_PERM_WRITE,
      sizeof(uint16_t), sizeof(client_cfg_workmode), (uint8_t *)client_cfg_workmode}
    },

    /* Characteristic Declaration: Role mode */
    [IDX_CHAR_ROLE_MODE] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_declaration_uuid, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
      CHAR_DECLARATION_SIZE, CHAR_DECLARATION_SIZE, (uint8_t *)&char_prop_read_write}
    },
    /* Characteristic Value: Role mode */
    [IDX_CHAR_VAL_ROLE_MODE] = {{ESP_GATT_RSP_BY_APP}, {ESP_UUID_LEN_16, (uint8_t *)&GATTS_CHAR_UUID_ROLE_MODE, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
      GATTS_DEMO_CHAR_VAL_LEN_MAX, sizeof(g_workmode), (uint8_t *)&g_workmode}
    },
    /* Client Characteristic Configuration Descriptor: Role mode */
    [IDX_CHAR_CFG_ROLE_MODE]  = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_client_config_uuid, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
      sizeof(uint16_t), sizeof(client_cfg_workmode), (uint8_t *)client_cfg_workmode}
    },

    /* Characteristic Declaration: BLE device name */
    [IDX_CHAR_BLE_NAME] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_declaration_uuid, ESP_GATT_PERM_WRITE,
      CHAR_DECLARATION_SIZE, CHAR_DECLARATION_SIZE, (uint8_t *)&char_prop_write}
    },
    /* Characteristic Value: BLE device name */
    [IDX_CHAR_VAL_BLE_NAME] = {{ESP_GATT_RSP_BY_APP}, {ESP_UUID_LEN_16, (uint8_t *)&GATTS_CHAR_UUID_BLE_NAME, ESP_GATT_PERM_WRITE,
      GATTS_DEMO_CHAR_VAL_LEN_MAX, sizeof(g_workmode), (uint8_t *)&g_workmode}
    },
    /* Client Characteristic Configuration Descriptor: BLE device name */
    [IDX_CHAR_CFG_BLE_NAME]  = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_client_config_uuid, ESP_GATT_PERM_WRITE,
      sizeof(uint16_t), sizeof(client_cfg_workmode), (uint8_t *)client_cfg_workmode}
    },

    /* Characteristic Declaration: BLE device name */
    [IDX_CHAR_OTA_CTRL] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_declaration_uuid, ESP_GATT_PERM_READ,
      CHAR_DECLARATION_SIZE, CHAR_DECLARATION_SIZE, (uint8_t *)&char_prop_write_writenorsp}
    },
    /* Characteristic Value: BLE device name */
    [IDX_CHAR_VAL_OTA_CTRL] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_128, char_ota_control_uuid, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
      GATTS_DEMO_CHAR_VAL_LEN_MAX, sizeof(char_value), (uint8_t *)char_value}
    },

    /* Characteristic Declaration: BLE device name */
    [IDX_CHAR_OTA_DATA] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_declaration_uuid, ESP_GATT_PERM_READ,
      CHAR_DECLARATION_SIZE, CHAR_DECLARATION_SIZE, (uint8_t *)&char_prop_write_writenorsp}
    },
    /* Characteristic Value: BLE device name */
    [IDX_CHAR_VAL_OTA_DATA] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_128, char_ota_data_uuid, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
      GATTS_DEMO_CHAR_VAL_LEN_MAX, sizeof(char_value), (uint8_t *)char_value}
    },
};

/* update handle : set by esp_ota_begin(), must be freed via esp_ota_end() */
esp_ota_handle_t update_handle = 0 ;
const esp_partition_t *update_partition = NULL;

static void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    switch (event) {
    #ifdef CONFIG_SET_RAW_ADV_DATA
        case ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT:
            adv_config_done &= (~ADV_CONFIG_FLAG);
            if (adv_config_done == 0){
                esp_ble_gap_start_advertising(&adv_params);
            }
            break;
        case ESP_GAP_BLE_SCAN_RSP_DATA_RAW_SET_COMPLETE_EVT:
            adv_config_done &= (~SCAN_RSP_CONFIG_FLAG);
            if (adv_config_done == 0){
                esp_ble_gap_start_advertising(&adv_params);
            }
            break;
    #else
        case ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT:
            adv_config_done &= (~ADV_CONFIG_FLAG);
            if (adv_config_done == 0){
                esp_ble_gap_start_advertising(&adv_params);
            }
            break;
        case ESP_GAP_BLE_SCAN_RSP_DATA_SET_COMPLETE_EVT:
            adv_config_done &= (~SCAN_RSP_CONFIG_FLAG);
            if (adv_config_done == 0){
                esp_ble_gap_start_advertising(&adv_params);
            }
            break;
    #endif
        case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
            /* advertising start complete event to indicate advertising start successfully or failed */
            if (param->adv_start_cmpl.status != ESP_BT_STATUS_SUCCESS) {
                ESP_LOGE(BLE_TAG, "advertising start failed");
            }else{
                ESP_LOGI(BLE_TAG, "advertising start successfully");
            }
            break;
        case ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT:
            if (param->adv_stop_cmpl.status != ESP_BT_STATUS_SUCCESS) {
                ESP_LOGE(BLE_TAG, "Advertising stop failed");
            }
            else {
                ESP_LOGI(BLE_TAG, "Stop adv successfully");
            }
            break;
        case ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT:
            ESP_LOGI(BLE_TAG, "update connection params status = %d, min_int = %d, max_int = %d,conn_int = %d,latency = %d, timeout = %d",
                  param->update_conn_params.status,
                  param->update_conn_params.min_int,
                  param->update_conn_params.max_int,
                  param->update_conn_params.conn_int,
                  param->update_conn_params.latency,
                  param->update_conn_params.timeout);
            break;
        default:
            break;
    }
}

void example_prepare_write_event_env(esp_gatt_if_t gatts_if, prepare_type_env_t *prepare_write_env, esp_ble_gatts_cb_param_t *param)
{
    ESP_LOGI(BLE_TAG, "prepare write, handle = %d, value len = %d", param->write.handle, param->write.len);
    esp_gatt_status_t status = ESP_GATT_OK;
    if (param->write.offset > PREPARE_BUF_MAX_SIZE) {
        status = ESP_GATT_INVALID_OFFSET;
    } else if ((param->write.offset + param->write.len) > PREPARE_BUF_MAX_SIZE) {
        status = ESP_GATT_INVALID_ATTR_LEN;
    }
    if (status == ESP_GATT_OK && prepare_write_env->prepare_buf == NULL) {
        prepare_write_env->prepare_buf = (uint8_t *)malloc(PREPARE_BUF_MAX_SIZE * sizeof(uint8_t));
        prepare_write_env->prepare_len = 0;
        if (prepare_write_env->prepare_buf == NULL) {
            ESP_LOGE(BLE_TAG, "%s, Gatt_server prep no mem", __func__);
            status = ESP_GATT_NO_RESOURCES;
        }
    }

    /*send response when param->write.need_rsp is true */
    if (param->write.need_rsp){
        esp_gatt_rsp_t *gatt_rsp = (esp_gatt_rsp_t *)malloc(sizeof(esp_gatt_rsp_t));
        if (gatt_rsp != NULL){
            gatt_rsp->attr_value.len = param->write.len;
            gatt_rsp->attr_value.handle = param->write.handle;
            gatt_rsp->attr_value.offset = param->write.offset;
            gatt_rsp->attr_value.auth_req = ESP_GATT_AUTH_REQ_NONE;
            memcpy(gatt_rsp->attr_value.value, param->write.value, param->write.len);
            esp_err_t response_err = esp_ble_gatts_send_response(gatts_if, param->write.conn_id, param->write.trans_id, status, gatt_rsp);
            if (response_err != ESP_OK) {
               ESP_LOGE(BLE_TAG, "Send response error");
            }
            free(gatt_rsp);
        }else{
            ESP_LOGE(BLE_TAG, "%s, malloc failed", __func__);
            status = ESP_GATT_NO_RESOURCES;
        }
    }
    if (status != ESP_GATT_OK){
        return;
    }
    memcpy(prepare_write_env->prepare_buf + param->write.offset,
           param->write.value,
           param->write.len);
    prepare_write_env->prepare_len += param->write.len;

}

void example_exec_write_event_env(prepare_type_env_t *prepare_write_env, esp_ble_gatts_cb_param_t *param){
    if (param->exec_write.exec_write_flag == ESP_GATT_PREP_WRITE_EXEC && prepare_write_env->prepare_buf){
        esp_log_buffer_hex(BLE_TAG, prepare_write_env->prepare_buf, prepare_write_env->prepare_len);
    }else{
        ESP_LOGI(BLE_TAG,"ESP_GATT_PREP_WRITE_CANCEL");
    }
    if (prepare_write_env->prepare_buf) {
        free(prepare_write_env->prepare_buf);
        prepare_write_env->prepare_buf = NULL;
    }
    prepare_write_env->prepare_len = 0;
}

static void gatts_profile_event_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param)
{
    esp_err_t err;
    switch (event) {
        case ESP_GATTS_REG_EVT:{
            /* Setting advertising device name */
            esp_err_t set_dev_name_ret = esp_ble_gap_set_device_name(para.ble_name);
            if (set_dev_name_ret){
                ESP_LOGE(BLE_TAG, "set device name failed, error code = %x", set_dev_name_ret);
            }
    #ifdef CONFIG_SET_RAW_ADV_DATA
            esp_err_t raw_adv_ret = esp_ble_gap_config_adv_data_raw(raw_adv_data, sizeof(raw_adv_data));
            if (raw_adv_ret){
                ESP_LOGE(BLE_TAG, "config raw adv data failed, error code = %x ", raw_adv_ret);
            }
            adv_config_done |= ADV_CONFIG_FLAG;
            esp_err_t raw_scan_ret = esp_ble_gap_config_scan_rsp_data_raw(raw_scan_rsp_data, sizeof(raw_scan_rsp_data));
            if (raw_scan_ret){
                ESP_LOGE(BLE_TAG, "config raw scan rsp data failed, error code = %x", raw_scan_ret);
            }
            adv_config_done |= SCAN_RSP_CONFIG_FLAG;
    #else
            /* Config advertising data */
            esp_err_t ret = esp_ble_gap_config_adv_data(&adv_data);
            if (ret){
                ESP_LOGE(BLE_TAG, "config adv data failed, error code = %x", ret);
            }
            adv_config_done |= ADV_CONFIG_FLAG;

            /* Config scan response data */
            ret = esp_ble_gap_config_adv_data(&scan_rsp_data);
            if (ret){
                ESP_LOGE(BLE_TAG, "config scan response data failed, error code = %x", ret);
            }
            adv_config_done |= SCAN_RSP_CONFIG_FLAG;
    #endif

            /* Register attribute table */
            esp_err_t create_attr_ret = esp_ble_gatts_create_attr_tab(gatt_db, gatts_if, MESH_IDX_NB, SVC_INST_ID);
            if (create_attr_ret){
                ESP_LOGE(BLE_TAG, "create attr table failed, error code = %x", create_attr_ret);
            }
        }
       	    break;
        case ESP_GATTS_READ_EVT: /* 收到客户端的读取事件 */
            ESP_LOGI(BLE_TAG, "ESP_GATTS_READ_EVT");
            esp_gatt_rsp_t rsp;
            memset(&rsp, 0, sizeof(esp_gatt_rsp_t));
            rsp.attr_value.handle = param->read.handle;
            if (mesh_conf_handle_table[IDX_CHAR_VAL_WORKMODE] == param->read.handle) {
                /* Read the work mode data */
                rsp.attr_value.len = sizeof(struct workmode_s);
                memcpy(rsp.attr_value.value, &para.work_mode, sizeof(struct workmode_s));
            }

            if (mesh_conf_handle_table[IDX_CHAR_VAL_IPADDR] == param->read.handle) {
                /* Read the ip address and port value data */
                rsp.attr_value.len = sizeof(para.ip_addr) + sizeof(para.ip_port) + 1;
                memcpy(rsp.attr_value.value, &para.ip_addr, sizeof(para.ip_addr));
                memcpy(rsp.attr_value.value + sizeof(para.ip_addr) + 1, &para.ip_port, sizeof(para.ip_port));
                rsp.attr_value.value[sizeof(para.ip_addr)] = ':';
            }

            if (mesh_conf_handle_table[IDX_CHAR_VAL_ALARM] == param->read.handle) {
                /* Read the alarm value data */
                rsp.attr_value.len = sizeof(para.event);
                memcpy(rsp.attr_value.value, para.event, sizeof(para.event));
            }

            if (mesh_conf_handle_table[IDX_CHAR_VAL_CURRENT] == param->read.handle) {
                /* Read the current value data */
                float irms = curr_rms_read();
                /* TODO: Whether notify this character to the client? */
                rsp.attr_value.len = sizeof(float);
                memcpy(rsp.attr_value.value, &irms, sizeof(float));
            }

            if (mesh_conf_handle_table[IDX_CHAR_VAL_GNSS] == param->read.handle) {
                /* Read the gnss value data */
                
                float latitude = dtu_gps.latitude;
                float longitude = dtu_gps.longitude;
                /* TODO: Whether notify this character to the client? */
                rsp.attr_value.len = sizeof(float) * 2;
                memcpy(rsp.attr_value.value, &latitude, sizeof(float));
                memcpy(rsp.attr_value.value + sizeof(float), &longitude, sizeof(float));
            }

            if (mesh_conf_handle_table[IDX_CHAR_VAL_ALARM_HYST] == param->read.handle) {
                /* Read the alarm hystersis value data */
                rsp.attr_value.len = sizeof(para.curr_thres_min) + sizeof(para.curr_thres_max);
                memcpy(rsp.attr_value.value, &para.curr_thres_min, sizeof(float));
                memcpy(rsp.attr_value.value + sizeof(float), &para.curr_thres_max, sizeof(float));
            }

            if (mesh_conf_handle_table[IDX_CHAR_VAL_CURR_CALI] == param->read.handle) {
                /* Read the current calibration value data */
                rsp.attr_value.len = sizeof(para.curr_coef);
                memcpy(rsp.attr_value.value, &para.curr_coef, sizeof(float));
            }

            esp_ble_gatts_send_response(gatts_if, param->read.conn_id, param->read.trans_id, ESP_GATT_OK, &rsp);
       	    break;
        case ESP_GATTS_WRITE_EVT: /* 收到客户端的写事件 */
            if (!param->write.is_prep) {
                // the data length of gattc write  must be less than GATTS_DEMO_CHAR_VAL_LEN_MAX.
                ESP_LOGI(BLE_TAG, "GATT_WRITE_EVT, handle = %d, value len = %d, value :", param->write.handle, param->write.len);
                esp_log_buffer_hex(BLE_TAG, param->write.value, param->write.len);
                
                if (mesh_conf_handle_table[IDX_CHAR_VAL_WORKMODE] == param->write.handle && param->write.len == sizeof(struct workmode_s)) {
                    memcpy(&g_workmode, param->write.value, param->write.len);

                    if (g_workmode.work_mode > WORK_MODE_INTERVAL
                     || g_workmode.upld_start_time > BIN2BCD(12)
                     || g_workmode.upld_stop_time > BIN2BCD(23)
                     || g_workmode.upld_stop_time < BIN2BCD(13)
                     || g_workmode.upld_intvl_set > (BCD2BIN(g_workmode.upld_stop_time) - BCD2BIN(g_workmode.upld_start_time)) * 60) {
                        ESP_LOGE(BLE_TAG, "ESP_GATTS_WRITE_EVT: work_mode = %d, start_time = %02x, stop_time = %02x, intvl_set = %d", 
                            g_workmode.work_mode, g_workmode.upld_start_time, g_workmode.upld_stop_time, (int)g_workmode.upld_intvl_set);
                    } else {
                        memcpy(&para.work_mode, &g_workmode, sizeof(struct workmode_s));
                        ESP_LOGI(BLE_TAG, "ESP_GATTS_WRITE_EVT: work_mode = %d, start_time = %02x, stop_time = %02x, intvl_set = %d", 
                            para.work_mode, para.upld_start_time, para.upld_stop_time, (int)para.upld_intvl_set);

                        nvs_para_save();
                    }
                }

                if (mesh_conf_handle_table[IDX_CHAR_VAL_IPADDR] == param->write.handle) {
                    char *pd;
                    pd = strchr((const char *)param->write.value, ':');
                    if (pd!= NULL) {
                        *pd = 0;
                        pd = pd + 1;
                        memset(&g_ipport, 0, sizeof(g_ipport));
                        strcpy((char *)&g_ipport.ip_port, (const char *)pd);
                        strcpy((char *)&g_ipport.ip_addr, (const char *)param->write.value);

                        memcpy(para.ip_addr, &g_ipport, sizeof(g_ipport));

                        ESP_LOGI(BLE_TAG, "ESP_GATTS_WRITE_EVT: ip_addr = %s, ip_port = %6s", 
                            para.ip_addr, para.ip_port);
                        
                        nvs_para_save();
                    }
                }

                if (mesh_conf_handle_table[IDX_CHAR_VAL_ALARM_HYST] == param->write.handle && param->write.len == 8) {
                    float curr_hyst_min = *((float *)&param->write.value[0]);
                    float curr_hyst_max = *((float *)&param->write.value[4]);
                    if (curr_hyst_min < curr_hyst_max && curr_hyst_min >= 0.05f) {
                        para.curr_thres_min = curr_hyst_min;
                        para.curr_thres_max = curr_hyst_max;
                    
                        ESP_LOGI(BLE_TAG, "ESP_GATTS_WRITE_EVT: curr_hyst_min = %f, curr_hyst_max = %f", 
                            para.curr_thres_min, para.curr_thres_max);

                        nvs_para_save();
                    }
                }

                if (mesh_conf_handle_table[IDX_CHAR_VAL_CURR_CALI] == param->write.handle && param->write.len == 4) {
                    float icali = *((float *)&param->write.value[0]);
                    if (icali >= 0.5f && icali <= 2.0f) {
                        para.curr_coef = icali;
                        ESP_LOGI(BLE_TAG, "ESP_GATTS_WRITE_EVT: curr_coef = %f", para.curr_coef);
                        nvs_para_save();
                    }
                }

                if (mesh_conf_handle_table[IDX_CHAR_VAL_BLE_NAME] == param->write.handle && param->write.len == 11) {
                    ESP_LOGI(BLE_TAG, "Setting the ble advertise name %s", param->write.value);
                    memcpy(&para.ble_name[0], param->write.value, param->write.len <= 19 ? param->write.len : 19);
                    nvs_para_save();

                    /* set device name */
                    esp_ble_gap_set_device_name((const char *)param->write.value);
                    /* if adv data include name */
                    esp_ble_gap_config_adv_data(&adv_data);
                    adv_config_done |= ADV_CONFIG_FLAG;
                    /* or if scan rsp data include name */
                    esp_ble_gap_config_adv_data(&scan_rsp_data);
                    adv_config_done |= SCAN_RSP_CONFIG_FLAG;
                    // 
                    // memcpy(&raw_adv_data[12], param->write.value, strlen((const char *)param->write.value));
                    // raw_adv_data[10] = strlen((const char *)param->write.value) + 1;
                    // esp_ble_gap_config_adv_data_raw(raw_adv_data, sizeof(raw_adv_data));
                    // esp_ble_gap_config_scan_rsp_data_raw(raw_scan_rsp_data, sizeof(raw_scan_rsp_data));
                    // esp_ble_gatts_create_attr_tab(gatt_db, gatts_if, MESH_IDX_NB, SVC_INST_ID);
                    // esp_ble_gap_start_advertising(&adv_params);
                }

                if (mesh_conf_handle_table[IDX_CHAR_VAL_OTA_CTRL] == param->write.handle && param->write.len == 1) {
                    uint8_t value = param->write.value[0];
                    ESP_LOGI(BLE_TAG, "ota-control = %d", value);
                    if (value == 0) {
                        ESP_LOGI(BLE_TAG, "ota-begin......");
                        update_partition = esp_ota_get_next_update_partition(NULL);
                        ESP_LOGI(BLE_TAG, "Write to partition subtype %d at offset 0x%x", 
                            update_partition->subtype, (unsigned int)update_partition->address);
                        assert(update_partition != NULL);
                        err = esp_ota_begin(update_partition, OTA_WITH_SEQUENTIAL_WRITES, &update_handle);
                        if (err != ESP_OK) {
                            ESP_LOGE(BLE_TAG, "esp_ota_begin failed (%s)", esp_err_to_name(err));
                            esp_ota_abort(update_handle);
                        }
                    } else if (value == 3) {
                        ESP_LOGI(BLE_TAG, "......ota-end");
                        err = esp_ota_end(update_handle);
                        if (err != ESP_OK) {
                            if (err == ESP_ERR_OTA_VALIDATE_FAILED) {
                                ESP_LOGE(BLE_TAG, "Image validation failed, image is corrupted");
                            }
                            ESP_LOGE(BLE_TAG, "esp_ota_end failed (%s)!", esp_err_to_name(err));
                        }

                        err = esp_ota_set_boot_partition(update_partition);
                        if (err != ESP_OK) {
                            ESP_LOGE(BLE_TAG, "esp_ota_set_boot_partition failed (%s)!", esp_err_to_name(err));
                        }
                        ESP_LOGI(BLE_TAG, "Prepare to restart system!");
                        esp_restart();
                        return;
                    }
                }

                if (mesh_conf_handle_table[IDX_CHAR_VAL_OTA_DATA] == param->write.handle) {
                    uint16_t length = param->write.len;
                    ESP_LOGI(BLE_TAG, "ota-data = %d", length);
                    err = esp_ota_write(update_handle, (const void *)param->write.value, length);
                    if (err != ESP_OK) {
                        esp_ota_abort(update_handle);
                        ESP_LOGE(BLE_TAG, "esp_ota_write error!");
                    }
                }

                /* send response when param->write.need_rsp is true*/
                if (param->write.need_rsp){
                    esp_ble_gatts_send_response(gatts_if, param->write.conn_id, param->write.trans_id, ESP_GATT_OK, NULL);
                }
            } else {
                /* handle prepare write */
                example_prepare_write_event_env(gatts_if, &prepare_write_env, param);
            }
      	    break;
        case ESP_GATTS_EXEC_WRITE_EVT:
            // the length of gattc prepare write data must be less than GATTS_DEMO_CHAR_VAL_LEN_MAX.
            ESP_LOGI(BLE_TAG, "ESP_GATTS_EXEC_WRITE_EVT");
            example_exec_write_event_env(&prepare_write_env, param);
            // nvs_para_save();
            break;
        case ESP_GATTS_MTU_EVT:
            ESP_LOGI(BLE_TAG, "ESP_GATTS_MTU_EVT, MTU %d", param->mtu.mtu);
            break;
        case ESP_GATTS_CONF_EVT:
            ESP_LOGI(BLE_TAG, "ESP_GATTS_CONF_EVT, status = %d, attr_handle %d", param->conf.status, param->conf.handle);
            break;
        case ESP_GATTS_START_EVT:
            ESP_LOGI(BLE_TAG, "SERVICE_START_EVT, status %d, service_handle %d", param->start.status, param->start.service_handle);
            break;
        case ESP_GATTS_CONNECT_EVT:
            ESP_LOGI(BLE_TAG, "ESP_GATTS_CONNECT_EVT, conn_id = %d", param->connect.conn_id);
            esp_log_buffer_hex(BLE_TAG, param->connect.remote_bda, 6);
            esp_ble_conn_update_params_t conn_params = {0};
            memcpy(conn_params.bda, param->connect.remote_bda, sizeof(esp_bd_addr_t));
            /* For the iOS system, please refer to Apple official documents about the BLE connection parameters restrictions. */
            conn_params.latency = 0;
            conn_params.max_int = 0x20;    // max_int = 0x20*1.25ms = 40ms
            conn_params.min_int = 0x10;    // min_int = 0x10*1.25ms = 20ms
            conn_params.timeout = 400;    // timeout = 400*10ms = 4000ms
            //start sent the update connection parameters to the peer device.
            esp_ble_gap_update_conn_params(&conn_params);
            break;
        case ESP_GATTS_DISCONNECT_EVT:
            ESP_LOGI(BLE_TAG, "ESP_GATTS_DISCONNECT_EVT, reason = 0x%x", param->disconnect.reason);
            esp_ble_gap_start_advertising(&adv_params);
            break;
        case ESP_GATTS_CREAT_ATTR_TAB_EVT:{
            /* 注册ATTR表成功事件 */
            if (param->add_attr_tab.status != ESP_GATT_OK) {
                ESP_LOGE(BLE_TAG, "create attribute table failed, error code=0x%x", param->add_attr_tab.status);
            }
            else if (param->add_attr_tab.num_handle != MESH_IDX_NB) {
                ESP_LOGE(BLE_TAG, "create attribute table abnormally, num_handle (%d) \
                        doesn't equal to MESH_IDX_NB(%d)", param->add_attr_tab.num_handle, MESH_IDX_NB);
            }
            else {
                ESP_LOGI(BLE_TAG, "create attribute table successfully, the number handle = %d",param->add_attr_tab.num_handle);
                memcpy(mesh_conf_handle_table, param->add_attr_tab.handles, sizeof(mesh_conf_handle_table));
                esp_ble_gatts_start_service(mesh_conf_handle_table[IDX_SVC]);
            }
            break;
        }
        case ESP_GATTS_STOP_EVT:
        case ESP_GATTS_OPEN_EVT:
        case ESP_GATTS_CANCEL_OPEN_EVT:
        case ESP_GATTS_CLOSE_EVT:
        case ESP_GATTS_LISTEN_EVT:
        case ESP_GATTS_CONGEST_EVT:
        case ESP_GATTS_UNREG_EVT:
        case ESP_GATTS_DELETE_EVT:
        default:
            break;
    }
}


static void gatts_event_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param)
{

    /* If event is register event, store the gatts_if for each profile */
    if (event == ESP_GATTS_REG_EVT) {
        if (param->reg.status == ESP_GATT_OK) {
            heart_rate_profile_tab[PROFILE_APP_IDX].gatts_if = gatts_if;
        } else {
            ESP_LOGE(BLE_TAG, "reg app failed, app_id %04x, status %d",
                    param->reg.app_id,
                    param->reg.status);
            return;
        }
    }
    do {
        int idx;
        for (idx = 0; idx < PROFILE_NUM; idx++) {
            /* ESP_GATT_IF_NONE, not specify a certain gatt_if, need to call every profile cb function */
            if (gatts_if == ESP_GATT_IF_NONE || gatts_if == heart_rate_profile_tab[idx].gatts_if) {
                if (heart_rate_profile_tab[idx].gatts_cb) {
                    heart_rate_profile_tab[idx].gatts_cb(event, gatts_if, param);
                }
            }
        }
    } while (0);
}

void ble_service_init(void)
{
    esp_err_t ret;

    /* Initialize NVS. */
    // ret = nvs_flash_init();
    // if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    //     ESP_ERROR_CHECK(nvs_flash_erase());
    //     ret = nvs_flash_init();
    // }
    // ESP_ERROR_CHECK( ret );

    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT));

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ret = esp_bt_controller_init(&bt_cfg);
    if (ret) {
        ESP_LOGE(BLE_TAG, "%s enable controller failed: %s", __func__, esp_err_to_name(ret));
        return;
    }

    ret = esp_bt_controller_enable(ESP_BT_MODE_BLE);
    if (ret) {
        ESP_LOGE(BLE_TAG, "%s enable controller failed: %s", __func__, esp_err_to_name(ret));
        return;
    }

    ret = esp_bluedroid_init();
    if (ret) {
        ESP_LOGE(BLE_TAG, "%s init bluetooth failed: %s", __func__, esp_err_to_name(ret));
        return;
    }

    ret = esp_bluedroid_enable();
    if (ret) {
        ESP_LOGE(BLE_TAG, "%s enable bluetooth failed: %s", __func__, esp_err_to_name(ret));
        return;
    }

    ret = esp_ble_gatts_register_callback(gatts_event_handler);
    if (ret){
        ESP_LOGE(BLE_TAG, "gatts register error, error code = %x", ret);
        return;
    }

    ret = esp_ble_gap_register_callback(gap_event_handler);
    if (ret){
        ESP_LOGE(BLE_TAG, "gap register error, error code = %x", ret);
        return;
    }

    ret = esp_ble_gatts_app_register(ESP_APP_ID);
    if (ret){
        ESP_LOGE(BLE_TAG, "gatts app register error, error code = %x", ret);
        return;
    }

    esp_err_t local_mtu_ret = esp_ble_gatt_set_local_mtu(500);
    if (local_mtu_ret){
        ESP_LOGE(BLE_TAG, "set local  MTU failed, error code = %x", local_mtu_ret);
    }
}
