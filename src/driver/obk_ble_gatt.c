#include "../new_common.h"
#include "../new_pins.h"
#include "../logging/logging.h"

#ifdef PLATFORM_BEKEN
#include "ble_api_5_x.h"
#include <string.h>

#define TARGET_OBK_CHANNEL         1       // Matches Relay Channel 1 in Web UI
#define CUSTOM_SVC_UUID            0xABF0
#define CHAR_PIN_CTRL_UUID         0xABF1

#define ATT_DECL_PRIMARY_SERVICE   0x2800
#define ATT_DECL_CHARACTERISTIC    0x2803
#define ATT_DESC_CLIENT_CHAR_CFG   0x2902

enum {
    IDX_SVC,
    IDX_CHAR_CTRL_DECL,
    IDX_CHAR_CTRL_VAL,
    IDX_CHAR_CTRL_CFG,
    IDX_NB
};

static const bk_attm_desc_t obk_gatt_db[IDX_NB] = {
    [IDX_SVC] = { ATT_DECL_PRIMARY_SERVICE, PERM(RD, ENABLE), 0, 0 },
    [IDX_CHAR_CTRL_DECL] = { ATT_DECL_CHARACTERISTIC, PERM(RD, ENABLE), 0, 0 },
    // Supports Read (check state), Write/Write-No-Response (set state), and Notify (push state)
    [IDX_CHAR_CTRL_VAL] = {
        CHAR_PIN_CTRL_UUID,
        PERM(RD, ENABLE) | PERM(WRITE_REQ, ENABLE) | PERM(WRITE_COMMAND, ENABLE) | PERM(NTF, ENABLE),
        PERM(RI, ENABLE),
        1 // 1-byte payload (0x00 or 0x01)
    },
    [IDX_CHAR_CTRL_CFG] = {
        ATT_DESC_CLIENT_CHAR_CFG,
        PERM(RD, ENABLE) | PERM(WRITE_REQ, ENABLE),
        0, 0
    }
};

static uint8_t s_prf_id = 0;
static uint8_t s_conn_idx = 0xFF;
static bool s_notify_enabled = false;
static uint8_t s_last_val = 0;

static void obk_ble_cmd_cb(ble_cmd_t cmd, ble_cmd_param_t *param) {
    if (cmd == BLE_CREATE_DB) {
        adv_info_t adv_info = {0};
        uint8_t adv_data[] = {
            0x02, 0x01, 0x06,                            // LE General Discoverable
            0x09, 0x09, 'O', 'B', 'K', '_', 'C', 'B', '2', 'S' // Name shown in nRF Connect
        };
        adv_info.channel_map = 7;      // Channels 37, 38, 39
        adv_info.interval_min = 160;   // 100ms
        adv_info.interval_max = 160;
        memcpy(adv_info.advData, adv_data, sizeof(adv_data));
        adv_info.advDataLen = sizeof(adv_data);

        bk_ble_create_advertising(0, &adv_info, obk_ble_cmd_cb);
    } else if (cmd == BLE_CREATE_ADV) {
        bk_ble_start_advertising(0, 0, obk_ble_cmd_cb);
    }
}

static void obk_ble_notice_cb(ble_notice_t notice, void *param) {
    switch (notice) {
        case BLE_5_CONNECT_EVENT: {
            conn_ind_t *conn = (conn_ind_t *)param;
            s_conn_idx = conn->conn_idx;
            ADDLOG_INFO(LOG_FEATURE_GENERAL, "BLE Connected (idx=%d)", s_conn_idx);
            break;
        }
        case BLE_5_DISCONNECT_EVENT: {
            s_conn_idx = 0xFF;
            s_notify_enabled = false;
            ADDLOG_INFO(LOG_FEATURE_GENERAL, "BLE Disconnected, restarting ADV");
            bk_ble_start_advertising(0, 0, obk_ble_cmd_cb);
            break;
        }
        case BLE_5_WRITE_EVENT: {
            write_req_t *w_req = (write_req_t *)param;
            if (w_req->prf_id != s_prf_id) break;

            if (w_req->att_idx == IDX_CHAR_CTRL_VAL && w_req->len >= 1) {
                int new_state = (w_req->value[0] > 0) ? 1 : 0;
                s_last_val = (uint8_t)new_state;
                // Updates Pin, Web UI, and MQTT simultaneously
                CHANNEL_Set(TARGET_OBK_CHANNEL, new_state, 0);
            } else if (w_req->att_idx == IDX_CHAR_CTRL_CFG && w_req->len >= 2) {
                uint16_t cfg = (w_req->value[1] << 8) | w_req->value[0];
                s_notify_enabled = (cfg == 0x0001);
            }
            break;
        }
        case BLE_5_READ_EVENT: {
            read_req_t *r_req = (read_req_t *)param;
            if (r_req->prf_id == s_prf_id && r_req->att_idx == IDX_CHAR_CTRL_VAL) {
                s_last_val = (CHANNEL_Get(TARGET_OBK_CHANNEL) > 0) ? 1 : 0;
                r_req->value = &s_last_val;
                r_req->length = 1;
            }
            break;
        }
        default:
            break;
    }
}

void OBK_BLE_Init(void) {
    ble_set_notice_cb(obk_ble_notice_cb);

    struct bk_ble_db_cfg db_cfg = {0};
    db_cfg.att_db = (bk_attm_desc_t *)obk_gatt_db;
    db_cfg.att_db_nb = IDX_NB;
    db_cfg.prf_task_id = s_prf_id;
    db_cfg.start_hdl = 0;
    db_cfg.svc_perm = BK_PERM_SET(SVC_UUID_LEN, UUID_16);

    uint16_t svc_uuid = CUSTOM_SVC_UUID;
    memcpy(db_cfg.uuid, &svc_uuid, sizeof(svc_uuid));

    bk_ble_create_db(&db_cfg);
}

// Call this periodically or on channel change to sync Web UI/MQTT toggles back to nRF Connect
void OBK_BLE_SyncChannelToPhone(void) {
    uint8_t current = (CHANNEL_Get(TARGET_OBK_CHANNEL) > 0) ? 1 : 0;
    if (current != s_last_val) {
        s_last_val = current;
        if (s_conn_idx != 0xFF && s_notify_enabled) {
            bk_ble_send_ntf_value(1, &s_last_val, s_prf_id, IDX_CHAR_CTRL_VAL, s_conn_idx);
        }
    }
}
#endif
