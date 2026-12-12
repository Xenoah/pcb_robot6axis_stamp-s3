#include "runtime.hpp"
#include "esp_log.h"
extern "C" {
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
}
#include <algorithm>
#include <cstring>
#include <cstdint>

namespace mr6 {
namespace {
constexpr const char* TAG="mr6-ble";
constexpr const char* NAME="MicroRobot-6";
uint8_t selfAddress=BLE_OWN_ADDR_PUBLIC;
const ble_uuid128_t serviceUUID=BLE_UUID128_INIT(0x0a,0x79,0x3e,0x2f,0xa1,0x77,0x83,0x93,0x01,0x4e,0xb2,0xa6,0x00,0x06,0x4d,0x52);
const ble_uuid128_t statusUUID =BLE_UUID128_INIT(0x0a,0x79,0x3e,0x2f,0xa1,0x77,0x83,0x93,0x01,0x4e,0xb2,0xa6,0x01,0x06,0x4d,0x52);
ble_gatt_chr_def chars[2]{};
ble_gatt_svc_def services[2]{};
void advertise();
int gap(ble_gap_event* ev,void*) {
    if(ev->type==BLE_GAP_EVENT_DISCONNECT||(ev->type==BLE_GAP_EVENT_CONNECT&&ev->connect.status!=0)||
       ev->type==BLE_GAP_EVENT_ADV_COMPLETE)advertise();
    return 0;
}
void advertise() {
    ble_hs_adv_fields a{};
    a.flags=BLE_HS_ADV_F_DISC_GEN|BLE_HS_ADV_F_BREDR_UNSUP;
    a.uuids128=const_cast<ble_uuid128_t*>(&serviceUUID);
    a.num_uuids128=1;
    a.uuids128_is_complete=1;
    if(ble_gap_adv_set_fields(&a)!=0)return;
    ble_hs_adv_fields scan{};
    scan.name=reinterpret_cast<const uint8_t*>(NAME);
    scan.name_len=std::strlen(NAME);
    scan.name_is_complete=1;
    if(ble_gap_adv_rsp_set_fields(&scan)!=0)return;
    ble_gap_adv_params p{};
    p.conn_mode=BLE_GAP_CONN_MODE_UND;
    p.disc_mode=BLE_GAP_DISC_MODE_GEN;
    (void)ble_gap_adv_start(selfAddress,nullptr,BLE_HS_FOREVER,&p,gap,nullptr);
}
void sync(){
    if(ble_hs_util_ensure_addr(0)==0&&ble_hs_id_infer_auto(0,&selfAddress)==0)advertise();
}
int readStatus(uint16_t,uint16_t,ble_gatt_access_ctxt* ctx,void*) {
    if(!ctx||ctx->op!=BLE_GATT_ACCESS_OP_READ_CHR)return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
    const std::string s=bleSnapshot();
    return os_mbuf_append(ctx->om,s.data(),s.size())==0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}
void hostTask(void*){nimble_port_run();nimble_port_freertos_deinit();}
}
void beginBLE(){
    const auto rc=nimble_port_init();
    if(rc!=ESP_OK){ESP_LOGW(TAG,"NimBLE init: %s",esp_err_to_name(rc));return;}
    ble_svc_gap_init();
    ble_svc_gatt_init();
    (void)ble_svc_gap_device_name_set(NAME);
    chars[0].uuid=&statusUUID.u;
    chars[0].access_cb=readStatus;
    chars[0].flags=BLE_GATT_CHR_F_READ;
    services[0].type=BLE_GATT_SVC_TYPE_PRIMARY;
    services[0].uuid=&serviceUUID.u;
    services[0].characteristics=chars;
    if(ble_gatts_count_cfg(services)!=0||ble_gatts_add_svcs(services)!=0){ESP_LOGW(TAG,"GATT service init failed");return;}
    ble_hs_cfg.sync_cb=sync;
    nimble_port_freertos_init(hostTask);
}
}
