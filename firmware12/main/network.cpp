#include "runtime.hpp"
#include "bootloader_random.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_random.h"
#include "esp_wifi.h"
#include "esp_wifi_default.h"
#include "nvs.h"
#include "lwip/sockets.h"

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

namespace mr6 {
namespace {
constexpr const char* TAG="mr6-net";
esp_netif_t* ap=nullptr;
esp_netif_t* sta=nullptr;
httpd_handle_t server=nullptr;
std::array<char,33> token{};
extern const uint8_t indexStart[] asm("_binary_pendant_html_start");
extern const uint8_t indexEnd[] asm("_binary_pendant_html_end");

void hexRand(char* out,std::size_t n) {
    constexpr char digits[]="0123456789abcdef";
    for(std::size_t i=0;i<n;i+=2){
        const unsigned r=esp_random()&255;
        out[i]=digits[r>>4]; out[i+1]=digits[r&15];
    }
    out[n]='\0';
}
bool tokenOK(const char* s){
    if(!s||std::strlen(s)!=token.size()-1)return false;
    unsigned diff=0;
    for(std::size_t i=0;i<token.size()-1;++i)diff|=static_cast<unsigned char>(s[i]^token[i]);
    return diff==0;
}
bool validOrigin(httpd_req_t* r) {
    std::array<char,50> actual{}, host{}, wanted{};
    const auto len=httpd_req_get_hdr_value_len(r,"Origin");
    if(len<8||len>=actual.size()||httpd_req_get_hdr_value_str(r,"Origin",actual.data(),actual.size())!=ESP_OK||
       httpd_req_get_hdr_value_str(r,"Host",host.data(),host.size())!=ESP_OK)return false;
    for(esp_netif_t* net : {ap,sta}){
        esp_netif_ip_info_t info{};
        if(!net||!esp_netif_is_netif_up(net)||esp_netif_get_ip_info(net,&info)!=ESP_OK||
           !info.ip.addr)continue;
        std::array<char,30> shortHost{}, explicitHost{};
        std::snprintf(shortHost.data(),shortHost.size(),IPSTR,IP2STR(&info.ip));
        std::snprintf(explicitHost.data(),explicitHost.size(),IPSTR ":80",IP2STR(&info.ip));
        if(std::strcmp(host.data(),shortHost.data())&&std::strcmp(host.data(),explicitHost.data()))continue;
        std::snprintf(wanted.data(),wanted.size(),"http://" IPSTR,IP2STR(&info.ip));
        if(!std::strcmp(actual.data(),wanted.data()))return true;
    }
    return false;
}
void station(void*,esp_event_base_t event,int32_t id,void* data){
    if(event==WIFI_EVENT&&id==WIFI_EVENT_STA_START)(void)esp_wifi_connect();
    if(event==IP_EVENT&&id==IP_EVENT_STA_GOT_IP){
        auto* p=static_cast<ip_event_got_ip_t*>(data);
        ESP_LOGI(TAG,"STA IP http://" IPSTR "/",IP2STR(&p->ip_info.ip));
    }
}
esp_err_t getIndex(httpd_req_t* r){
    httpd_resp_set_type(r,"text/html; charset=utf-8");
    httpd_resp_set_hdr(r,"Cache-Control","no-store");
    httpd_resp_set_hdr(r,"X-Content-Type-Options","nosniff");
    httpd_resp_set_hdr(r,"Referrer-Policy","no-referrer");
    httpd_resp_set_hdr(r,"X-Frame-Options","DENY");
    return httpd_resp_send(r,reinterpret_cast<const char*>(indexStart),indexEnd-indexStart);
}
esp_err_t sendJSON(httpd_req_t* r,const cJSON* j){
    char* s=cJSON_PrintUnformatted(j);
    if(!s)return ESP_ERR_NO_MEM;
    httpd_ws_frame_t f{};
    f.type=HTTPD_WS_TYPE_TEXT;
    f.payload=reinterpret_cast<uint8_t*>(s);
    f.len=std::strlen(s);
    auto rc=httpd_ws_send_frame(r,&f);
    cJSON_free(s);
    return rc;
}
esp_err_t wsOrigin(httpd_req_t* r){
    if(validOrigin(r))return ESP_OK;
    (void)httpd_resp_send_err(r,HTTPD_403_FORBIDDEN,"Use the pendant page loaded directly from this controller");
    return ESP_FAIL;
}
esp_err_t ws(httpd_req_t* r){
    const int fd=httpd_req_to_sockfd(r);
    if(r->method==HTTP_GET){
        // Origin was validated by the pre-handshake hook.
        return ESP_OK;
    }
    httpd_ws_frame_t f{};
    esp_err_t rc=httpd_ws_recv_frame(r,&f,0);
    if(rc!=ESP_OK||f.type!=HTTPD_WS_TYPE_TEXT||!f.final||f.len==0||f.len>MAX_WIRE){
        disconnect(fd); return ESP_FAIL;
    }
    std::vector<uint8_t> data(f.len+1,0);
    f.payload=data.data();
    if(httpd_ws_recv_frame(r,&f,f.len)!=ESP_OK||!jsonDepthOK(reinterpret_cast<const char*>(data.data()),f.len)){
        disconnect(fd);return ESP_FAIL;
    }
    // Reject escaped NUL too: cJSON represents strings as NUL-terminated.
    std::string_view wire(reinterpret_cast<const char*>(data.data()),f.len);
    if(wire.find("\\u0000")!=std::string_view::npos){disconnect(fd);return ESP_FAIL;}
    auto* req=cJSON_ParseWithLengthOpts(reinterpret_cast<const char*>(data.data()),f.len+1,nullptr,true);
    if(!cJSON_IsObject(req)){cJSON_Delete(req);disconnect(fd);return ESP_FAIL;}
    auto* id=cJSON_GetObjectItemCaseSensitive(req,"id");
    if(id&&!(cJSON_IsNumber(id)||(cJSON_IsString(id)&&std::strlen(id->valuestring)<=64))){
        cJSON_Delete(req);disconnect(fd);return ESP_FAIL;
    }
    const char* op=cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(req,"op"));
    std::string err;
    cJSON* state=nullptr;
    if(op&&std::strcmp(op,"auth")==0){
        const auto* t=cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(req,"token"));
        if(!tokenOK(t))err="操作コードが一致しません";
        else if(!claim(fd))err="別の操作画面が接続中です";
        else state=readState(fd);
    } else state=execute(fd,req,err);
    auto* ack=cJSON_CreateObject();
    if(!ack){cJSON_Delete(req);cJSON_Delete(state);disconnect(fd);return ESP_ERR_NO_MEM;}
    cJSON_AddStringToObject(ack,"type","ack");
    if(id)cJSON_AddItemToObject(ack,"id",cJSON_Duplicate(id,false));else cJSON_AddNullToObject(ack,"id");
    cJSON_AddBoolToObject(ack,"ok",err.empty());
    if(!err.empty())cJSON_AddStringToObject(ack,"error",err.c_str());
    rc=sendJSON(r,ack);
    if(rc==ESP_OK&&state)rc=sendJSON(r,state);
    cJSON_Delete(ack); cJSON_Delete(state); cJSON_Delete(req);
    if(rc!=ESP_OK)disconnect(fd);
    return rc;
}
void closeSocket(httpd_handle_t,int fd){
    disconnect(fd);
    close(fd);
}
esp_err_t ota(httpd_req_t* req){
    std::array<char,48> pass{}, yes{};
    if(!validOrigin(req)||httpd_req_get_hdr_value_str(req,"X-MR6-Token",pass.data(),pass.size())!=ESP_OK||
       !tokenOK(pass.data())||httpd_req_get_hdr_value_str(req,"X-MR6-Confirm",yes.data(),yes.size())!=ESP_OK||
       std::strcmp(yes.data(),"apply-ota")){
        return httpd_resp_send_err(req,HTTPD_403_FORBIDDEN,"Origin, token or explicit confirmation missing");
    }
    const auto* part=esp_ota_get_next_update_partition(nullptr);
    if(!part||req->content_len<32||req->content_len>part->size)return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"App image length invalid");
    std::string err;
    if(!beginOTA(err))return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,err.c_str());
    esp_ota_handle_t h{};
    esp_err_t rc=esp_ota_begin(part,req->content_len,&h);
    const bool started=rc==ESP_OK;
    std::vector<char> chunk(4096);
    bool first=true;
    size_t left=req->content_len;
    while(rc==ESP_OK&&left){
        if(!otaStillSafe()){rc=ESP_ERR_INVALID_STATE;break;}
        const int n=httpd_req_recv(req,chunk.data(),std::min(left,chunk.size()));
        if(n<=0){rc=ESP_FAIL;break;}
        if(first&&static_cast<unsigned char>(chunk[0])!=0xE9){rc=ESP_ERR_INVALID_ARG;break;}
        first=false;
        rc=esp_ota_write(h,chunk.data(),n);
        left-=n;
    }
    if(rc==ESP_OK)rc=esp_ota_end(h);
    else if(started)(void)esp_ota_abort(h);
    if(rc==ESP_OK)rc=otaStillSafe()?esp_ota_set_boot_partition(part):ESP_ERR_INVALID_STATE;
    endOTA(rc==ESP_OK);
    if(rc!=ESP_OK){
        ESP_LOGW(TAG,"local OTA rejected: %s",esp_err_to_name(rc));
        return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Invalid or incomplete ESP32-S3 app image");
    }
    httpd_resp_set_type(req,"application/json");
    return httpd_resp_sendstr(req,"{\"ok\":true,\"reboot_required\":true}");
}
}
bool beginWiFi(){
    // Generate unique local secrets before either radio is enabled.
    bootloader_random_enable();
    hexRand(token.data(),token.size()-1);
    std::array<char,21> password{};
    hexRand(password.data(),password.size()-1);
    bootloader_random_disable();

    esp_err_t rc=esp_netif_init();
    if(rc!=ESP_OK)return false;
    if(esp_event_loop_create_default()!=ESP_OK)return false;
    ap=esp_netif_create_default_wifi_ap();
    if(!ap)return false;
    std::array<char,33> rememberedSsid{};
    std::array<char,65> rememberedPwd{};
    nvs_handle_t h{};
    if(nvs_open("robot",NVS_READONLY,&h)==ESP_OK){
        std::size_t sn=rememberedSsid.size(),pn=rememberedPwd.size();
        (void)nvs_get_str(h,"sta_ssid",rememberedSsid.data(),&sn);
        (void)nvs_get_str(h,"sta_pwd",rememberedPwd.data(),&pn);
        nvs_close(h);
    }
    bool useSta=rememberedSsid[0]!=0&&std::strlen(rememberedPwd.data())>=8;
    if(useSta){
        sta=esp_netif_create_default_wifi_sta();useSta=sta!=nullptr;
        if(useSta){
            ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT,WIFI_EVENT_STA_START,station,nullptr));
            ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT,IP_EVENT_STA_GOT_IP,station,nullptr));
        }
    }
    wifi_init_config_t cfg=WIFI_INIT_CONFIG_DEFAULT();
    if(esp_wifi_init(&cfg)!=ESP_OK||esp_wifi_set_storage(WIFI_STORAGE_RAM)!=ESP_OK||
       esp_wifi_set_mode(useSta?WIFI_MODE_APSTA:WIFI_MODE_AP)!=ESP_OK)return false;
    wifi_config_t a{};
    uint8_t mac[6]{};
    ESP_ERROR_CHECK(esp_read_mac(mac,ESP_MAC_WIFI_SOFTAP));
    std::snprintf(reinterpret_cast<char*>(a.ap.ssid),sizeof(a.ap.ssid),"MicroRobot-6-%02X%02X%02X",mac[3],mac[4],mac[5]);
    std::memcpy(a.ap.password,password.data(),password.size());
    a.ap.ssid_len=std::strlen(reinterpret_cast<const char*>(a.ap.ssid));
    a.ap.channel=1;
    a.ap.authmode=WIFI_AUTH_WPA2_PSK;
    a.ap.max_connection=3;
    a.ap.pmf_cfg.capable=true;
    if(esp_wifi_set_config(WIFI_IF_AP,&a)!=ESP_OK)return false;
    if(useSta){
        wifi_config_t s{};
        std::memcpy(s.sta.ssid,rememberedSsid.data(),std::strlen(rememberedSsid.data()));
        std::memcpy(s.sta.password,rememberedPwd.data(),std::strlen(rememberedPwd.data()));
        s.sta.threshold.authmode=WIFI_AUTH_WPA2_PSK;
        if(esp_wifi_set_config(WIFI_IF_STA,&s)!=ESP_OK)return false;
    }
    if(esp_wifi_start()!=ESP_OK)return false;
    // No logging of this material on HTTP, BLE, or a cloud service.
    std::printf("\n[mr6] Local USB console only. AP: %s\n[mr6] WPA2: %s\n[mr6] Visit http://192.168.4.1/ | Control code: %s\n\n",
                reinterpret_cast<char*>(a.ap.ssid),password.data(),token.data());
    return true;
}
esp_err_t beginServer(){
    httpd_config_t c=HTTPD_DEFAULT_CONFIG();
    c.stack_size=16384;
    c.max_open_sockets=6;
    c.recv_wait_timeout=2;
    c.send_wait_timeout=2;
    c.close_fn=closeSocket;
    auto rc=httpd_start(&server,&c);
    if(rc!=ESP_OK)return rc;
    httpd_uri_t i{}; i.uri="/";i.method=HTTP_GET;i.handler=getIndex;
    httpd_uri_t w{}; w.uri="/ws";w.method=HTTP_GET;w.is_websocket=true;w.handler=ws;w.ws_pre_handshake_cb=wsOrigin;
    httpd_uri_t o{}; o.uri="/api/ota";o.method=HTTP_POST;o.handler=ota;
    if((rc=httpd_register_uri_handler(server,&i))!=ESP_OK||
       (rc=httpd_register_uri_handler(server,&w))!=ESP_OK||
       (rc=httpd_register_uri_handler(server,&o))!=ESP_OK){httpd_stop(server); server=nullptr;}
    return rc;
}
}
