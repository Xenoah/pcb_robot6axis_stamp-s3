#include "runtime.hpp"
#include "board.hpp"
#include "gate_policy.hpp"
#include "motion.hpp"
#include "aux_servo.hpp"
#include "power_profile.hpp"

#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <mutex>
#include <string>
#include <string_view>
#include <vector>

namespace mr6 {
namespace {
constexpr const char* TAG = "mr6";
constexpr auto OWNER_TIMEOUT_MS=safety::owner_ms, PHYSICAL_ARM_WINDOW_MS=safety::arm_ms, CONTROL_TIMING_MAX_MS=safety::control_ms;
constexpr uint32_t MONITOR_PERIOD_MS=50;
constexpr double ABS_UNARMED_V=0.5;
constexpr std::size_t MAX_POINTS=64;
static_assert(std::atomic<uint32_t>::is_always_lock_free);
constexpr uint32_t bit(uint32_t ix) { return 1u<<(ix-1); }
uint32_t nowMS(){return static_cast<uint32_t>(esp_timer_get_time()/1000);}
struct Calibration {int low=1100; int high=1900; int direction=1;};
struct Settings{
    Config axes=default_config();
    std::array<Calibration,6> pwm{};
    std::array<AuxConfig,6> aux{};
    Profile profile=Profile::SCurve;
};
struct Project {
    Settings cfg;
    Points points;
    std::string program="END";
};
using Power=safety::Stage;
using AsyncFault=safety::Fault;

std::mutex mux;
Board board;
Controller control;
AuxServos auxiliary;
Project project;
std::atomic<uint32_t> lastBeat{0}, lastTick{0}, powerUnsafe{0}, asyncFault{0};
Power power=Power::Off;
int owner=-1;
bool ready=false, otaBusy=false, otaAwaitReset=false;
bool autoMode=false, known=false;
uint32_t armStarted=0, lastSample=0, overStart=0;
Board::Supply supply;
double overridePct=20;
uint32_t inputs=0, manualOutputs=0;
std::string alarm;
std::deque<std::string> alarms;

void reportAlarm(const std::string& why) {
    if(why.empty()) return;
    if (alarm != why) {
        alarms.push_back(why);
        if (alarms.size()>12) alarms.pop_front();
    }
    alarm=why;
}
void off(const std::string& why={}) {
    powerUnsafe.store(0);
    board.cut();
    control.stop();
    auxiliary.stop();
    power=Power::Off;
    overStart=0;
    known=false;
    manualOutputs=0;
    reportAlarm(why);
}
void asyncCut(AsyncFault reason) {
    board.requestPower(false);
    uint32_t prior=0;
    asyncFault.compare_exchange_strong(prior,static_cast<uint32_t>(reason));
}
bool processAsyncFault() {
    auto fault=static_cast<AsyncFault>(asyncFault.exchange(0));
    switch(fault) {
        case AsyncFault::None:return false;
        case AsyncFault::StopOpen:off("外部停止入力が開きました");break;
        case AsyncFault::Heartbeat:off("通信監視で停止しました"); break;
        case AsyncFault::LostPG:off("サーボ電源正常信号が消失しました");break;
        case AsyncFault::ControlStall:off("制御周期異常で停止しました");break;
    }
    if(fault==AsyncFault::Heartbeat) owner=-1;
    return true;
}
cJSON* entry(const cJSON* p, const char* key){return cJSON_GetObjectItemCaseSensitive(p,key);}
bool number(const cJSON* p,double lo,double hi,double& out){
    if(!cJSON_IsNumber(p)||!std::isfinite(p->valuedouble)||p->valuedouble<lo||p->valuedouble>hi)return false;
    out=p->valuedouble;return true;
}
bool integer(const cJSON* p,int lo,int hi,int& out){
    double n=0; if(!number(p,lo,hi,n)||n!=std::floor(n))return false;
    out=static_cast<int>(n);return true;
}
bool readAxes(const cJSON* p, const Config& c, Axes& axes) {
    if(!cJSON_IsArray(p)||cJSON_GetArraySize(p)!=6)return false;
    for(int i=0;i<6;++i) if(!number(cJSON_GetArrayItem(p,i),c[i].min,c[i].max,axes[i]))return false;
    return true;
}
bool readCal(const cJSON* a, Calibration& p) {
    return integer(entry(a,"low_us"),500,2400,p.low) &&
           integer(entry(a,"high_us"),600,2500,p.high) && p.high>=p.low+100 &&
           integer(entry(a,"pwm_direction"),-1,1,p.direction) && p.direction!=0;
}
bool readAux(const cJSON* a,AuxConfig& c) {
    if(!cJSON_IsBool(entry(a,"configured")))return false;
    c.configured=cJSON_IsTrue(entry(a,"configured"));
    return number(entry(a,"min"),-180,180,c.min)&&number(entry(a,"max"),-180,180,c.max)&&
      number(entry(a,"deg_s"),1,90,c.deg_s)&&integer(entry(a,"low_us"),500,2400,c.low)&&
      integer(entry(a,"high_us"),600,2500,c.high)&&integer(entry(a,"pwm_direction"),-1,1,c.direction)&&c.valid();
}
cJSON* auxConfigJSON(const AuxConfig& c){
    auto* p=cJSON_CreateObject();cJSON_AddBoolToObject(p,"configured",c.configured);
    cJSON_AddNumberToObject(p,"min",c.min);cJSON_AddNumberToObject(p,"max",c.max);
    cJSON_AddNumberToObject(p,"deg_s",c.deg_s);cJSON_AddNumberToObject(p,"low_us",c.low);
    cJSON_AddNumberToObject(p,"high_us",c.high);cJSON_AddNumberToObject(p,"pwm_direction",c.direction);return p;
}
bool readSettings(const cJSON* j,Settings& c) {
    auto* p=entry(j,"axes");
    auto* s=cJSON_GetStringValue(entry(j,"profile"));
    if(!cJSON_IsArray(p)||cJSON_GetArraySize(p)!=6||!s)return false;
    if(std::strcmp(s,"SCurve")==0)c.profile=Profile::SCurve;
    else if(std::strcmp(s,"Trapezoid")==0)c.profile=Profile::Trapezoid;
    else return false;
    for(int i=0;i<6;++i) {
        auto* a=cJSON_GetArrayItem(p,i);
        auto& k=c.axes[i];
        if(!cJSON_IsObject(a)||!number(entry(a,"a"),-1000,1000,k.a)||!number(entry(a,"alpha"),-360,360,k.alpha)
           ||!number(entry(a,"d"),-1000,1000,k.d)||!number(entry(a,"offset"),-360,360,k.offset)
           ||!number(entry(a,"min"),-180,180,k.min)||!number(entry(a,"max"),-180,180,k.max)
           ||k.max<k.min+1||k.max-k.min>180||!number(entry(a,"deg_s"),1,180,k.deg_s)
           ||!number(entry(a,"direction"),-1,1,k.direction)||std::abs(k.direction)!=1||!readCal(a,c.pwm[i]))return false;
    }
    c.aux={}; // Old six-axis imports never retain auxiliary configuration/enables.
    if(auto* list=entry(j,"aux")){
      if(!cJSON_IsArray(list)||cJSON_GetArraySize(list)!=6)return false;
      for(unsigned i=0;i<6;++i)if(!readAux(cJSON_GetArrayItem(list,i),c.aux[i]))return false;
    }
    return true;
}
bool readProject(const cJSON* j, Project& p,std::string& err) {
    if(!cJSON_IsObject(j)) {err="project が必要です"; return false;}
    if(auto* s=entry(j,"config"); s && !readSettings(s,p.cfg)){err="軸設定が不正です";return false;}
    const char* code=cJSON_GetStringValue(entry(j,"program"));
    auto* pts=entry(j,"points");
    if(!code||std::strlen(code)>MAX_PROGRAM||!cJSON_IsObject(pts)) {err="points / program が不正・上限超過です";return false;}
    p.program=code;
    p.points.clear();
    const cJSON* row=nullptr;
    cJSON_ArrayForEach(row,pts) {
        if(!row->string||p.points.size()>=MAX_POINTS){err="教示点の上限は64点です";return false;}
        int n=0; const char* z=row->string; const char* end=z+std::strlen(z);
        auto conv=std::from_chars(z,end,n);
        Axes a{};
        if(conv.ec!=std::errc{}||conv.ptr!=end||n<1||n>999||*z=='0'||
           p.points.count(n)||!readAxes(row,p.cfg.axes,a)) {err="教示点番号・指令角度が不正です";return false;}
        p.points.emplace(n,a);
    }
    return true;
}
bool preflightOK(void*) {
    const uint32_t now=nowMS();
    return powerUnsafe.load()==2 && asyncFault.load()==0 &&
           now-lastBeat.load()<OWNER_TIMEOUT_MS && now-lastTick.load()<125 &&
           board.stopOK() && board.powerGood();
}
bool makeProjectController(const Project& p,Controller& candidate,std::string& err){
    // cfg may exclude 0 degrees. Set a virtual placeholder on a NEW, unwired
    // controller with an intermediate range covering zero, then narrow it
    // and validate the compiled program. This never changes actual PWM.
    Config extended=p.cfg.axes;
    Axes placeholder{};
    for(std::size_t i=0;i<extended.size();++i){
        const auto& k=p.cfg.axes[i];
        placeholder[i]=std::clamp(0.0,k.min,k.max);
        extended[i].min=std::min(0.0,k.min);
        extended[i].max=std::max(0.0,k.max);
    }
    if(!candidate.configure(extended,err)||!candidate.reset_position(placeholder,err)||
       !candidate.configure(p.cfg.axes,err)||!candidate.load(p.program,p.points,err))return false;
    candidate.set_profile(p.cfg.profile);
    candidate.set_override(overridePct);
    candidate.set_preflight_guard(preflightOK);
    return true;
}
cJSON* settingsJSON(const Settings& s) {
    auto* o=cJSON_CreateObject();
    auto* a=cJSON_AddArrayToObject(o,"axes");
    cJSON_AddStringToObject(o,"profile",s.profile==Profile::SCurve?"SCurve":"Trapezoid");
    for(std::size_t i=0;i<6;++i) {
        auto* p=cJSON_CreateObject(); cJSON_AddItemToArray(a,p);
        const auto& k=s.axes[i]; const auto& w=s.pwm[i];
        cJSON_AddNumberToObject(p,"a",k.a); cJSON_AddNumberToObject(p,"alpha",k.alpha);
        cJSON_AddNumberToObject(p,"d",k.d); cJSON_AddNumberToObject(p,"offset",k.offset);
        cJSON_AddNumberToObject(p,"min",k.min); cJSON_AddNumberToObject(p,"max",k.max);
        cJSON_AddNumberToObject(p,"deg_s",k.deg_s); cJSON_AddNumberToObject(p,"direction",k.direction);
        cJSON_AddNumberToObject(p,"low_us",w.low); cJSON_AddNumberToObject(p,"high_us",w.high);
        cJSON_AddNumberToObject(p,"pwm_direction",w.direction);
    }
    auto* aux=cJSON_AddArrayToObject(o,"aux");
    for(const auto& c:s.aux)cJSON_AddItemToArray(aux,auxConfigJSON(c));
    return o;
}
cJSON* pointsJSON(){
    auto* o=cJSON_CreateObject();
    for(const auto& [i,a]:project.points){
        char key[5]; std::snprintf(key,sizeof(key),"%d",i);
        cJSON_AddItemToObject(o,key,cJSON_CreateDoubleArray(a.data(),a.size()));
    }
    return o;
}
cJSON* projectJSON() {
    auto* p=cJSON_CreateObject();
    cJSON_AddItemToObject(p,"config",settingsJSON(project.cfg));
    cJSON_AddItemToObject(p,"points",pointsJSON()); cJSON_AddStringToObject(p,"program",project.program.c_str());
    return p;
}
bool applyProject(Project&& p,std::string& err) {
    Controller candidate;
    if(!makeProjectController(p,candidate,err))return false;
    control=std::move(candidate);
    project=std::move(p);
    auxiliary.stop();auxiliary.config=project.cfg.aux;
    known=false;
    return true;
}
bool saveProject(std::string& err) {
    auto* p=projectJSON(); char* str=cJSON_PrintUnformatted(p); cJSON_Delete(p);
    if(!str){err="Flash 用 JSON を作れません";return false;}
    const std::size_t n=std::strlen(str)+1;
    nvs_handle_t h{};
    esp_err_t rc=n>MAX_WIRE+1?ESP_ERR_INVALID_SIZE:nvs_open("robot",NVS_READWRITE,&h);
    if(rc==ESP_OK){rc=nvs_set_blob(h,"project",str,n); if(rc==ESP_OK)rc=nvs_commit(h); nvs_close(h);}
    cJSON_free(str);
    if(rc!=ESP_OK){err=std::string("Flash save: ")+esp_err_to_name(rc);return false;}
    return true;
}
bool loadProject(std::string& err) {
    nvs_handle_t h{};
    if(nvs_open("robot",NVS_READONLY,&h)!=ESP_OK){err="Flash に保存済みプログラムがありません";return false;}
    std::vector<char> buf(MAX_WIRE+1); std::size_t n=buf.size();
    auto rc=nvs_get_blob(h,"project",buf.data(),&n); nvs_close(h);
    if(rc!=ESP_OK||n==0||n>buf.size()||buf[n-1]!='\0'||!jsonDepthOK(buf.data(),n-1)){err="Flash のプロジェクトがありません／無効です";return false;}
    cJSON* p=cJSON_ParseWithLengthOpts(buf.data(),n,nullptr,true);
    Project checked;
    const bool ok=p&&readProject(p,checked,err)&&applyProject(std::move(checked),err);
    cJSON_Delete(p);
    if(!ok&&err.empty())err="Flash のプロジェクト解析失敗";
    return ok;
}
bool writePulse() {
    std::array<int,12> us{};
    const auto& q=control.axes();
    for(std::size_t i=0;i<6;++i){
        const auto& a=project.cfg.axes[i]; const auto& p=project.cfg.pwm[i];
        if(!std::isfinite(q[i])||q[i]<a.min-1e-7||q[i]>a.max+1e-7)return false;
        const double t=std::clamp((q[i]-a.min)/(a.max-a.min),0.0,1.0);
        us[i]=std::lround(p.low+(p.high-p.low)*(p.direction==1?t:1.0-t));
    }
    for(unsigned i=0;i<6;++i)us[i+6]=auxiliary.pulse(i);
    return board.pulses(us)==ESP_OK;
}
void guard(void*) {
    ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));
    for(;;){
        esp_task_wdt_reset();
        const uint32_t stage=powerUnsafe.load();
        if(stage){
            if(!board.pwmHealthy())asyncCut(AsyncFault::ControlStall);
            const uint32_t now=nowMS();
            const auto fault=safety::supervision(static_cast<Power>(stage),board.stopOK(),board.powerGood(),now,lastBeat.load(),lastTick.load());
            if(fault!=AsyncFault::None)asyncCut(fault);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
void timing(void*) {
    ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));
    uint32_t prev=nowMS();
    TickType_t wake=xTaskGetTickCount();
    for(;;){
        esp_task_wdt_reset();
        const uint32_t now=nowMS();
        {
            const std::lock_guard<std::mutex> hold(mux);
            const uint32_t t=nowMS();
            processAsyncFault();
            if(owner>=0&&t-lastBeat.load()>=OWNER_TIMEOUT_MS){off("通信監視で停止しました");owner=-1;}
            if(lastSample==0||t-lastSample>=MONITOR_PERIOD_MS){lastSample=t;supply=board.readSupply();}
            // Production power limits deliberately absent: no qualified 12 A
            // Basic-only monitor/cutoff. Never inherit the Rev D 5 A profile.
            if(power!=Power::Off)off(power_profile::hold);
            if(power==Power::On){
                if(t-lastTick.load()>=CONTROL_TIMING_MAX_MS)off("制御周期異常で停止しました");
                else {
                    control.tick(std::min<uint32_t>(now-prev,25)/1000.0,inputs);
                    if(!auxiliary.tick(std::min<uint32_t>(now-prev,25)/1000.0))off("補助サーボ指令異常");
                    if(!processAsyncFault()){
                        if(control.state()==Controller::State::Fault)off(std::string(control.error()));
                        else if(!board.stopOK()||!board.powerGood())off("PWM 直前に外部停止・電源条件が変化しました");
                        else if(!writePulse())off("PWM 指令範囲／出力異常");
                    }
                }
            }
            board.status(power==Power::On||(power==Power::WaitButton&&t%800<400)||
                         (!alarm.empty()&&power==Power::Off&&t%320<160));
            OledStatus view;
            for(unsigned i=0;i<6;++i)view.commanded_tenths[i]=static_cast<int>(std::lround(control.axes()[i]*10));
            view.power=static_cast<uint8_t>(power);view.automatic=autoMode;view.alarm=!alarm.empty();
            view.supply_valid=supply.valid;view.millivolts=static_cast<int>(std::lround(supply.volts*1000));
            view.milliamps=static_cast<int>(std::lround(supply.amps*1000));view.stop_ok=board.stopOK();view.pg=board.powerGood();
            board.display(view); // Snapshot only; I2C runs in the separate low-priority display task.
            lastTick.store(t);
        }
        prev=now;
        vTaskDelayUntil(&wake,pdMS_TO_TICKS(20));
    }
}
cJSON* getStateUnlocked() {
    auto* p=cJSON_CreateObject();
    cJSON_AddStringToObject(p,"type","state");
    cJSON_AddNumberToObject(p,"servo_ports",12);
    cJSON_AddBoolToObject(p,"power_profile_ready",power_profile::qualified);
    cJSON_AddStringToObject(p,"power_hold",power_profile::hold);
    auto* aux=cJSON_AddArrayToObject(p,"aux");
    for(unsigned i=0;i<6;++i){
      auto* row=auxConfigJSON(auxiliary.config[i]);auto& st=auxiliary.state[i];
      cJSON_AddNumberToObject(row,"port",i+7);cJSON_AddBoolToObject(row,"enabled",st.enabled);
      if(st.enabled){cJSON_AddNumberToObject(row,"command_deg",st.command);cJSON_AddNumberToObject(row,"target_deg",st.target);}
      else{cJSON_AddNullToObject(row,"command_deg");cJSON_AddNullToObject(row,"target_deg");}
      cJSON_AddNullToObject(row,"actual_deg");cJSON_AddItemToArray(aux,row);
    }
    cJSON_AddStringToObject(p,"mode",autoMode?"AUTO":"TEACH");
    cJSON_AddItemToObject(p,"axes",cJSON_CreateDoubleArray(control.axes().data(),6));
    const auto pose=control.pose(); cJSON_AddItemToObject(p,"pose",cJSON_CreateDoubleArray(pose.data(),6));
    cJSON_AddBoolToObject(p,"armed",power==Power::On);
    cJSON_AddBoolToObject(p,"pending_arm",power==Power::WaitButton);
    cJSON_AddBoolToObject(p,"stop_ok",board.stopOK()); cJSON_AddBoolToObject(p,"power_good",board.powerGood());
    cJSON_AddBoolToObject(p,"position_known",known);
    cJSON_AddNullToObject(p,"actual_angles");
    const auto st=control.state();
    cJSON_AddStringToObject(p,"status",st==Controller::State::Running?"RUN":st==Controller::State::Paused?"PAUSED":"IDLE");
    if(alarm.empty())cJSON_AddNullToObject(p,"alarm"); else cJSON_AddStringToObject(p,"alarm",alarm.c_str());
    cJSON* a=cJSON_AddArrayToObject(p,"alarm_history");
    for(const auto& s:alarms)cJSON_AddItemToArray(a,cJSON_CreateString(s.c_str()));
    if(supply.valid){
        cJSON_AddNumberToObject(p,"millivolts",std::lround(1000*supply.volts)); cJSON_AddNumberToObject(p,"milliamps",std::lround(1000*supply.amps));
    }else {cJSON_AddNullToObject(p,"millivolts"); cJSON_AddNullToObject(p,"milliamps");}
    cJSON_AddNumberToObject(p,"percent",overridePct); cJSON_AddNumberToObject(p,"line",control.line());
    const uint32_t out=manualOutputs|control.outputs();
    cJSON* di=cJSON_AddArrayToObject(p,"di"); cJSON* dout=cJSON_AddArrayToObject(p,"do");
    for(int i=1;i<=16;++i){cJSON_AddItemToArray(di,cJSON_CreateBool(inputs&bit(i))); cJSON_AddItemToArray(dout,cJSON_CreateBool(out&bit(i)));}
    cJSON_AddItemToObject(p,"points",pointsJSON()); cJSON_AddStringToObject(p,"program",project.program.c_str());
    cJSON_AddItemToObject(p,"config",settingsJSON(project.cfg));
    return p;
}
}

bool jsonDepthOK(const char* p,size_t n){
    int d=0; bool quote=false,escaped=false;
    for(size_t i=0;i<n;++i){
        const char c=p[i]; if(c=='\0')return false;
        if(quote){if(escaped)escaped=false;else if(c=='\\')escaped=true;else if(c=='"')quote=false;}
        else if(c=='"')quote=true;
        else if(c=='{'||c=='['){if(++d>16)return false;}
        else if(c=='}'||c==']'){if(--d<0)return false;}
    }
    return d==0&&!quote;
}
void initRuntime(){
    esp_err_t rc=nvs_flash_init();
    if(rc!=ESP_OK) ESP_LOGE(TAG,"NVS init: %s; not erasing",esp_err_to_name(rc));
    const std::lock_guard<std::mutex> hold(mux);
    ready=board.init()==ESP_OK;
    board.cut();
    std::string err;
    if(!control.configure(project.cfg.axes,err)||!control.load(project.program,project.points,err))reportAlarm(err);
    control.set_profile(project.cfg.profile); control.set_override(overridePct);
    control.set_preflight_guard(preflightOK);
    if(rc==ESP_OK) {
        std::string e;
        if(!loadProject(e))ESP_LOGI(TAG,"No saved project loaded: %s",e.c_str());
    }
    if(!ready)reportAlarm("GPIO/PWM/I2C 初期化エラー");
    lastTick.store(nowMS());
    if(xTaskCreatePinnedToCore(guard,"mr6_guard",3072,nullptr,12,nullptr,0)!=pdPASS||
       xTaskCreatePinnedToCore(timing,"mr6_motion",8192,nullptr,7,nullptr,1)!=pdPASS){
        ready=false;off("制御タスク起動エラー");
    }
}
bool claim(int fd) {
    const std::lock_guard<std::mutex> hold(mux);
    processAsyncFault();
    const auto now=nowMS();
    const auto action=safety::claim(owner,fd,now,lastBeat.load());
    if(action==safety::Claim::Deny)return false;
    // Re-authentication of a live lease cannot refresh it; only ping does.
    if(action==safety::Claim::Keep)return true;
    // Expiry invalidates even the SAME fd. Re-auth cannot preserve arm/pose.
    off(action==safety::Claim::Expired?"通信監視で停止しました":"");
    autoMode=false;
    inputs=0;
    owner=fd;
    lastBeat.store(now);
    return true;
}
void disconnect(int fd){
    const std::lock_guard<std::mutex> hold(mux);
    if(owner==fd){off();owner=-1;inputs=0;}
}
bool authenticated(int fd){
    const std::lock_guard<std::mutex> hold(mux);
    return owner==fd&&nowMS()-lastBeat.load()<OWNER_TIMEOUT_MS;
}
cJSON* readState(int fd){
    const std::lock_guard<std::mutex> hold(mux);
    return owner==fd?getStateUnlocked():nullptr;
}
std::string bleSnapshot(){
    const std::lock_guard<std::mutex> hold(mux);
    char buf[160];
    if(supply.valid)std::snprintf(buf,sizeof(buf),"{\"armed\":%s,\"stop_ok\":%s,\"mv\":%ld,\"ma\":%ld}",power==Power::On?"true":"false",board.stopOK()?"true":"false",std::lround(1000*supply.volts),std::lround(1000*supply.amps));
    else std::snprintf(buf,sizeof(buf),"{\"armed\":%s,\"stop_ok\":%s,\"mv\":null,\"ma\":null}",power==Power::On?"true":"false",board.stopOK()?"true":"false");
    return buf;
}
bool beginOTA(std::string& err){
    const std::lock_guard<std::mutex> hold(mux);
    if(otaBusy||otaAwaitReset||power!=Power::Off||board.stopOK()||board.powerGood()){
        err="OTA 前に外部停止を押し、サーボ電源を OFF にしてください";return false;
    }
    otaBusy=true;
    off();
    return true;
}
bool otaStillSafe(){
    const std::lock_guard<std::mutex> hold(mux);
    return otaBusy&&power==Power::Off&&!board.stopOK()&&!board.powerGood();
}
void endOTA(bool pendingReboot){
    const std::lock_guard<std::mutex> hold(mux);
    otaBusy=false;otaAwaitReset=pendingReboot;
    if(pendingReboot)reportAlarm("OTA 検証済み。外部停止のまま本体を再起動してください");
}
cJSON* execute(int fd,const cJSON* req,std::string& err){
    const std::lock_guard<std::mutex> hold(mux);
    auto* opString=cJSON_GetStringValue(entry(req,"op"));
    auto reject=[&](const char* why)->cJSON*{err=why;return nullptr;};
    processAsyncFault();
    if(owner!=fd||nowMS()-lastBeat.load()>=OWNER_TIMEOUT_MS){
        if(owner==fd){off("通信監視で停止しました");owner=-1;}
        return reject("有効な操作セッションがありません");
    }
    if(!opString)return reject("op がありません");
    const std::string_view op(opString);
    if(op=="ping"){lastBeat.store(nowMS());return nullptr;}
    if(op=="state")return getStateUnlocked();
    if(op=="stop"||op=="disarm"){off(op=="stop"?"ブラウザ停止指令":"");return nullptr;}
    if(otaBusy||otaAwaitReset)return reject("OTA のため操作をロックしています");

    const bool idle=control.state()==Controller::State::Idle;
    if(op=="mode") {
        auto* m=cJSON_GetStringValue(entry(req,"mode"));
        if(!m||(std::strcmp(m,"TEACH")&&std::strcmp(m,"AUTO")))return reject("TEACH / AUTO を指定してください");
        const bool next=std::strcmp(m,"AUTO")==0;
        if(next!=autoMode){off();autoMode=next;}
        return nullptr;
    }
    if(op=="arm"){
        if(!power_profile::qualified)return reject(power_profile::hold);
        if(!ready||power!=Power::Off||!idle||!board.stopOK()||board.powerGood()||
           !supply.valid||supply.volts>ABS_UNARMED_V)return reject("外部停止・サーボ電源・電源監視を確認してください");
        Axes q{};
        if(!cJSON_IsTrue(entry(req,"pose_confirmed"))||!readAxes(entry(req,"axes"),project.cfg.axes,q))
            return reject("安全な始動姿勢の目視確認と 6 軸の入力を行ってください");
        if(!control.reset_position(q,err))return nullptr;
        // Arm only raises the hardware permit. The clock-edge physical ARM
        // latch on the PCB is the separate permission to enable the rail.
        known=false;
        armStarted=nowMS();
        lastTick.store(armStarted);
        power=Power::WaitButton;
        powerUnsafe.store(1);
        board.requestPower(true);
        if(!board.stopOK()||asyncFault.load()){
            off("ARM 直前の停止条件");
            return reject("ARM 直前に停止条件が変化しました");
        }
        alarm.clear();
        return nullptr;
    }
    if(op=="aux_config"||op=="aux_enable"||op=="aux_move"||op=="aux_disable"){
        int port=0;if(!integer(entry(req,"port"),7,12,port))return reject("補助ポートは7–12です");
        const unsigned i=port-7;
        if(op=="aux_disable"){auxiliary.disable(i);return nullptr;}
        if(op=="aux_config"){
            AuxConfig c;
            if(!readAux(entry(req,"config"),c)||!idle||!auxiliary.configure(i,c,power==Power::Off&&!board.powerGood()))return reject("電源OFFで有効な補助校正値を指定してください");
            project.cfg.aux[i]=c;return nullptr;
        }
        double q=0;if(!number(entry(req,"angle"),-180,180,q))return reject("補助指令角度が不正です");
        const bool allowed=!autoMode&&power==Power::On&&known&&idle&&power_profile::qualified;
        bool ok=op=="aux_enable"?auxiliary.enable(i,q,allowed,cJSON_IsTrue(entry(req,"pose_confirmed"))):auxiliary.move(i,q,allowed);
        if(!ok)return reject("補助校正・始動姿勢確認・TEACH/ARM条件を確認してください");
        return nullptr;
    }
    if(op=="override"){
        double p=0;
        if(!number(entry(req,"percent"),1,100,p))return reject("速度は 1–100 % で指定してください");
        control.set_override(p);overridePct=p;
        return nullptr;
    }
    if(op=="set_di"||op=="set_do"){
        int i=0; auto* v=entry(req,"value");
        if(!integer(entry(req,"index"),1,16,i)||!cJSON_IsBool(v))return reject("仮想 I/O 番号・値が不正です");
        if(op=="set_do"&&!idle)return reject("自動運転中は手動 DO を変更できません");
        auto& mask=op=="set_di"?inputs:manualOutputs;
        if(cJSON_IsTrue(v))mask|=bit(i); else mask&=~bit(i);
        return nullptr;
    }
    if(op=="program"){
        auto* code=cJSON_GetStringValue(entry(req,"program"));
        if(!idle||!code||std::strlen(code)>MAX_PROGRAM)return reject("停止中のみ。プログラム上限は 6144 バイトです");
        if(control.load(code,project.points,err))project.program=code;
        return nullptr;
    }
    if(op=="save"||op=="load"||op=="import"){
        if(power!=Power::Off||board.powerGood()||!idle)return reject("先にサーボを無通電にしてください");
        if(op=="save"){
            Controller candidate;
            if(makeProjectController(project,candidate,err))saveProject(err);
            return nullptr;
        }
        if(op=="load"){if(loadProject(err))off();return nullptr;}
        Project candidate=project;
        if(readProject(entry(req,"project"),candidate,err)&&applyProject(std::move(candidate),err))off();
        return nullptr;
    }
    if(op=="teach"||op=="remove_point"||op=="goto"){
        int p=0;
        if(!integer(entry(req,"point"),1,999,p))return reject("教示番号は 1–999 で指定してください");
        if(op=="remove_point"){
            if(!idle||!project.points.erase(p))return reject("停止中に既存の点を指定してください");
            return nullptr;
        }
        if(!idle||autoMode||power!=Power::On||!known)return reject("TEACH・ARM 済み・停止中のみ操作できます");
        if(op=="teach"){
            if(!project.points.count(p)&&project.points.size()>=MAX_POINTS)return reject("教示点の上限は 64 点です");
            project.points[p]=control.axes(); return nullptr;
        }
        auto point=project.points.find(p);
        if(point==project.points.end())return reject("教示点がありません");
        control.jog_joint(point->second,30,err);return nullptr;
    }
    if(op=="joint_jog"||op=="cart_jog"){
        if(autoMode||power!=Power::On||!known||!idle)return reject("TEACH・ARM 済み・停止中のみ JOG できます");
        int ax=0; double d=0;
        if(op=="joint_jog"){
            if(!integer(entry(req,"axis"),1,6,ax)||!number(entry(req,"delta"),-5,5,d)||d==0)
                return reject("JOG は 1 指令につき最大 ±5° です");
            Axes q=control.axes(); q[ax-1]+=d; control.jog_joint(q,30,err);
        }else{
            const char* frame=cJSON_GetStringValue(entry(req,"frame"));
            if(!integer(entry(req,"axis"),0,5,ax)||!number(entry(req,"delta"),-5,5,d)||d==0||
                !frame||(std::strcmp(frame,"base")&&std::strcmp(frame,"tool")))
                return reject("座標・軸・増分(最大 ±5 mm / ±5°)を確認してください");
            control.jog_pose(offset_pose(control.pose(),ax,d,std::strcmp(frame,"tool")==0),10,err);
        }
        return nullptr;
    }
    if(op=="run"||op=="step"||op=="pause"||op=="resume"){
        if(!autoMode||power!=Power::On||!known)return reject("AUTO・ARM 済みが必要です");
        if(op=="pause"){if(!control.pause())err="再生中ではありません";return nullptr;}
        if(op=="resume"){if(!control.resume())err="一時停止中ではありません";return nullptr;}
        if(!idle&&!(op=="step"&&control.state()==Controller::State::Paused))return reject("再生動作が完了していません");
        // Refresh point resolution and command validation at program start.
        if(idle){manualOutputs=0;if(!control.load(project.program,project.points,err))return nullptr;}
        control.start(op=="step",err);return nullptr;
    }
    if(op=="wifi"){
        if(power!=Power::Off||board.powerGood())return reject("Wi-Fi 設定変更前にサーボを無通電にしてください");
        auto* ap=entry(req,"ap_only");
        const bool only=cJSON_IsTrue(ap);
        const char* ssid=cJSON_GetStringValue(entry(req,"ssid"));
        const char* pwd=cJSON_GetStringValue(entry(req,"password"));
        if(!cJSON_IsBool(ap)||(!only&&(!ssid||std::strlen(ssid)<1||std::strlen(ssid)>32||
                                      !pwd||std::strlen(pwd)<8||std::strlen(pwd)>63)))return reject("WPA2 の SSID/パスワードを指定してください");
        nvs_handle_t h{};
        auto rc=nvs_open("robot",NVS_READWRITE,&h);
        if(rc==ESP_OK){
            rc=nvs_set_str(h,"sta_ssid",only?"":ssid);
            if(rc==ESP_OK)rc=nvs_set_str(h,"sta_pwd",only?"":pwd);
            if(rc==ESP_OK)rc=nvs_commit(h);
            nvs_close(h);
        }
        if(rc!=ESP_OK)err=std::string("Wi-Fi save: ")+esp_err_to_name(rc);
        return nullptr;
    }
    return reject("未対応の操作です");
}
}

extern "C" void app_main(){
    mr6::initRuntime();
    if (mr6::beginWiFi()) ESP_ERROR_CHECK(mr6::beginServer());
    mr6::beginBLE();
}
