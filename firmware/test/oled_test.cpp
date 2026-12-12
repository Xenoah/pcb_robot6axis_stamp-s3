#include "oled.hpp"
#include <vector>
#include <cstring>
#include <iostream>
#include <fstream>
#include <cassert>
static void(*taskfn)(void*)=nullptr;static void* taskarg=nullptr;
static std::vector<std::vector<uint8_t>> packets;static unsigned delay=0;static bool nack=false;
int xTaskCreate(void(*fn)(void*),const char*,unsigned stack,void* ctx,unsigned prio,void*){assert(stack>=4096&&prio==2);taskfn=fn;taskarg=ctx;return 1;}
void vTaskDelay(unsigned t){delay=t;throw 1;}
esp_err_t i2c_master_bus_add_device(void*,const i2c_device_config_t* c,void** d){assert(c->device_address==0x3c&&c->scl_speed_hz==100000);*d=reinterpret_cast<void*>(1);return ESP_OK;}
esp_err_t i2c_master_bus_rm_device(void*){return ESP_OK;}
esp_err_t i2c_master_transmit(void*,const uint8_t* data,std::size_t n,int timeout){assert(n<=32&&timeout==5);packets.emplace_back(data,data+n);return nack?ESP_FAIL:ESP_OK;}
int main(int argc,char** argv){
 mr6::OledStatus s;s.commanded_tenths={-900,123,456,789,-333,1800};s.power=2;s.automatic=true;s.supply_valid=true;s.millivolts=5500;s.milliamps=2150;s.stop_ok=true;s.pg=true;
 char lines[8][22]{};mr6::oledLines(s,lines);for(auto& l:lines)assert(std::strlen(l)<=21);
 assert(std::strstr(lines[0],"CMD")&&std::strstr(lines[1],"AUTO ON"));assert(std::strstr(lines[7],"NOT FEEDBACK"));
 uint8_t buf[1024];mr6::oledPixels(lines,buf);
 if(argc>1){std::ofstream f(argv[1],std::ios::binary);f<<"P1\n128 64\n";for(unsigned y=0;y<64;++y){for(unsigned x=0;x<128;++x)f<<((buf[(y/8)*128+x]>>(y%8))&1)<<' ';f<<'\n';}}
 mr6::StatusOled oled;oled.publish(s);oled.start(nullptr);assert(taskfn);
 try{taskfn(taskarg);}catch(int){}
 assert(delay==1000);assert(packets.size()==74); // init + 8*(page + 8 data chunks) + ON.
 assert(packets.front()[0]==0&&packets.front()[1]==0xae);assert(packets.back()==std::vector<uint8_t>({0,0xaf}));
 unsigned page=0,x=0,dataCount=0;
 for(const auto& p:packets){if(p[0]==0x40){assert(p.size()==17);for(unsigned k=1;k<p.size();++k)assert(p[k]==buf[page*128+x++]);++dataCount;if(x==128){++page;x=0;}}}
 assert(page==8&&dataCount==64);
 nack=true;packets.clear();delay=0;mr6::StatusOled missing;missing.start(nullptr);try{taskfn(taskarg);}catch(int){}
 assert(delay==5000&&packets.size()==1);
 s.supply_valid=false;s.alarm=true;s.stop_ok=false;s.pg=false;s.power=0;mr6::oledLines(s,lines);assert(std::strstr(lines[5],"UNKNOWN")&&std::strstr(lines[6],"OPEN")&&std::strstr(lines[7],"ALARM"));
 std::cout<<"SSD1306 host: 1024 framebuffer bytes + 74 bounded I2C packets, offline backoff, read-only status labels passed; no hardware tested\n";
}
