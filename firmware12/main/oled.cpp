#include "oled.hpp"
#include "freertos/task.h"
#include <cstring>
namespace mr6 {
void StatusOled::start(i2c_master_bus_handle_t bus){
#if CONFIG_MR6_SSD1306
    i2c_device_config_t c{};c.dev_addr_length=I2C_ADDR_BIT_LEN_7;c.device_address=CONFIG_MR6_SSD1306_ADDRESS;c.scl_speed_hz=100000;
    if(i2c_master_bus_add_device(bus,&c,&display_)!=ESP_OK)return;
    // Display failure is never an ARM source and never marks a bad supply good.
    if(xTaskCreate(task,"mr6_oled",4096,this,2,nullptr)!=pdPASS){i2c_master_bus_rm_device(display_);display_=nullptr;}
#else
    (void)bus;
#endif
}
void StatusOled::publish(const OledStatus& s){portENTER_CRITICAL(&lock_);status_=s;portEXIT_CRITICAL(&lock_);}
void StatusOled::task(void* p){static_cast<StatusOled*>(p)->run();}
bool StatusOled::commands(const uint8_t* data,unsigned n){
    if(n>31) return false;
    uint8_t packet[32]{};
    std::memcpy(packet+1,data,n);
    return i2c_master_transmit(display_,packet,n+1,5)==ESP_OK;
}
bool StatusOled::show(const uint8_t (&data)[1024]){
    for(unsigned page=0;page<8;++page){
        const uint8_t pos[]={uint8_t(0xb0+page),0x00,0x10};if(!commands(pos,3))return false;
        for(unsigned x=0;x<128;x+=16){
            uint8_t packet[17];packet[0]=0x40;std::memcpy(packet+1,data+page*128+x,16);
            // <=1.6 ms wire time @100kHz. Never one 1024-byte bus monopolization.
            if(i2c_master_transmit(display_,packet,sizeof packet,5)!=ESP_OK)return false;
            taskYIELD();
        }
    }
    return true;
}
void StatusOled::run(){
    const uint8_t init[]={0xae,0xd5,0x80,0xa8,0x3f,0xd3,0x00,0x40,0x8d,0x14,0x20,0x02,0xa1,0xc8,0xda,0x12,0x81,0x7f,0xd9,0xf1,0xdb,0x40,0xa4,0xa6};
    bool online=false;
    for(;;){
        if(!online){online=commands(init,sizeof init);}
        if(online){
            OledStatus s;portENTER_CRITICAL(&lock_);s=status_;portEXIT_CRITICAL(&lock_);
            char lines[8][22]{};uint8_t pixels[1024];oledLines(s,lines);oledPixels(lines,pixels);
            online=show(pixels);if(online){const uint8_t on=0xaf;online=commands(&on,1);}
        }
        vTaskDelay(pdMS_TO_TICKS(online?1000:5000));
    }
}
}
