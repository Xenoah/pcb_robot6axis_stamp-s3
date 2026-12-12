#pragma once
#include "sdkconfig.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include <array>
#include <cstdint>
namespace mr6 {
struct OledStatus {
    std::array<int,6> commanded_tenths{};
    int millivolts=0,milliamps=0;
    uint8_t power=0;
    bool automatic=false,alarm=false,supply_valid=false,stop_ok=false,pg=false;
};
void oledLines(const OledStatus&, char (&lines)[8][22]);
void oledPixels(const char (&lines)[8][22], uint8_t (&buffer)[1024]);
class StatusOled {
public:
    void start(i2c_master_bus_handle_t);
    void publish(const OledStatus&);
private:
    portMUX_TYPE lock_=portMUX_INITIALIZER_UNLOCKED;
    OledStatus status_{};
    i2c_master_dev_handle_t display_=nullptr;
    static void task(void*);
    void run();
    bool commands(const uint8_t*,unsigned);
    bool show(const uint8_t (&)[1024]);
};
}
