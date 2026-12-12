#pragma once
#include <array>
#include <cstdint>
#include "esp_err.h"
#include "driver/i2c_master.h"
#include "pwm_driver.hpp"
#include "oled.hpp"

namespace mr6 {
class Board {
public:
    struct Supply { bool valid = false; double volts = 0; double amps = 0; };
    esp_err_t init();
    bool stopOK() const;
    bool powerGood() const;
    void requestPower(bool on);
    void status(bool on);
    esp_err_t pulses(const std::array<int, 12>& microseconds);
    void cut();
    bool pwmHealthy() { return pwm_.healthy(); }
    Supply readSupply();
    void display(const OledStatus& s) { oled_.publish(s); }
private:
    esp_err_t readRegister(uint8_t reg, uint16_t& value);
    bool led_configured_=false;
    bool output_configured_ = false;
    ServoPwm pwm_;
    StatusOled oled_;
    i2c_master_bus_handle_t bus_ = nullptr;
    i2c_master_dev_handle_t ina_ = nullptr;
};
}
