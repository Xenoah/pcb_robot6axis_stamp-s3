#include "board.hpp"
#include "driver/gpio.h"

#include "esp_check.h"
#include <algorithm>

namespace mr6 {
namespace {
// Stamp-S3A S007-V033 PWM study only. Carrier is NOT released for assembly or energizing.
// INA226 driver retained pending a qualified Basic-only monitoring redesign.
constexpr const char* TAG = "mr6-board";
constexpr gpio_num_t STOP_OK = GPIO_NUM_15, SERVO_REQ = GPIO_NUM_10, SERVO_PG = GPIO_NUM_11, STATUS = GPIO_NUM_14;
constexpr double SHUNT_OHMS = 0.010;
}
esp_err_t Board::init() {
    // Preload a low output latch, then configure GPIO. The PCB has a separate
    // physical pull-down for the interval before firmware/pin mux is running.
    gpio_set_level(SERVO_REQ, 0);
    gpio_config_t req{};
    req.pin_bit_mask = 1ULL << SERVO_REQ;
    req.mode = GPIO_MODE_OUTPUT;
    ESP_RETURN_ON_ERROR(gpio_config(&req), TAG, "SERVO_REQ configuration");
    output_configured_ = true;
    requestPower(false);

    gpio_config_t statusPin{};
    statusPin.pin_bit_mask=1ULL<<STATUS;
    statusPin.mode=GPIO_MODE_OUTPUT;
    led_configured_=gpio_config(&statusPin)==ESP_OK;
    status(false);

    gpio_config_t inp{};
    inp.pin_bit_mask = (1ULL << STOP_OK) | (1ULL << SERVO_PG);
    inp.mode = GPIO_MODE_INPUT;
    inp.pull_down_en = GPIO_PULLDOWN_ENABLE;
    ESP_RETURN_ON_ERROR(gpio_config(&inp), TAG, "STOP / power good configuration");

    ESP_RETURN_ON_ERROR(pwm_.init(), TAG, "servo PWM backend");

    i2c_master_bus_config_t bus{};
    bus.i2c_port = I2C_NUM_0;
    bus.sda_io_num = GPIO_NUM_12;
    bus.scl_io_num = GPIO_NUM_13;
    bus.clk_source = I2C_CLK_SRC_DEFAULT;
    bus.glitch_ignore_cnt = 7;
    // External pull-ups to the always-on 3.3 V supply are required.
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus, &bus_), TAG, "I2C master configuration");
    i2c_device_config_t dev{};
    dev.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev.device_address = 0x40;
    dev.scl_speed_hz = 100000;
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bus_, &dev, &ina_), TAG, "INA226 address configuration");
    oled_.start(bus_);
    return ESP_OK;
}
bool Board::stopOK() const { return gpio_get_level(STOP_OK) != 0; }
bool Board::powerGood() const { return gpio_get_level(SERVO_PG) != 0; }
void Board::requestPower(bool on) {
    if(!on){ if(output_configured_)gpio_set_level(SERVO_REQ,0);pwm_.permit(false); }
    else if(output_configured_){pwm_.permit(true);}
}
void Board::status(bool on) { if(led_configured_) gpio_set_level(STATUS,on?1:0); }
void Board::cut() { requestPower(false); }
esp_err_t Board::pulses(const std::array<int, 6>& us) { return pwm_.submit(us); }
esp_err_t Board::readRegister(uint8_t reg, uint16_t& value) {
    if (!ina_) return ESP_ERR_INVALID_STATE;
    uint8_t b[2]{};
    auto err=i2c_master_transmit_receive(ina_,&reg,1,b,2,8);
    if (err==ESP_OK) value=static_cast<uint16_t>((b[0]<<8)|b[1]);
    return err;
}
Board::Supply Board::readSupply() {
    // The shunt-voltage ADC works without the CAL register; the bus-voltage ADC
    // senses the switched rail. Require the TI manufacturer ID (0x5449).
    uint16_t id=0, die=0, sv=0, bv=0;
    if(readRegister(0xfe,id)!=ESP_OK || id!=0x5449 ||
       readRegister(0xff,die)!=ESP_OK || (die & 0xfff0)!=0x2260 ||
       readRegister(0x01,sv)!=ESP_OK || readRegister(0x02,bv)!=ESP_OK) return {};
    return {true, bv*0.00125, static_cast<int16_t>(sv)*0.0000025/SHUNT_OHMS};
}
}
