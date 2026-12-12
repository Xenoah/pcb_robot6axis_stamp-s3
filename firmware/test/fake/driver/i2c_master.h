#pragma once
#include "fake_idf.hpp"
#include <cstddef>
using i2c_master_bus_handle_t=void*;using i2c_master_dev_handle_t=void*;
constexpr int I2C_ADDR_BIT_LEN_7=7;
struct i2c_device_config_t{int dev_addr_length=0,device_address=0,scl_speed_hz=0;};
esp_err_t i2c_master_bus_add_device(void*,const i2c_device_config_t*,void**);
esp_err_t i2c_master_bus_rm_device(void*);
esp_err_t i2c_master_transmit(void*,const uint8_t*,std::size_t,int);
