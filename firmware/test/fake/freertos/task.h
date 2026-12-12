#pragma once
#include "fake_idf.hpp"
#define pdPASS 1
#define pdMS_TO_TICKS(x) (x)
int xTaskCreate(void(*)(void*),const char*,unsigned,void*,unsigned,void*);
void vTaskDelay(unsigned);
inline void taskYIELD(){}
