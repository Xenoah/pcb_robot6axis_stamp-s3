#pragma once
#include <array>
#include <cstdint>
#include "esp_err.h"
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "driver/mcpwm_prelude.h"
namespace mr6 {
class ServoPwm {
public:
 static constexpr unsigned PORTS=12, FRAME_TICKS=20000, RESOLUTION_HZ=1000000;
 struct Diagnostics { uint32_t staged=0, late=0, failures=0, max_isr_us=0; };
 esp_err_t init();
 void permit(bool on);
 esp_err_t submit(const std::array<int,12>& us); // 0 allowed only on auxiliary ports 7..12.
 bool healthy(); // Call at least every 10 ms when permitted. Detects missing BOTH interrupts.
 Diagnostics diagnostics();
private:
 portMUX_TYPE lock_=portMUX_INITIALIZER_UNLOCKED;
 bool initialized_=false, permitted_=false, pending_=false, running_=false;
 unsigned channels_=0, seen_=0;
 int64_t pair_start_=0, last_pair_=0;
 uint16_t next_[12]{};
 Diagnostics diag_{};
 mcpwm_timer_handle_t timers_[2]{};
 mcpwm_sync_handle_t sync_[2]{};
 mcpwm_oper_handle_t operators_[6]{};
 mcpwm_cmpr_handle_t comparators_[12]{};
 mcpwm_gen_handle_t generators_[12]{};
 struct Context { ServoPwm* self; unsigned group; } ctx_[2]{{this,0},{this,1}};
 void IRAM_ATTR inhibitLocked();
 static bool IRAM_ATTR onFull(mcpwm_timer_handle_t,const mcpwm_timer_event_data_t*,void*);
 bool IRAM_ATTR frame(unsigned,const mcpwm_timer_event_data_t*);
};
}
