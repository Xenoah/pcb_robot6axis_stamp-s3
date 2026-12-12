#pragma once
#include <array>
#include <cstdint>
#include "sdkconfig.h"
#include "esp_err.h"
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#if CONFIG_MR6_PWM_MCPWM
#include "driver/mcpwm_prelude.h"
#endif
namespace mr6 {
// One Board owns this object for the lifetime of the application. No dynamic
// allocation, logging or STL containers are used by the frame interrupt.
class ServoPwm {
public:
    static constexpr unsigned AXES=6, FRAME_TICKS=20000, RESOLUTION_HZ=1000000;
    struct Diagnostics { uint32_t staged=0, late=0, failures=0, max_isr_us=0; };
    esp_err_t init();
    void permit(bool on); // false invalidates queued work; true never emits PWM.
    esp_err_t submit(const std::array<int,6>& us);
    Diagnostics diagnostics();
private:
    portMUX_TYPE lock_=portMUX_INITIALIZER_UNLOCKED;
    bool initialized_=false, permitted_=false, pending_=false, fault_=false, running_=false;
    unsigned channels_=0;
    uint16_t next_[6]{};
    Diagnostics diag_{};
    void IRAM_ATTR inhibitLocked();
#if CONFIG_MR6_PWM_MCPWM
    mcpwm_timer_handle_t timer_=nullptr;
    mcpwm_oper_handle_t operators_[3]{};
    mcpwm_cmpr_handle_t comparators_[6]{};
    mcpwm_gen_handle_t generators_[6]{};
    static bool IRAM_ATTR onFull(mcpwm_timer_handle_t,const mcpwm_timer_event_data_t*,void*);
    bool IRAM_ATTR frame(const mcpwm_timer_event_data_t*);
#endif
};
}
