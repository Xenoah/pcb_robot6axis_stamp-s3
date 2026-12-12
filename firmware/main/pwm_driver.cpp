#include "pwm_driver.hpp"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_timer.h"
#include "soc/soc_caps.h"
namespace mr6 {
namespace {
constexpr int pins[6]={4,5,6,7,8,9};
constexpr gpio_num_t REQ=GPIO_NUM_10, STOP=GPIO_NUM_15, PG=GPIO_NUM_11;
constexpr unsigned LEDC_PERIOD_TICKS=1u<<14;
#if CONFIG_MR6_PWM_MCPWM
static_assert(SOC_MCPWM_OPERATORS_PER_GROUP>=3 && SOC_MCPWM_COMPARATORS_PER_OPERATOR>=2 && SOC_MCPWM_GENERATORS_PER_OPERATOR>=2);
#else
static_assert(SOC_LEDC_CHANNEL_NUM>=6); // S3 has 8; this robot uses 6 of them.
#endif
}
esp_err_t ServoPwm::init() {
    if(initialized_)return ESP_ERR_INVALID_STATE;
    // REQ is preloaded LOW by Board. Also preload each PWM GPIO LOW before muxing.
    gpio_config_t io{}; io.mode=GPIO_MODE_OUTPUT;
    for(int p:pins){gpio_set_level(static_cast<gpio_num_t>(p),0);io.pin_bit_mask|=1ULL<<p;}
    esp_err_t e=gpio_config(&io); if(e!=ESP_OK)return e;
#if CONFIG_MR6_PWM_MCPWM
    // IDF 5.5.3 divides period_ticks by 2 in UP_DOWN mode: peak=10000,
    // zero-to-zero=20000 us. Only UP compare actions are installed.
    mcpwm_timer_config_t t{};t.group_id=0;t.clk_src=MCPWM_TIMER_CLK_SRC_DEFAULT;
    t.resolution_hz=RESOLUTION_HZ;t.period_ticks=FRAME_TICKS;
    t.count_mode=MCPWM_TIMER_COUNT_MODE_UP_DOWN;t.intr_priority=3;
    e=mcpwm_new_timer(&t,&timer_);if(e!=ESP_OK)return e;
    for(unsigned op=0;op<3;++op){
        mcpwm_operator_config_t o{};o.group_id=0;
        e=mcpwm_new_operator(&o,&operators_[op]);if(e!=ESP_OK)return e;
        e=mcpwm_operator_connect_timer(operators_[op],timer_);if(e!=ESP_OK)return e;
        for(unsigned j=0;j<2;++j){
            const unsigned i=op*2+j;
            mcpwm_comparator_config_t c{};c.flags.update_cmp_on_tez=true;
            e=mcpwm_new_comparator(operators_[op],&c,&comparators_[i]);if(e!=ESP_OK)return e;
            e=mcpwm_comparator_set_compare_value(comparators_[i],1500);if(e!=ESP_OK)return e;
            mcpwm_generator_config_t g{};g.gen_gpio_num=pins[i];
            e=mcpwm_new_generator(operators_[op],&g,&generators_[i]);if(e!=ESP_OK)return e;
            ++channels_;
            e=mcpwm_generator_set_force_level(generators_[i],0,true);if(e!=ESP_OK)return e;
            e=mcpwm_generator_set_action_on_timer_event(generators_[i],
                MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,MCPWM_TIMER_EVENT_EMPTY,MCPWM_GEN_ACTION_HIGH));if(e!=ESP_OK)return e;
            e=mcpwm_generator_set_action_on_compare_event(generators_[i],
                MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,comparators_[i],MCPWM_GEN_ACTION_LOW));if(e!=ESP_OK)return e;
        }
    }
    mcpwm_timer_event_callbacks_t cb{};cb.on_full=onFull;
    e=mcpwm_timer_register_event_callbacks(timer_,&cb,this);if(e!=ESP_OK)return e;
    e=mcpwm_timer_enable(timer_);if(e!=ESP_OK)return e;
    // Forced LOW remains active across start. A timer running is not permission.
    e=mcpwm_timer_start_stop(timer_,MCPWM_TIMER_START_NO_STOP);if(e!=ESP_OK)return e;
#else
    ledc_timer_config_t t{};t.speed_mode=LEDC_LOW_SPEED_MODE;t.duty_resolution=LEDC_TIMER_14_BIT;
    t.timer_num=LEDC_TIMER_0;t.freq_hz=50;t.clk_cfg=LEDC_USE_APB_CLK;
    e=ledc_timer_config(&t);if(e!=ESP_OK)return e;
    for(unsigned i=0;i<6;++i){
        ledc_channel_config_t c{};c.gpio_num=pins[i];c.speed_mode=LEDC_LOW_SPEED_MODE;
        c.channel=static_cast<ledc_channel_t>(i);c.timer_sel=LEDC_TIMER_0;c.duty=0;
        e=ledc_channel_config(&c);if(e!=ESP_OK)return e;++channels_;
    }
#endif
    portENTER_CRITICAL(&lock_);initialized_=true;portEXIT_CRITICAL(&lock_);
    return ESP_OK;
}
void IRAM_ATTR ServoPwm::inhibitLocked() {
    permitted_=false;pending_=false;running_=false;
    gpio_set_level(REQ,0);
#if CONFIG_MR6_PWM_MCPWM
    for(unsigned i=0;i<channels_;++i){
        if(mcpwm_generator_set_force_level(generators_[i],0,true)!=ESP_OK)++diag_.failures;
    }
#else
    // Keep LEDC mux configured so fresh ARM can update duty after a stop.
    for(unsigned i=0;i<channels_;++i){
        const auto c=static_cast<ledc_channel_t>(i);
        if(ledc_set_duty(LEDC_LOW_SPEED_MODE,c,0)!=ESP_OK || ledc_update_duty(LEDC_LOW_SPEED_MODE,c)!=ESP_OK)++diag_.failures;
    }
#endif
}
void ServoPwm::permit(bool on) {
    portENTER_CRITICAL(&lock_);
    if(!on){inhibitLocked();}
    else if(initialized_&&!permitted_&&gpio_get_level(STOP)){
        // Only Board's explicit ARM path calls this; no retained pulse is replayed.
        pending_=false;fault_=false;running_=false;permitted_=true;gpio_set_level(REQ,1);
    }
    portEXIT_CRITICAL(&lock_);
}
esp_err_t ServoPwm::submit(const std::array<int,6>& us) {
    // Validate the complete frame BEFORE touching any axis.
    for(int u:us)if(u<500||u>2500){permit(false);return ESP_ERR_INVALID_ARG;}
    portENTER_CRITICAL(&lock_);
    if(!initialized_||!permitted_||fault_||!gpio_get_level(STOP)||!gpio_get_level(PG)){
        inhibitLocked();portEXIT_CRITICAL(&lock_);return ESP_ERR_INVALID_STATE;
    }
#if CONFIG_MR6_PWM_MCPWM
    for(unsigned i=0;i<6;++i)next_[i]=static_cast<uint16_t>(us[i]);
    pending_=true; // Latest whole frame wins; never a partially updated mailbox.
    const esp_err_t result=ESP_OK;
#else
    esp_err_t result=ESP_OK;
    for(unsigned i=0;i<6;++i){
        const auto c=static_cast<ledc_channel_t>(i);
        const uint32_t duty=(static_cast<uint32_t>(us[i])*LEDC_PERIOD_TICKS+FRAME_TICKS/2)/FRAME_TICKS;
        result=ledc_set_duty(LEDC_LOW_SPEED_MODE,c,duty);
        if(result==ESP_OK)result=ledc_update_duty(LEDC_LOW_SPEED_MODE,c);
        if(result!=ESP_OK){inhibitLocked();break;}
    }
#endif
    portEXIT_CRITICAL(&lock_);return result;
}
ServoPwm::Diagnostics ServoPwm::diagnostics(){portENTER_CRITICAL(&lock_);auto d=diag_;portEXIT_CRITICAL(&lock_);return d;}
#if CONFIG_MR6_PWM_MCPWM
bool IRAM_ATTR ServoPwm::onFull(mcpwm_timer_handle_t,const mcpwm_timer_event_data_t* e,void* ctx){
    return static_cast<ServoPwm*>(ctx)->frame(e);
}
bool IRAM_ATTR ServoPwm::frame(const mcpwm_timer_event_data_t* e){
    // Peak at 10 ms is well after the longest 2.5 ms servo pulse. Stage all
    // six shadows during this LOW interval; they latch at the SAME next TEZ.
    portENTER_CRITICAL_ISR(&lock_);
    if(!initialized_||!permitted_){portEXIT_CRITICAL_ISR(&lock_);return false;}
    // Waiting for a physical ARM edge may legitimately have PG LOW, until submit.
    if(!gpio_get_level(STOP) || (running_ && !gpio_get_level(PG))){
        fault_=true;inhibitLocked();portEXIT_CRITICAL_ISR(&lock_);return false;
    }
    if(!pending_){portEXIT_CRITICAL_ISR(&lock_);return false;}
    if(!gpio_get_level(PG) || e->count_value<9000 || e->count_value>10000){
        ++diag_.late;fault_=true;inhibitLocked();portEXIT_CRITICAL_ISR(&lock_);return false;
    }
    const int64_t start=esp_timer_get_time();
    esp_err_t result=ESP_OK;
    // All outputs are LOW already. Hold all six LOW before any shadow write.
    // This also prevents partial-frame output if an unexpected stall overruns.
    for(unsigned i=0;i<6&&result==ESP_OK;++i)result=mcpwm_generator_set_force_level(generators_[i],0,true);
    for(unsigned i=0;i<6&&result==ESP_OK;++i)result=mcpwm_comparator_set_compare_value(comparators_[i],next_[i]);
    const int64_t elapsed=esp_timer_get_time()-start;
    if(elapsed>diag_.max_isr_us)diag_.max_isr_us=static_cast<uint32_t>(elapsed);
    if(result!=ESP_OK || elapsed>500 || !gpio_get_level(STOP)||!gpio_get_level(PG)){
        ++diag_.failures;fault_=true;inhibitLocked();
    }else{
        // Cancel continuous force, then assert a one-shot LOW until the next
        // configured event (TEZ). No mid-frame rising edge on first ARM.
        for(unsigned i=0;i<6&&result==ESP_OK;++i){
            result=mcpwm_generator_set_force_level(generators_[i],-1,true);
            if(result==ESP_OK)result=mcpwm_generator_set_force_level(generators_[i],0,false);
        }
        if(result!=ESP_OK || esp_timer_get_time()-start>1000){
            ++diag_.failures;fault_=true;inhibitLocked();
        }else{pending_=false;running_=true;++diag_.staged;}
    }
    portEXIT_CRITICAL_ISR(&lock_);return false;
}
#endif
}
