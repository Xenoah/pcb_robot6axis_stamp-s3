#include "pwm_driver.hpp"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "soc/soc_caps.h"
namespace mr6 {
namespace {
constexpr int pins[12]={4,5,6,7,8,9,1,2,39,40,41,42};
constexpr gpio_num_t REQ=GPIO_NUM_10, STOP=GPIO_NUM_15, PG=GPIO_NUM_11, SYNC=GPIO_NUM_44;
static_assert(SOC_MCPWM_GROUPS>=2 && SOC_MCPWM_OPERATORS_PER_GROUP>=3 && SOC_MCPWM_COMPARATORS_PER_OPERATOR>=2 && SOC_MCPWM_GENERATORS_PER_OPERATOR>=2);
}
esp_err_t ServoPwm::init(){
 if(initialized_)return ESP_ERR_INVALID_STATE;
 gpio_set_level(REQ,0);
 gpio_config_t io{};io.mode=GPIO_MODE_OUTPUT;
 for(int p:pins){gpio_set_level(static_cast<gpio_num_t>(p),0);io.pin_bit_mask|=1ULL<<p;}
 gpio_set_level(SYNC,0);io.pin_bit_mask|=1ULL<<SYNC;
 esp_err_t e=gpio_config(&io);if(e!=ESP_OK)return e;
 for(unsigned g=0;g<2;++g){
  mcpwm_timer_config_t t{};t.group_id=g;t.clk_src=MCPWM_TIMER_CLK_SRC_DEFAULT;
  t.resolution_hz=RESOLUTION_HZ;t.period_ticks=FRAME_TICKS;
  t.count_mode=MCPWM_TIMER_COUNT_MODE_UP_DOWN;t.intr_priority=3;
  e=mcpwm_new_timer(&t,&timers_[g]);if(e!=ESP_OK)return e;
  for(unsigned op=0;op<3;++op){
   const unsigned oi=g*3+op;
   mcpwm_operator_config_t o{};o.group_id=g;
   e=mcpwm_new_operator(&o,&operators_[oi]);if(e!=ESP_OK)return e;
   e=mcpwm_operator_connect_timer(operators_[oi],timers_[g]);if(e!=ESP_OK)return e;
   for(unsigned j=0;j<2;++j){
    const unsigned i=oi*2+j;
    mcpwm_comparator_config_t c{};c.flags.update_cmp_on_tez=true;
    e=mcpwm_new_comparator(operators_[oi],&c,&comparators_[i]);if(e!=ESP_OK)return e;
    e=mcpwm_comparator_set_compare_value(comparators_[i],1500);if(e!=ESP_OK)return e;
    mcpwm_generator_config_t gen{};gen.gen_gpio_num=pins[i];
    e=mcpwm_new_generator(operators_[oi],&gen,&generators_[i]);if(e!=ESP_OK)return e;
    ++channels_;
    e=mcpwm_generator_set_force_level(generators_[i],0,true);if(e!=ESP_OK)return e;
    e=mcpwm_generator_set_action_on_timer_event(generators_[i],MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,MCPWM_TIMER_EVENT_EMPTY,MCPWM_GEN_ACTION_HIGH));if(e!=ESP_OK)return e;
    e=mcpwm_generator_set_action_on_compare_event(generators_[i],MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,comparators_[i],MCPWM_GEN_ACTION_LOW));if(e!=ESP_OK)return e;
   }
  }
  // Software/timer sync handles cannot cross groups. Both group-local input
  // synchronizers listen to the SAME GPIO44 rising edge through GPIO loopback.
  mcpwm_gpio_sync_src_config_t s{};s.group_id=g;s.gpio_num=SYNC;s.flags.io_loop_back=true;
  e=mcpwm_new_gpio_sync_src(&s,&sync_[g]);if(e!=ESP_OK)return e;
  mcpwm_timer_sync_phase_config_t phase{};phase.sync_src=sync_[g];phase.count_value=0;phase.direction=MCPWM_TIMER_DIRECTION_UP;
  e=mcpwm_timer_set_phase_on_sync(timers_[g],&phase);if(e!=ESP_OK)return e;
  mcpwm_timer_event_callbacks_t cb{};cb.on_full=onFull;
  e=mcpwm_timer_register_event_callbacks(timers_[g],&cb,&ctx_[g]);if(e!=ESP_OK)return e;
  e=mcpwm_timer_enable(timers_[g]);if(e!=ESP_OK)return e;
  e=mcpwm_timer_start_stop(timers_[g],MCPWM_TIMER_START_NO_STOP);if(e!=ESP_OK)return e;
 }
 // Outputs are still forced LOW. This is not an ARM or a servo pulse.
 gpio_set_level(SYNC,1);esp_rom_delay_us(3);gpio_set_level(SYNC,0);
 portENTER_CRITICAL(&lock_);initialized_=true;portEXIT_CRITICAL(&lock_);
 return ESP_OK;
}
void IRAM_ATTR ServoPwm::inhibitLocked(){
 permitted_=false;pending_=false;running_=false;seen_=0;
 gpio_set_level(REQ,0);
 for(unsigned i=0;i<channels_;++i)if(mcpwm_generator_set_force_level(generators_[i],0,true)!=ESP_OK)++diag_.failures;
}
void ServoPwm::permit(bool on){
 portENTER_CRITICAL(&lock_);
 if(!on)inhibitLocked();
 else if(initialized_&&!permitted_&&gpio_get_level(STOP)){
  pending_=false;running_=false;seen_=0;last_pair_=esp_timer_get_time();permitted_=true;gpio_set_level(REQ,1);
 }
 portEXIT_CRITICAL(&lock_);
}
esp_err_t ServoPwm::submit(const std::array<int,12>& us){
 for(unsigned i=0;i<12;++i)if(!((i>=6&&us[i]==0)||(us[i]>=500&&us[i]<=2500))){permit(false);return ESP_ERR_INVALID_ARG;}
 portENTER_CRITICAL(&lock_);
 if(!initialized_||!permitted_||!gpio_get_level(STOP)||!gpio_get_level(PG)){
  inhibitLocked();portEXIT_CRITICAL(&lock_);return ESP_ERR_INVALID_STATE;
 }
 for(unsigned i=0;i<12;++i)next_[i]=static_cast<uint16_t>(us[i]);
 pending_=true;portEXIT_CRITICAL(&lock_);return ESP_OK;
}
bool ServoPwm::healthy(){
 portENTER_CRITICAL(&lock_);
 if(permitted_&&esp_timer_get_time()-last_pair_>30000){++diag_.late;inhibitLocked();}
 bool ok=initialized_&&permitted_;portEXIT_CRITICAL(&lock_);return ok;
}
ServoPwm::Diagnostics ServoPwm::diagnostics(){portENTER_CRITICAL(&lock_);auto d=diag_;portEXIT_CRITICAL(&lock_);return d;}
bool IRAM_ATTR ServoPwm::onFull(mcpwm_timer_handle_t,const mcpwm_timer_event_data_t* e,void* c){auto* ctx=static_cast<Context*>(c);return ctx->self->frame(ctx->group,e);}
bool IRAM_ATTR ServoPwm::frame(unsigned g,const mcpwm_timer_event_data_t* e){
 portENTER_CRITICAL_ISR(&lock_);
 if(!initialized_||!permitted_){portEXIT_CRITICAL_ISR(&lock_);return false;}
 const int64_t now=esp_timer_get_time();
 if(!gpio_get_level(STOP)||(running_&&!gpio_get_level(PG))){inhibitLocked();portEXIT_CRITICAL_ISR(&lock_);return false;}
 if((seen_&(1u<<g))||e->count_value<9000||e->count_value>10000||(seen_&&now-pair_start_>500)){
  ++diag_.late;inhibitLocked();portEXIT_CRITICAL_ISR(&lock_);return false;
 }
 if(!seen_)pair_start_=now;
 seen_|=1u<<g;
 if(seen_!=3){portEXIT_CRITICAL_ISR(&lock_);return false;}
 seen_=0;last_pair_=now;
 if(!pending_){portEXIT_CRITICAL_ISR(&lock_);return false;}
 if(!gpio_get_level(PG)){inhibitLocked();portEXIT_CRITICAL_ISR(&lock_);return false;}
 esp_err_t result=ESP_OK;
 // Both timers are at the low midpoint; all shadows target their next common
 // TEZ. Forced LOW covers a partial update. Physical skew still needs a scope.
 for(unsigned i=0;i<12&&result==ESP_OK;++i)result=mcpwm_generator_set_force_level(generators_[i],0,true);
 for(unsigned i=0;i<12&&result==ESP_OK;++i)result=mcpwm_comparator_set_compare_value(comparators_[i],next_[i]?next_[i]:1500);
 const int64_t elapsed=esp_timer_get_time()-now;
 if(elapsed>diag_.max_isr_us)diag_.max_isr_us=static_cast<uint32_t>(elapsed);
 if(result!=ESP_OK||elapsed>500||!gpio_get_level(STOP)||!gpio_get_level(PG)){
  ++diag_.failures;inhibitLocked();
 }else{
  for(unsigned i=0;i<12&&result==ESP_OK;++i)if(next_[i]){
   result=mcpwm_generator_set_force_level(generators_[i],-1,true);
   if(result==ESP_OK)result=mcpwm_generator_set_force_level(generators_[i],0,false);
  }
  if(result!=ESP_OK||esp_timer_get_time()-now>1000||!gpio_get_level(STOP)||!gpio_get_level(PG)){
   ++diag_.failures;inhibitLocked();
  }else{pending_=false;running_=true;++diag_.staged;}
 }
 portEXIT_CRITICAL_ISR(&lock_);return false;
}
}
