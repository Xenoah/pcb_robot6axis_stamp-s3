#pragma once
#include <cstdint>
#include <array>
#include <vector>
#include <cassert>
using esp_err_t=int;
constexpr int ESP_OK=0,ESP_FAIL=-1,ESP_ERR_INVALID_ARG=1,ESP_ERR_INVALID_STATE=2;
#define IRAM_ATTR
using portMUX_TYPE=int;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))
#define portENTER_CRITICAL_ISR(x) ((void)(x))
#define portEXIT_CRITICAL_ISR(x) ((void)(x))
#define SOC_MCPWM_GROUPS 2
#define SOC_MCPWM_OPERATORS_PER_GROUP 3
#define SOC_MCPWM_COMPARATORS_PER_OPERATOR 2
#define SOC_MCPWM_GENERATORS_PER_OPERATOR 2
#define SOC_LEDC_CHANNEL_NUM 8
using gpio_num_t=int;constexpr int GPIO_NUM_10=10,GPIO_NUM_11=11,GPIO_NUM_15=15,GPIO_NUM_44=44;
constexpr int GPIO_MODE_OUTPUT=1;
struct gpio_config_t{uint64_t pin_bit_mask=0;int mode=0;};
extern int levels[49];inline int gpio_set_level(int p,int l){levels[p]=l;return 0;}inline int gpio_get_level(int p){return levels[p];}inline int gpio_config(const gpio_config_t*){return 0;}
extern int64_t fake_us;inline int64_t esp_timer_get_time(){return fake_us;}
constexpr int LEDC_LOW_SPEED_MODE=0,LEDC_TIMER_14_BIT=14,LEDC_TIMER_0=0,LEDC_USE_APB_CLK=1;using ledc_channel_t=int;
struct ledc_timer_config_t{int speed_mode=0,duty_resolution=0,timer_num=0,freq_hz=0,clk_cfg=0;};
struct ledc_channel_config_t{int gpio_num=0,speed_mode=0,channel=0,timer_sel=0,duty=0,hpoint=0;};
extern unsigned duty[8];inline int ledc_timer_config(const ledc_timer_config_t* t){assert(t->freq_hz==50&&t->duty_resolution==14);return 0;}
inline int ledc_channel_config(const ledc_channel_config_t* c){duty[c->channel]=c->duty;return 0;}inline int ledc_set_duty(int,int c,unsigned d){duty[c]=d;return 0;}inline int ledc_update_duty(int,int){return 0;}
constexpr int MCPWM_TIMER_CLK_SRC_DEFAULT=0,MCPWM_TIMER_COUNT_MODE_UP_DOWN=2,MCPWM_TIMER_DIRECTION_UP=0,MCPWM_TIMER_DIRECTION_DOWN=1,MCPWM_TIMER_EVENT_EMPTY=0,MCPWM_GEN_ACTION_HIGH=1,MCPWM_GEN_ACTION_LOW=0,MCPWM_TIMER_START_NO_STOP=0;
struct Timer;struct Oper;struct Cmp;struct Gen;
using mcpwm_timer_handle_t=Timer*;using mcpwm_oper_handle_t=Oper*;using mcpwm_cmpr_handle_t=Cmp*;using mcpwm_gen_handle_t=Gen*;
struct mcpwm_timer_event_data_t{uint32_t count_value;int direction;};
using CB=bool(*)(Timer*,const mcpwm_timer_event_data_t*,void*);
struct Timer{CB cb=nullptr;void* ctx=nullptr;int group=0;};struct Oper{unsigned index;Timer* timer=nullptr;};struct Cmp{unsigned axis,shadow=0,active=0;Oper* op;};struct Gen{unsigned axis;bool held=true;bool output=false;Cmp* cmp=nullptr;};
struct mcpwm_timer_config_t{int group_id=0,clk_src=0;unsigned resolution_hz=0,period_ticks=0;int count_mode=0,intr_priority=0;};
struct mcpwm_operator_config_t{int group_id=0;};struct mcpwm_comparator_config_t{struct{bool update_cmp_on_tez=false;}flags;};struct mcpwm_generator_config_t{int gen_gpio_num=0;};
struct TimerAction{int direction,event,action;};struct CompareAction{int direction;Cmp* cmp;int action;};
#define MCPWM_GEN_TIMER_EVENT_ACTION(d,e,a) TimerAction{d,e,a}
#define MCPWM_GEN_COMPARE_EVENT_ACTION(d,c,a) CompareAction{d,c,a}
struct mcpwm_timer_event_callbacks_t{CB on_full=nullptr;};
extern Timer timers[2];extern std::vector<Oper*> ops;extern std::vector<Cmp*> cmps;extern std::vector<Gen*> gens;
extern int fail_cmp,fail_force,delay_cmp,cut_gpio_on_cmp;extern unsigned writes;
inline int mcpwm_new_timer(const mcpwm_timer_config_t* c,Timer** p){assert(c->group_id<2&&c->resolution_hz==1000000&&c->period_ticks==20000&&c->count_mode==2);*p=&timers[c->group_id];(*p)->group=c->group_id;return 0;}
inline int mcpwm_new_operator(const mcpwm_operator_config_t* c,Oper** p){assert(c->group_id==int(ops.size()/3));*p=new Oper{unsigned(ops.size())};ops.push_back(*p);return 0;}
inline int mcpwm_operator_connect_timer(Oper* o,Timer* t){o->timer=t;return 0;}
inline int mcpwm_new_comparator(Oper* o,const mcpwm_comparator_config_t* c,Cmp** p){assert(c->flags.update_cmp_on_tez);*p=new Cmp{unsigned(cmps.size()),0,0,o};cmps.push_back(*p);return 0;}
inline int mcpwm_comparator_set_compare_value(Cmp* c,unsigned v){++writes;if(int(c->axis)==fail_cmp)return ESP_FAIL;c->shadow=v;fake_us+=delay_cmp;if(int(c->axis)==cut_gpio_on_cmp)levels[15]=0;return 0;}
inline int mcpwm_new_generator(Oper*,const mcpwm_generator_config_t* c,Gen** p){constexpr int pins[]={4,5,6,7,8,9,1,2,39,40,41,42};assert(c->gen_gpio_num==pins[gens.size()]);*p=new Gen{unsigned(gens.size())};gens.push_back(*p);return 0;}
inline int mcpwm_generator_set_force_level(Gen* g,int l,bool hold){if(int(g->axis)==fail_force)return ESP_FAIL;if(hold)g->held=(l>=0);if(l==0)g->output=false;return 0;}
inline int mcpwm_generator_set_action_on_timer_event(Gen*,TimerAction a){assert(a.direction==0&&a.action==1);return 0;}
inline int mcpwm_generator_set_action_on_compare_event(Gen* g,CompareAction a){assert(a.direction==0&&a.action==0);g->cmp=a.cmp;return 0;}
inline int mcpwm_timer_register_event_callbacks(Timer* t,const mcpwm_timer_event_callbacks_t* c,void* ctx){t->cb=c->on_full;t->ctx=ctx;return 0;}
inline int mcpwm_timer_enable(Timer*){return 0;}inline int mcpwm_timer_start_stop(Timer*,int){return 0;}

struct Sync {int group;};using mcpwm_sync_handle_t=Sync*;
struct mcpwm_gpio_sync_src_config_t{int group_id=0,gpio_num=0;struct {bool io_loop_back=false;}flags;};
struct mcpwm_timer_sync_phase_config_t{Sync* sync_src=nullptr;unsigned count_value=0;int direction=0;};
extern Sync syncs[2];extern unsigned phase_count;
inline int mcpwm_new_gpio_sync_src(const mcpwm_gpio_sync_src_config_t* c,Sync** s){assert(c->group_id<2&&c->gpio_num==44&&c->flags.io_loop_back);*s=&syncs[c->group_id];(*s)->group=c->group_id;return 0;}
inline int mcpwm_timer_set_phase_on_sync(Timer* t,const mcpwm_timer_sync_phase_config_t* p){assert(t->group==p->sync_src->group&&p->count_value==0&&p->direction==0);++phase_count;return 0;}
inline void esp_rom_delay_us(unsigned n){fake_us+=n;}
