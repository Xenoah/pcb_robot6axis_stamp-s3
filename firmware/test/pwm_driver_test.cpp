#include "pwm_driver.hpp"
#include <iostream>
int levels[49]{};int64_t fake_us=0;unsigned duty[8]{};Timer timer;std::vector<Oper*> ops;std::vector<Cmp*> cmps;std::vector<Gen*> gens;int fail_cmp=-1,delay_cmp=0,cut_gpio_on_cmp=-1;unsigned writes=0;
unsigned checks=0;
#define CHECK(x) do{++checks;if(!(x)){std::cerr<<"line "<<__LINE__<<": "<<#x<<"\n";std::abort();}}while(0)
void low(){for(auto* g:gens)CHECK(!g->output);}
void full(unsigned count=10000){for(auto* g:gens)g->output=false;mcpwm_timer_event_data_t e{count,MCPWM_TIMER_DIRECTION_DOWN};timer.cb(&timer,&e,timer.ctx);}
void empty(){for(auto* c:cmps)c->active=c->shadow;for(auto* g:gens)g->output=!g->held;}
void widths(const std::array<int,6>& u){for(unsigned i=0;i<6;++i){CHECK(cmps[i]->active==unsigned(u[i]));CHECK(gens[i]->cmp==cmps[i]);}}
int main(){
 mr6::ServoPwm pwm;levels[15]=1;CHECK(pwm.init()==ESP_OK);CHECK(pwm.init()==ESP_ERR_INVALID_STATE);
 std::array<int,6> a{500,777,1100,1500,2200,2500},b{2500,2300,1900,1501,800,501};
 CHECK(pwm.submit(a)==ESP_ERR_INVALID_STATE);CHECK(levels[10]==0);
#if CONFIG_MR6_PWM_MCPWM
 CHECK(ops.size()==3&&cmps.size()==6&&gens.size()==6);for(auto* o:ops)CHECK(o->timer==&timer);
 empty();low();pwm.permit(true);CHECK(levels[10]==1);full();empty();low(); // PG LOW while waiting is allowed.
 levels[11]=1;CHECK(pwm.submit(a)==ESP_OK);const auto oldwrites=writes;CHECK(pwm.submit(b)==ESP_OK);CHECK(writes==oldwrites);
 full();low();CHECK(pwm.diagnostics().staged==1);empty();widths(b); // newest complete vector, common boundary.
 CHECK(pwm.submit(a)==ESP_OK);widths(b);full();widths(b);empty();widths(a);
 CHECK(pwm.submit(b)==ESP_OK);pwm.permit(false);CHECK(levels[10]==0);full();empty();low();
 levels[11]=0;pwm.permit(true);full();CHECK(levels[10]==1);empty();low(); // regression: cumulative stats must not kill re-ARM wait.
 levels[11]=1;CHECK(pwm.submit(b)==ESP_OK);full();empty();widths(b);
 levels[15]=0;full();empty();low();CHECK(levels[10]==0);levels[15]=1;full();empty();low();CHECK(pwm.submit(a)==ESP_ERR_INVALID_STATE);
 pwm.permit(true);CHECK(pwm.submit(a)==ESP_OK);auto bad=a;bad[5]=2501;CHECK(pwm.submit(bad)==ESP_ERR_INVALID_ARG);full();empty();low();
 pwm.permit(true);CHECK(pwm.submit(a)==ESP_OK);full(200);CHECK(levels[10]==0);empty();low();CHECK(pwm.diagnostics().late==1);
 pwm.permit(true);CHECK(pwm.submit(a)==ESP_OK);fail_cmp=3;full();empty();low();CHECK(levels[10]==0);fail_cmp=-1;
 pwm.permit(true);CHECK(pwm.submit(b)==ESP_OK);delay_cmp=100;full();empty();low();CHECK(levels[10]==0);delay_cmp=0;
 pwm.permit(true);CHECK(pwm.submit(a)==ESP_OK);cut_gpio_on_cmp=2;full();empty();low();CHECK(levels[10]==0);cut_gpio_on_cmp=-1;levels[15]=1;
 pwm.permit(true);CHECK(pwm.submit(b)==ESP_OK);full();empty();widths(b);levels[11]=0;full();empty();low();CHECK(levels[10]==0);
 // Reset creates a disarmed object. Host reset uses a fresh mock peripheral set.
 for(auto* p:ops)delete p;ops.clear();for(auto* p:cmps)delete p;cmps.clear();for(auto* p:gens)delete p;gens.clear();timer={};
 mr6::ServoPwm reset;CHECK(reset.init()==ESP_OK);empty();low();CHECK(reset.submit(a)==ESP_ERR_INVALID_STATE);
 for(auto* p:ops)delete p;for(auto* p:cmps)delete p;for(auto* p:gens)delete p;
#else
 pwm.permit(true);levels[11]=1;CHECK(pwm.submit(a)==ESP_OK);for(unsigned i=0;i<6;++i)CHECK(duty[i]==(unsigned(a[i])*16384+10000)/20000);
 pwm.permit(false);for(unsigned i=0;i<6;++i)CHECK(duty[i]==0);
 CHECK(pwm.submit(b)==ESP_ERR_INVALID_STATE);pwm.permit(true);CHECK(pwm.submit(b)==ESP_OK);auto bad=a;bad[3]=499;CHECK(pwm.submit(bad)==ESP_ERR_INVALID_ARG);for(unsigned i=0;i<6;++i)CHECK(duty[i]==0);
#endif
 std::cout<<"pwm driver host mock: "<<checks<<" checks passed; MCPWM="<<CONFIG_MR6_PWM_MCPWM<<" (not physical waveform evidence)\n";
}
