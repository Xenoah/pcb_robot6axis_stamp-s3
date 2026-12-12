#include "pwm_driver.hpp"
#include <iostream>
int levels[49]{};int64_t fake_us=0;unsigned duty[8]{};Timer timers[2];Sync syncs[2];unsigned phase_count=0;
std::vector<Oper*> ops;std::vector<Cmp*> cmps;std::vector<Gen*> gens;
int fail_cmp=-1,fail_force=-1,delay_cmp=0,cut_gpio_on_cmp=-1;unsigned writes=0,checks=0;
#define CHECK(x) do{++checks;if(!(x)){std::cerr<<"line "<<__LINE__<<": "<<#x<<"\n";std::abort();}}while(0)
void low(){for(auto* g:gens)CHECK(!g->output);}
void full(unsigned g,unsigned count=10000){for(unsigned i=g*6;i<g*6+6;++i)gens[i]->output=false;mcpwm_timer_event_data_t e{count,MCPWM_TIMER_DIRECTION_DOWN};timers[g].cb(&timers[g],&e,timers[g].ctx);}
void pair(){fake_us+=20000;full(0);full(1);}
void empty(){for(auto* c:cmps)c->active=c->shadow;for(auto* g:gens)g->output=!g->held;}
void widths(const std::array<int,12>& u){for(unsigned i=0;i<12;++i){CHECK(cmps[i]->active==unsigned(u[i]?u[i]:1500));CHECK(gens[i]->output==(u[i]!=0));CHECK(gens[i]->cmp==cmps[i]);}}
int main(){
 mr6::ServoPwm pwm;levels[15]=1;CHECK(pwm.init()==ESP_OK);CHECK(pwm.init()==ESP_ERR_INVALID_STATE);
 CHECK(ops.size()==6&&cmps.size()==12&&gens.size()==12&&phase_count==2);
 for(unsigned i=0;i<6;++i)CHECK(ops[i]->timer==&timers[i/3]);
 std::array<int,12> a{500,777,1100,1500,2200,2500,0,0,0,0,0,0},b{2500,2300,1900,1501,800,501,501,800,1000,1600,2000,2500};
 CHECK(pwm.submit(a)==ESP_ERR_INVALID_STATE);empty();low();
 pwm.permit(true);pair();empty();low();CHECK(levels[10]==1); // physical ARM wait.
 levels[11]=1;CHECK(pwm.submit(b)==ESP_OK);auto old=writes;CHECK(pwm.submit(a)==ESP_OK);CHECK(writes==old);
 fake_us+=20000;full(1);CHECK(writes==old);full(0);low();empty();widths(a);
 CHECK(pwm.submit(b)==ESP_OK);pair();empty();widths(b);
 // Auxiliary OFF latches on a complete common frame, with independent widths.
 b[8]=0;CHECK(pwm.submit(b)==ESP_OK);pair();empty();widths(b);
 pwm.permit(false);empty();low();pair();CHECK(pwm.submit(a)==ESP_ERR_INVALID_STATE);
 pwm.permit(true);pair();empty();low(); // no retained command on re-ARM.
 CHECK(pwm.submit(b)==ESP_OK);pair();empty();widths(b);
 levels[15]=0;pair();empty();low();CHECK(levels[10]==0);levels[15]=1;pair();empty();low();
 for(unsigned axis:{0u,5u,6u,11u}){
  pwm.permit(true);auto bad=a;bad[axis]=2501;CHECK(pwm.submit(bad)==ESP_ERR_INVALID_ARG);empty();low();CHECK(levels[10]==0);
 }
 pwm.permit(true);auto bad=a;bad[0]=0;CHECK(pwm.submit(bad)==ESP_ERR_INVALID_ARG);
 for(int axis:{2,8,11}){
  pwm.permit(true);CHECK(pwm.submit(b)==ESP_OK);fail_cmp=axis;pair();empty();low();CHECK(levels[10]==0);fail_cmp=-1;
 }
 pwm.permit(true);CHECK(pwm.submit(b)==ESP_OK);delay_cmp=50;pair();empty();low();CHECK(levels[10]==0);delay_cmp=0;
 pwm.permit(true);CHECK(pwm.submit(b)==ESP_OK);cut_gpio_on_cmp=9;pair();empty();low();CHECK(levels[10]==0);cut_gpio_on_cmp=-1;levels[15]=1;
 pwm.permit(true);CHECK(pwm.submit(b)==ESP_OK);pair();empty();widths(b);levels[11]=0;pair();empty();low();CHECK(levels[10]==0);levels[11]=1;
 pwm.permit(true);full(0);fake_us+=501;full(1);empty();low();CHECK(levels[10]==0); // cross-group deadline.
 pwm.permit(true);full(1);fake_us+=20000;full(1);empty();low();CHECK(levels[10]==0); // one missing group.
 pwm.permit(true);fake_us+=30001;CHECK(!pwm.healthy());CHECK(levels[10]==0);empty();low(); // both missing.
 pwm.permit(true);full(0,200);empty();low();CHECK(levels[10]==0);
 // A force API fault cannot guarantee that pin LOW: independent hardware REQ
 // cutoff is asserted even if forcing one generator fails. Do not fake LOW.
 pwm.permit(true);CHECK(pwm.submit(b)==ESP_OK);pair();empty();fail_force=10;pwm.permit(false);CHECK(levels[10]==0);CHECK(pwm.diagnostics().failures>0);fail_force=-1;pwm.permit(false);empty();low();
 for(auto* p:ops)delete p;ops.clear();for(auto* p:cmps)delete p;cmps.clear();for(auto* p:gens)delete p;gens.clear();timers[0]={};timers[1]={};
 mr6::ServoPwm reset;CHECK(reset.init()==ESP_OK);empty();low();CHECK(reset.submit(b)==ESP_ERR_INVALID_STATE);
 for(auto* p:ops)delete p;for(auto* p:cmps)delete p;for(auto* p:gens)delete p;
 std::cout<<"12-port dual-group PWM host mock: "<<checks<<" checks passed (NOT waveform evidence)\n";
}
