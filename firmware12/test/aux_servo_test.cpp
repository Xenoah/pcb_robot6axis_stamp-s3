#include "aux_servo.hpp"
#include "power_profile.hpp"
#include <limits>
#include <iostream>
#include <cassert>
int main(){
 mr6::AuxServos a;assert(!mr6::power_profile::qualified);
 for(unsigned i=0;i<6;++i){assert(a.pulse(i)==0);assert(!a.enable(i,0,true,true));}
 mr6::AuxConfig c;c.configured=true;
 assert(!a.configure(0,c,false));assert(a.configure(0,c,true));assert(!a.enable(0,0,false,true));assert(!a.enable(0,0,true,false));
 assert(!a.enable(0,100,true,true));assert(a.enable(0,-45,true,true));assert(a.pulse(0)==1100);
 assert(!a.move(0,0,false));assert(!a.move(0,46,true));assert(a.move(0,45,true));
 for(unsigned i=0;i<300;++i){assert(a.tick(.02));assert(a.state[0].command<=45);}
 assert(a.pulse(0)==1900);assert(a.disable(0));assert(a.pulse(0)==0);assert(!a.move(0,0,true));
 c.direction=-1;assert(a.configure(5,c,true));assert(a.enable(5,-45,true,true));assert(a.pulse(5)==1900);
 assert(!a.tick(std::numeric_limits<double>::quiet_NaN()));for(auto& s:a.state)assert(!s.enabled);
 assert(!a.enable(6,0,true,true));c.high=2600;assert(!a.configure(1,c,true));
 assert(a.enable(5,0,true,true));a.stop();assert(a.pulse(5)==0);assert(!a.move(5,0,true));
 assert(a.enable(5,0,true,true));assert(!a.tick(.1));assert(a.pulse(5)==0);
 std::cout<<"aux config/range/slew/off/rearm and unqualified power tests passed\n";
}
