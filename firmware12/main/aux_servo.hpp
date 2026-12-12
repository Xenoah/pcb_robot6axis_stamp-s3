#pragma once
#include <array>
#include <cmath>
#include <algorithm>
namespace mr6 {
struct AuxConfig {
 bool configured=false;
 double min=-45,max=45,deg_s=15;
 int low=1100,high=1900,direction=1;
 bool valid() const {return std::isfinite(min)&&std::isfinite(max)&&std::isfinite(deg_s)&&min>=-180&&max<=180&&max-min>=1&&max-min<=180&&deg_s>=1&&deg_s<=90&&low>=500&&high<=2500&&high-low>=100&&(direction==1||direction==-1);}
};
class AuxServos {
public:
 std::array<AuxConfig,6> config{};
 struct State {bool enabled=false;double command=0,target=0;};
 std::array<State,6> state{};
 void stop(){for(auto& s:state)s={};}
 bool configure(unsigned i,const AuxConfig& c,bool power_off){if(i>=6||!power_off||!c.valid())return false;config[i]=c;state[i]={};return true;}
 bool enable(unsigned i,double q,bool teach_armed_idle,bool pose_confirmed){
  if(i>=6||!teach_armed_idle||!pose_confirmed||state[i].enabled||!inside(i,q))return false;
  state[i]={true,q,q};return true;
 }
 bool move(unsigned i,double q,bool teach_armed_idle){if(i>=6||!teach_armed_idle||!state[i].enabled||!inside(i,q))return false;state[i].target=q;return true;}
 bool disable(unsigned i){if(i>=6)return false;state[i]={};return true;}
 bool tick(double dt){
  if(!std::isfinite(dt)||dt<0||dt>0.025){stop();return false;}
  for(unsigned i=0;i<6;++i)if(state[i].enabled){
   if(!inside(i,state[i].command)||!inside(i,state[i].target)){stop();return false;}
   auto& s=state[i];const double step=config[i].deg_s*dt;
   s.command+=std::clamp(s.target-s.command,-step,step);
  }
  return true;
 }
 int pulse(unsigned i) const {
  if(i>=6||!state[i].enabled)return 0;
  if(!inside(i,state[i].command))return -1;
  const auto& c=config[i];double t=(state[i].command-c.min)/(c.max-c.min);
  return static_cast<int>(std::lround(c.low+(c.high-c.low)*(c.direction==1?t:1-t)));
 }
private:
 bool inside(unsigned i,double q)const{const auto& c=config[i];return c.configured&&c.valid()&&std::isfinite(q)&&q>=c.min&&q<=c.max;}
};
}
