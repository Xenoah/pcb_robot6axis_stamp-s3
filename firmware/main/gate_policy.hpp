#pragma once
#include <cstdint>
namespace mr6::safety {
constexpr uint32_t owner_ms=750, control_ms=150, arm_ms=10000;
enum class Stage:uint32_t{Off, WaitButton, On};
enum class Fault:uint32_t{None, StopOpen, Heartbeat, LostPG, ControlStall};
enum class Claim{Deny, Keep, Fresh, Expired};
constexpr bool elapsed(uint32_t now,uint32_t start,uint32_t interval){return now-start>=interval;}
constexpr Claim claim(int owner,int incoming,uint32_t now,uint32_t beat){
    if(owner<0)return Claim::Fresh;
    if(elapsed(now,beat,owner_ms))return Claim::Expired;
    return owner==incoming?Claim::Keep:Claim::Deny;
}
constexpr Fault supervision(Stage stage,bool stop_ok,bool pg,uint32_t now,uint32_t heartbeat,uint32_t tick){
    if(stage==Stage::Off)return Fault::None;
    if(!stop_ok)return Fault::StopOpen;
    if(elapsed(now,heartbeat,owner_ms))return Fault::Heartbeat;
    if(elapsed(now,tick,control_ms))return Fault::ControlStall;
    if(stage==Stage::On&&!pg)return Fault::LostPG;
    return Fault::None;
}
}
