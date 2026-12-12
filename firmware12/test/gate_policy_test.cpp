#include "gate_policy.hpp"
#include <cassert>
#include <cstdio>
using namespace mr6::safety;
int main() {
    assert(claim(-1,3,0,0)==Claim::Fresh);
    assert(claim(3,3,749,0)==Claim::Keep);
    assert(claim(3,4,749,0)==Claim::Deny);
    assert(claim(3,3,750,0)==Claim::Expired);
    assert(claim(3,4,750,0)==Claim::Expired);
    assert(claim(3,3,800,0)==Claim::Expired);
    assert(supervision(Stage::Off,false,false,6000,0,0)==Fault::None);
    assert(supervision(Stage::WaitButton,true,false,50,0,30)==Fault::None);
    assert(supervision(Stage::WaitButton,false,false,50,0,30)==Fault::StopOpen);
    assert(supervision(Stage::WaitButton,true,true,750,0,730)==Fault::Heartbeat);
    assert(supervision(Stage::On,true,true,750,0,730)==Fault::Heartbeat);
    assert(supervision(Stage::On,true,true,740,600,590)==Fault::ControlStall);
    assert(supervision(Stage::On,true,false,740,600,730)==Fault::LostPG);
    assert(supervision(Stage::On,true,true,740,600,730)==Fault::None);
    assert(supervision(Stage::On,false,true,740,600,730)==Fault::StopOpen);
    assert(elapsed(150,0,control_ms));
    assert(!elapsed(9999,0,arm_ms));
    assert(elapsed(10000,0,arm_ms));
    assert(!elapsed(30,0xfffffffeu,50));
    assert(elapsed(48,0xfffffffeu,50));
    std::puts("gate_policy: 20 assertions passed (portable policy, not PCB timing)");
}
