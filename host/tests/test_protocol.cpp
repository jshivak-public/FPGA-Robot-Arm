// AI-assisted standalone host protocol unit tests.
#include "arm_bridge/protocol.hpp"
#include <cassert>
#include <iostream>
int main(){
    const auto frame=arm_bridge::encode(130,-90,120,1);
    const arm_bridge::Command expected{0xa5,0x5a,0x82,0,0xa6,0xff,0x78,0,1,0x5f};
    // Calculate checksum independently below; check all fields first.
    assert(frame==expected);
    unsigned sum=0;for(int i=2;i<9;++i)sum+=frame[i];
    assert((sum+frame[9])%256==255);
    bool bad=false;try{arm_bridge::encode(40000,0,0,0);}catch(const std::invalid_argument&){bad=true;}assert(bad);
    arm_bridge::StatusParser p;
    for(auto n:{0x00,0x5a,0xa5,0,1})assert(!p.push(n));
    auto s=p.push(0xfe);assert(s&&s->code==0&&s->flags==1);
    for(auto n:{0x5a,0xa5,2,0,0})assert(!p.push(n));
    std::cout<<"PASS host protocol encode/checksum, signed coordinates, malformed status rejection\n";
}
