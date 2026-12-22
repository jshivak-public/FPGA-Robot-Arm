// AI-assisted host protocol; no ROS dependency for byte-level unit testing.
#pragma once
#include <array>
#include <cstdint>
#include <optional>
#include <stdexcept>
namespace arm_bridge {
using Command=std::array<std::uint8_t,10>;
inline Command encode(int x,int y,int z,int close) {
    if(x<-32768||x>32767||y<-32768||y>32767||z<-32768||z>32767||(close!=0&&close!=1))
        throw std::invalid_argument("coordinate/flag out of range");
    auto lo=[](int n){return static_cast<std::uint8_t>(static_cast<std::uint16_t>(n)&0xff);};
    auto hi=[](int n){return static_cast<std::uint8_t>(static_cast<std::uint16_t>(n)>>8);};
    Command p{0xa5,0x5a,lo(x),hi(x),lo(y),hi(y),lo(z),hi(z),static_cast<std::uint8_t>(close),0};
    std::uint8_t sum=0;
    for(std::size_t i=2;i<9;++i)sum=static_cast<std::uint8_t>(sum+p[i]);
    p[9]=static_cast<std::uint8_t>(~sum);
    return p;
}
struct Status {std::uint8_t code,flags;};
class StatusParser {
    int index_=0;
    std::uint8_t code_=0,flags_=0;
public:
    std::optional<Status> push(std::uint8_t b){
        switch(index_){
            case 0:if(b==0x5a)index_=1;break;
            case 1:if(b==0xa5)index_=2;else index_=(b==0x5a)?1:0;break;
            case 2:code_=b;index_=3;break;
            case 3:flags_=b;index_=4;break;
            case 4:{
                index_=0;
                if(b==static_cast<std::uint8_t>(~static_cast<std::uint8_t>(code_+flags_)))
                    return Status{code_,flags_};
                break;
            }
        }
        return std::nullopt;
    }
};
}
