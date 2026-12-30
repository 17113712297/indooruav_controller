// Pure encoder contract: no ROS node, PSDK initialization, aircraft or controller.
#include "indooruav_controller/controller_hardware.hpp"
#include <cassert>
#include <iomanip>
#include <iostream>
#include <string>
using namespace drone_comm;
int main(){
    constexpr uint64_t now=1001000;
    const std::string scope="01234567-89ab-cdef-0123-456789abcdef";
    uint8_t b[124]{};
    assert(!encode_return_preview(0,b,sizeof(b)));
    assert(!encode_return_preview(6,b,sizeof(b)));
    for (uint8_t code=1;code<=5;++code) {
        assert(encode_return_preview(code,b,sizeof(b))==5);
        assert(b[0]==0xAA && b[1]==0x98 && b[2]==1 && b[3]==code);
        assert(b[4]==(0xAA ^ 0x98 ^ 1 ^ code));
    }
    // A separate 0x98 preview carries the unmodified battery readings and route in mm.
    assert(!encode_return_sample(0,0,0,0,b,sizeof(b)));
    assert(!encode_return_sample(80,81,10000,5000,b,sizeof(b)));
    assert(!encode_return_sample(80,40,10000,10001,b,sizeof(b)));
    assert(!encode_return_sample(80,40,1000000001,0,b,sizeof(b)));
    assert(encode_return_sample(80,40,17000,5000,b,sizeof(b))==15);
    const uint8_t sample[]={0xaa,0x98,11,6,80,40,0x68,0x42,0,0,0x88,0x13,0,0};
    assert(!std::memcmp(b,sample,sizeof(sample)));
    uint8_t check=0;
    for (auto v:sample) check^=v;
    assert(b[14]==check);
    auto emit=[&](const std::string& text) {
        const auto n=encode_return_budget_notice(text,now,b,sizeof(b));
        assert(n>4 && b[0]==0xAA && b[1]==0x97);
        assert(b[2]==n-4);
        uint8_t x=0; for(unsigned i=0;i<n-1;++i)x^=b[i]; assert(x==b[n-1]);
        for(unsigned i=0;i<n;++i)std::cout<<std::hex<<std::setfill('0')<<std::setw(2)<<unsigned(b[i]);
        std::cout<<"\n";
    };
    emit("1|"+scope+"|1|1|1|7|20000|0|0|1000000");
    emit("1|"+scope+"|1|1|2|15|20000|10000|10000|1000000");
    emit("1|"+scope+"|1|1|3|9|0|0|0|1000000");
    emit("1|-|0|0|4|0|0|0|0|1000000");
    assert(!encode_return_budget_notice("1|"+scope+"|1|1|4|15|20000|10000|10000|998000",now,b,sizeof(b)));
    assert(!encode_return_budget_notice("1|"+scope+"|1|1|4|15|20000|10000|10000|1001001",now,b,sizeof(b)));
    assert(!encode_return_budget_notice("1|"+scope+"|1|1|4|15|20000|10000|10000|bad",now,b,sizeof(b)));
    assert(!encode_return_budget_notice("1|missing|1000000",now,b,sizeof(b)));
    std::cerr<<"RETURN_BUDGET_PROTOCOL_TEST_PASS\n";
}
