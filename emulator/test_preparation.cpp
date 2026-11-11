#include "PreparationChecks.h"
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cmath>
int passed=0;
void check(bool ok,const char* what) {if(!ok){std::fprintf(stderr,"FAIL: %s\n",what);std::exit(1);}++passed;}
int main() {
    std::array<uint16_t,TelemFrame::WORDS> w{};
    auto crc=[&]{const auto c=TelemFrame::frame_crc(w.data());w[4103]=uint16_t(c>>16);w[4104]=uint16_t(c);};
    w[0]=1;
    for(int t=0;t<1024;++t)for(int ch=0;ch<4;++ch)
        w[3+4*t+ch]=(0xacedu&(1u<<(15-(t%16))))?0xffff:0;
    crc();check(PreparationChecks::acedFrame(w.data(),w.size()),"all four ASICs ACED");
    check(!PreparationChecks::acedFrame(w.data(),100),"truncated frame");
    w[12]^=1;check(!PreparationChecks::acedFrame(w.data(),w.size()),"bad CRC");
    crc();check(!PreparationChecks::acedFrame(w.data(),w.size()),"wrong data with valid CRC");
    w[12]^=1;crc();
    for(int leg=0;leg<4;++leg) {
        for(uint16_t flag:{0x1000,0x2000,0x4000,0x3ff}) {
            w[4099+leg]=flag;crc();check(!PreparationChecks::acedFrame(w.data(),w.size()),"fault/missing leg");
        }
        w[4099+leg]=0;crc();
    }
    check(PreparationChecks::bitErrors(0,0xffff)==16,"count bits, not mismatching words");
    check(PreparationChecks::contiguous(0x1fffffff,0),"timestamp wrap");
    PreparationChecks::FrameLoss loss;
    loss.observe(100);loss.badCrc();loss.observe(104);
    check(loss.excluded()==1 && loss.timestampGapTicks==3,"timestamp gaps are not packet loss counts");
    check(!loss.observe(104) && loss.excluded()==1,"duplicate timestamp is not invented lost data");
    check(std::abs(PreparationChecks::poissonUpper95(0)-2.995732273554)<1e-9,"zero-error 95 percent bound");
    check(std::abs(PreparationChecks::poissonUpper95(4)-9.153519026637)<1e-8,"four-error 95 percent bound");
    check(PreparationChecks::poissonUpper95(10000)>10000,"no cap or numerical underflow on large error counts");
    check(std::abs(PreparationChecks::excludedFraction(2,8)-0.8)<1e-10,"pool using frame counts");
    std::printf("RESULTS: %d passed, 0 failed\nSTATUS: PASS\n",passed);
}
