// Bench-only CRSF pair: A Serial4 RX16/TX17, B Serial1 RX0/TX1.
// Uses the verified elrs_loopback framing. No servo outputs; throttle and AUX1 stay low.
#pragma once
#include <Arduino.h>
#include "core/params.h"
#include "services/health_report.h"
namespace dashboard_radio {
inline uint8_t crc(const uint8_t* p, size_t n) {
    uint8_t c=0;
    while(n--) { c^=*p++; for(int i=0;i<8;++i) c=(c&128)?(c<<1)^0xD5:c<<1; }
    return c;
}
struct Parser {
    uint8_t data[64]{}; unsigned used=0;
    uint32_t bytes=0, bad=0, frames=0;
    bool feed(uint8_t b) {
        ++bytes;
        if(!used) { if(b==0xC8 || b==0xEA || b==0xEE) data[used++]=b; return false; }
        if(used==1 && (b<2 || b>62)) {used=0;return false;}
        data[used++]=b;
        if(used < unsigned(data[1])+2) return false;
        used=0;
        if(crc(data+2,data[1]-1)!=data[data[1]+1]) {++bad;return false;}
        ++frames; return true;
    }
};
class Pair {
public:
    int32_t enabled=0, pattern=0, rate=100, ch1=1500, ch2=1500, ch4=1500;
    void params(ap::ParamRegistry& p) {
        p.add_int("demo.radio_tx",&enabled,0,1,"0 stop / 1 send CRSF to XR1 A");
        p.add_int("demo.pattern",&pattern,0,1,"0 manual / 1 moving test channels");
        p.add_int("demo.radio_hz",&rate,10,250,"requested CRSF send rate");
        p.add_int("demo.ch1_us",&ch1,1000,2000,"radio test channel 1");
        p.add_int("demo.ch2_us",&ch2,1000,2000,"radio test channel 2");
        p.add_int("demo.ch4_us",&ch4,1000,2000,"radio test channel 4; throttle/AUX1 fixed low");
    }
    void begin() {
        Serial4.addMemoryForRead(rxA,sizeof rxA); Serial1.addMemoryForRead(rxB,sizeof rxB);
        Serial4.begin(400000);Serial1.begin(420000);
        for(auto& c: expected) c=992;
        expected[2]=expected[4]=172;
    }
    void once(uint32_t now) {
        uint16_t next[16]; for(int i=0;i<16;++i) next[i]=expected[i];
        int values[3]={ch1,ch2,ch4};
        if(pattern) {int phase=(now/500)%4; values[0]=1100+phase*250;values[1]=1900-phase*250;values[2]=phase%2?1750:1250;}
        const int ids[3]={0,1,3};
        for(int i=0;i<3;++i) next[ids[i]]=172+(values[i]-1000)*1639/1000;
        if(memcmp(next,expected,sizeof next)) {memcpy(expected,next,sizeof next);changed=now;}
        uint8_t frame[26]={0xEE,24,0x16};
        for(int i=0;i<16;++i) for(int b=0;b<11;++b) if(expected[i]&(1<<b)) frame[3+(i*11+b)/8]|=1<<((i*11+b)%8);
        frame[25]=crc(frame+2,23);
        if(Serial4.availableForWrite()>=26) {Serial4.write(frame,26);++sent;} else ++drops;
    }
    void poll(uint32_t now, ap::LogOutput& out, bool logging) {
        if(enabled && now-lastSend>=uint32_t(1000/rate)) {lastSend=now;once(now);}
        for(int n=0;n<512 && Serial4.available();++n) if(a.feed(Serial4.read())) {
            if(a.data[2]==0x14 && a.data[1]>=12) {telLq=a.data[11];lastStatsA=now;}
        }
        for(int n=0;n<512 && Serial1.available();++n) if(b.feed(Serial1.read())) {
            if(b.data[2]==0x14 && b.data[1]>=12) {lq=b.data[5];rssi=-int(b.data[3]);lastStatsB=now;}
            if(b.data[2]!=0x16 || b.data[1]!=24) continue;
            lastRc=now;++received;
            uint16_t got[16]{};
            for(int i=0;i<16;++i) for(int bit=0;bit<11;++bit) if(b.data[3+(i*11+bit)/8]&(1<<((i*11+bit)%8))) got[i]|=1<<bit;
            if(enabled && now-changed>150) {
                ++checks;bool match=true;
                for(int i=0;i<4;++i) if(abs(int(got[i])-int(expected[i]))>5) match=false;
                if((got[4]>992)!=(expected[4]>992)) match=false;
                if(match) ++matches;
            }
            if(logging && now-lastRcLog>=50) {
                lastRcLog=now;ap::LogLine line("radio_rc",now);
                for(int i=0;i<5;++i) line.f(1000+(int(got[i])-172)*1000.0/1639,1);
                out.write(line);
            }
        }
        if(logging && now-lastLog>=500) {
            lastLog=now;ap::LogLine line("radio_pair",now);
            line.u(enabled).u(sent).u(received).u(matches).u(checks).u(a.bytes).u(b.bytes).u(a.bad+b.bad).u(drops)
                .i(lastStatsB && now-lastStatsB<3000?lq:-1).i(lastStatsB && now-lastStatsB<3000?rssi:0)
                .i(lastStatsA && now-lastStatsA<3000?telLq:-1).u(lastRc?now-lastRc:0xFFFFFFFF);
            out.write(line);
        }
    }
    static void schema(ap::LogOutput& out) {
        ap::write_schema(out,"radio_pair","enabled,tx_packets,rx_packets,matches,checks,a_bytes,b_bytes,bad_crc,tx_drops,lq,rssi_dbm,telemetry_lq,rc_age_ms");
        ap::write_schema(out,"radio_rc","ch1_us,ch2_us,ch3_us,ch4_us,aux1_us");
    }
private:
    Parser a,b;uint8_t rxA[2048]{},rxB[2048]{};uint16_t expected[16]{};
    uint32_t lastSend=0,lastLog=0,lastRcLog=0,changed=0,lastRc=0,lastStatsA=0,lastStatsB=0;
    uint32_t sent=0,received=0,matches=0,checks=0,drops=0;int lq=-1,rssi=0,telLq=-1;
};
}
