// All-device demonstration firmware. No autopilot control loop or PWM outputs.
#include <Arduino.h>
#include <Wire.h>
#include "app/build_info.h"
#include "platform/teensy_io.h"
#include "drivers/bno085/bno085.h"
#include "drivers/ms5611/ms5611.h"
#include "drivers/ms4525do/ms4525do.h"
#include "drivers/vl53l1x/vl53l1x.h"
#include "drivers/gps/gps_nmea.h"
#include "services/console.h"
#include "services/health_report.h"
#include "bench/dashboard_radio.h"
namespace {
using namespace ap;
class UsbLog : public LogOutput {public:using LogOutput::write;void write(const char* s,size_t n) override {if(Serial) Serial.write(s,n);}} logOut;
TeensyI2c bus(Wire);
Bno085Config imuConfig;Ms5611Config baroConfig;Ms4525Config airConfig;Vl53l1xConfig rangeConfig;GpsConfig gpsConfig;
Bno085 imu(imuConfig);Ms5611 baro(bus,baroConfig);Ms4525do air(bus,airConfig);Vl53l1x range(rangeConfig);
uint8_t gpsBuffer[2048];TeensyUart gpsUart(Serial2,gpsBuffer,sizeof gpsBuffer,nullptr,0);GpsNmea gps(gpsUart,gpsConfig);
Device* devices[]={&imu,&baro,&air,&range,&gps};
ParamRegistry params;FirmwareInfo info{"dashboard","cpp",kBuildVersion};Console console(info,params,devices,5);
HealthReporter health;Periodic healthTimer(1000);dashboard_radio::Pair radio;
void schema(void*,LogOutput& out) {dashboard_radio::Pair::schema(out);}
void radioOnce(void*,int,char**,uint32_t now,LogOutput& out) {radio.once(now);out.write("#ok,CRSF packet queued to A; inspect RX counters for delivery\n");}
}
void setup() {
    Serial.begin(115200);
    uint32_t start=millis();while(!Serial && millis()-start<2000) {}
    Wire.begin();Wire.setClock(400000);
    for(auto* d:devices) d->register_params(params);
    radio.params(params);radio.begin();
    console.add_command("radio_once","radio_once: one test packet; throttle/AUX1 low",radioOnce,nullptr);
    console.set_schema_printer(schema,nullptr);
    console.print_hello(logOut);console.print_schema(logOut);
    for(auto* d:devices) d->begin(millis());
}
void loop() {
    for(int n=0;n<128 && Serial.available();++n) console.feed(Serial.read(),millis(),logOut);
    radio.poll(millis(),logOut,console.data_logging_enabled());
    for(auto* d:devices) {
        d->service(millis());
        LogLine line;if(d->take_log_line(line) && console.data_logging_enabled()) logOut.write(line);
        radio.poll(millis(),logOut,console.data_logging_enabled());
    }
    if(healthTimer.ready(millis())) health.report(devices,5,millis(),logOut);
}
