"""Host integration checks of actual Nextion, State and VFD source with serial mocks.

Run with Python and set ZIG_EXE to a portable Zig compiler if needed. Generated
fixtures and executables stay in .pio; no hardware is contacted.
"""
from pathlib import Path
import os
import subprocess

root = Path(__file__).resolve().parents[1]
work = root / '.pio' / 'nextion-verification'
stubs = work / 'stubs'
stubs.mkdir(parents=True, exist_ok=True)
headers = {
'Arduino.h': r'''
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#define TWO_PI 6.2831853071795864769
#define HIGH 1
#define LOW 0
extern uint32_t fakeClockUs;
void fake_pump();
inline uint32_t millis() { fakeClockUs += 100; fake_pump(); return fakeClockUs/1000; }
inline uint32_t micros() { return fakeClockUs; }
inline void delay(uint32_t ms) { fakeClockUs += ms*1000; fake_pump(); }
inline void delayMicroseconds(uint32_t us) { fakeClockUs += us; fake_pump(); }
inline void digitalWrite(uint8_t,int) {}
inline int digitalRead(uint8_t) { return LOW; }
inline void noInterrupts() {}
inline void interrupts() {}
template<typename T> T constrain(T x,T low,T high) { return x<low?low:x>high?high:x; }
struct String {
    char text[96] = {};
    String(const char* value="") { snprintf(text,sizeof(text),"%s",value); }
    bool operator==(const String& other) const { return strcmp(text,other.text)==0; }
};
struct HardwareSerial {
    uint8_t rx[4096] = {}, tx[8192] = {}, echo[8] = {};
    unsigned readPos=0,writePos=0,txLength=0,frameStart=0;
    unsigned echoLength=0,runFrames=0,stopFrames=0,frequencyFrames=0;
    uint32_t echoReadyUs=0,echoDelayMs=0;
    int responseMode=0; // 0 good echo, 1 absent, 2 corrupted CRC.
    bool echoPending=false,frameLengthsValid=true;
    unsigned extraRxSize=0;
    void reset() { *this=HardwareSerial{}; }
    void inject(const uint8_t* bytes,unsigned length) {
        for (unsigned i=0;i<length;++i) rx[writePos++%sizeof(rx)]=bytes[i];
    }
    int available() {
        fake_pump();
        if (echoPending && fakeClockUs>=echoReadyUs) {
            echoPending=false; inject(echo,echoLength);
        }
        return writePos-readPos;
    }
    int read() { return readPos==writePos?-1:rx[readPos++%sizeof(rx)]; }
    size_t readBytes(uint8_t* bytes,size_t length) {
        size_t n=0; while(n<length && available()) bytes[n++]=read(); return n;
    }
    size_t write(uint8_t value) { tx[txLength++%sizeof(tx)]=value; return 1; }
    size_t write(const uint8_t* bytes,size_t length) {
        for(size_t i=0;i<length;++i) write(bytes[i]); return length;
    }
    void print(const char* value) { write((const uint8_t*)value,strlen(value)); }
    void print(const String& value) { print(value.text); }
    void print(unsigned int value) { char b[24]; snprintf(b,sizeof(b),"%u",value); print(b); }
    void print(int value) { char b[24]; snprintf(b,sizeof(b),"%d",value); print(b); }
    void println(const char* value) { print(value); print("\n"); }
    template<typename... A> void printf(const char* format,A... args) {
        char b[384]; snprintf(b,sizeof(b),format,args...); print(b);
    }
    void begin(unsigned long) {}
    void addMemoryForRead(uint8_t*,unsigned length) { extraRxSize=length; }
    void flush() {
        const unsigned n=txLength-frameStart;
        frameLengthsValid &= n==8;
        if(n==8) {
            memcpy(echo,tx+frameStart,8);
            if(echo[1]==5 && (echo[3]==0x49 || echo[3]==0x4a)) ++runFrames;
            if(echo[1]==5 && echo[3]==0x4b) ++stopFrames;
            if(echo[1]==6) ++frequencyFrames;
            if(responseMode!=1) {
                if(responseMode==2) echo[7]^=1;
                echoLength=8; echoReadyUs=fakeClockUs+echoDelayMs*1000;
                echoPending=true;
            }
        }
        frameStart=txLength;
    }
};
extern HardwareSerial Serial,Serial2,Serial3;
''',
'EasyNextionLibrary.h': r'''
#pragma once
#include "Arduino.h"
struct EasyNex {
    int currentPageId=0,lastCurrentPageId=0;
    EasyNex(HardwareSerial&) {}
};
''',
'QuadEncoder.h': r'''
#pragma once
#include <stdint.h>
struct QuadEncoder {
    int32_t value=0;
    QuadEncoder(int,uint8_t,uint8_t,int) {}
    int32_t read() {return value;}
};
''',
'Protocentral_ADS1220.h': '#pragma once\nstruct Protocentral_ADS1220 {int32_t value=0; int32_t Read_Data_Samples(){return value;} void Read_Data(){} int32_t DataToInt(){return value;}};\n',
}
for name,text in headers.items():
    (stubs/name).write_text(text,encoding='utf-8')
source = r'''
#include "Config.hpp"
#include "Nextion.hpp"
#include "State.hpp"
#include "Vfd.hpp"
#include "Sensors.hpp"
#include <stdlib.h>

HardwareSerial Serial,Serial2,Serial3;
uint32_t fakeClockUs=0;
uint8_t injection[32]={};
unsigned injectionSize=0;
uint32_t injectionTimeUs=0,estopTimeUs=0;
void fake_pump() {
    if(injectionSize && fakeClockUs>=injectionTimeUs) {
        const unsigned length=injectionSize; injectionSize=0;
        Serial3.inject(injection,length);
    }
    if(estopTimeUs && fakeClockUs>=estopTimeUs) { estopTimeUs=0; estopPressed=true; }
}
void trigger1(){enqueue_command(CMD_START_TEST);} void trigger2(){enqueue_command(CMD_PRESET_15);}
void trigger3(){enqueue_command(CMD_STOP_ALL);} void trigger4(){enqueue_command(CMD_TARE);}
void trigger5(){enqueue_command(CMD_ZERO_ENCODER);} void trigger7(){enqueue_command(CMD_JOG_FWD);}
void trigger8(){enqueue_command(CMD_JOG_REV);} void trigger9(){enqueue_command(CMD_JOG_STOP);}
void trigger10(){enqueue_command(CMD_PRESET_LOW);} void trigger11(){enqueue_command(CMD_PRESET_HIGH);}
void trigger12(){enqueue_command(CMD_PRESET_SWEEP);} void trigger13(){enqueue_command(CMD_INCREASE_HZ);}
void trigger14(){enqueue_command(CMD_DECREASE_HZ);}
static unsigned checks=0;
static void check(bool ok,const char* label) {
    ++checks; if(!ok) {fprintf(stderr,"FAIL: %s\n",label);exit(1);}
}
static void reset() {
    commandQueue=CommandQueue{}; Serial.reset();Serial2.reset();Serial3.reset();
    fakeClockUs=0;injectionSize=0;estopTimeUs=0;estopPressed=false;
    vfdRunning=false;testRunning=false;jogActive=false;currentFreq=0;
    sliderPending=false;targetHzPending=false;
}
static void schedule(const uint8_t* bytes,unsigned length,unsigned ms) {
    memcpy(injection,bytes,length);injectionSize=length;injectionTimeUs=ms*1000;
}
int main() {
    reset();configure_nextion_rx_buffer();
    check(Serial3.extraRxSize==1024,"persistent enlarged RX buffer");
    const uint8_t burst[]={'#',2,'T',1,'#',2,'T',4,'#',2,'T',13};
    Serial3.inject(burst,sizeof(burst));service_control_inputs();
    check(commandQueue.pop()==CMD_START_TEST,"actual receive dispatch preserves start");
    check(commandQueue.pop()==CMD_TARE,"actual receive dispatch preserves tare");
    check(commandQueue.pop()==CMD_INCREASE_HZ,"actual receive dispatch preserves frequency touch");
    reset();
    const uint8_t missingSliderStop[]={'#',2,'T',6,'#',2,'T',3};
    Serial3.inject(missingSliderStop,sizeof(missingSliderStop));service_control_inputs();
    check(commandQueue.pop()==CMD_STOP_ALL && !sliderPending,"actual missing slider preserves Stop");
    commandQueue.complete_stop();
    reset();Serial2.echoDelayMs=80;
    const uint8_t twoButtons[]={'#',2,'T',13,'#',2,'T',14};
    schedule(twoButtons,sizeof(twoButtons),10);
    check(vfd_run(5),"valid delayed VFD response acknowledged");
    check(commandQueue.pop()==CMD_INCREASE_HZ && commandQueue.pop()==CMD_DECREASE_HZ,
          "multiple touches survive actual Modbus waits");
    check(Serial2.frameLengthsValid && Serial2.frequencyFrames==2 && Serial2.runFrames==1,
          "all transmitted register and coil frames are eight bytes");
    for(unsigned i=0;i<Serial2.txLength;i+=8) {
        const uint16_t crc=crc16(Serial2.tx+i,6);
        check(Serial2.tx[i+6]==(crc&255) && Serial2.tx[i+7]==(crc>>8),"transmitted CRC bytes valid");
    }
    reset();Serial2.echoDelayMs=80;sliderPending=true;targetHzPending=true;
    const uint8_t stop[]={'#',2,'T',3};schedule(stop,4,20);
    check(!vfd_run(5),"Stop during startup cancels run");
    check(Serial2.runFrames==0,"cancelled startup sends no run coil");
    check(!sliderPending && !targetHzPending,"Stop clears deferred frequency changes");
    check(commandQueue.pop()==CMD_STOP_ALL,"Stop remains pending after cancelled startup");
    check(vfd_stop() && Serial2.stopFrames==2,"Stop completes using valid eight-byte coil writes");
    commandQueue.complete_stop();check(commandQueue.empty(),"no stale command restarts stopped drive");
    reset();Serial2.echoDelayMs=80;jogActive=true;
    const uint8_t release[]={'#',2,'T',9};schedule(release,4,20);
    check(!vfd_run(JOG_HZ) && Serial2.runFrames==0,"jog release during startup prevents motion");
    check(commandQueue.pop()==CMD_JOG_STOP,"jog release preserved");
    reset();Serial2.responseMode=2;
    check(!vfd_run(5) && !vfdRunning,"bad CRC cannot report Running");
    check(strcmp(cache.tStatus.text,"VFD comm error")==0,"bad response visible on screen");
    reset();Serial2.responseMode=1;
    const uint8_t tare[]={'#',2,'T',4};schedule(tare,4,20);
    check(!vfd_run(5) && !vfdRunning,"missing VFD response cannot report Running");
    check(commandQueue.pop()==CMD_TARE,"touch serviced while VFD disconnected");
    reset();vfdRunning=true;Serial2.responseMode=1;
    check(!vfd_stop() && vfdRunning,"unconfirmed Stop preserves known running state");
    check(strcmp(cache.tStatus.text,"VFD stop unconfirmed")==0,"stop failure visible");
    reset();Serial2.echoDelayMs=80;estopTimeUs=20000;
    check(!vfd_run(5) && Serial2.runFrames==0,"E-stop serviced during startup");
    check(commandQueue.pop()==CMD_STOP_ALL,"E-stop persists until executed");
    reset();
    const uint8_t framedSlider[]={'#',4,'T',6,35,0};
    Serial3.inject(framedSlider,sizeof(framedSlider));service_control_inputs();
    check(sliderPending && sliderPendingValue==35,"actual framed slider dispatch");
    const uint8_t page[]={'#',2,'P',2};Serial3.inject(page,4);service_control_inputs();
    check(myNex.currentPageId==2 && cache.hPos==-1,"page event invalidates display cache");
    reset();pc_ads1220.value=500;
    const uint8_t zero[]={'#',2,'T',5};schedule(zero,4,10);
    check(do_tare(200) && tareValue==500,"valid tare with continuous input service");
    check(commandQueue.pop()==CMD_ZERO_ENCODER,"button survives actual tare wait");
    reset();tareValue=123;pc_ads1220.value=500;schedule(stop,4,10);
    check(!do_tare(200) && tareValue==123,"Stop cancels tare without changing zero");
    check(commandQueue.pop()==CMD_STOP_ALL,"Stop remains queued after tare cancellation");
    printf("PASS: %u actual Nextion/State/VFD integration checks.\n",checks);
}
'''
(work/'io_test.cpp').write_text(source,encoding='utf-8')
env=os.environ.copy()
env['ZIG_GLOBAL_CACHE_DIR']=str(root/'.pio/zig-cache')
compiler=os.environ.get('ZIG_EXE',str(root/'.pio/native-tools/ziglang/zig.exe'))
command=[compiler,'c++','-std=c++11','-O2','-nostdlib++','-Wall','-Wextra',
         '-I'+str(stubs),'-I'+str(root/'include'),str(work/'io_test.cpp'),
         str(root/'source/Nextion.cpp'),str(root/'source/State.cpp'),
         str(root/'source/Vfd.cpp'),str(root/'source/Sensors.cpp'),'-o',str(work/'io_test.exe')]
subprocess.run(command,cwd=root,env=env,check=True)
subprocess.run([str(work/'io_test.exe')],cwd=root,check=True)
