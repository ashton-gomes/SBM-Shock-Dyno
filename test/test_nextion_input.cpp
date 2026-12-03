#include "NextionProtocol.hpp"
#include "CommandQueue.hpp"
#include <stdio.h>
#include <stdlib.h>

static unsigned checks = 0;
static void check(bool ok, const char* message) {
    ++checks;
    if (!ok) { fprintf(stderr, "FAIL: %s\n", message); exit(1); }
}

static PendingCommand command_for(uint8_t id) {
    switch (id) {
        case 1: return CMD_START_TEST; case 2: return CMD_PRESET_15;
        case 3: return CMD_STOP_ALL; case 4: return CMD_TARE;
        case 5: return CMD_ZERO_ENCODER; case 7: return CMD_JOG_FWD;
        case 8: return CMD_JOG_REV; case 9: return CMD_JOG_STOP;
        case 10: return CMD_PRESET_LOW; case 11: return CMD_PRESET_HIGH;
        case 12: return CMD_PRESET_SWEEP; case 13: return CMD_INCREASE_HZ;
        case 14: return CMD_DECREASE_HZ; default: return CMD_NONE;
    }
}

struct Receiver {
    nextion::Parser parser;
    CommandQueue commands;
    unsigned sliders = 0, pages = 0;
    uint16_t slider = 0;
    uint8_t page = 0;
    void bytes(const uint8_t* data, unsigned length, uint32_t now=0) {
        for (unsigned i = 0; i < length; ++i) {
            nextion::Event event;
            if (!parser.feed(data[i], now, event)) continue;
            if (event.type == nextion::EventType::Trigger) commands.push(command_for(event.id));
            else if (event.type == nextion::EventType::Slider) { ++sliders; slider = event.value; }
            else { ++pages; page = event.id; }
        }
    }
};

int main() {
    const uint8_t start[] = {'#',2,'T',1};
    const uint8_t tare[] = {'#',2,'T',4};
    const uint8_t stop[] = {'#',2,'T',3};
    const uint8_t plus[] = {'#',2,'T',13};
    // Every possible UART split, across repeated calls, preserves a touch.
    for (unsigned split = 0; split <= 4; ++split) {
        Receiver r;
        r.bytes(start,split,0);
        r.bytes(start+split,4-split,1);
        check(r.commands.pop()==CMD_START_TEST,"fragmented button received exactly once");
        check(r.commands.empty(),"no duplicate callback");
    }
    Receiver burst;
    burst.bytes(start,4); burst.bytes(tare,4); burst.bytes(plus,4);
    check(burst.commands.pop()==CMD_START_TEST,"burst order 1");
    check(burst.commands.pop()==CMD_TARE,"burst order 2: no single-slot overwrite");
    check(burst.commands.pop()==CMD_INCREASE_HZ,"burst order 3");
    for (unsigned value=0; value<=100; ++value) {
        const uint8_t legacy[] = {'#',2,'T',6,uint8_t(value),0};
        const uint8_t framed[] = {'#',4,'T',6,uint8_t(value),0};
        for (unsigned split=0; split<=6; ++split) {
            Receiver r;
            r.bytes(legacy,split); r.bytes(legacy+split,6-split,1); r.bytes(tare,4,2);
            check(r.sliders==1 && r.slider==value,"fragmented legacy slider");
            check(r.commands.pop()==CMD_TARE,"button after legacy slider preserved");
            Receiver s;
            s.bytes(framed,split); s.bytes(framed+split,6-split,1); s.bytes(tare,4,2);
            check(s.sliders==1 && s.slider==value,"fragmented framed slider");
            check(s.commands.pop()==CMD_TARE,"button after framed slider preserved");
        }
    }
    // Original trigger6 read '#' and length as its missing payload, eating Stop.
    Receiver missing;
    const uint8_t missingSlider[] = {'#',2,'T',6};
    missing.bytes(missingSlider,4); missing.bytes(stop,4);
    check(missing.sliders==0,"missing slider payload cannot change speed");
    check(missing.commands.pop()==CMD_STOP_ALL,"missing slider cannot consume Stop");
    Receiver missingFramed;
    const uint8_t missingFramedSlider[] = {'#',4,'T',6};
    missingFramed.bytes(missingFramedSlider,4); missingFramed.bytes(stop,4);
    check(missingFramed.sliders==0 && missingFramed.commands.pop()==CMD_STOP_ALL,
          "framed slider without payload cannot consume Stop");
    Receiver oneByte;
    const uint8_t partialSlider[] = {'#',2,'T',6,12};
    oneByte.bytes(partialSlider,5); oneByte.bytes(tare,4);
    check(oneByte.commands.pop()==CMD_TARE,"one-byte slider cannot consume next button");
    Receiver timeout;
    timeout.bytes(start,3,0xfffffffaU);
    timeout.parser.expire(20);
    timeout.bytes(tare,4,21);
    check(timeout.parser.timeouts==1,"timeout handles millis wrap");
    check(timeout.commands.pop()==CMD_TARE,"recover after truncated trigger");
    Receiver native;
    const uint8_t replies[] = {0x65,0,0x23,1,0xff,0xff,0xff,
        0x71,0x23,2,'T',1,0xff,0xff,0xff,0x70,'x','#','T',0xff,0xff,0xff};
    native.bytes(replies,sizeof(replies)); native.bytes(tare,4);
    check(native.parser.nativePackets==3,"native packets consumed independently");
    check(native.commands.pop()==CMD_TARE && native.commands.empty(),"native payload cannot spoof a touch");
    Receiver page;
    const uint8_t page35[] = {'#',2,'P',35};
    page.bytes(page35,4); check(page.pages==1 && page.page==35,"page ID equal to marker is valid");
    Receiver bad;
    const uint8_t garbage[] = {0x55,0xff,'#',255,'#',0,'#',2,'T',99,'#',4,'T',6,101,0};
    bad.bytes(garbage,sizeof(garbage)); bad.bytes(tare,4);
    check(bad.commands.pop()==CMD_TARE,"recover from invalid length, ID and slider value");
    check(bad.sliders==0,"invalid slider does not clamp into unintended motion");
    Receiver priority;
    priority.bytes(start,4); priority.bytes(plus,4); priority.bytes(stop,4);
    priority.bytes(start,4);
    check(priority.commands.pop()==CMD_STOP_ALL,"Stop overrides all buffered actions");
    check(priority.commands.stopping(),"Stop stays latched during operation");
    check(!priority.commands.push(CMD_START_TEST),"start during stop cannot restart drive");
    priority.commands.complete_stop();
    check(priority.commands.empty(),"no stale restart after Stop");
    check(priority.commands.push(CMD_START_TEST),"fresh input accepted after completed Stop");
    CommandQueue full;
    for (unsigned i=0;i<CommandQueue::CAPACITY;++i) check(full.push(CMD_TARE),"queue capacity");
    check(!full.push(CMD_START_TEST) && full.overflow==1,"overflow is counted, not silently overwritten");
    check(full.push(CMD_STOP_ALL) && full.pop()==CMD_STOP_ALL,"Stop accepted even with full queue");
    CommandQueue jog;
    jog.push(CMD_JOG_FWD); jog.push(CMD_JOG_STOP);
    check(jog.pop()==CMD_JOG_STOP,"fast press/release cancels pending jog");
    jog.complete_stop(); check(jog.empty(),"no jog start after release");
    // Continuous traffic, with parser and command queue drained in small chunks.
    Receiver longRun;
    for (unsigned i=0;i<10000;++i) {
        const uint8_t frame[] = {'#',2,'T',uint8_t((i%2)?13:14)};
        for (unsigned j=0;j<4;++j) longRun.bytes(frame+j,1,i);
        check(longRun.commands.pop()==((i%2)?CMD_INCREASE_HZ:CMD_DECREASE_HZ),"long fragmented burst");
    }
    check(longRun.parser.accepted==10000 && longRun.commands.overflow==0,"long-run no dropped valid packets");
    printf("PASS: %u Nextion parser and queue checks.\n",checks);
}
