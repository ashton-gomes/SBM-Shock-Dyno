#pragma once

#include <Arduino.h>
#include <EasyNextionLibrary.h>
#include "QuadEncoder.h"
#include <Protocentral_ADS1220.h>
#include "CommandQueue.hpp"

// Automatic test profiles selected from the Nextion interface.
enum PresetMode {
    PRESET_NONE,
    PRESET_LOW,
    PRESET_HIGH,
    PRESET_SWEEP,
};

struct DisplayCache {
    String tForce;
    String tDeg;
    String tRad;
    String tFreq;
    String tRPM;
    String tVel;
    String tElapsed;
    String tStatus;
    int jForce;
    int hPos;
};

// Hardware interfaces shared by the subsystem implementations.
extern EasyNex myNex;
extern Protocentral_ADS1220 pc_ads1220;
extern QuadEncoder amtEncoder;
extern int32_t adc_data;
extern int32_t tareValue;
extern long encOffset;
extern int32_t prevCounts;
extern bool crankAngleZeroed;

// Runtime state.
extern bool tared;
extern bool vfdRunning;
extern bool testRunning;
extern bool jogActive;
extern bool sliderPending;
extern bool targetHzPending;
extern float currentFreq;
extern float lastForce;
extern float lastDegrees;
extern float lastRadians;
extern float currentRPM;
extern float currentVelocity;
extern float targetHzValue;
extern unsigned long testStartTime;
extern unsigned long lastUiTick;
extern unsigned long lastWaveform;
extern uint32_t prevCountsTs;
extern unsigned long sliderPendingTime;
extern unsigned long lastSweepUpdate;
extern int sliderPendingValue;
extern String cmdBuffer;
extern volatile bool estopPressed;
extern PresetMode presetMode;
extern CommandQueue commandQueue;
bool enqueue_command(PendingCommand command);
bool control_stop_requested();
extern DisplayCache cache;
extern uint8_t uiSlot;
extern uint32_t droppedCsvRows;
