#include "Config.hpp"
#include "State.hpp"
#include "Nextion.hpp"

namespace {

// Serial3 buffers incoming commands in this storage. It must remain alive
// for the entire program, so it is intentionally file-static.
uint8_t serial3_rx_buf[1024];

}  // namespace

// Hardware interfaces
EasyNex myNex(Serial3);
Protocentral_ADS1220 pc_ads1220;
QuadEncoder amtEncoder(1, PIN_ENC_A, PIN_ENC_B, 0);

// Measurement and encoder state
int32_t adc_data = 0;
int32_t tareValue = 0;
long encOffset = 0;
int32_t prevCounts = 0;
bool crankAngleZeroed = false;

// System and UI state
bool tared = false;
bool vfdRunning = false;
bool testRunning = false;
bool jogActive = false;
bool sliderPending = false;
bool targetHzPending = false;
float currentFreq = 0.0F;
float lastForce = NAN;
float lastDegrees = 0.0F;
float lastRadians = 0.0F;
float currentRPM = 0.0F;
float currentVelocity = NAN;
float targetHzValue = 0.0F;
unsigned long testStartTime = 0;
unsigned long lastUiTick = 0;
unsigned long lastWaveform = 0;
uint32_t prevCountsTs = 0;
unsigned long sliderPendingTime = 0;
unsigned long lastSweepUpdate = 0;
int sliderPendingValue = 0;
String cmdBuffer;
volatile bool estopPressed = false;
PresetMode presetMode = PRESET_NONE;
CommandQueue commandQueue;
DisplayCache cache = {"", "", "", "", "", "", "", "", -1, -1};
uint8_t uiSlot = 0;
uint32_t droppedCsvRows = 0;

void configure_nextion_rx_buffer() {
    Serial3.addMemoryForRead(serial3_rx_buf, sizeof(serial3_rx_buf));
}

bool enqueue_command(PendingCommand command) {
    const bool stopping = commandQueue.stopping();
    const bool accepted = commandQueue.push(command);
    if (!accepted && !stopping) nex_status("Input queue full");
    if (command == CMD_STOP_ALL || command == CMD_JOG_STOP) {
        sliderPending = false;
        targetHzPending = false;
    }
    return accepted;
}

bool control_stop_requested() {
    return estopPressed || commandQueue.stopping();
}
