// ─────────────────────────────────────────────
// PinTracker Tag
// Real-time multi-anchor ranging with filtering & stabilization
// ─────────────────────────────────────────────

// ───────────── INCLUDES ─────────────

#define PINTRACKER_SUPPRESS_ARDUINO_ENTRY

#include "PinTracker_tag_role.h"

// Standard / Arduino
#include <math.h>
#include <SPI.h>
#include <Wire.h>
#include <string.h>
#include <Arduino.h>

// Display
#include <TFT_eSPI.h>

// UWB
#include "dw3000.h"
#include "PinTracker_shared.h"

// ─────────────────────────────────────────────
// SYSTEM CONFIGURATION
// ─────────────────────────────────────────────

// ───────────── BUILD CONFIG ─────────────

#define FW_VERSION "v1.0"

#define DEBUG_LEVEL   1   // 0 = off, 1 = normal, 2 = verbose
#define DEBUG_UWB     0
#define DEBUG_RX      0
#define DEBUG_SYS     0
#define USE_DISPLAY   1

#if DEBUG_LEVEL > 0
  #define DEBUG_SERIAL_BEGIN(baud) Serial.begin(baud)
  #define DEBUG_PRINT(...)         Serial.print(__VA_ARGS__)
  #define DEBUG_PRINTLN(...)       Serial.println(__VA_ARGS__)
  #define DEBUG_PRINTF(...)        Serial.printf(__VA_ARGS__)
#else
  #define DEBUG_SERIAL_BEGIN(baud)
  #define DEBUG_PRINT(...)
  #define DEBUG_PRINTLN(...)
  #define DEBUG_PRINTF(...)
#endif


// ───────────── SYSTEM SIZES ─────────────
const uint8_t MEDIAN_WINDOW = 7;
const uint8_t DISPLAY_BUFFER_LEN = 16;
const uint8_t RX_BUFFER_LEN = 22;
const uint8_t CAL_SAMPLES = 50;
const uint8_t STABILITY_SAMPLES = 120;


// ───────────── TIMING ─────────────
const uint32_t RANGE_INTERVAL_MS   = 33;
const uint32_t DISPLAY_INTERVAL_MS = 500;

const uint32_t RX_TIMEOUT_MS      = 20;
const uint32_t RX_EARLY_EXIT_MS   = 12;
const uint32_t TX_TIMEOUT_MS      = 50;


// ───────────── UNIT CONVERSIONS ─────────────
const float METERS_TO_INCHES = 39.3701f;


// ───────────── CALIBRATION ─────────────
const float DISTANCE_SCALE  = 1.0625f;
const float DISTANCE_OFFSET = -0.159f;


// ───────────── ANCHOR PROCESSING ─────────────
const float MAX_ANCHOR_JUMP_METERS   = 1.5f;   // reject extreme spikes
const float ANCHOR_DISAGREE_THRESH   = 0.25f;  // outlier rejection
const float MAX_ANCHOR_ERROR_METERS  = 0.5f;   // weighted fusion cutoff
const float WEIGHT_DECAY             = 6.0f;   // exp falloff strength
const float ANCHOR_REJECT_THRESH     = 0.18f;


// ───────────── CONFIDENCE MODEL ─────────────
const float SPREAD_THRESH_1 = 0.20f;
const float SPREAD_THRESH_2 = 0.40f;
const float SPREAD_THRESH_3 = 0.70f;

const float CONF_SPREAD_PENALTY_1 = 0.7f;
const float CONF_SPREAD_PENALTY_2 = 0.4f;
const float CONF_SPREAD_PENALTY_3 = 0.2f;

const float CONF_ANCHOR_2 = 0.8f;
const float CONF_ANCHOR_1 = 0.5f;

const float CONF_MOTION_PENALTY = 0.7f;
const float CONF_MIN            = 0.05f;


// ───────────── FILTER RESPONSE ─────────────
const float ALPHA_MIN = 0.05f;
const float ALPHA_MAX = 0.35f;

const float VELOCITY_LP_ALPHA = 0.2f;
const float VELOCITY_LP_DECAY = 0.8f;


// ───────────── LOCK STATE MACHINE ─────────────
const float LOCK_ACQUIRE_TOL_METERS = 0.05f;
const float LOCK_BREAK_TOL_METERS   = 0.20f;
const float LOCK_MIN_CONFIDENCE     = 80.0f;

const uint8_t   LOCK_CONFIRM_COUNT  = 5;

// ───────────── VELOCITY ─────────────
const float VELOCITY_BASE = 0.015f;
const float VELOCITY_DISTANCE_SCALE = 0.004f;
const float VELOCITY_LOCK_MULTIPLIER = 1.5f;


// ───────────── FREEZE LOGIC ─────────────
const float FREEZE_MAX_VELOCITY   =  0.03f;

const float FREEZE_MIN_CONFIDENCE = 65.0f;
const float UNFREEZE_DELTA_METERS =  0.2f;
const float VERY_STABLE_RATIO     =  0.8f;


// ───────────── RELIABILITY ─────────────
const float MAX_SPREAD_FOR_RELIABILITY = 1.2f;
const float MIN_CONFIDENCE_FOR_RELIABILITY = 70.0f;


// ───────────── DISPLAY ─────────────
const float DISPLAY_TAP_IN_FEET = 2.5f;
const float DISPLAY_STEP_NEAR_FEET = 0.5f;
const float DISPLAY_STEP_LONG_FEET = 1.0f;
const uint32_t DISPLAY_MOTION_HOLD_MS = 700;
const float DISPLAY_MOTION_ON_THRESH = 0.12f;
const float DISPLAY_MOTION_OFF_THRESH = 0.06f;
const float DISPLAY_ROT_ON_THRESH = 60.0f;
const float DISPLAY_ROT_OFF_THRESH = 25.0f;


// ───────────── UWB RADIO CONFIG ─────────────
const uint16_t POLL_TX_TO_RESP_RX_DLY_UUS =  300;
const uint16_t RESP_RX_TIMEOUT_UUS        = 9000;
const uint16_t TX_DELAY_UUS               = 3000;

constexpr float DW3000_RSSI_SCALE_FACTOR = 131072.0f;   // 2^17 per DW3000 RSSI formula
constexpr float DW3000_RSSI_OFFSET_DB    = 113.77f;     // calibration offset for DW3000
constexpr float DW3000_NO_SIGNAL_DBM     = -120.0f;     // fallback when no valid signal

SPISettings uwbSpiSettings;


// ───────────── IMU CONFIG ─────────────
const uint8_t IMU_WARMUP_SAMPLES = 5;

const uint8_t IMU_ADDR = 0x6B;

const float MOTION_ON_THRESH  = 0.08f;
const float MOTION_OFF_THRESH = 0.04f;

const float ROT_ON_THRESH  = 60.0f;
const float ROT_OFF_THRESH = 25.0f;

const float IMU_ROTATION_LP_ALPHA = 0.15f;
const float IMU_ROTATION_MAX = 300.0f;

const float IMU_GRAVITY = 1.0f;




const float CUP_DIAMETER_METERS = 0.108f;
const float DEBUG_STABILITY_MAX_SPREAD = 0.4f;



// ───────────── TYPES ─────────────
enum SystemState
{
  SYS_SEARCH,
  SYS_ACQUIRE,
  SYS_LOCKED,
  SYS_MOVING,
  SYS_REACQUIRE
};

struct SystemControl
{
  SystemState state = SYS_SEARCH;
  uint32_t lastMotionTime = 0;
  uint32_t lastStableTime = 0;
  uint32_t lastReacquireTime = 0;
};

SystemControl sys;

struct FilterState
{
  float smoothed = 0.0f;
  float confidence = 0.0f;
  float velocity_lp = 0.0f;
  bool  valid = false;
};

enum LockState
{
  SEARCHING,
  CANDIDATE,
  LOCKED
};

struct AnchorMeasurement
{
  uint8_t id;
  float   distance;
  float   rssi;
  bool    valid;
  bool    rejected;
};

struct UWBState
{
  // Buffers / radio
  uint8_t rx_buffer[RX_BUFFER_LEN];
  uint8_t frame_seq_nb = 0;
  uint32_t status_reg = 0;

  // Anchors
  AnchorMeasurement anchors[MAX_ANCHORS];
  uint8_t anchor_count = 0;
  float distance_spread = 0.0f;
  bool last_anchor_rejected[MAX_ANCHORS];

  // Signal
  float signal_strength = 0.0f;
  float signal_strength_peak = 0.0f;
};

struct IMUState
{
  // Raw sensor values
  float ax = 0, ay = 0, az = 0;
  float gx = 0, gy = 0, gz = 0;

  // Derived values
  float accel_mag = 0.0f;
  float motion = 0.0f;
  float rotation_rate = 0.0f;

  // Motion state (hysteresis)
  bool moving = false;

  // Warmup counter
  uint8_t warmup = 0;
};

struct RangeState
{
  // Median filter buffer
  float buffer[MEDIAN_WINDOW];
  uint8_t index = 0;
  uint8_t count = 0;

  // Raw measurement tracking
  float last_raw_distance = 0.0f;
  float raw_velocity = 0.0f;
};

struct DisplayState
{
  TFT_eSPI display;
  bool ready = false;

  bool frozen = false;
  float frozen_distance = 0.0f;
  int stable_count = 0;

  bool lock_displayed = false;

  char displayed_text[DISPLAY_BUFFER_LEN] = "";
  float displayed_distance = 0.0f;
  bool has_displayed_distance = false;
};

struct DebugSnapshot
{
  uint32_t dt_ms;
  uint32_t cycle;

  float median_now;
  float display_distance;
  float spread;

  char disp_buf[DISPLAY_BUFFER_LEN];
  char lcd_buf[DISPLAY_BUFFER_LEN];
  char motion_str[6];
  char lock_str[6];
};


// ───────────── GLOBAL STATE ─────────────

// Calibration
float cal_buffer[MAX_ANCHORS][CAL_SAMPLES];
uint16_t cal_index[MAX_ANCHORS] = {0};
float cal_spread_sum = 0.0f;
uint16_t cal_spread_count = 0;

float stability_sum[MAX_ANCHORS] = {0};
float stability_sum_sq[MAX_ANCHORS] = {0};
float stability_min[MAX_ANCHORS] = {0};
float stability_max[MAX_ANCHORS] = {0};
uint8_t stability_count[MAX_ANCHORS] = {0};
uint16_t stability_total_count = 0;

// Filter & Lock
FilterState filter;
LockState lockState = SEARCHING;
float lock_distance = 0.0f;
int lock_counter = 0;

// UWB
UWBState  uwb;
float anchor_last_dist[MAX_ANCHORS] = {0};

// IMU
IMUState imu;
bool imuPresent = false;

// Display
DisplayState displayState;
float current_display_distance = 0.0f;
float display_confidence = 0.0f;

// Ranging
RangeState rangeState;
uint8_t sweep_next_anchor_id = 0;

// Timing
uint32_t last_range_ms = 0;
uint32_t last_print_ms = 0;

// Debug/Stats
volatile uint16_t rx_attempt_count = 0;
volatile uint16_t rx_valid_count = 0;

int debug_health_valid = 0;
int debug_health_attempt = 0;

// UWB Config
extern dwt_txconfig_t txconfig_options;   // defined in dw3000 library

// messages
static uint8_t tx_poll_msg[] = PT_POLL_FRAME_INIT;
static uint8_t rx_resp_msg[] = PT_RESPONSE_FRAME_INIT;


// ─────────────────────────────────────────────
// FUNCTION DECLARATIONS
// ─────────────────────────────────────────────

// ───────────── INITIALIZATION ─────────────
void printStartupBanner(uint32_t device_id, bool imu_ok);
void initUWB();
void initDisplay();
void initIMU();

// ───────────── RANGING PIPELINE ─────────────
bool  runRangingCycle(float *distance);
void processMeasurement(float distance, float spread, bool moving);
float updateDisplayDistance(bool moving);

// ───────────── DISPLAY ─────────────
void formatDisplayFeetInches(float meters, char *out);
void formatGolferDistance(float meters, char *out);
bool updateDisplay(const float meters, char *display_str);
void drawConfidenceBars(float confidence);
void drawSearching();

// ───────────── UWB ─────────────
bool  sendPoll(uint8_t targetAnchorId);
bool  collectAnchorResponses();
bool  processAnchorResponse();
void  clearAnchorData();
float fuseAnchorDistances();
float computeAnchorSpread();

// ───────────── RADIO UTILITIES ─────────────
void clearRxFlags();
inline void restartReceiver();
inline void handleRadioErrors();
bool waitForIdle(uint32_t timeout_ms);
void logRadioStatus(const char* msg);
void stabilizeRadio();

// ───────────── SIGNAL & VALIDATION ─────────────
void extractSignalQuality();
float getVelocityThreshold(float distance);

// ───────────── FILTERING & CONFIDENCE ─────────────
void updateFilter(float measurement, float confidence);
float computeConfidence(float spread, int anchor_count, bool moving);
float confidenceToAlpha(float confidence);
void updateVelocity(const float distance);

// ───────────── IMU ─────────────
void readIMU();
void updateIMU();
bool imuIsMoving();

// ───────────── LOCK STATE MACHINE ─────────────
void updateFlagLock(const float distance, bool moving);
void updateLockIndicator();
void updateSystemState(bool moving, float spread, uint8_t anchor_count);
void filterReset();
void applyStateBehavior();
void printSystemState(SystemState s);

// ───────────── MATH ─────────────
float computeMedian(const float *values, uint8_t count);
float getMedianDistance();

// ───────────── DEBUG ─────────────
void debugTelemetry(bool moving);
void updateDebugTiming(DebugSnapshot &dbg);
void updateHealthStats();
void printTelemetryHeader(bool printForce);
void prepareDebugSnapshot(DebugSnapshot &dbg, bool moving, uint32_t cycle);
void printAnchorDebug(bool detailed);
void printDebugLevel1(const DebugSnapshot &dbg, bool moving);
void printDebugLevel2(const DebugSnapshot &dbg, bool moving);
void debugRxFrame(uint8_t* buf, uint32_t len);
void printAnchorTelemetrySummary(uint8_t anchor_id, float distance);
void updateAnchorStability(uint8_t anchor_id, float distance);
void printStabilityTable();
void resetStabilityStats();


// ─────────────────────────────────────────────
// IMPLEMENTATION
// ─────────────────────────────────────────────

// ───────────── ARDUINO ENTRY ─────────────

void setup_tag()
{
  DEBUG_SERIAL_BEGIN(115200);
  delay(200);

  initUWB();

#if USE_DISPLAY
  initDisplay();
#endif

  initIMU();

  for (int i = 0; i < MEDIAN_WINDOW; i++)
  {
    rangeState.buffer[i] = 0.0f;
  }

  uint32_t device_id = dwt_readdevid();   
  bool imu_ok = true;                     
  printStartupBanner(device_id, imu_ok);
}

void loop_tag() 
{
  uint32_t now = millis();
  float raw_distance;

  readIMU();
  updateIMU();
  bool moving = imuIsMoving();
  static uint32_t last_display_motion_ms = 0;
  static bool display_motion_active = false;

  bool display_motion_on =
    (imu.motion > DISPLAY_MOTION_ON_THRESH) ||
    (imu.rotation_rate > DISPLAY_ROT_ON_THRESH);

  bool display_motion_off =
    (imu.motion < DISPLAY_MOTION_OFF_THRESH) &&
    (imu.rotation_rate < DISPLAY_ROT_OFF_THRESH);

  if (display_motion_on)
  {
    display_motion_active = true;
    last_display_motion_ms = now;
  }
  else if (display_motion_active &&
           display_motion_off &&
           (now - last_display_motion_ms) >= DISPLAY_MOTION_HOLD_MS)
  {
    display_motion_active = false;
  }

  bool display_motion_hold = display_motion_active;

#if USE_DISPLAY
  if (display_motion_hold && displayState.ready)
  {
    drawSearching();
    drawConfidenceBars(0.0f);
  }
#endif

  // ---- Ranging ----
  if (now - last_range_ms >= RANGE_INTERVAL_MS) 
  {
    last_range_ms = now;
    if (runRangingCycle(&raw_distance))
    {
      processMeasurement(raw_distance, uwb.distance_spread, moving);

      updateSystemState(moving, uwb.distance_spread, uwb.anchor_count);
      applyStateBehavior();
    }
  }

  // ---- Display Update ----
  if (now - last_print_ms >= DISPLAY_INTERVAL_MS) 
  {
    last_print_ms = now;
    if (filter.valid) 
    {
      char display_str[DISPLAY_BUFFER_LEN];
      float display_distance = updateDisplayDistance(moving);
      current_display_distance = display_distance;
#if USE_DISPLAY
      static bool showing_distance = false;

      if (display_motion_hold)
      {
          showing_distance = false;
          drawSearching();
          drawConfidenceBars(0.0f);
      }
      else if (filter.confidence >= 50.0f)
      {
          if (!showing_distance)
          {
              displayState.display.fillRect(0, 65, 240, 190, TFT_BLACK);

              // force redraw
              displayState.displayed_text[0] = '\0';
              displayState.has_displayed_distance = false;

              showing_distance = true;
          }

          updateDisplay(display_distance, display_str);

          display_confidence =
            display_confidence * 0.85f +
            filter.confidence * 0.15f;

          drawConfidenceBars(display_confidence);
      }
      else
      {
          display_confidence =
            display_confidence * 0.85f +
            filter.confidence * 0.15f;

          if (showing_distance)
          {
              bool significant_change =
                displayState.has_displayed_distance &&
                (fabs(display_distance - displayState.displayed_distance) > UNFREEZE_DELTA_METERS);

              if (moving || significant_change)
              {
                  displayState.display.fillRect(0, 65, 240, 190, TFT_BLACK);
                  displayState.displayed_text[0] = '\0';
                  displayState.has_displayed_distance = false;
                  showing_distance = false;
                  drawSearching();
              }
              else
              {
                  drawConfidenceBars(display_confidence);
              }
          }
          else
          {
              drawSearching();
          }
      }
#endif
    }
  }

#if USE_DISPLAY
//  updateLockIndicator();  // always update this
#endif

  handleRadioErrors();    // radio cleanup
}

#ifndef PINTRACKER_SUPPRESS_ARDUINO_ENTRY
void setup()
{
  setup_tag();
}

void loop()
{
  loop_tag();
}
#endif

int confidenceToBars(float confidence)
{
    if (confidence <= 0.0f) return 0;
    if (confidence >= 90.0f) return 5;
    if (confidence >= 80.0f) return 4;
    if (confidence >= 70.0f) return 3;
    if (confidence >= 60.0f) return 2;
    return 1;
}

void drawConfidenceBars(float confidence)
{
    if (!displayState.ready) return;

    int bars = confidenceToBars(confidence);

    const int barWidth  = 16;
    const int barHeight = 10;
    const int spacing   = 6;

    const int totalWidth = (5 * barWidth) + (4 * spacing);

    int startX = (240 - totalWidth) / 2;
    int y = 200;

    for (int i = 0; i < 5; i++)
    {
        uint16_t color = (i < bars) ? TFT_GREEN : TFT_DARKGREY;

        displayState.display.fillRoundRect(
            startX + i * (barWidth + spacing),
            y,
            barWidth,
            barHeight,
            3,
            color
        );
    }
}

void drawSearching()
{
    const char* msg = "---";

    if (strcmp(displayState.displayed_text, msg) == 0)
        return;

    displayState.display.fillRect(0, 65, 240, 190, TFT_BLACK);

    snprintf(displayState.displayed_text, sizeof(displayState.displayed_text), "%s", msg);
    displayState.has_displayed_distance = false;

    displayState.display.setTextColor(TFT_YELLOW, TFT_BLACK);
    displayState.display.setTextSize(3);

    int w = displayState.display.textWidth(msg);

    displayState.display.setCursor((240 - w) / 2, 105);
    displayState.display.print(msg);
}


// ─────────────────────────────────────────────
// INITIALIZATION
// ─────────────────────────────────────────────

void printStartupBanner(uint32_t device_id, bool imu_ok)
{
#if DEBUG_LEVEL >= 1

  DEBUG_PRINTLN();
  DEBUG_PRINTLN("================================");
  DEBUG_PRINTF("   PinTracker %s \r\n", FW_VERSION);
  DEBUG_PRINTLN("================================");

  DEBUG_PRINTF("UWB : OK (0x%08lX)\r\n", device_id);
  DEBUG_PRINTF("IMU : %s\r\n", imu_ok ? "OK" : "FAIL");
  
  DEBUG_PRINTLN("MODE: RANGE RX");
  DEBUG_PRINTLN("--------------------------------");
  DEBUG_PRINTLN();

#endif
}

void initUWB()
{
  uwbSpiSettings = SPISettings(8000000L, MSBFIRST, SPI_MODE0);
  spiBegin(PIN_IRQ, PIN_RST);
  spiSelect(PIN_SS);

  delay(2);

  DEBUG_PRINTF("Applying manual XTRIM: 0x%02X\r\n", DW3000_XTRIM_VALUE);

  uint8_t init_result = pintrackerInitDw3000WithTrim();

  if (init_result != PT_DW3000_INIT_OK)
  {
    if (init_result == PT_DW3000_INIT_IDLE_FAILED)
      DEBUG_PRINTLN("DW3000 IDLE_RC check failed");
    else if (init_result == PT_DW3000_INIT_FIRST_FAILED)
      DEBUG_PRINTLN("DW3000 INIT FAILED (first pass)");
    else
      DEBUG_PRINTLN("DW3000 INIT FAILED (second pass)");

    while (1);
  }

  DEBUG_PRINTF("\r\nDEVICE ID: %08lX\r\n", dwt_readdevid());

  // ---- Optional debug LEDs ----
  dwt_setleds(DWT_LEDS_ENABLE | DWT_LEDS_INIT_BLINK);

  // ---- Radio configuration ----
  if (!pintrackerApplyRadioConfig(&txconfig_options))
  {
    DEBUG_PRINTLN("DW3000 CONFIG FAILED");
    while (1);
  }

  dwt_configciadiag(1);
  dwt_setrxaftertxdelay(POLL_TX_TO_RESP_RX_DLY_UUS);
  dwt_setrxtimeout(RESP_RX_TIMEOUT_UUS);
}

void initDisplay() 
{
  displayState.display.init();
  displayState.display.setRotation(0);
  displayState.display.fillScreen(TFT_BLACK);

  // Title: slightly bigger and lower
  displayState.display.setTextSize(3);
  displayState.display.setTextColor(TFT_GREEN, TFT_BLACK);

  const char *title = "PinTracker";
  int w = displayState.display.textWidth(title);

  displayState.display.setCursor(((240 - w) / 2) + 2, 40);
  displayState.display.print(title);

  displayState.ready = true;
}

void initIMU()
{
    Wire.begin(21, 22);       
    Wire.setClock(400000);
    Wire.setTimeOut(10);

    delay(50);                // give bus time

    uint8_t whoami = 0xFF;

    Wire.beginTransmission(IMU_ADDR);
    Wire.write(0x0F);   // WHO_AM_I

    if (Wire.endTransmission(false) != 0)  // repeated start
    {
        DEBUG_PRINTLN("IMU not responding (no ACK)");
        imuPresent = false;
        return;
    }

    uint8_t n = Wire.requestFrom(IMU_ADDR, (uint8_t)1);

    if (n == 1)
    {
        whoami = Wire.read();
        DEBUG_PRINTF("WHO_AM_I = 0x%02X\r\n", whoami);
        imuPresent = true;
    }
    else
    {
        DEBUG_PRINTLN("IMU read failed!");
        imuPresent = false;
        return;
    }

    delay(50);

    // ───────────── CONFIGURE IMU ─────────────

    // Reset device
    Wire.beginTransmission(IMU_ADDR);
    Wire.write(0x12); // CTRL3_C
    Wire.write(0x01); // SW_RESET
    Wire.endTransmission();
    delay(50);

    // Enable accelerometer (104 Hz, ±4g)
    Wire.beginTransmission(IMU_ADDR);
    Wire.write(0x10); // CTRL1_XL
    Wire.write(0x4A); // 104 Hz, 4g
    Wire.endTransmission();

    // Enable gyro (104 Hz, 2000 dps)
    Wire.beginTransmission(IMU_ADDR);
    Wire.write(0x11); // CTRL2_G
    Wire.write(0x4C); // 104 Hz, 2000 dps
    Wire.endTransmission();

    delay(10);

    DEBUG_PRINTLN("IMU initialized");
}


// ─────────────────────────────────────────────
// MAIN PROCESSING FLOW
// ─────────────────────────────────────────────

bool runRangingCycle(float *distance)
{
  if (sweep_next_anchor_id == 0)
    clearAnchorData();

  uint8_t target_anchor_id = ANCHOR_ID_BASE + sweep_next_anchor_id;

  if (!sendPoll(target_anchor_id))
  {
    DEBUG_PRINTF("Poll failed for A%d\r\n", target_anchor_id);
    return false;
  }

  if (!collectAnchorResponses())
    return false;

  sweep_next_anchor_id++;

  if (sweep_next_anchor_id < MAX_ANCHORS)
    return false;

  sweep_next_anchor_id = 0;

  if (uwb.anchor_count == 0)
  {
    uwb.distance_spread = 0.0f;
    *distance = 0.0f;
    DEBUG_PRINTLN("No anchor responses");
    return true;
  }

  float d = fuseAnchorDistances();

  uwb.distance_spread = computeAnchorSpread();

  bool good_for_cal =
      (uwb.anchor_count > 0) &&
      ((uwb.anchor_count < 2) || (uwb.distance_spread < DEBUG_STABILITY_MAX_SPREAD));

  if (good_for_cal)
  {
    cal_spread_sum += uwb.distance_spread;
    cal_spread_count++;

    for (int i = 0; i < uwb.anchor_count; i++)
    {
      printAnchorTelemetrySummary(
        uwb.anchors[i].id,
        uwb.anchors[i].distance
      );
    }
  }

  *distance = d;
  return true;
}

void processMeasurement(float distance, float spread, bool moving)
{
  bool valid = (uwb.anchor_count != 0);
 
  if (!valid)
  {
    filter.valid = false;
    displayState.frozen = false;
    lockState = SEARCHING;
  }
  else
  {
    updateVelocity(distance);

    rangeState.buffer[rangeState.index++] = distance;

    if (rangeState.index >= MEDIAN_WINDOW)
      rangeState.index = 0;

    if (rangeState.count < MEDIAN_WINDOW)
      rangeState.count++;

    float confidence = computeConfidence(
        spread,
        uwb.anchor_count,
        moving
    );

    if (sys.state == SYS_REACQUIRE)
    {
      confidence *= 0.5f;
    }

    filter.confidence = confidence * 100.0f;   // for display (0–100%)

    bool very_unreliable = (filter.confidence < 10.0f) &&
                           (spread > MAX_SPREAD_FOR_RELIABILITY) &&
                           (fabs(filter.velocity_lp) > 0.03f);

    if (very_unreliable)
    {
      updateFilter(distance, 1.0f);   // force max responsiveness
      DEBUG_PRINTF("  UR:%c\r\n", very_unreliable ? 'Y' : 'N');
    }
    else
    {
      updateFilter(distance, confidence);
    }

    float filtered = filter.smoothed;
    updateFlagLock(filtered, moving);
  }

  debugTelemetry(moving);
}

float updateDisplayDistance(bool moving)
{
  // ---- Inputs ----
  float spread = uwb.distance_spread;

  bool stable = (fabs(filter.velocity_lp) < FREEZE_MAX_VELOCITY);

  bool strong_lock = ((lockState == LOCKED) &&
                      (filter.confidence > FREEZE_MIN_CONFIDENCE));

  bool anchors_agree = (spread < ANCHOR_DISAGREE_THRESH);

  bool confidence_ok = (filter.confidence > MIN_CONFIDENCE_FOR_RELIABILITY);

  bool data_reliable = anchors_agree && confidence_ok;

  bool very_stable   = (fabs(filter.velocity_lp) < (FREEZE_MAX_VELOCITY * VERY_STABLE_RATIO));
  
  bool measurement_reliable = (data_reliable || very_stable);

  if (!displayState.frozen)
  {
    if (stable && measurement_reliable)
      displayState.stable_count++;
    else
      displayState.stable_count = 0;
  }

  // ---- Freeze Logic ----
  bool should_freeze = (displayState.stable_count > 7) &&
                       (measurement_reliable);

  bool should_unfreeze = (fabs(filter.velocity_lp) > FREEZE_MAX_VELOCITY) ||
                         (fabs(filter.smoothed - displayState.frozen_distance) > UNFREEZE_DELTA_METERS) ||
                         (!measurement_reliable);

  if (!displayState.frozen)
  {
    if (should_freeze)
    {
      displayState.frozen_distance = filter.smoothed;
      displayState.frozen = true;
    }
  }
  else
  {
    if (should_unfreeze)
    {
      displayState.frozen = false;
    }
  }

  // ---- Output ----
  if (displayState.frozen)
  {
    return displayState.frozen_distance;
  }

  if (rangeState.count < MEDIAN_WINDOW)
  {
    return filter.smoothed;
  }

  // ---- median (stable case) ----
  return getMedianDistance();
}

void formatDisplayFeetInches(float meters, char *out)
{
  int total_inches = (int)(meters * METERS_TO_INCHES + 0.5f);
  int feet = total_inches / 12;
  int inches = total_inches % 12;

  snprintf(out, DISPLAY_BUFFER_LEN, "%2d'%2d\"", feet, inches);
}

void formatGolferDistance(float meters, char *out)
{
  float feet = meters * METERS_TO_INCHES / 12.0f;

  if (feet < DISPLAY_TAP_IN_FEET)
  {
    snprintf(out, DISPLAY_BUFFER_LEN, "TAP-IN");
    return;
  }

  float step = DISPLAY_STEP_NEAR_FEET;
  if (feet >= 30.0f)
    step = DISPLAY_STEP_LONG_FEET;

  float rounded_feet = roundf(feet / step) * step;

  if (step >= 1.0f)
    snprintf(out, DISPLAY_BUFFER_LEN, "%.0f'", rounded_feet);
  else
    snprintf(out, DISPLAY_BUFFER_LEN, "%.1f'", rounded_feet);
}

bool updateDisplay(const float smoothed_m, char *display_str) 
{
  if (!displayState.ready) return false;

  formatGolferDistance(smoothed_m, display_str);

  if (strcmp(display_str, displayState.displayed_text) == 0)
  {
    displayState.displayed_distance = smoothed_m;
    displayState.has_displayed_distance = true;
    return false;
  }

  snprintf(displayState.displayed_text, sizeof(displayState.displayed_text), "%s", display_str);
  displayState.displayed_distance = smoothed_m;
  displayState.has_displayed_distance = true;

  displayState.display.fillRect(0, 65, 240, 140, TFT_BLACK);

  if (strcmp(display_str, "TAP-IN") == 0)
  {
    displayState.display.setTextSize(5);
    displayState.display.setTextColor(TFT_WHITE, TFT_BLACK);
    int textWidth = displayState.display.textWidth(display_str);
    displayState.display.setCursor((240 - textWidth) / 2, 105);
    displayState.display.print(display_str);
    return true;
  }

  char wholeBuf[8];
  char fracBuf[8] = "";
  char *dot = strchr(display_str, '.');

  if (dot != NULL)
  {
    size_t whole_len = dot - display_str;
    snprintf(wholeBuf, sizeof(wholeBuf), "%.*s", (int)whole_len, display_str);
    snprintf(fracBuf, sizeof(fracBuf), "%s", dot);
  }
  else
  {
    size_t len = strlen(display_str);
    if (len > 0 && display_str[len - 1] == '\'')
    {
      snprintf(wholeBuf, sizeof(wholeBuf), "%.*s", (int)(len - 1), display_str);
      snprintf(fracBuf, sizeof(fracBuf), "'");
    }
    else
    {
      snprintf(wholeBuf, sizeof(wholeBuf), "%s", display_str);
    }
  }

  char prefixBuf[8] = "";
  char onesBuf[2] = "";
  size_t wholeLen = strlen(wholeBuf);

  if (wholeLen > 0)
  {
    snprintf(prefixBuf, sizeof(prefixBuf), "%.*s", (int)(wholeLen - 1), wholeBuf);
    onesBuf[0] = wholeBuf[wholeLen - 1];
    onesBuf[1] = '\0';
  }

  displayState.display.setTextSize(6);
  int prefixWidth = displayState.display.textWidth(prefixBuf);
  int onesWidth = displayState.display.textWidth(onesBuf);
  int wholeWidth = displayState.display.textWidth(wholeBuf);

  int startX;
  if (dot != NULL)
  {
    const int onesCenterX = 120;
    startX = onesCenterX - prefixWidth - (onesWidth / 2);
  }
  else
  {
    startX = (240 - wholeWidth) / 2;
  }

  displayState.display.setTextSize(6);
  displayState.display.setTextColor(TFT_WHITE, TFT_BLACK);
  displayState.display.setCursor(startX, 105);
  displayState.display.print(wholeBuf);

  displayState.display.setTextSize(4);
  displayState.display.setTextColor(TFT_DARKGREY, TFT_BLACK);
  displayState.display.setCursor(startX + wholeWidth, 121);
  displayState.display.print(fracBuf);

  return true;
}

// ─────────────────────────────────────────────
// UWB RANGING
// ─────────────────────────────────────────────

bool sendPoll(uint8_t targetAnchorId)
{
  dwt_forcetrxoff();

  // ---- Prepare poll frame ---- 
  tx_poll_msg[PT_SEQ_NUM_INDEX] = uwb.frame_seq_nb;
  tx_poll_msg[PT_POLL_TARGET_ANCHOR_ID_INDEX] = targetAnchorId;

  // ---- Clear status ----
  dwt_write32bitreg(SYS_STATUS_ID,
                    SYS_STATUS_TXFRS_BIT_MASK |
                    SYS_STATUS_RXFCG_BIT_MASK |
                    SYS_STATUS_ALL_RX_TO |
                    SYS_STATUS_ALL_RX_ERR);

  dwt_writetxdata(sizeof(tx_poll_msg), tx_poll_msg, 0);
  dwt_writetxfctrl(sizeof(tx_poll_msg), 0, 1);

  // ---- Start transmission ----
  if (dwt_starttx(DWT_START_TX_IMMEDIATE) != DWT_SUCCESS)
  {
    uint32_t state = dwt_read32bitreg(SYS_STATE_LO_ID);
    uint32_t status = dwt_read32bitreg(SYS_STATUS_ID);
    DEBUG_PRINTF("TX start failed A%d STATE=0x%08lX STATUS=0x%08lX\r\n",
                 targetAnchorId, state, status);
    return false;
  }

  uint32_t start = millis();

  while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK))
  {
    if (millis() - start > TX_TIMEOUT_MS)
    {
      uint32_t state = dwt_read32bitreg(SYS_STATE_LO_ID);
      uint32_t status = dwt_read32bitreg(SYS_STATUS_ID);
      DEBUG_PRINTF("TX timeout A%d STATE=0x%08lX STATUS=0x%08lX\r\n",
                   targetAnchorId, state, status);
      restartReceiver();
      return false;
    }
  }

  dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);

  restartReceiver();
  rx_attempt_count++;
  return true;
}

bool collectAnchorResponses()
{
  uint32_t start = millis();
  uint32_t first_rx_time = 0;

  while (millis() - start < RX_TIMEOUT_MS)   
  {
    uwb.status_reg = dwt_read32bitreg(SYS_STATUS_ID);

    // good frame
    if (uwb.status_reg & SYS_STATUS_RXFCG_BIT_MASK)
    {
      if (first_rx_time == 0)
        first_rx_time = millis();

      dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);

      processAnchorResponse();   // ✅ your existing logic
      restartReceiver();

      if (uwb.anchor_count >= MAX_ANCHORS)
        break;
    }

    // timeout
    if (uwb.status_reg & SYS_STATUS_ALL_RX_TO)
    {
      dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO);
      break;
    }

    // error
    if (uwb.status_reg & SYS_STATUS_ALL_RX_ERR)
    {
      dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_ERR);
    }

    // early exit if nothing received
    if (first_rx_time == 0 && millis() - start > RX_EARLY_EXIT_MS)
    {
      break;
    }
  }

  uwb.frame_seq_nb++;
  uwb.frame_seq_nb &= 0xFF;
  return true;
}

bool processAnchorResponse()
{
  // ---- Frame Length ----
  uint32_t frame_len = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;

  if (frame_len < RX_BUFFER_LEN || frame_len > sizeof(uwb.rx_buffer))
    return false;

  // ---- Read Frame ----
  dwt_readrxdata(uwb.rx_buffer, frame_len, 0);

  // ---- Debug (optional) ----
#if DEBUG_RX
  debugRxFrame(uwb.rx_buffer, frame_len);
#endif

  // ---- Header Validation ----
  uint8_t seq = uwb.rx_buffer[PT_SEQ_NUM_INDEX];
  uwb.rx_buffer[PT_SEQ_NUM_INDEX] = 0;

  bool valid = (memcmp(uwb.rx_buffer, rx_resp_msg, PT_COMMON_HEADER_LENGTH) == 0);
  
  uwb.rx_buffer[PT_SEQ_NUM_INDEX] = seq;

  if (!valid)
    return false;

  // ---- Timestamps ----
  uint64_t resp_rx_ts = get_rx_timestamp_u64();

  uint32_t poll_rx_ts, resp_tx_ts;

  resp_msg_get_ts(&uwb.rx_buffer[PT_RESPONSE_POLL_RX_TS_INDEX], &poll_rx_ts);
  resp_msg_get_ts(&uwb.rx_buffer[PT_RESPONSE_RESP_TX_TS_INDEX], &resp_tx_ts);

  uint64_t poll_tx_ts = get_tx_timestamp_u64();

  // ---- TOF ----
  int64_t rtd_init = resp_rx_ts - poll_tx_ts;
  int64_t rtd_resp = resp_tx_ts - poll_rx_ts;

  if (rtd_init <= 0 || rtd_resp <= 0)
    return false;

  float clockOffsetRatio = ((float)dwt_readclockoffset()) / (uint32_t)(1 << 26);
  float tof = ((rtd_init - rtd_resp * (1.0f - clockOffsetRatio)) / 2.0f) * DWT_TIME_UNITS;
  float distance = tof * SPEED_OF_LIGHT;

  // ---- Calibration ----
  distance = distance * DISTANCE_SCALE + DISTANCE_OFFSET;

  if (distance < 0.0f) 
      distance = 0.0f;

  extractSignalQuality();

  // ---- Stability ----
  uint8_t anchor_id = uwb.rx_buffer[PT_RESPONSE_ANCHOR_ID_INDEX];

  if (anchor_id < ANCHOR_ID_BASE || anchor_id >= ANCHOR_ID_BASE + MAX_ANCHORS)
    return false;

  uint8_t anchor_index = anchor_id - ANCHOR_ID_BASE;

  bool rejected = false;

  {
      float prev = anchor_last_dist[anchor_index];

      if (prev > 0.0f)
      {
          float delta = distance - prev;

          // Reject obvious garbage
          if (fabs(delta) > MAX_ANCHOR_JUMP_METERS)
          {
              rejected = true;
/*
              DEBUG_PRINTF("[REJECT] A%d %.2f -> %.2f\r\n",
                          anchor_id,
                          prev,
                          distance);
*/
          }
      }

      // only update history if accepted
      if (!rejected)
      {
          anchor_last_dist[anchor_index] = distance;
      }
  }

  if (!rejected && uwb.anchor_count < MAX_ANCHORS)
  {
    uwb.anchors[uwb.anchor_count].id       = anchor_id;
    uwb.anchors[uwb.anchor_count].distance = distance;
    uwb.anchors[uwb.anchor_count].rssi     = uwb.signal_strength_peak;
    uwb.anchors[uwb.anchor_count].valid    = true;

    uwb.anchor_count++;
    rx_valid_count++;
//    updateAnchorStability(anchor_id, distance);
  }
  return true;
}

void clearAnchorData()
{
  uwb.anchor_count = 0;

  for (int i = 0; i < MAX_ANCHORS; i++)
  {
    uwb.anchors[i].valid = false;
    uwb.anchors[i].rejected = false;
  }
}

float fuseAnchorDistances()
{
  if (uwb.anchor_count == 0)
    return 0.0f;

  // ---- Copy Valid Anchors ----
  float d[MAX_ANCHORS];
  int count = 0;

  for (int i = 0; i < uwb.anchor_count; i++)
  {
    if (uwb.anchors[i].valid)
    {
      d[count++] = uwb.anchors[i].distance;
    }
  }

  if (count == 0)
    return 0.0f;

  if (count == 2 && filter.valid && fabs(d[1] - d[0]) > ANCHOR_REJECT_THRESH)
  {
    float reference = filter.smoothed;
    float err0 = fabs(d[0] - reference);
    float err1 = fabs(d[1] - reference);
    float keep = (err0 <= err1) ? d[0] : d[1];

    for (int i = 0; i < uwb.anchor_count; i++)
    {
      if (uwb.anchors[i].valid && fabs(uwb.anchors[i].distance - keep) > 0.001f)
      {
        uwb.anchors[i].rejected = true;
      }
    }

    return keep;
  }

  // ---- Sort ----
  for (int i = 0; i < count - 1; i++)
  {
    for (int j = i + 1; j < count; j++)
    {
      if (d[j] < d[i])
      {
        float tmp = d[i];
        d[i] = d[j];
        d[j] = tmp;
      }
    }
  }

  float median;

  if (count % 2 == 0)
  {
    median = 0.5f * (d[count/2 - 1] + d[count/2]);
  }
  else
  {
    median = d[count/2];
  }

  float sum = 0.0f;
  float wsum = 0.0f;
  int accepted = 0;

  for (int i = 0; i < uwb.anchor_count; i++)
  {
    if (!uwb.anchors[i].valid)
      continue;

    float dist = uwb.anchors[i].distance;
    float err = fabs(dist - median);

    if (err > ANCHOR_REJECT_THRESH)
    {
      uwb.anchors[i].rejected = true;
      continue;
    }

    float w = expf(-err * WEIGHT_DECAY);

    sum += dist * w;
    wsum += w;
    accepted++;
  }

  if (accepted > 0 && wsum > 0.0f)
    return sum / wsum;

  return median;
}

float computeAnchorSpread()
{
  if (uwb.anchor_count < 2)
    return 0.0f;

  float min_d = uwb.anchors[0].distance;
  float max_d = uwb.anchors[0].distance;

  for (int i = 1; i < uwb.anchor_count; i++)
  {
    if (uwb.anchors[i].distance < min_d)
      min_d = uwb.anchors[i].distance;

    if (uwb.anchors[i].distance > max_d)
      max_d = uwb.anchors[i].distance;
  }

  // Raw spread between farthest and nearest anchor
  float spread = max_d - min_d;

  // Compensate for golf cup physical diameter
  spread -= CUP_DIAMETER_METERS;

  // Clamp so spread never goes negative
  if (spread < 0.0f) 
    spread = 0.0f;

  return spread;
}


// ─────────────────────────────────────────────
// RADIO UTILITIES
// ─────────────────────────────────────────────

inline void restartReceiver()
{
  pintrackerRestartReceiver();
}

inline void handleRadioErrors()
{
  uint32_t status = dwt_read32bitreg(SYS_STATUS_ID);

  if (status & (SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR))
  {
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
  }
}

void clearRxFlags()
{
  dwt_write32bitreg(SYS_STATUS_ID,
                    SYS_STATUS_RXFCG_BIT_MASK | 
                    SYS_STATUS_ALL_RX_TO | 
                    SYS_STATUS_ALL_RX_ERR);
}

bool waitForIdle(uint32_t timeout_ms)
{
  uint32_t start = millis();

  while ((millis() - start) < timeout_ms)
  {
    uint32_t state = dwt_read32bitreg(SYS_STATE_LO_ID);
    uint8_t pmsc = (state >> 16) & 0xFF;

    if (pmsc == 0x03) return true;    // IDLE
    delay(1);
  }

  DEBUG_PRINTLN("DW3000 failed to reach IDLE");
  return false;
}

void logRadioStatus(const char* msg)
{
#if DEBUG_UWB
  uint32_t state  = dwt_read32bitreg(SYS_STATE_LO_ID);
  uint32_t status = dwt_read32bitreg(SYS_STATUS_ID);

  DEBUG_PRINTF("%-10.10s | STATE_LO=0x%08lX | STATUS=0x%08lX\r\n", msg, state, status);
#endif
}

void stabilizeRadio()
{
#if DEBUG_UWB
  uint8_t last_pmsc = 0xFF;
  uint32_t start = millis();

  while (1)
  {
    uint32_t state   = dwt_read32bitreg(SYS_STATE_LO_ID);
    uint8_t  pmsc    = (state >> 16) & 0xFF;
    uint32_t elapsed = millis() - start;

    // Print only on change
    if (pmsc != last_pmsc)
    {
      DEBUG_PRINTF("[%6lu ms]  PMSC_STATE = 0x%02X\r\n", elapsed, pmsc);
      last_pmsc = pmsc;
    }

    if (pmsc == 0x03)
    {
      DEBUG_PRINTF("Radio ready after %lu ms\r\n", elapsed);
      return;
    }

    delay(1);  // prevent tight spin
  }
#endif
}


// ─────────────────────────────────────────────
// SIGNAL & VALIDATION
// ─────────────────────────────────────────────

void extractSignalQuality()
{
  dwt_rxdiag_t diag;
  dwt_readdiagnostics(&diag);

  if (diag.ipatovAccumCount > 0 && diag.ipatovPower > 0)
  {
    float N = (float)diag.ipatovAccumCount;
    float C = (float)diag.ipatovPower;

    uwb.signal_strength =
        10.0f * log10f((C * DW3000_RSSI_SCALE_FACTOR) / (N * N)) - DW3000_RSSI_OFFSET_DB;
  }
  else
  {
    uwb.signal_strength = DW3000_NO_SIGNAL_DBM;
  }

  uwb.signal_strength_peak = uwb.signal_strength;
}

float getVelocityThreshold(float distance)
{
  float threshold = VELOCITY_BASE + VELOCITY_DISTANCE_SCALE * distance;

  // Increase threshold when locked (more stable)
  if (lockState == LOCKED)
  {
    threshold *= VELOCITY_LOCK_MULTIPLIER;
  }
  return threshold;
}


// ─────────────────────────────────────────────
// FILTERING & CONFIDENCE
// ─────────────────────────────────────────────

float computeConfidence(float spread, int anchor_count, bool moving)
{
  float c = 1.0f;

  // ================= SPREAD =================

  // 0.00 spread -> no penalty
  // 0.30 spread -> heavy penalty

  float spread_penalty = 1.0f - (spread * 2.5f);

  // clamp
  if (spread_penalty < 0.15f)
      spread_penalty = 0.15f;

  c *= spread_penalty;

  // ================= ANCHOR COUNT =================
  if (anchor_count == 2) c *= CONF_ANCHOR_2;
  if (anchor_count <= 1) c *= CONF_ANCHOR_1;

  // ================= MOTION =================
  if (moving) c *= CONF_MOTION_PENALTY;

  // Clamp
  if (c < CONF_MIN) c = CONF_MIN;

  return c;
}

float confidenceToAlpha(float confidence)
{
  const float alpha_min = ALPHA_MIN;  // very smooth
  const float alpha_max = ALPHA_MAX;  // very responsive

  return alpha_min + (alpha_max - alpha_min) * confidence;
}

void  updateVelocity(const float distance)
{
  rangeState.raw_velocity = distance - rangeState.last_raw_distance;
  rangeState.last_raw_distance = distance; 

  filter.velocity_lp = VELOCITY_LP_DECAY * filter.velocity_lp + VELOCITY_LP_ALPHA * rangeState.raw_velocity;
}

void updateFilter(float measurement, float confidence)
{
    float alpha = confidenceToAlpha(confidence);

    if (!filter.valid)
    {
        filter.smoothed = measurement;
        filter.valid = true;
        return;
    }

    // Exponential smoothing
    filter.smoothed = filter.smoothed + alpha * (measurement - filter.smoothed);
    return;
}


// ─────────────────────────────────────────────
// IMU
// ─────────────────────────────────────────────

void readIMU()
{
  if (!imuPresent)
    return;

  // ───────────── WARMUP ─────────────
  if (imu.warmup < IMU_WARMUP_SAMPLES)
  {
    imu.warmup++;
    return;
  }

  // ───────────── CONNECTION CHECK ─────────────
  Wire.beginTransmission(IMU_ADDR);
  if (Wire.endTransmission(true) != 0)
  {
    imuPresent = false;
    DEBUG_PRINTLN("IMU disconnected!");
    return;
  }

  // ───────────── REQUEST DATA ─────────────
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(0x22); // start at OUTX_L_G
    
  if (Wire.endTransmission(false) != 0)
  {
    imuPresent = false;
    DEBUG_PRINTLN("IMU write failed!");
    return;
  }

  uint8_t n = Wire.requestFrom(IMU_ADDR, (uint8_t)12);

 // ───────────── VALIDAT READ LENGTH ─────────────
  if (n != 12)
  {
    imuPresent = false;
    DEBUG_PRINTLN("IMU read incomplete!");
    return;
  }

  // ───────────── SAFE READ ─────────────
  int16_t gx_raw = Wire.read() | (Wire.read() << 8);
  int16_t gy_raw = Wire.read() | (Wire.read() << 8);
  int16_t gz_raw = Wire.read() | (Wire.read() << 8);

  int16_t ax_raw = Wire.read() | (Wire.read() << 8);
  int16_t ay_raw = Wire.read() | (Wire.read() << 8);
  int16_t az_raw = Wire.read() | (Wire.read() << 8);

  // Gyro: 2000 dps → 70 mdps/LSB
  imu.gx = gx_raw * 0.07f;
  imu.gy = gy_raw * 0.07f;
  imu.gz = gz_raw * 0.07f;

  // Accel: 4g → 0.122 mg/LSB
  imu.ax = ax_raw * 0.000122f;
  imu.ay = ay_raw * 0.000122f;
  imu.az = az_raw * 0.000122f;
}

void updateIMU()
{
  if (!imuPresent)
  {
    imu.accel_mag = IMU_GRAVITY;
    imu.motion = 0.0f;
    imu.rotation_rate = 0.0f;
    return;
  }

  imu.accel_mag = sqrtf(imu.ax*imu.ax + imu.ay*imu.ay + imu.az*imu.az);
  imu.motion = fabs(imu.accel_mag - IMU_GRAVITY);

  const float MOTION_DEADBAND = 0.03f;  // start here

  if (imu.motion < MOTION_DEADBAND)
    imu.motion = 0.0f;

  float rotation_raw = sqrtf(imu.gx*imu.gx + imu.gy*imu.gy + imu.gz*imu.gz);

  const float ROTATION_DEADBAND = 1.0f;  // deg/sec

  if (rotation_raw < ROTATION_DEADBAND)
    rotation_raw = 0.0f;

// Low-pass filter
  imu.rotation_rate = (1.0f - IMU_ROTATION_LP_ALPHA) * imu.rotation_rate + IMU_ROTATION_LP_ALPHA * rotation_raw;

// Clamp extreme spikes
  if (imu.rotation_rate > IMU_ROTATION_MAX) imu.rotation_rate = IMU_ROTATION_MAX;
}

bool imuIsMoving()
{
    static uint8_t motionOnCount = 0;
    static uint8_t motionOffCount = 0;

    const uint8_t ON_COUNT_REQUIRED  = 3;  // ~300 ms
    const uint8_t OFF_COUNT_REQUIRED = 5;  // ~500 ms

    bool motionTrigger =
        (imu.motion > MOTION_ON_THRESH) ||
        (imu.rotation_rate > ROT_ON_THRESH);

    bool stillTrigger =
        (imu.motion < MOTION_OFF_THRESH) &&
        (imu.rotation_rate < ROT_OFF_THRESH);

    if (!imu.moving)
    {
        if (motionTrigger)
        {
            motionOnCount++;
            if (motionOnCount >= ON_COUNT_REQUIRED)
            {
                imu.moving = true;
                motionOnCount = 0;
            }
        }
        else
        {
            motionOnCount = 0;
        }
    }
    else
    {
        if (stillTrigger)
        {
            motionOffCount++;
            if (motionOffCount >= OFF_COUNT_REQUIRED)
            {
                imu.moving = false;
                motionOffCount = 0;
            }
        }
        else
        {
            motionOffCount = 0;
        }
    }

    return imu.moving;
}


// ─────────────────────────────────────────────
// LOCK STATE MACHINE
// ─────────────────────────────────────────────

void updateFlagLock(const float distance, bool moving) 
{
  if (sys.state == SYS_REACQUIRE || sys.state == SYS_MOVING)
  {
    lockState = SEARCHING;
    displayState.frozen = false;
    displayState.stable_count = 0;
    return;
  }

  float delta = fabs(distance - lock_distance);

  switch (lockState)
  {
    case SEARCHING:
      lock_counter = 0;

      if (!moving  && filter.confidence > LOCK_MIN_CONFIDENCE)
      {
        lock_distance = distance;
        lock_counter = 1;
        lockState = CANDIDATE;
      }
      break;

    case CANDIDATE:
      if (delta <LOCK_ACQUIRE_TOL_METERS && filter.confidence > LOCK_MIN_CONFIDENCE)
      {
        lock_counter++;

        if (lock_counter > LOCK_CONFIRM_COUNT)
        {
          lockState = LOCKED;
        }
      }
      else
      {
        lockState = SEARCHING;
        displayState.frozen = false;
        displayState.stable_count = 0;
      }
      break;

    case LOCKED:
      if (delta > LOCK_BREAK_TOL_METERS || moving)
      {
        lockState = SEARCHING;
        displayState.frozen = false;
        displayState.stable_count = 0;
      }
      break;
  }
}

void updateLockIndicator() 
{
  if (!displayState.ready) return;

  const int y = 190;  // 210 is bottom of screen

  if (lockState == LOCKED)
  {
    if (!displayState.lock_displayed)
    {
      displayState.display.setTextSize(2);
      displayState.display.setTextColor(TFT_YELLOW, TFT_BLACK);

      const char* msg = "LOCK";
      int w = displayState.display.textWidth(msg);

      displayState.display.fillRect(0, y, 240, 30, TFT_BLACK);
      displayState.display.setCursor((240 - w) / 2, y);
      displayState.display.print(msg);

      displayState.lock_displayed = true;
    }
  }
  else
  {
    if (displayState.lock_displayed)
    {
      displayState.display.fillRect(0, y, 240, 30, TFT_BLACK);
      displayState.lock_displayed = false;
    }
  }
}


void updateSystemState(bool moving, float spread, uint8_t anchor_count)
{
  const float STABLE_SPREAD = 0.10f;
  const uint8_t UNSTABLE_THRESHOLD = 5;
  const uint32_t MOTION_SETTLE_MS = 800;

  uint32_t now = millis();
  
  bool settling = (now - sys.lastMotionTime < MOTION_SETTLE_MS);

  // 🔥 persistent across calls
  static uint8_t unstableCount = 0;

  bool stable = (spread < STABLE_SPREAD) && (anchor_count >= 2);

  // track instability
  if (!stable && !settling)
    unstableCount++;
  else
    unstableCount = 0;

  if (moving)
  {
    sys.lastMotionTime = now;
    sys.state = SYS_MOVING;
    return;
  }

  switch (sys.state)
  {
    case SYS_SEARCH:
      if (anchor_count > 0)
        sys.state = SYS_ACQUIRE;
      break;

    case SYS_ACQUIRE:
      if (stable)
        sys.state = SYS_LOCKED;
      break;

    case SYS_LOCKED:
    {
      const float HARD_SPREAD = 0.25f;

      // 🔥 Immediate trigger for clearly bad data
      if (spread > HARD_SPREAD)
      {
        sys.state = SYS_REACQUIRE;
        sys.lastReacquireTime = now;
        unstableCount = 0;

#if DEBUG_SYS
        DEBUG_PRINTF("[REACQ HARD] spread=%.2f\r\n", spread);
#endif
        break;
      }

      // 🧠 Normal instability (requires persistence)
      if (unstableCount >= UNSTABLE_THRESHOLD)
      {
        uint8_t count = unstableCount;

        sys.state = SYS_REACQUIRE;
        sys.lastReacquireTime = now;
        unstableCount = 0;

#if DEBUG_SYS
        DEBUG_PRINTF("[REACQ SOFT] spread=%.2f count=%d\r\n", spread, count);
#endif
      }
    }
    break;

    case SYS_MOVING:
      if (now - sys.lastMotionTime > MOTION_SETTLE_MS)
      {
        sys.state = SYS_REACQUIRE;
        sys.lastReacquireTime = now;   // ✅ transition moment
      }
      break;

    case SYS_REACQUIRE:
      if (stable && (now - sys.lastReacquireTime > 300))
      {
        sys.state = SYS_LOCKED;
      }
      break;
  }
}


void filterReset()
{
  filter.valid = false;

  rangeState.count = 0;
  rangeState.index = 0;

  filter.velocity_lp = 0.0f;

#if DEBUG_SYS
  DEBUG_PRINTLN("Filter reset");
#endif
}


void applyStateBehavior()
{
  static SystemState lastState = SYS_SEARCH;

  if (sys.state == lastState)
    return;

  lastState = sys.state;

  printSystemState(sys.state);

  switch (sys.state)
  {
    case SYS_REACQUIRE:
      filterReset();
      break;

    case SYS_MOVING:
      break;

    case SYS_LOCKED:
      break;

    default:
      break;
  }
}


void printSystemState(SystemState s)
{
#if DEBUG_SYS
  switch (s)
  {
    case SYS_SEARCH:    Serial.println("[SYS] SEARCH"); break;
    case SYS_ACQUIRE:   Serial.println("[SYS] ACQUIRE"); break;
    case SYS_LOCKED:    Serial.println("[SYS] LOCKED"); break;
    case SYS_MOVING:    Serial.println("[SYS] MOVING"); break;
    case SYS_REACQUIRE: Serial.println("[SYS] REACQUIRE"); break;
  }
#endif
}


// ─────────────────────────────────────────────
// MATH UTILITIES
// ─────────────────────────────────────────────

float computeMedian(const float *arr, uint8_t n)
{
  float temp[MEDIAN_WINDOW];
 
  if (n > MEDIAN_WINDOW)
  {
    n = MEDIAN_WINDOW;
  }

  memcpy(temp, arr, n * sizeof(float));

  for (int i = 0; i < n - 1; i++)
  {
    for (int j = i + 1; j < n; j++)
    {
      if (temp[j] < temp[i])
      {
        float t = temp[i];
        temp[i] = temp[j];
        temp[j] = t;
      }
    }
  }
  return temp[n/2];
}

float getMedianDistance()
{
  if (rangeState.count == 0)
    return filter.smoothed;

  return computeMedian(rangeState.buffer, rangeState.count);
}


// ─────────────────────────────────────────────
// DEBUG
// ─────────────────────────────────────────────

void debugTelemetry(bool moving)
{
#if DEBUG_LEVEL == 0
  return;
#endif

  static uint32_t cycle = 0;
  cycle++;

  DebugSnapshot dbg;

  updateDebugTiming(dbg);
  updateHealthStats();
  printTelemetryHeader(false);
  prepareDebugSnapshot(dbg, moving, cycle);

#if DEBUG_LEVEL == 1
  printDebugLevel1(dbg, moving);
#elif DEBUG_LEVEL >= 2
  printDebugLevel2(dbg, moving);
#endif
}

void updateDebugTiming(DebugSnapshot &dbg)
{
  static uint32_t last_ms = 0;

  uint32_t now_ms = millis();
  dbg.dt_ms = now_ms - last_ms;
  last_ms = now_ms;
}

void updateHealthStats()
{
  static unsigned long last_health = 0;
 
  if (millis() - last_health > 1000)
  {
    last_health = millis();

    debug_health_valid   = rx_valid_count;
    debug_health_attempt = rx_attempt_count * MAX_ANCHORS;

    rx_valid_count = 0;
    rx_attempt_count = 0;
  }
}

void printTelemetryHeader(bool forcePrint = false)
{
  static bool header_printed = false;

  if (header_printed && !forcePrint)
    return;

  DEBUG_PRINTLN();

#if DEBUG_LEVEL == 1
  DEBUG_PRINTLN("   CYC     TIME      A1      A2      A3     SPRD   STATE     VEL   CONF   S    DIST    DISPm   DISPi     LCD    BAR  ");
  DEBUG_PRINTLN(" --------------------------------------------------------------------------------------------------------------------");
#elif DEBUG_LEVEL >= 2
  DEBUG_PRINTLN("   CYC     TIME      A1      A2      A3     SPRD   STATE     VEL   CONF   S    DIST    DISPm   DISPi     LCD    R1    R2    R3    AMAG    MOT   ROT ");
  DEBUG_PRINTLN(" --------------------------------------------------------------------------------------------------------------------------------------------------");
#endif

  header_printed = true;
}

void prepareDebugSnapshot(DebugSnapshot &dbg, bool moving, uint32_t cycle)
{
  dbg.cycle = cycle;
  dbg.median_now = getMedianDistance();
  dbg.display_distance = current_display_distance;

//      displayState.frozen ?
//      displayState.frozen_distance :
//      filter.smoothed;

  dbg.spread = uwb.distance_spread;

  formatDisplayFeetInches(dbg.display_distance, dbg.disp_buf);
  snprintf(dbg.lcd_buf, sizeof(dbg.lcd_buf), "%s", displayState.displayed_text[0] ? displayState.displayed_text : "----");

  strcpy(dbg.motion_str, moving ? "MOVE" : "STOP");

  switch (lockState)
  {
    case SEARCHING: strcpy(dbg.lock_str, "SRCH"); break;
    case CANDIDATE: strcpy(dbg.lock_str, "CAND"); break;
    case LOCKED:    strcpy(dbg.lock_str, "LOCK"); break;
  }
}

void printConfidenceBars(float confidence)
{
    int bars = confidenceToBars(confidence);

    DEBUG_PRINT("  ");
    
    for (int i = 0; i < 5; i++)
    {
        DEBUG_PRINT(i < bars ? "#" : "-");
    }
}

void printAnchorDebug(bool detailed)
{
  for (int slot = 0; slot < MAX_ANCHORS; slot++)
  {
    uint8_t anchor_id = ANCHOR_ID_BASE + slot;
    bool found = false;

    for (int i = 0; i < uwb.anchor_count; i++)
    {
      if (uwb.anchors[i].id == anchor_id && uwb.anchors[i].valid)
      {
        float dist = uwb.anchors[i].distance;

        if (detailed)
        {
          DEBUG_PRINTF("%6.2f%c(%3.0f%%) ",
              dist,
              uwb.anchors[i].rejected ? 'x' : ' ',
              uwb.anchors[i].rssi);
        }
        else
        {
          DEBUG_PRINTF("%6.2f%c ",
              dist,
              uwb.anchors[i].rejected ? 'x' : ' ');
        }

        found = true;
        break;
      }
    }

    if (!found)
    {
      if (detailed)
        DEBUG_PRINTF("%6s (%3s) ", "  ---- ", " --- ");
      else
        DEBUG_PRINTF("%6s ", "  ---- ");
    }
  }
}

void printDebugLevel1(const DebugSnapshot &dbg, bool moving)
{
  DEBUG_PRINTF("%6lu  %5lu ms  ", dbg.cycle, dbg.dt_ms);

  printAnchorDebug(false);

  if (uwb.anchor_count >= 2)
    DEBUG_PRINTF("%6.2f ", dbg.spread);
  else
    DEBUG_PRINTF("%6s ", "----");

  int bars = 0;

  if (displayState.frozen)
    bars = 5;
  else if (lockState == CANDIDATE)
    bars = 3;
  else if (moving)
    bars = 0;
  else
    bars = 1;

  DEBUG_PRINT("  ");
  for (int i = 0; i < 5; i++)
    DEBUG_PRINT(i < bars ? "#" : "-");
  DEBUG_PRINT("  ");

  DEBUG_PRINTF("  %4.2f", fabs(filter.velocity_lp));
  DEBUG_PRINTF("   %3.0f%%", filter.confidence);
  DEBUG_PRINTF("  %2d", displayState.stable_count);

  DEBUG_PRINTF("  %6.2f", filter.smoothed);
  DEBUG_PRINTF("  %6.2f", dbg.display_distance);
  DEBUG_PRINTF("   %6s", dbg.disp_buf);
  DEBUG_PRINTF("  %7s", dbg.lcd_buf);

  printConfidenceBars(display_confidence);

  DEBUG_PRINTLN();
}

void printDebugLevel2(const DebugSnapshot &dbg, bool moving)
{
  DEBUG_PRINTF("%6lu  %5lu ms  ", dbg.cycle, dbg.dt_ms);

  /* Same anchor layout as Level 1 */
  printAnchorDebug(false);

  /* Spread */
  if (uwb.anchor_count >= 2)
    DEBUG_PRINTF("%6.2f ", dbg.spread);
  else
    DEBUG_PRINTF("%6s ", "----");

  /* STATE bar */
  int bars = 0;

  if (displayState.frozen)
    bars = 5;
  else if (lockState == CANDIDATE)
    bars = 3;
  else if (moving)
    bars = 0;
  else
    bars = 1;

  DEBUG_PRINT("  ");
  for (int i = 0; i < 5; i++)
    DEBUG_PRINT(i < bars ? "#" : "-");
  DEBUG_PRINT("  ");

  /* VEL / CONF / Stable Count */
  DEBUG_PRINTF("  %4.2f", fabs(filter.velocity_lp));
  DEBUG_PRINTF("   %3.0f%%", filter.confidence);
  DEBUG_PRINTF("  %2d", displayState.stable_count);

  /* SM / DIST / DISP */
  DEBUG_PRINTF("  %6.2f", filter.smoothed);
  DEBUG_PRINTF("  %6.2f", dbg.display_distance);
  DEBUG_PRINTF("   %6s", dbg.disp_buf);
  DEBUG_PRINTF("  %7s", dbg.lcd_buf);

  /* RSSI columns */
  for (int slot = 0; slot < MAX_ANCHORS; slot++)
  {
    uint8_t anchor_id = ANCHOR_ID_BASE + slot;
    bool found = false;

    for (int i = 0; i < uwb.anchor_count; i++)
    {
      if (uwb.anchors[i].id == anchor_id && uwb.anchors[i].valid)
      {
        DEBUG_PRINTF("  %4.0f", uwb.anchors[i].rssi);
        found = true;
        break;
      }
    }

    if (!found)
      DEBUG_PRINTF("  ---");
  }

  /* IMU diagnostics */
  DEBUG_PRINTF("   %5.2f", imu.accel_mag);
  DEBUG_PRINTF("  %5.2f", imu.motion);
  DEBUG_PRINTF("%6.1f", imu.rotation_rate);

  printConfidenceBars(display_confidence);

  DEBUG_PRINTLN();
}

void debugRxFrame(uint8_t* buf, uint32_t len)
{
  DEBUG_PRINTF("LEN=%lu  RX BUF: ", len);

  for (int i = 0; i < len; i++)
  {
    DEBUG_PRINTF("%02X ", buf[i]);
  }
  DEBUG_PRINTLN();
}

void printAnchorTelemetrySummary(uint8_t id, float distance)
{
#if DEBUG_LEVEL >= 1

  if (id < ANCHOR_ID_BASE || id >= ANCHOR_ID_BASE + MAX_ANCHORS)
    return;

  uint8_t slot = id - ANCHOR_ID_BASE;

  cal_buffer[slot][cal_index[slot]++] = distance;

  if (cal_index[slot] < CAL_SAMPLES)
    return;

  float medians[MAX_ANCHORS] = {0};

  for (int i = 0; i < MAX_ANCHORS; i++)
  {
    int count = cal_index[i];
    medians[i] = (count > 0) ? computeMedian(cal_buffer[i], count) : 0.0f;
  }

  float avg_spread = (cal_spread_count > 0) ? (cal_spread_sum / cal_spread_count) : 0.0f;

  DEBUG_PRINTLN();
  DEBUG_PRINTLN();

#if DEBUG_LEVEL == 1
//  DEBUG_PRINTF("[ANCHOR AVG]   A1=%.2f   A2=%.2f   A3=%.2f   SPRD=%.2f",
//                medians[0], medians[1], medians[2], max_v - min_v);
  DEBUG_PRINTF("    [anchor avg]    %.2f    %.2f    %.2f    %.2f",
                medians[0], medians[1], medians[2], avg_spread);
#else
  DEBUG_PRINTF("    [anchor avg]    %.2f          %.2f          %.2f          %.2f",
                  medians[0], medians[1], medians[2], avg_spread);
#endif

  DEBUG_PRINTLN();
  DEBUG_PRINTLN();

  printTelemetryHeader(true);

  for (int i = 0; i < MAX_ANCHORS; i++)  
  {
    cal_index[i] = 0;
  }

  cal_spread_sum = 0.0f;
  cal_spread_count = 0;
#endif
}

void updateAnchorStability(uint8_t anchor_id, float distance)
{
#if DEBUG_LEVEL >= 1
  if (anchor_id < ANCHOR_ID_BASE || anchor_id >= ANCHOR_ID_BASE + MAX_ANCHORS)
    return;

  uint8_t slot = anchor_id - ANCHOR_ID_BASE;

  if (stability_count[slot] == 0)
  {
    stability_min[slot] = distance;
    stability_max[slot] = distance;
  }
  else
  {
    if (distance < stability_min[slot]) stability_min[slot] = distance;
    if (distance > stability_max[slot]) stability_max[slot] = distance;
  }

  stability_sum[slot] += distance;
  stability_sum_sq[slot] += distance * distance;
  stability_count[slot]++;
  stability_total_count++;

  if (stability_total_count >= STABILITY_SAMPLES)
  {
    printStabilityTable();
    resetStabilityStats();
  }
#endif
}

void printStabilityTable()
{
#if DEBUG_LEVEL >= 1
  DEBUG_PRINTLN();
  DEBUG_PRINTLN("ANCHOR     N      AVG     SPAN      STD");
  DEBUG_PRINTLN("---------------------------------------");

  for (uint8_t anchor_id = 0; anchor_id < MAX_ANCHORS; anchor_id++)
  {
    uint8_t count = stability_count[anchor_id];

    if (count == 0)
    {
      DEBUG_PRINTF("A%-5u %5u %8s %8s %8s\r\n",
                   anchor_id + 1,
                   count,
                   "----",
                   "----",
                   "----");
      continue;
    }

    float mean = stability_sum[anchor_id] / count;
    float variance = (stability_sum_sq[anchor_id] / count) - (mean * mean);

    if (variance < 0.0f)
      variance = 0.0f;

    float stddev = sqrtf(variance);
    float span = stability_max[anchor_id] - stability_min[anchor_id];

    DEBUG_PRINTF("A%-5u %5u %8.3f %8.3f %8.3f\r\n",
                 anchor_id + 1,
                 count,
                 mean,
                 span,
                 stddev);
  }

  DEBUG_PRINTLN();
#endif
}

void resetStabilityStats()
{
#if DEBUG_LEVEL >= 1
  for (uint8_t anchor_id = 0; anchor_id < MAX_ANCHORS; anchor_id++)
  {
    stability_sum[anchor_id] = 0.0f;
    stability_sum_sq[anchor_id] = 0.0f;
    stability_min[anchor_id] = 0.0f;
    stability_max[anchor_id] = 0.0f;
    stability_count[anchor_id] = 0;
  }

  stability_total_count = 0;
#endif
}
