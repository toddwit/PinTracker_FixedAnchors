// ─────────────────────────────────────────────
// PinTracker Anchor
// Real-time multi-anchor ranging
// ─────────────────────────────────────────────


// ───────────── INCLUDES ─────────────

#define PINTRACKER_SUPPRESS_ARDUINO_ENTRY

#include "PinTracker_anchor_role.h"
#include <SPI.h>
#include <Preferences.h>
#include "dw3000.h"
#include "PinTracker_shared.h"
#include <Arduino.h>

// ───────────── BUILD CONFIG ─────────────

#define FW_VERSION "v1.0"
#define DEBUG_TX_BUFFER  0      // print TX buffer
#define DEBUG_RX_BUFFER  0      // print RX buffer


// ───────────── HARDWARE CONFIG ─────────────

const int LED_PIN = 32;
const uint8_t INVALID_ANCHOR_SLOT = 0xFF;


// ───────────── RADIO CONFIG & TIMING ─────────────

// SPI
const uint32_t SPI_CLOCK_HZ = 8000000;

// Timing (hardware-dependent)
const uint32_t RADIO_CONFIG_SETTLE_DELAY_MS = 200;
const uint32_t DW3000_RESET_DELAY_MS        = 200;
const uint32_t RX_ENABLE_RETRY_DELAY_MS     = 10;
const uint32_t POST_RESET_INIT_DELAY_MS     = 10;
// RX state handling
const uint32_t SYS_STATE_MASK      = 0xFF000000;
const uint32_t SYS_STATE_RX_ACTIVE = 0x01000000;
const uint16_t RX_TIMEOUT_DISABLED = 0;


// ───────────── SLOT & RESPONSE TIMING ─────────────
const uint32_t ANCHOR_BASE_DELAY_UUS  = 1000;
const uint32_t ANCHOR_SLOT_DELAY_UUS  = 3000;
const uint32_t TX_COMPLETE_TIMEOUT_US = 15000;


// ───────────── DEVICE ID / STORAGE ─────────────
const uint8_t ANCHOR_MODULE_ID_MASK = 0x3F;

const char PREF_NAMESPACE[]   = "uwb";
const char PREF_KEY_MODULE[]  = "module";
const uint8_t DEFAULT_MODULE_ID = 0;


// ───────────── DEBUG & UI ─────────────
const uint32_t RX_FAILURE_WARNING_INTERVAL = 10;

const uint32_t LED_BLINK_ON_MS   = 300;
const uint32_t LED_BLINK_OFF_MS  = 300;
const uint32_t LED_SEQUENCE_PAUSE_MS = 1200;


// ───────────── TYPE DEFINITIONS ─────────────

struct AnchorState
{
  uint8_t module_id = 0;
  uint8_t slot = 0;
  uint8_t anchor_id = 0;
  uint8_t frame_seq_nb = 0;
  uint32_t status_reg = 0;
};


// ───────────── GLOBAL STATE ─────────────

AnchorState anchor;
Preferences prefs;

extern SPISettings _fastSPI;
extern dwt_txconfig_t txconfig_options;

uint32_t poll_rx_to_resp_tx_delay_uus;

static uint8_t rx_buffer[PT_RESPONSE_FRAME_LENGTH];

static uint8_t rx_poll_msg[] = PT_POLL_FRAME_INIT;
static uint8_t tx_resp_msg[] = PT_RESPONSE_FRAME_INIT;


// ───────────── FUNCTION DECLARATIONS ─────────────

// Initialization
void initPins();
void initAnchorIdentity();
void initSPI();
void initDW3000();
void armReceiver();
void printStartupBanner();

// Radio event pipeline
void processRadioEvents();
void handleGoodFrame();
void handleRxError();
void handleRxTimeout();

// Frame processing
bool processPollFrame(uint32_t frame_len);
void buildResponseFrame(uint64_t poll_rx_ts, uint64_t resp_tx_ts);
bool handleTxComplete(uint32_t timeout_us = TX_COMPLETE_TIMEOUT_US);

// Radio control helpers
void configureRadio();
void restartReceiverAnchor();

// Hardware helpers
uint8_t readAnchorSlot();
uint8_t readModuleID();
void setModuleID(uint8_t id);
void blinkSlot(uint8_t slot);

// Debug utilities
void printTxBuffer(uint8_t *buf, int len);
void printRxBuffer(uint8_t *buf, int len);


// ─────────────────────────────────────────────
// ARDUINO FUNCTIONS
// ─────────────────────────────────────────────

void setup_anchor()
{
  initPins();
  initAnchorIdentity();
  initSPI();
  initDW3000();
  armReceiver();
  printStartupBanner();
}

void loop_anchor()
{
  processRadioEvents();
}

#ifndef PINTRACKER_SUPPRESS_ARDUINO_ENTRY
void setup()
{
  setup_anchor();
}

void loop()
{
  loop_anchor();
}
#endif


// ─────────────────────────────────────────────
// INITIALIZATION
// ─────────────────────────────────────────────

void initPins()
{
  pinMode(PIN_ID0, INPUT_PULLDOWN);
  pinMode(PIN_ID1, INPUT_PULLDOWN);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
}

void initAnchorIdentity()
{
  anchor.module_id = readModuleID() & ANCHOR_MODULE_ID_MASK;
  anchor.slot = readAnchorSlot();

  if (anchor.slot == INVALID_ANCHOR_SLOT)
  {
    Serial.println("Invalid anchor slot: set ID0 and/or ID1 jumper");
    while (1);
  }

  blinkSlot(anchor.slot);

  anchor.anchor_id = ANCHOR_ID_BASE + anchor.slot;

  poll_rx_to_resp_tx_delay_uus = ANCHOR_BASE_DELAY_UUS;
}

void initSPI()
{
  UART_init();

  _fastSPI = SPISettings(SPI_CLOCK_HZ, MSBFIRST, SPI_MODE0);

  spiBegin(PIN_IRQ, PIN_RST);
  spiSelect(PIN_SS);

  delay(2);
}

void initDW3000()
{
  Serial.printf("Applying XTRIM: 0x%02X\r\n", DW3000_XTRIM_VALUE);

  uint8_t init_result = pintrackerInitDw3000WithTrim();

  if (init_result != PT_DW3000_INIT_OK)
  {
    if (init_result == PT_DW3000_INIT_IDLE_FAILED)
      UART_puts("IDLE FAILED\r\n");
    else if (init_result == PT_DW3000_INIT_FIRST_FAILED)
      UART_puts("INIT FAILED (first pass)\r\n");
    else
      UART_puts("INIT FAILED (second pass)\r\n");

    while (1);
  }

  configureRadio();
}

void armReceiver()
{
  uint32_t attempt = 0;

  while (true)
  {
    attempt++;

    restartReceiverAnchor();
    delay(RX_ENABLE_RETRY_DELAY_MS);

    uint32_t state = dwt_read32bitreg(SYS_STATE_LO_ID);

    if ((state & SYS_STATE_MASK) == SYS_STATE_RX_ACTIVE)
        break;

    Serial.println("RX failed, resetting...");

    dwt_softreset();
    delay(DW3000_RESET_DELAY_MS);

    if (dwt_initialise(DWT_DW_INIT) == DWT_ERROR)
    {
      Serial.println("Recovery init failed (pass 1)");
      continue;
    }

    dwt_setxtaltrim(DW3000_XTRIM_VALUE);

    dwt_softreset();
    delay(POST_RESET_INIT_DELAY_MS);

    if (dwt_initialise(DWT_DW_INIT) == DWT_ERROR)
    {
      Serial.println("Recovery init failed (pass 2)");
      continue;
    }

    configureRadio();
    dwt_setleds(DWT_LEDS_ENABLE);

    if (attempt % RX_FAILURE_WARNING_INTERVAL == 0)
    {
      Serial.println("Repeated RX failures — check hardware or timing");
    }
  }

  Serial.println("Receiver armed and ready");
}

void printStartupBanner()
{
  Serial.printf("\r\nModule %d  Slot %d  AnchorID %d\r\n",
                anchor.module_id,
                anchor.slot + 1,
                anchor.anchor_id);

  Serial.println("Setup complete");
  Serial.print("Slot timing delay: ");
  Serial.println(poll_rx_to_resp_tx_delay_uus);
}


// ─────────────────────────────────────────────
// RADIO EVENT PIPELINE
// ─────────────────────────────────────────────

void processRadioEvents()
{
  anchor.status_reg = dwt_read32bitreg(SYS_STATUS_ID);

  if (anchor.status_reg & SYS_STATUS_RXFCG_BIT_MASK)
  {
    handleGoodFrame();
  }
  else if (anchor.status_reg & SYS_STATUS_ALL_RX_ERR)
  {
    handleRxError();
  }
  else if (anchor.status_reg & SYS_STATUS_ALL_RX_TO)
  {
    handleRxTimeout();
  }
}

void handleGoodFrame()
{
  dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);

  uint32_t frame_len = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
  processPollFrame(frame_len);
}

void handleRxError()
{
  dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_ERR);
  restartReceiverAnchor();
}

void handleRxTimeout()
{
  dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO);
  restartReceiverAnchor();
}

// ─────────────────────────────────────────────
// FRAME PROCESSING
// ─────────────────────────────────────────────

bool processPollFrame(uint32_t frame_len)
{
  const uint16_t RX_BUFFER_OFFSET = 0;
  const uint8_t  DWT_TIME_SHIFT = 8;
  const uint32_t DWT_TX_TIME_ALIGNMENT_MASK = 0xFFFFFFFEUL;

  if (frame_len > sizeof(rx_buffer))
    return false;

  dwt_readrxdata(rx_buffer, frame_len, RX_BUFFER_OFFSET);

#if DEBUG_RX_BUFFER
  printRxBuffer(rx_buffer, frame_len);
#endif

  uint8_t seq = rx_buffer[PT_SEQ_NUM_INDEX];

  rx_buffer[PT_SEQ_NUM_INDEX] = 0;

  if (memcmp(rx_buffer, rx_poll_msg, PT_COMMON_HEADER_LENGTH) == 0)
  {
    rx_buffer[PT_SEQ_NUM_INDEX] = seq;

    uint8_t targetAnchorId =
        rx_buffer[PT_POLL_TARGET_ANCHOR_ID_INDEX];

    if (targetAnchorId != anchor.anchor_id)
    {
      restartReceiverAnchor();
      return true;
    }

    uint64_t poll_rx_ts = get_rx_timestamp_u64();

    uint32_t resp_tx_time =
        (poll_rx_ts + (poll_rx_to_resp_tx_delay_uus * UUS_TO_DWT_TIME)) >> DWT_TIME_SHIFT;

    dwt_setdelayedtrxtime(resp_tx_time);

    uint64_t resp_tx_ts =
        (((uint64_t)(resp_tx_time & DWT_TX_TIME_ALIGNMENT_MASK)) << DWT_TIME_SHIFT) + TX_ANT_DLY;

    buildResponseFrame(poll_rx_ts, resp_tx_ts);

    if (dwt_starttx(DWT_START_TX_DELAYED) == DWT_SUCCESS)
    {
      if (!handleTxComplete())
        return false;
    }
    else
    {
      Serial.println("Delayed TX failed");
    }
  }

  restartReceiverAnchor();
  return true;
}


void buildResponseFrame(uint64_t poll_rx_ts, uint64_t resp_tx_ts)
{
  const uint8_t TIMESTAMP_FIELD_TOTAL_LENGTH = 2 * PT_TIMESTAMP_FIELD_LENGTH;
  const uint16_t TX_BUFFER_OFFSET = 0;
  const uint8_t  TX_RANGING_FLAG  = 1;

  memset(tx_resp_msg + PT_RESPONSE_POLL_RX_TS_INDEX, 0, TIMESTAMP_FIELD_TOTAL_LENGTH);

  resp_msg_set_ts(&tx_resp_msg[PT_RESPONSE_POLL_RX_TS_INDEX], poll_rx_ts);
  resp_msg_set_ts(&tx_resp_msg[PT_RESPONSE_RESP_TX_TS_INDEX], resp_tx_ts);

  tx_resp_msg[PT_SEQ_NUM_INDEX] = anchor.frame_seq_nb++;
  tx_resp_msg[PT_RESPONSE_ANCHOR_ID_INDEX] = anchor.anchor_id;

#if DEBUG_TX_BUFFER
  printTxBuffer(tx_resp_msg, PT_RESPONSE_FRAME_LENGTH);
#endif

  dwt_writetxdata(PT_RESPONSE_FRAME_LENGTH, tx_resp_msg, TX_BUFFER_OFFSET);
  dwt_writetxfctrl(PT_RESPONSE_FRAME_LENGTH, TX_BUFFER_OFFSET, TX_RANGING_FLAG);
}

bool handleTxComplete(uint32_t timeout_us)
{
  uint32_t start = micros();

  while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK))
  {
    if ((micros() - start) > timeout_us)
    {
      Serial.println("TX timeout");

      dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
      restartReceiverAnchor();
      return false;
    }
  }

  dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
  return true;
}


// ─────────────────────────────────────────────
// RADIO CONTROL HELPERS
// ─────────────────────────────────────────────

void configureRadio()
{
  if (!pintrackerApplyRadioConfig(&txconfig_options))
  {
    Serial.println("DW3000 CONFIG FAILED");
    while (1);
  }

  dwt_setrxtimeout(RX_TIMEOUT_DISABLED);
  delay(RADIO_CONFIG_SETTLE_DELAY_MS );
}

void restartReceiverAnchor()
{
#if DEBUG_TX_BUFFER
  Serial.println("restartReceiver");
#endif

  if (!pintrackerRestartReceiver())
  {
    Serial.println("RX restart failed");
  }
}


// ─────────────────────────────────────────────
// HARDWARE HELPERS
// ─────────────────────────────────────────────

uint8_t readAnchorSlot()
{
  bool id0 = digitalRead(PIN_ID0);
  bool id1 = digitalRead(PIN_ID1);

  if (id0 && !id1) return 0;  // A1 / AnchorID 1
  if (!id0 && id1) return 1;  // A2 / AnchorID 2
  if (id0 && id1)  return 2;  // A3 / AnchorID 3

  return INVALID_ANCHOR_SLOT;
}

uint8_t readModuleID()
{
  prefs.begin(PREF_NAMESPACE, true);   // read-only
  uint8_t id = prefs.getUChar(PREF_KEY_MODULE, DEFAULT_MODULE_ID);
  prefs.end();
  return id;
}

void setModuleID(uint8_t id)
{
  prefs.begin("uwb", false);
  prefs.putUChar("module", id);
  prefs.end();

  Serial.print("Stored module ID: ");
  Serial.println(id);
}

void blinkSlot(uint8_t slot)
{
  uint8_t blink_count = slot + 1;   // slot0=1, slot1=2, slot2=3

  for (int i = 0; i < blink_count; i++)
  {
    digitalWrite(LED_PIN, HIGH);
    delay(LED_BLINK_ON_MS);

    digitalWrite(LED_PIN, LOW);
    delay(LED_BLINK_OFF_MS);

#if DEBUG_TX_BUFFER
    Serial.printf("Blink %d\n", i + 1);
#endif
  }

  delay(LED_SEQUENCE_PAUSE_MS);
}


// ─────────────────────────────────────────────
// DEBUG UTILITIES
// ─────────────────────────────────────────────

void printTxBuffer(uint8_t *buf, int len)
{
  const uint8_t HEX_PAD_THRESHOLD = 0x10;

  Serial.print("TX BUF: ");

  for (int i = 0; i < len; i++)
  {
    if (buf[i] < HEX_PAD_THRESHOLD) Serial.print("0");
    Serial.print(buf[i], HEX);
    Serial.print(" ");
  }
  Serial.println();
}

void printRxBuffer(uint8_t *buf, int len)
{
  const uint8_t HEX_PAD_THRESHOLD = 0x10;

  Serial.print("RX BUF: ");

  for (int i = 0; i < len; i++)
  {
    if (buf[i] < HEX_PAD_THRESHOLD) Serial.print("0");
    Serial.print(buf[i], HEX);
    Serial.print(" ");
  }
  Serial.println();
}
