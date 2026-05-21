#ifndef PINTRACKER_SHARED_H
#define PINTRACKER_SHARED_H

#include <Arduino.h>
#include "dw3000.h"

// Hardware pins shared by current ESP32/DW3000 modules.
const int PIN_RST = 27;
const int PIN_IRQ = 34;
const int PIN_SS  =  4;
const int PIN_ID0 = 25;
const int PIN_ID1 = 26;

// Device IDs: tag reserves protocol ID 0, anchors use 1..3.
const uint8_t MAX_ANCHORS = 3;
const uint8_t TAG_DEVICE_ID = 0;
const uint8_t ANCHOR_ID_BASE = 1;

// DW3000 calibration values shared by tag and anchors.
const uint16_t TX_ANT_DLY = 16384;
const uint16_t RX_ANT_DLY = 16384;
const uint8_t  DW3000_XTRIM_VALUE = 0x10;
const uint32_t RX_RESTART_DELAY_US = 5;

const uint8_t PT_DW3000_INIT_OK = 0;
const uint8_t PT_DW3000_INIT_IDLE_FAILED = 1;
const uint8_t PT_DW3000_INIT_FIRST_FAILED = 2;
const uint8_t PT_DW3000_INIT_SECOND_FAILED = 3;

// Common protocol layout.
const uint8_t PT_COMMON_HEADER_LENGTH = 10;
const uint8_t PT_SEQ_NUM_INDEX = 2;

const uint8_t PT_POLL_TARGET_ANCHOR_ID_INDEX = 10;

const uint8_t PT_RESPONSE_FRAME_LENGTH = 22;
const uint8_t PT_RESPONSE_POLL_RX_TS_INDEX = 10;
const uint8_t PT_RESPONSE_RESP_TX_TS_INDEX = 14;
const uint8_t PT_RESPONSE_ANCHOR_ID_INDEX = 18;

const uint8_t PT_TIMESTAMP_FIELD_LENGTH = 4;

#define PT_POLL_FRAME_INIT \
    {0xC1, 0x88, 0, 0xCA, 0xDE, 'W', 'A', 'V', 'E', 0xE0, 0, 0, 0}

#define PT_RESPONSE_FRAME_INIT \
    {0xC1, 0x88, 0, 0xCA, 0xDE, 'V', 'E', 'W', 'A', 0xE1, \
     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}

static dwt_config_t pintracker_uwb_config = {
    5,                  // Channel number
    DWT_PLEN_256,       // Preamble length
    DWT_PAC16,          // Preamble acquisition chunk size
    9,                  // TX preamble code
    9,                  // RX preamble code
    1,                  // Non-standard 8-symbol SFD
    DWT_BR_6M8,         // Data rate
    DWT_PHRMODE_STD,    // PHY header mode
    DWT_PHRRATE_STD,    // PHY header rate
    (256 + 1 + 8 - 16), // SFD timeout
    DWT_STS_MODE_OFF,   // STS disabled
    DWT_STS_LEN_64,     // STS length, ignored when STS is off
    DWT_PDOA_M0         // PDOA mode off
};

inline uint8_t pintrackerInitDw3000WithTrim()
{
    if (!dwt_checkidlerc())
        return PT_DW3000_INIT_IDLE_FAILED;

    if (dwt_initialise(DWT_DW_INIT) == DWT_ERROR)
        return PT_DW3000_INIT_FIRST_FAILED;

    dwt_setxtaltrim(DW3000_XTRIM_VALUE);
    dwt_softreset();

    if (dwt_initialise(DWT_DW_INIT) == DWT_ERROR)
        return PT_DW3000_INIT_SECOND_FAILED;

    return PT_DW3000_INIT_OK;
}

inline bool pintrackerApplyRadioConfig(dwt_txconfig_t *tx_config)
{
    if (dwt_configure(&pintracker_uwb_config))
        return false;

    dwt_configuretxrf(tx_config);
    dwt_setrxantennadelay(RX_ANT_DLY);
    dwt_settxantennadelay(TX_ANT_DLY);
    dwt_setlnapamode(DWT_LNA_ENABLE | DWT_PA_ENABLE);

    return true;
}

inline bool pintrackerRestartReceiver()
{
    dwt_write32bitreg(SYS_STATUS_ID,
                      SYS_STATUS_RXFCG_BIT_MASK |
                      SYS_STATUS_ALL_RX_TO |
                      SYS_STATUS_ALL_RX_ERR);

    delayMicroseconds(RX_RESTART_DELAY_US);
    return dwt_rxenable(DWT_START_RX_IMMEDIATE) == DWT_SUCCESS;
}

#endif
