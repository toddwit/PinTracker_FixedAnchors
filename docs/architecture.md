# Architecture – ESP32 + DW3000 UWB Ranging

## System Overview
This project implements **Single-Sided Two-Way Ranging (SS‑TWR)** using:
- ESP32 as host MCU
- Qorvo / Decawave DW3000 as UWB transceiver

Roles:
- **Tag (Initiator)** – starts ranging, computes distance
- **Anchor (Responder)** – replies with precise timestamps

---

## High-Level Block Diagram

Tag (Initiator)                     Anchor (Responder)
----------------                   --------------------
[ ESP32 ]                           [ ESP32 ]
   |                                    |
   | SPI                                | SPI
   v                                    v
[ DW3000 ] <~~~~ UWB RF ~~~~> [ DW3000 ]
   |                                    |
 Timestamping HW                  Timestamping HW

---

## SS‑TWR Timing Flow (ASCII)

Tag                                 Anchor
 |                                    |
 |  Poll TX (t1) -------------------> |
 |                                    |
 |                     RX Poll (t2)   |
 |                     TX Resp (t3)   |
 | <------------------- Resp RX (t4)  |
 |                                    |

Round‑trip times:
- rtd_init = t4 − t1
- rtd_resp = t3 − t2

Time‑of‑Flight:
TOF = (rtd_init − rtd_resp * (1 − clockOffset)) / 2

Distance:
distance = TOF × speed_of_light

---

## Software Architecture

### Tag Responsibilities
- Schedule ranging at fixed interval
- Transmit POLL frame
- Wait for RESPONSE
- Validate timestamps
- Compute TOF and distance
- Apply EMA smoothing
- Output serial data at fixed cadence

### Anchor Responsibilities
- Remain in RX
- Timestamp POLL RX
- Transmit RESPONSE with embedded timestamps
- No distance calculation (lightweight)

---

## Data Flow (Tag)

Raw distance (meters)
        |
        v
 EMA smoothing
        |
        v
 Inches / feet conversion
        |
        v
 Serial output (human + CSV)

---

## Timing Domains

- DW3000 timestamps: ~15.65 ps resolution
- ESP32 millis(): scheduling / logging only
- Clock offset correction applied via carrier integrator

---

## Key Design Decisions

- **Print decoupled from ranging**
- **Invalid exchanges rejected**
- **Last valid value held during NO RX**
- **Relative RSSI only (not calibrated dBm)**

---

## Known Error Sources

- Antenna delay mismatch
- PCB / enclosure coupling
- Near‑field effects < 0.5 m
- Clock drift (mitigated via correction)

---

## Future Extensions

- Multi‑anchor SS‑TWR
- TDoA hybrid mode
- Anchor synchronization
- Power‑gated anchors
- Calibration tooling

