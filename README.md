# PinTracker

![Platform](https://img.shields.io/badge/platform-ESP32-blue)
![Framework](https://img.shields.io/badge/framework-Arduino-green)
![UWB](https://img.shields.io/badge/UWB-DW3000-purple)
![Status](https://img.shields.io/badge/status-experimental-yellow)
![License](https://img.shields.io/badge/license-Apache--2.0-lightgrey)

📡 **ESP32 + DW3000 Ultra-Wideband Ranging (Anchor / Tag)**

High-accuracy short-range distance measurement using an ESP32 and Qorvo / Decawave DW3000 UWB transceiver.
Designed for experimentation, learning, and real-world prototyping (golf distance, indoor ranging, anchors/tags).

---

## ✨ Features

- Single-Sided Two-Way Ranging (SS-TWR)
- Stable **anchor ↔ tag** distance measurement
- Raw + smoothed distance output
- Signal quality (RSSI-like) estimate
- Human-readable + CSV-friendly serial logging
- Arduino-IDE friendly (PlatformIO migration in progress)

---

## 🧩 Hardware

- **MCU:** ESP32
- **UWB:** Qorvo / Decawave DW3000
- **Module:** Makerfabs ESP32 UWB DW3000 (or equivalent)
- **Antenna:** On-board UWB antenna

**Typical setup**
- 1× Anchor
- 1× Tag
(Expandable to multiple anchors)

---

## 📁 Repository Structure

```
ESP32_UWB_DW3000/
├── ESP32_UWB_DW3000_Anchor/
│   └── ESP32_UWB_DW3000_Anchor.ino
├── ESP32_UWB_DW3000_Tag/
│   └── ESP32_UWB_DW3000_Tag.ino
├── libraries/
│   └── Dw3000/
├── docs/
│   ├── architecture.md
│   └── calibration.md
├── .gitignore
└── README.md
```

---

## 🚀 Quick Start (Arduino IDE)

1. Install **Arduino IDE**
2. Board:
   ```
   Espressif ESP32 Dev Module
   ```
3. Clone this repository
4. Ensure `libraries/Dw3000` is inside your Arduino libraries path
5. Flash:
   - `ESP32_UWB_DW3000_Anchor.ino` → Anchor board
   - `ESP32_UWB_DW3000_Tag.ino` → Tag board
6. Open Serial Monitor (115200 baud)

---

## 📤 Example Serial Output

```
[00:12.002]   6'11" |   6'11" | EXCELLENT | LOG,83,83,-66.7
```

---


## 📚 Documentation

- [Architecture Overview](docs/architecture.md)
- [Timing Flow & Diagrams](docs/timing.md)
- [Calibration Guide](docs/calibration.md)

---

## 🧪 Status

✅ Single anchor ↔ single tag stable
🟡 Multi-anchor, PlatformIO, power optimization in progress

---

## 📄 License

Personal, experimental, and educational use.
DW3000 library components retain their original licenses.
