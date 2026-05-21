# DW3000 Antenna Delay Calibration

## Purpose
Accurate UWB ranging with the DW3000 requires calibration of TX and RX antenna delays.
Small timing offsets in the RF path translate directly into distance error.

Rule of thumb:
- ~1 ns timing error ≈ 30 cm distance error

This guide describes a practical, repeatable calibration method for ESP32 + DW3000 modules.

---

## What Is Being Calibrated

Each DW3000 has two relevant constants:

- TX antenna delay
- RX antenna delay

In code:
```c
#define TX_ANT_DLY 16385
#define RX_ANT_DLY 16385
```

These values compensate for:
- RF path length
- PCB traces
- Antenna matching network
- Module-to-module variation

---

## Recommended Method: Fixed-Distance Calibration

### What You Need
- One anchor
- One tag
- Measuring tape (metric preferred)
- Rigid, repeatable setup (table, tripod, jig)

### Setup
1. Place anchor and tag facing each other
2. Keep antennas at the same height
3. Measure a known distance **D_actual**
   - Recommended: 2.0 m to 3.0 m
   - Avoid <0.5 m (near-field effects)

---

## Calibration Procedure

1. Set **TX_ANT_DLY** and **RX_ANT_DLY** to the same initial value
2. Flash both anchor and tag
3. Let readings stabilize (ignore first few seconds)
4. Record **measured distance D_measured**
5. Compute error:

```
error = D_measured - D_actual
```

6. Adjust antenna delay:

- If measured distance is **too long** → decrease delay
- If measured distance is **too short** → increase delay

### Adjustment Step Size
Start with steps of:
- ±50 to ±100 units

Then refine to:
- ±5 to ±10 units

---

## Example

Actual distance:
```
D_actual = 2.000 m
```

Measured:
```
D_measured = 2.060 m
```

Error:
```
+0.060 m (too long)
```

Action:
```
Decrease TX_ANT_DLY and RX_ANT_DLY slightly
```

Repeat until error < 1–2 cm.

---

## Where to Apply the Values

### Single Anchor + Single Tag
Use the same values on both devices:
```c
#define TX_ANT_DLY 16290
#define RX_ANT_DLY 16290
```

### Multiple Anchors
- Keep tag delays constant
- Calibrate each anchor independently if needed

---

## Tips for Best Results

- Keep orientation fixed during calibration
- Avoid metal near antennas
- Do not touch boards while measuring
- Average several seconds of readings
- Disable aggressive smoothing while calibrating

---

## What Calibration Does NOT Fix

- Multipath reflections
- NLOS (non-line-of-sight)
- Poor antenna orientation
- Clock drift between devices

Calibration corrects *systematic bias*, not noise.

---

## Recommended Workflow

1. Rough calibration at 2–3 m
2. Verify at a second distance
3. Lock values
4. Recalibrate only if:
   - Hardware changes
   - Antenna changes
   - Mounting changes

---

## Notes

- RSSI values are relative only
- Smoothing does not affect calibration accuracy
- Once calibrated, avoid changing delays unless necessary

---

## Status

✔ Suitable for SS-TWR  
✔ Matches Makerfabs / Qorvo reference behavior  
✔ Field-tested friendly
