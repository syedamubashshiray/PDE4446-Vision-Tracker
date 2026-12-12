# PDE4446 Vision Control: Pan-Tilt Camera Rig Tracker

## Module Information
* **Author:** Syeda Mubashshira Yusuff
* **MISIS:** M01141910
* **Course:** MSc Robotics
* **Module:** Sensing and Motion Control
* **Module code:** PDE4446
* **Institution:** Middlesex University Dubai
* **Software / Libraries:** Python, OpenCV, NumPy, PySerial
* **Hardware / Firmware:** USB Webcam, Two-Axis Pan-Tilt Rig, Arduino (PanTiltSerial at 115200 baud)
* **Repository:** https://github.com/syedamubashshiray/PDE4446-Vision-Tracker.git
* **Demonstration Video:** https://youtu.be/CjPvdAyWUwU?si=DZeuQlyk5572XKek

A real-time Python vision and closed-loop control system that tracks a selected object with a USB camera mounted on a two-axis pan-tilt mechanism. The software computes the target's offset from the image centre, filters its motion, and transmits bounded velocity commands (`-1.0` to `+1.0`) over USB serial to an Arduino running the unmodified `PanTiltSerial` firmware at `115200` baud. All sensing comes strictly from the rig's camera.

| Mode / Target | Role in Project | Detection & Tracking Method |
| --- | --- | --- |
| **1 — Ping Pong Ball** | Spherical target (developed/tested with an orange ping pong ball; tunable via sliders for a tennis ball) | HSV thresholding, skin/face exclusion, `5×5` opening & `11×11` closing, contour shape/area checks, `BallConfirmer`, and `BallStabilizer` (`BallStateKalman6D`) |
| **2 — Soccer Ball** | Patterned black-and-white spherical target | CLAHE + adaptive/global dark-panel thresholding, local ring contrast check, Union-Find panel grouping, white-surface check, and `BallStabilizer` |
| **3 — Sticky Note** | Non-spherical target chosen to test orientation and rotation effects | HSV + CIE LAB yellow segmentation, `pale_fill` glare recovery, `minAreaRect` rotated box, and corner-level `NoteStabilizer` |

---

## 1. How the System Works

Each frame flows through the pipeline in `run_tracker()`:

1. **Threaded Frame Capture (`CameraStream`):** Reads frames on a background thread with `CAP_PROP_BUFFERSIZE = 1` and exposes the latest frame via a sequence counter (`seq`) so the vision loop processes current frames rather than stale buffered ones.
2. **Preprocessing & Skin/Face Masking (`FaceMasker`, `get_skin_mask`):** Applies a `13×13` Gaussian blur for HSV conversion (`blur_bgr`) while keeping `raw_frame` for display/recording and `gray` for face detection. A Haar cascade (`haarcascade_frontalface_default.xml`, evaluated every `FACE_EVERY_N = 4` frames on a `0.5×` downscaled image) plus HSV skin ranges builds `skin_mask` to reduce false matches on hands or faces.
3. **Target Detection & Stabilisation:**
   - **Mode 1 (`detect_ball` + `BallConfirmer` + `BallStabilizer`):** Segments colour in HSV, removes `skin_mask`, cleans noise with opening (`5×5`) and closing (`11×11`), checks contour area, circularity, solidity, aspect ratio, fill ratio, saturation/value means, and local skin overlap, then smooths `[cx, cy, r, vx, vy, vr]` with `BallStateKalman6D`.
   - **Mode 2 (`detect_football_bright_lab` + `BallStabilizer`):** Enhances contrast with CLAHE (`clipLimit=2.5`, `8×8` grid), extracts dark panels via adaptive + global thresholding, checks local ring contrast (`_panel_ring_contrast`), clusters nearby panels with Union-Find, and checks white-surface and dark-panel fractions inside the candidate circle.
   - **Mode 3 (`detect_sticky_note` + `NoteStabilizer`):** Combines HSV and LAB (`b*` channel) yellow masks with `pale_fill` glare recovery (preserving pale/glare regions connected to yellow evidence), fits a canonical rotated rectangle (`_canonical_box`), and smooths corners, centre, and scale continuously.
4. **Lock Gating & Offset Kalman Filter (`DetectionGate`, `CenterKalman2D`):** `DetectionGate` requires `LOCK_FRAMES = 2` consistent frames to lock, ignores suspicious jumps unless persistent, and tracks target offset and velocity (`[dx, dy, vx, vy]`) in `CenterKalman2D`. When a target is lost or occluded, the loop coasts for up to `COAST_FRAMES = 10` with a `smoothstep` gain decay before transitioning to `IDLE` / `SEARCH`.
5. **Smooth Velocity Control (`step_rig_smooth`):** Converts normalised horizontal and vertical errors through a `DEADBAND = 0.04` soft deadband, computes desired velocity using `KP_PAN = KP_TILT = 0.42` and `KV_PAN = KV_TILT = 0.08` (ramped in over `ACQUIRE_RAMP_S = 0.30 s` after lock), filters velocity with time constant `VEL_TAU = 0.10 s`, enforces `MAX_VEL = 0.35` and `MAX_ACCEL = 1.00`, and applies an outward braking cap between `SOFT_LIMIT = 0.75` and `HARD_LIMIT = 0.95`.
6. **Rate-Limited Serial Output (`RigSerialController`):** A background worker sends `<pan> <tilt>\n` at up to `SERIAL_HZ = 40.0` Hz, clamping values to `[-1.0, 1.0]`, skipping duplicate unchanged coordinates unless refreshing for `OK` tracking, and checking incoming `b"OK"` responses.
7. **Overlay, Diagnostic Windows & Recording:** Draws frame centre crosshairs, target contour/circle/rotated box, error line and velocity arrow, mode buttons, state/error/pan/tilt/FPS HUD lines, and separate **HSV Mask**, **Detected Object**, and **Threshold Tuner** windows. When `RECORD_VIDEO = True`, writes `rig_raw.mp4`, `rig_hsv_mask.mp4`, and `rig_tracking.mp4` to `VIDEO_OUT_DIR`.

---

## 2. Design Choices & Justifications

- **Classical Vision + Kalman Filters Instead of Heavy Learned Detectors:** Running HSV/LAB/morphology/contour routines on CPU keeps frame rates around `25–30 FPS` with low loop delay, avoids training data requirements for custom objects, and lets thresholds be tuned live via sliders under changing room lighting.
- **Why Object C Is a Sticky Note:** Unlike a ball whose 2D outline stays circular from any angle, tilting or rotating a rectangular sticky note changes its apparent aspect ratio, skew, and bounding-box angle. Using `minAreaRect` plus corner-aware smoothing in `NoteStabilizer` tracks its orientation cleanly, while rejecting extreme edge-on slivers to avoid false positives.
- **Coasting & Smooth Control Instead of Raw Jumps:** Sudden target dropouts or hand occlusions can cause jerky servo motion if commands drop abruptly or chase noisy centroids. `DetectionGate`, `CenterKalman2D` coasting (`10` frames), deadband (`0.04`), velocity damping, slew rate limiting, and `SOFT_LIMIT` / `HARD_LIMIT` braking keep motion steady and prevent hard-stop pinning.
- **Background Camera & Serial Threads:** Decoupling frame grabbing (`CAP_PROP_BUFFERSIZE = 1`) and `40 Hz` serial writes prevents camera read stalls or serial I/O from blocking vision and control timing.

---

## 3. Setup & Running Instructions

### Requirements

- Python 3.8+ (tested with `opencv-python`, `numpy`, and `pyserial`)
- USB webcam and (for rig runs) an Arduino running `PanTiltSerial` at `115200` baud

### Install & Run

```bash
git clone [https://github.com/syedamubashshiray/PDE4446-Vision-Tracker.git](https://github.com/syedamubashshiray/PDE4446-Vision-Tracker.git)
cd PDE4446-Vision-Tracker
pip install opencv-python numpy pyserial

```

1. Adjust `# ================= Quick Settings =================` in the script:
* Set `DRY_RUN = False` for hardware operation (`SERIAL_PORT = None` auto-detects a port, or specify e.g. `"COM3"` / `"/dev/ttyUSB0"`).
* Set `START_MODE` (`1`, `2`, or `3`), `INVERT_PAN`, `INVERT_TILT`, `RECORD_VIDEO`, and `VIDEO_OUT_DIR` as needed.


2. Run the tracker:

```bash
python tracker.py

```

### Keys & UI Controls

* **`1` / `2` / `3**` (or clicking the top HUD buttons): Switch target mode and reset filter state.
* **`I` / `K**`: Toggle `INVERT_PAN` / `INVERT_TILT` live.
* **`C`**: Reset pan/tilt to `0.000`, clear velocities/errors, reset filters, and send `0.000 0.000`.
* **`Q` or `Esc**`: Exit the loop, release video writers and camera, and close the serial connection cleanly.
* **Threshold Tuner Window**: Adjust HSV bounds, ball/soccer confidence thresholds, soccer dark threshold, note `Pale Fill`, and view live parameter values.

---

## 4. Testing, Results & Limitations

### Testing Without the Rig

* **`DRY_RUN = True`** (or running when no serial port is available) runs the full vision, gating, Kalman, and control loop with `DRY-OK` status and simulated pan/tilt values.
* **`RECORD_VIDEO = True`** captures `rig_raw.mp4`, `rig_hsv_mask.mp4`, and `rig_tracking.mp4` so detection masks, coasting behaviour, and HUD telemetry can be reviewed after a session.

### Measured Bench Performance (`640×480`, EMA FPS & HUD Telemetry)

| Metric | Mode 1 (Ping Pong Ball) | Mode 2 (Soccer Ball) | Mode 3 (Sticky Note) | Notes |
| --- | --- | --- | --- | --- |
| **Mean Frame Rate** | ~25.1 FPS (~30 FPS peak) | ~24.8 FPS | ~25.2 FPS | EMA of `1.0 / dt` in main loop |
| **Steady-State Error** | `±0.02 – 0.04` | `±0.03 – 0.05` | `±0.03 – 0.05` | Normalised error inside `0.04` deadband |
| **Hand-Speed Error** | `0.08 – 0.22` | `0.10 – 0.26` | `0.10 – 0.24` | Normal hand motion (`KP=0.42`, `KV=0.08`) |
| **Occlusion Coast** | 10 frames (~0.40 s) | 10 frames (~0.40 s) | 10 frames (~0.40 s) | `smoothstep` decay to `IDLE` / `SEARCH` |
| **Serial Output** | `<= 40.0 Hz` | `<= 40.0 Hz` | `<= 40.0 Hz` | Clamped `[-1.0, 1.0]`, `OK` ACK monitored |

### Limitations & Next Steps

* **Specular Glare:** Bright overhead lighting creates white highlights on glossy spheres and sticky notes that can lower colour saturation; further exposure/saturation tuning and glare masking help preserve detection.
* **Fast Hand Motion & Occlusions:** Rapid movements exceeding the gate distance or leaving the frame drop tracking to coast/search before re-locking (`LOCK_FRAMES = 2`); tuning `MAX_VEL`, `MAX_ACCEL`, and lighting improves high-speed responsiveness.

```

```
