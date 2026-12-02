# ADAS Visualization Engine

A Tesla-style real-time 3D and 2D visualization web application for autonomous vehicle **ADAS Perception backends**.  
Streams live telemetry, lane models, and tracked 3D/2D obstacles over **WebSocket** (`ws://localhost:9002`) with automatic reconnection and interactive controls.

---

## Features

| Feature | Details |
|---|---|
| **Real-time WebSocket Client** | Connects to `ws://localhost:9002` (configurable host & port); auto-reconnect with exponential backoff |
| **Stream Telemetry HUD** | Live packet rate (Hz / FPS), frame sequence `#`, frame delta $\Delta t$, and timestamp badge |
| **Stream Controls** | One-click Connect/Disconnect, Pause/Resume stream rendering (freeze-frame inspection), **FORCE STOP** bidirectional WebSocket E-Stop toggle, Snapshot to JSON editor |
| **3D World View** | Three.js WebGL renderer with dynamic lighting, tone mapping, fog, and shadow mapping |
| **Ego Vehicle** | Stylized car model with dynamic steering angle animation responding to live telemetry |
| **BEV & Metric Lane Geometry** | Detects 640×480 BEV pixel polynomials (`lane_id > 0` or `\|c0\| > 10`) and converts `y_bev ∈ [0, 480]` to metric `(x_fwd, y_right)` using `0.00084 m/px` and configurable lookahead (`0.3m` default), with blind-zone indicator and metric fallback |
| **3D Tracked Obstacles & Stop Signs** | Color-coded 3D wireframe boxes with corner brackets and velocity vectors; renders `"stop sign"` detections directly from `obstacles` as octagonal 3D stop signs |
| **Planned Trajectory Corridor** | 3D ribbon path, centerline guide, heading orientation arrows (`yaw` from `+x` toward `+y`), waypoint beads, destination beacon, raw velocity/effort tag, and emergency stop styling |
| **Control Command Vector** | Subtle 3D red arrow indicating active steering angle command and target velocity/effort, with ground anchor halo, directional label, and 2D viewfinder projection |
| **2D Camera Viewfinder (PiP)** | Picture-in-picture 640×480 forward camera HUD rendering 2D bounding boxes, projected trajectory corridor, and control command vector |
| **Camera Presets** | Follow (Tesla-style 3rd person), Bird's-Eye-View (BEV top-down), and Side profile |
| **Dual Mode Interface** | **Live Stream** tab (telemetry gauges, BEV lookahead calibration, trajectory metrics, live raw JSON viewer) & **Manual JSON** tab (editor & offline samples) |

---

## Backend Connection Details

- **Protocol**: WebSocket (`ws://` — no TLS)
- **Default Endpoint**: `ws://localhost:9002` (configurable in top bar, e.g. `ws://127.0.0.1:9002` or remote IP)
- **Persistence**: Custom WebSocket URL is automatically saved in `localStorage` across page refreshes
- **Auto-reconnect**: Exponential backoff starting at 2.0s up to 10.0s max, with real-time UI countdown
- **Status Indicator**:
  - 🟢 **CONNECTED** — Active WebSocket feed, real-time rendering
  - 🔵 **CONNECTING** — Establishing socket handshake
  - 🟡 **RECONNECTING** — Retrying with exponential backoff & countdown timer
  - 🔴 **DISCONNECTED** — Offline or manually disconnected
- **Outbound Control Commands (Frontend → `adas_stack`)**:
  - **FORCE STOP** button (`#btn-force-stop`) sends JSON over the active WebSocket:
    ```json
    {
      "type": "force_stop",
      "force_stop": true,
      "timestamp_us": 1733110767123456
    }
    ```
  - Clicking **E-STOP ACTIVE (RELEASE)** sends `"force_stop": false` to clear the remote stop latch.

---

## Vehicle & Sensor Coordinate Frame

The perception engine publishes positions in the local vehicle coordinate system:
- **All distances**: Meters ($m$)
- **All velocities**: Meters per second ($m/s$)
- **+X axis**: **Forward** (longitudinal distance in front of vehicle)
- **+Y axis**: **Right** (lateral offset; positive is right of centerline, negative is left)
- **+Z axis**: **Up** (vertical height from ground level)
- **2D Bounding Boxes**: Normalized to standard 640×480 pixel camera space with `{ "x", "y", "width", "height" }`

### Three.js World Coordinate Mapping

```
Vehicle Frame         Three.js World Frame
+X (Forward)    →     -Z (forward into screen)
+Y (Right)      →     +X (screen-right)
+Z (Up)         →     +Y (screen-up)
```

Implementation formula:
```javascript
toThree(jx, jy, jz) = new THREE.Vector3(jy, jz, -jx)
```

---

## Lane Polynomial Calculation

Each `PolynomialLaneBoundary` `{ c0, c1, c2 }` is evaluated as:
$$\text{eval}(t) = c_0 + c_1 \cdot t + c_2 \cdot t^2$$

### Coordinate Space Detection
- **No Valid Lane**: If `lane_id === 0` and all `(c0, c1, c2)` coefficients across boundaries are `0`, lane rendering is skipped.
- **BEV 640×480 Pixel Space (`lane_id > 0 || Math.abs(c0) > 10.0`)**:
  - Input $t = y_{\text{bev}} \in [0, 480]$ (`480` = bottom edge nearest vehicle, `0` = top edge farther ahead), sampled strictly inside `[0, 480]` (never extrapolated past `y_bev > 480`).
  - Converted to metric vehicle coordinates (`+x` forward, `+y` right) via:
    - `x_bev = c0 + c1 * y_bev + c2 * y_bev^2`
    - `x_fwd = lookahead_distance + (480.0 - y_bev) * 0.00084`
    - `y_right = (x_bev - 320.0) * 0.00084`
  - Configurable `lookahead_distance` defaults to `0.3` m (`0.0` fallback) with a visual `[0, lookahead_distance]` blind-zone indicator.
- **Metric Fallback (`lane_id === 0 && Math.abs(c0) <= 10.0`)**:
  - Treated as metric `y(x) = c0 + c1*x + c2*x^2`, sampled over $x \in [0.2\text{m}, 5.0\text{m}]$.

---

## WorldModel JSON Schema

Incoming WebSocket messages must be JSON strings matching:

```json
{
  "timestamp_us": 1729725890123456,
  "frame_seq": 142,
  "ego_state": {
    "x": 0.0,
    "y": 0.0,
    "yaw": 0.0,
    "velocity": 0.45,
    "steering_angle": 0.02
  },
  "current_lane": {
    "lane_id": 1,
    "lane_width": 0.27,
    "can_change_left": true,
    "can_change_right": true,
    "centerline":     { "c0": 344.0, "c1": 0.0, "c2": 0.0 },
    "left_boundary":  { "c0": 183.3, "c1": 0.0, "c2": 0.0 },
    "right_boundary": { "c0": 504.7, "c1": 0.0, "c2": 0.0 }
  },
  "left_neighbor_lane": null,
  "right_neighbor_lane": null,
  "obstacles": [
    {
      "id": 1,
      "label": "vehicle",
      "confidence": 0.88,
      "bounding_box": { "x": 310.0, "y": 215.0, "width": 80.0, "height": 70.0 },
      "position": { "x": 1.45, "y": 0.02, "z": 0.05 },
      "velocity": { "x": 0.0, "y": 0.0, "z": 0.0 },
      "length": 0.30,
      "width": 0.17,
      "height": 0.13
    },
    {
      "id": 7,
      "label": "stop sign",
      "confidence": 0.96,
      "bounding_box": { "x": 430.0, "y": 155.0, "width": 56.0, "height": 56.0 },
      "position": { "x": 1.35, "y": 0.22, "z": 0.18 },
      "velocity": { "x": 0.0, "y": 0.0, "z": 0.0 },
      "length": 0.08,
      "width": 0.08,
      "height": 0.22
    }
  ],
  "trajectory": {
    "timestamp_us": 1729725890120000,
    "is_emergency_stop": false,
    "points": [
      { "x": 0.00, "y": 0.00, "yaw": 0.02, "target_velocity": 18.0 },
      { "x": 0.30, "y": 0.01, "yaw": 0.03, "target_velocity": 18.0 },
      { "x": 0.65, "y": 0.02, "yaw": 0.02, "target_velocity": 18.0 }
    ]
  },
  "control_command": {
    "timestamp_us": 1729725890123456,
    "target_steering_angle": 0.0523598,
    "target_velocity": 18.0,
    "target_acceleration": 0.0,
    "emergency_brake": false
  }
}
```

---

## Running Locally

### Start Local Web Server:

Using Python simple HTTP server:
```bash
python -m http.server 8080
```

Then open in browser:
**`http://localhost:8080`**

### Running with ADAS Backend:

1. Launch your C++ ADAS Perception backend WebSocket publisher on port `9002`.
2. Open `http://localhost:8080`.
3. The visualization webapp automatically connects to `ws://localhost:9002` on startup.
4. If your backend is hosted on a different machine or port, update the address in the top bar (e.g. `ws://192.168.1.50:9002`) and click **Connect**.

---

## AI Assistance & Citation

This project's visualization web application (`index.html`, `style.css`, `app.js`, sample JSON datasets, and WebSocket streaming integration) was developed with the assistance of agentic AI coding tools within the **Antigravity IDE**.

### Tool & Environment

- **IDE / Environment:** [Antigravity](https://antigravity.dev) — Agentic AI coding assistant powered by Google DeepMind
- **Interaction Mode:** Agentic pair-programming (autonomous code generation, UI design, WebSocket client implementation, and interactive browser verification)

### Prompts & Development History

#### Phase 1 — Initial 3D Visualization Engine
- **Date:** September 2026
- **Model:** Claude Sonnet 4.6
- **Objective:** Create an offline 3D visualization tool for ADAS perception data using Three.js, rendering ego vehicle, polynomial cubic boundaries, bounding boxes with corner brackets, and traffic signs from structured `WorldModel` JSON.

#### Phase 2 — WebSocket Live Telemetry & ADAS Perception Backend Integration
- **Date:** October 2026
- **Model:** Gemini 3.8 Flash (High)
- **Prompt Submitted:**
  > *"Connect this visualization web application to our autonomous vehicle ADAS Perception backend via WebSocket to display real-time live telemetry, lane models, and tracked obstacles.*  
  > *Backend Connection Details: Protocol: WebSocket (no TLS / ws://), Default Address: ws://localhost:9002 (provide a UI input/config field allowing host/port configuration). Connection Lifecycle: auto-connect on startup, auto-reconnect with exponential backoff (2-3s retry), clear connection status indicator (Connected/Disconnected/Reconnecting) with latency or packet/frame rate counter in UI.*  
  > *Vehicle & Sensor Coordinate Frame: All distances in meters (m), velocities in m/s, +X forward, +Y right, +Z up. 2D Bounding Boxes normalized to 640x480 camera space.*  
  > *Lane boundaries represented as 2nd-degree polynomials: y(x) = c0 + c1*x + c2*x^2, sampled discretely from x = 0.2m to 5.0m in 0.1m increments."*
- **Deliverables Implemented:**
  - Robust `ADASStreamClient` with exponential backoff and connection state machine.
  - Vehicle coordinate frame transformation (`toThree: Three.js (-Z, +X, +Y)`).
  - 2nd-degree polynomial sampling ($x = 0.2\text{m} \to 5.0\text{m}$, step $0.1\text{m}$) and math HUD display.
  - Picture-in-picture 2D camera viewfinder overlay ($640 \times 480$ normalized camera space) with crosshairs and 2D bounding boxes.
  - Live stream telemetry dashboard with velocity, steering angle, and yaw indicators.

#### Phase 3 — Trajectory Planning Visualization & Autonomous Path Rendering
- **Date:** October 2026
- **Model:** Gemini 3.8 Flash (High) / Antigravity Agent
- **Prompt Submitted:**
  > *"I have added the Trajectory to the WorldModel that we are rendering. The trajectory consists of a list of positions and yaw. Add in a rendering of the Trajectory accordingly. Update the AI citation.*  
  > `{ timestamp_us, frame_seq, ego_state, current_lane, left_neighbor_lane, right_neighbor_lane, obstacles, traffic_signs, trajectory: { timestamp_us, is_emergency_stop: false, points: [{ x, y, yaw, target_velocity }, ...] } }`"*
- **Deliverables Implemented:**
  - **3D Trajectory Ribbon Highway**: Dynamic mesh generation sampling waypoint positions $(x, y)$ with lateral normal offsets based on waypoint $yaw$, rendered as a glowing neon cyan path with transparent emissive highway ribbon.
  - **Heading & Waypoint Orientation**: Directional `ArrowHelper` arrows and discs at each waypoint indicating the vehicle's planned heading angle $\theta$ (yaw).
  - **Target Velocity Beacon & Text Tag**: End-of-trajectory pulsing beacon ring with a billboard text sprite displaying `v_tgt: X.X m/s` or `EMERGENCY STOP`.
  - **Emergency Stop Safety Mode**: Dynamic style shifting when `is_emergency_stop: true` — transitions ribbon, arrows, HUD badges, and cards to emergency red with hazard warnings.
  - **2D Camera Viewfinder Projection**: Perspective-projected trajectory path line and waypoint dots superimposed onto the live 640×480 camera overlay.
  - **Planned Trajectory Telemetry Card**: Real-time left dashboard card displaying Target Velocity (m/s & km/h), Lookahead Distance (m), End Yaw (rad & deg), and Mode/E-Stop status.
  - **Waypoint Inspector Panel**: Right-side collapsible card showing ordered discrete waypoints with coordinate coordinates $(x, y)$, heading yaw, and target speed.
  - **Sample Datasets & HUD Badges**: Updated sample payloads and top-right HUD with live waypoint counters.

#### Phase 4 — Real-time Vehicle Control Command Rendering
- **Date:** October 2026
- **Model:** Gemini 3.8 Flash (High) / Antigravity Agent
- **Prompt Submitted:**
  > *"I have now added a control command to the WorldModel JSON which we are rendering. See the updated full JSON sample below: ... Add this in to the visualization - have a subtle red arrow indicating the current command. Update the README AI citation accordingly."*
- **Deliverables Implemented:**
  - **3D Subtle Red Control Command Arrow**: High-fidelity compound 3D mesh (cylinder shaft + cone tip) anchored at the ego vehicle front bumper hovering slightly above the ground plane, pointing along `target_steering_angle` with length scaled to `target_velocity`.
  - **Ground Anchor Ring & Floating Tag**: Ground contact halo ring and floating billboard sprite displaying `CMD: +X.X°` (or `E-BRAKE`).
  - **2D Camera Viewfinder Indicator**: Directional red command arrow and steering angle label rendered at the bottom-center of the 640×480 forward camera viewfinder.
  - **Left Stream Dashboard Card**: Live **Control Command** card featuring Target Steering Angle (rad and deg), Target Velocity (m/s and km/h), Target Acceleration (m/s² and g), and Brake/E-Stop state.
  - **Top-Right HUD & Inspector Badge**: Added `Cmd: δ +X.X°` live badge to the top HUD and active command details in the right inspector panel.
  - **Sample Presets Updated**: Updated offline reference samples and mock WebSocket publisher with control commands.

#### Phase 5 — C++ `adas_stack` Schema Alignment, BEV Pixel Lane Projection & Live Raw JSON
- **Date:** December 2026
- **Model:** Gemini 4 (High) / Antigravity Agent
- **Prompt Submitted:**
  > *"Update the ADAS visualization app to match the current WebSocket JSON schema and Bird's-Eye-View (BEV) lane model coordinate conventions emitted by the C++ `adas_stack` backend... Update lane polynomial evaluation to detect BEV pixel space (`lane_id > 0 || Math.abs(c0) > 10.0`), sample `y_bev` within `[0, 480]`, and convert `(x_bev, y_bev)` to metric `(x_fwd, y_right)` using `METERS_PER_BEV_PIXEL = 0.00084`, `BEV_CENTER_X = 320.0`, `BEV_FRAME_BOTTOM_Y = 480.0`, and configurable `lookahead_distance` (default `0.3`). Remove any legacy `traffic_signs` references and render stop signs from `obstacles` (`label === "stop sign"`). Also, remove the control command box on the left panel, and replace it with a box that contains the raw JSON, updated live. Finally, update the AI citation section."*
- **Deliverables Implemented:**
  - **BEV 640×480 Lane Projection**: Implemented coordinate-space detection (`lane_id > 0 || Math.abs(c0) > 10.0`), zero-lane skipping (`lane_id === 0` with all-zero coefficients), strict `y_bev ∈ [0, 480]` sampling (no extrapolation past `y_bev > 480`), pixel-to-metric conversion (`0.00084 m/px`), configurable `lookahead_distance` (`0.3m` default, `0.0` fallback, persisted in `localStorage`), and `[0, lookahead_distance]` blind-zone rendering.
  - **Unified Obstacles & Stop Sign Rendering**: Removed all legacy `traffic_signs` fields/panels and added octagonal 3D STOP sign rendering directly for `obstacles` entries with `label === "stop sign"`.
  - **Live Raw JSON Dashboard Card**: Replaced the left-panel Control Command card with a live-updating, scrollable Raw `WorldModel` JSON viewer showing frame sequence and payload byte size.
  - **Raw Velocity / Effort Display**: Updated trajectory and control displays to show raw `target_velocity` values without assuming m/s bounds or converting to km/h.
  - **Updated Test Payloads**: Updated sample datasets to cover BEV straight, BEV curve, single-line synthesized BEV, stop sign inside `obstacles`, and metric fallback lanes.

#### Phase 6 — Remote Force Stop (E-Stop) WebSocket Control
- **Date:** December 2026
- **Model:** Gemini 4 (High) / Antigravity Agent
- **Prompt Submitted:**
  > *"Add a button to force stop the vehicle. Write me a prompt I can run in adas_stack to actually receive the stop command."*
- **Deliverables Implemented:**
  - **Header Force Stop Control (`#btn-force-stop`)**: Latched emergency-stop button in the WebSocket control bar with active pulsing crimson state (`E-STOP ACTIVE (RELEASE)`) and offline warning flash (`NO WS CONNECTION`).
  - **Bidirectional WebSocket Sender**: Added `ADASStreamClient.isConnected()` and `ADASStreamClient.sendJson(payload)` transmitting `{ "type": "force_stop", "force_stop": <bool>, "timestamp_us": <int> }` to `adas_stack`.

