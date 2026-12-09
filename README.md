# Mecademic Demo App

[![License](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/license/mit)
[![Python 3.12+](https://shields.io/badge/Python-3.12+-blue?logo=Python)](https://www.python.org/downloads/)


A Flask-based web application for controlling a robotic cell built around [Mecademic](https://www.mecademic.com/) robots.
Provides a single-page web UI and a REST API to initialize, monitor, and run tasks across all connected devices.

Users can define their cell configuration in `config.yaml`, and the app will automatically connect to all declared devices, monitor their status, and provide unified controls and logging.

Users can build their own application logic in `app_logic/` and trigger it via the web UI, while the core framework handles all device management, state transitions, and fault monitoring.

In this repository `app_logic/` holds the **laser lens alignment demo** (Meca500 + Tulip gripper + GigE camera; see `CLAUDE.md`). The hardware-free simulated pick / inspect / place template it replaced is in [`examples/simulated_cell`](examples/simulated_cell) (`python app.py --workspace examples/simulated_cell`); the test suite runs against it.

---

## Table of Contents

- [Mecademic Demo App](#mecademic-demo-app)
  - [Table of Contents](#table-of-contents)
  - [Features](#features)
  - [Requirements](#requirements)
  - [Quick Start](#quick-start)
    - [Typical workflow](#typical-workflow)
  - [Configuration](#configuration)
    - [Supported device types](#supported-device-types)
    - [Config validation](#config-validation)
    - [Production history](#production-history)
  - [Web UI](#web-ui)
    - [Control tab](#control-tab)
    - [Production tab](#production-tab)
    - [Variables tab](#variables-tab)
    - [Manual tab](#manual-tab)
    - [Settings tab](#settings-tab)
    - [Live updates](#live-updates)
  - [Releasing a device](#releasing-a-device)
  - [Workspaces](#workspaces)
  - [Camera feed in a custom view](#camera-feed-in-a-custom-view)
  - [Camera features](#camera-features)
  - [Computer-vision processing](#computer-vision-processing)
  - [State Machine](#state-machine)
  - [Stop vs. Abort](#stop-vs-abort)
  - [Build your own application logic](#build-your-own-application-logic)
    - [Function signatures](#function-signatures)
    - [Reporting sequence steps](#reporting-sequence-steps)
    - [Context: params \& variables (optional)](#context-params--variables-optional)
    - [Accessing devices](#accessing-devices)
    - [How the PROD loop works](#how-the-prod-loop-works)
    - [Error handling](#error-handling)
    - [Example — a simple pick-and-place cycle](#example--a-simple-pick-and-place-cycle)
  - [Adding a New Device](#adding-a-new-device)
  - [Logging](#logging)
  - [Tests](#tests)
  - [Architecture](#architecture)
  - [Project Structure](#project-structure)
  - [REST API](#rest-api)
    - [System](#system)
    - [Devices](#devices)
    - [Tasks](#tasks)
    - [Logs](#logs)
    - [Production](#production)
    - [Context](#context)
    - [Workspaces](#workspaces-1)
    - [Live events](#live-events)
    - [Camera feeds](#camera-feeds)

---

## Features

| Area | Details |
|---|---|
| **Multi-device architecture** | Abstract `Device` base class with per-device rotating log files |
| **Mecademic robot support** | Wraps [mecademicpy](https://github.com/Mecademic/mecademicpy) — connection, homing, motion, fault detection, and clearing |
| **Additional devices** | Asyril Eye+ feeder, planar motor, Arduino I/O (Firmata), Moxa ioLogik E1212 and Brainboxes ED remote I/O, LMI Gocator 3D sensor, GigE Vision cameras, Thorlabs PM-series power meters, SmarAct MCS2 linear stages, Percipio Tulip grippers, Zaber axes, and a hardware-free simulated device |
| **Device registry & config validation** | Every `type` and its keys are declared in `devices/registry.py`; typos and bad values in `config.yaml` are listed in a UI banner instead of failing silently |
| **Per-device link control** | Release one device to another program and connect it again; a released Mecademic robot keeps a read-only link so the live view keeps its position |
| **Live data & I/O** | Device telemetry (robot joints/pose, stage positions, power...) and digital I/O with output toggles in Settings > Devices |
| **Cycle timeline** | Gantt chart of every PROD cycle's steps, with averages and idle time |
| **Production history** | Runs and cycles saved locally, per-day summary, CSV export |
| **Workspace picker** | Switch between demo workspaces, or reload the current one's code, without restarting |
| **Web UI** | Real-time status badges, manual/auto task controls, device cards, integrated log viewer, pushed over server-sent events |
| **REST API** | Full endpoint set for status, task management, initialization, shutdown, and fault clearing |
| **Thread-safe state machine** | `ControllerState` (OFF → INITIALIZING → READY → BUSY → FAULTED) with lock-protected transitions |
| **Task system** | Background `Task` thread — PROD loop, HOME, SHIPMENT, and CALIBRATION |
| **Graceful stop vs. immediate abort** | STOP finishes the current cycle; ABORT calls `ClearMotion()` to unblock `WaitIdle()` instantly |
| **Fault monitoring** | Background thread polls every 200 ms; any device fault auto-aborts and sets FAULTED |

---

## Requirements

- **Python 3.12+** (`devices/api/ed_device.py` uses PEP 695 `type` aliases)

Install all dependencies:

```bash
pip install -r requirements.txt
```

> The `ressources/` folder contains a bundled wheel for `pmclib` (planar motor library) that is not on PyPI.
> Install it manually if needed: `pip install ressources/pmclib-117.9.1-py3-none-any.whl`

---

## Quick Start

```bash
# 1. Clone the repository and navigate into it
cd mecademic_demo_app

# 2. Install dependencies
pip install -r requirements.txt

# 3. Edit config.yaml to declare your devices and IP addresses
#    (see the Configuration section below)

# 4. Start the server
python app.py
```

Open **http://localhost:5000** in a browser.

To run against a workspace kept outside this repository (the usual setup, see [Workspaces](#workspaces)):

```bash
python app.py --workspace ../my_client_workspace
```

On Windows, the `mecademic_demo` superproject's **`start_demo.bat`** creates the virtual environment, installs the requirements and starts the app on a workspace.

### Typical workflow

1. Open the web UI.
2. Click **INITIALIZE** — the controller connects to every device declared in `config.yaml` and homes them.
3. Run a task: **HOME**, **SHIPMENT**, **CALIBRATION** (single-run) or **PROD** (continuous loop).
4. **STOP** finishes the current cycle gracefully; **ABORT** interrupts immediately.
5. Click **SHUTDOWN** when done.

---

## Configuration

All devices are declared in **`config.yaml`**. Each entry needs a unique name and a `type` that maps to a device driver class.

### Supported device types

| Device type | Driver class | Description |
|---|---|---|
| `mecademic` | `MecaRobot` | Mecademic robot via [mecademicpy](https://github.com/Mecademic/mecademicpy) |
| `asyril` | `AsyrilEyePlus` | Asyril Eye+ intelligent feeder (REST API) |
| `arduino` | `ArduinoBoard` | Arduino I/O board via Firmata protocol |
| `planarmotor` | `PlanarMotor` | Planar motor system |
| `iologik` | `IoLogikE1212` | Moxa ioLogik E1212 remote I/O (Modbus TCP) |
| `lmi` | `LMISensor` | LMI Gocator 3D sensor (Ethernet ASCII) |
| `thorlabs_pm` | `ThorlabsPowerMeter` | Thorlabs PM-series power meter (SCPI via PyVISA, USB or TCPIP) |
| `smaract_mcs2` | `SmarActMCS2` | SmarAct MCS2 positioner controller and its linear stages (Ethernet ASCII) |
| `percipio_tulip` | `TulipGripper` | Percipio Robotics Tulip gripper driver (text protocol v2.0, Ethernet or USB serial) |
| `brainboxes_ed_digital` | `BrainboxesEDDigital` | Brainboxes ED digital I/O module |
| `gige_camera` | `GigEVisionDevice` | GigE Vision camera (harvesters / GenTL) |
| `simulated_camera` | `SimulatedCamera` | Hardware-free camera serving a moving test pattern |
| `cv_process` | `CVProcessDevice` | Computer-vision analysis on the frames of a camera device (see [Computer-vision processing](#computer-vision-processing)) |
| `zaber` | `ZaberAxis` | Zaber linear axis (legacy driver) |
| `simulated` | `SimulatedDevice` | Hardware-free stand-in for any of the above |
| `custom` | your class | A workspace driver: `driver: "module:ClassName"`, every other key goes to its constructor |

Aliases and the keys each type accepts (with defaults) are listed in the reference comments at the top of [`app_logic/config.yaml`](app_logic/config.yaml) and returned by `GET /api/devices/types`.

### Config validation

Every `devices:` entry is checked against [`devices/registry.py`](devices/registry.py) when the app starts:

- **Errors** keep the device from being created and block INITIALIZE until they are fixed. Examples: an unknown type ("did you mean 'mecademic'?"), a missing required key, a value of the wrong type, a value outside the allowed choices, or a driver whose SDK is not installed.
- **Warnings** are reported and the key is ignored. Example: an unknown key, usually a typo ("did you mean 'port'?").

Both are listed in a banner at the top of the UI. Add `enabled: false` to an entry to keep it in the file without creating the device.

### Production history

Every archived PROD run and every finished cycle, including its step timeline, is written locally under `logs/history/<workspace folder>/`:

- `runs.jsonl`: one line per run
- `cycles-YYYY-MM-DD.jsonl`: one line per cycle

The Production tab's History section reads them back, so runs survive restarts. Two CSV exports are available: all runs, and every cycle of one day with one column per top-level step. Nothing is sent anywhere.

```yaml
history:
  enabled: true          # default
  retention_days: 30     # cycle files older than this are deleted at startup
```

---

## Web UI

The single-page UI at `http://localhost:5000` is divided into tabs, listed in the sidebar under the system status and current step. When the workspace ships a custom view, its link comes first, above the tabs.

### Control tab

| Section | Description |
|---|---|
| **System Status** | Live state badge and last status message |
| **Tasks — Manual** | HOME, SHIPMENT, CALIBRATION (single-run) |
| **Tasks — Auto** | PROD (infinite loop), STOP (graceful), ABORT (immediate) |
| **System Control** | INITIALIZE, CLEAR FAULTS, SHUTDOWN |
| **Device Network** | One read-only card per device: status badges and static info. Device actions are in **Settings > Devices**. |

### Production tab

- **Controls and metrics**: START / STOP / ABORT for the PROD loop, the live step and declared sequence, and cycle/run metrics (completed cycles, run time, last/average cycle time, last error).
- **Cycle Timeline**:
  - a strip of the last 30 cycles: bar height is the duration, colour is the status, click one to select it
  - a Gantt chart of the selected cycle: one row per top-level step in declared order, nested steps as thin bars, each step's average as a dashed box, and the idle time in the caption
- **History**: a per-day summary and the last runs from disk, with CSV downloads.
- **Show Details** adds per-step timings and the recent cycle/run history.
- **Export Runs** downloads the runs kept in memory as JSON.

### Variables tab

The params and variables declared in the optional `context.yaml` (see [Context](#context-params--variables-optional)), with their current value, default, reset policy and persistence. Values can be edited and reset while no task is running. Without a context file the tab explains how to add one.

### Manual tab

- **ABORT** and **CLEAR FAULTS** sit above the actions. CLEAR FAULTS is disabled while a task runs, since clearing faults would abort it, and it reports which devices are still faulted.
- Below them: HOME, SHIPMENT, CALIBRATION and the workspace's manual actions. When a device is released, the confirmation lists it.

### Settings tab

The last tab gathers cell setup and maintenance in four sections. The section you used last is remembered by the browser.

#### Workspace

The active workspace. Pick another one and press **LOAD**, or reload the current one's code and config with **RELOAD CODE**, see [Workspaces](#workspaces).

#### Devices

One card per device with its badges (OK/FAULTED, Connected/Monitoring/Disconnected, Ready, Released) and static info, plus:

- **Release control / Disconnect** and **Connect**, for drivers that support reconnecting, see [Releasing a device](#releasing-a-device)
- **Clear fault** on a faulted device
- **Show live data**: the driver's telemetry and I/O points, refreshed twice a second while the panel is open. Writable outputs toggle on click. That is refused while a task runs or while the device is released.

| Driver | Live data |
|---|---|
| `mecademic` | Activated, homed, paused and error flags; target joints and pose; gripper state; I/O module inputs and outputs (read-only). Works over the monitoring link too. |
| `iologik` | DI 0–7 and DO 0–7 (writable) |
| `brainboxes_ed_digital` | DI/DO over `channels` (writable outputs) |
| `smaract_mcs2` | Position, moving and referenced state per channel |
| `percipio_tulip` | Opening, speed, travel time and driver error; an `open` toggle (writable: release / grip) |
| `thorlabs_pm` | Power, unit and wavelength |
| `simulated` | Fake telemetry, 4 DI and 4 writable DO (`di2` loops `do1` back) |

#### Backup / Restore

Back up all connected Mecademic robots, or one, as a downloadable archive; restore an archive to a selected robot. Only robots this app controls are offered: a released robot is not.

#### Logs

Browse and auto-refresh any rotating log file from `logs/app/` or `logs/devices/`.

### Live updates

Each page holds one server-sent events stream (`/api/events`) carrying the controller status and live step, device health, production metrics and the context. It sends only what changed: the step timer streams at 10 Hz while a task runs, and an idle cell sends heartbeats only.

Faults, failed tasks and device link changes arrive as toasts. When the stream is down, the page falls back to polling the REST endpoints until it reconnects.

Behind nginx, the stream's `X-Accel-Buffering: no` header disables proxy buffering, so no proxy change is needed.

---

## Releasing a device

A device whose driver supports reconnecting can be released from its card in **Settings > Devices** and connected again later, while the rest of the cell keeps running. Typical use: drive the robot from its web portal (or another script) while the custom view keeps plotting a sensor.

- **Mecademic robots: Release control.**
  - The app clears its motion queue and drops its control connection. The robot is *not* deactivated, so it stays homed.
  - The robot pauses when the control client disconnects, so the other client must **resume motion** before moving it.
  - The app keeps a read-only monitoring connection, so `robot.rt` and the custom view still get the robot's position.
- **Other devices: Disconnect.** The connection is closed.
- **While any device is released:**
  - the cell stays READY and ignores that device's health
  - only manual actions run (with a warning); PROD, HOME, SHIPMENT and CALIBRATION are refused until it is reconnected
  - INITIALIZE, CLEAR FAULTS and ABORT leave released devices alone
- **Connect** takes the device back:
  - A robot activates and homes.
  - If another client still holds the robot's control port, the attempt fails with a clear message and the monitoring link stays up.
  - SHUTDOWN reconnects nothing and forgets every release.

Release and connect are refused while a task runs or the cell initializes. They are offered for: `mecademic` (with monitoring), `iologik`, `brainboxes_ed_digital`, `asyril`, `smaract_mcs2`, `percipio_tulip`, `thorlabs_pm` and `simulated`. Set `supports_monitoring: true` on a simulated device to rehearse the robot flow without hardware.

In workspace code, read a robot's real-time data through the link that is up:

```python
robot = devices["my_meca_robot"]
pose = robot.rt.GetRtTargetCartPos(include_timestamp=True, synchronous_update=False)
```

Always pass `synchronous_update=False`. The default (`True`) sends a query to the robot, which is not thread-safe from a DataHub source and is refused on the monitoring link. A DataHub source can name its device (`hub.add_source(..., device="my_meca_robot")`), so it pauses while that device is fully disconnected.

---

## Workspaces

A workspace is a folder holding the cell's `config.yaml` (optionally `context.yaml`, `custom_view/`) and its task modules. They sit either directly in the folder (as made by the superproject's `create_project.bat`) or in an `app_logic/` subfolder (like this repository).

The workspace picker (**Settings > Workspace**) lists the workspaces next to the startup one: the subfolders of the parent of `--workspace` that hold a `config.yaml`. Override the folder with `--workspaces-root` or `MECADEMIC_WORKSPACES_ROOT`. An optional `title:` in `config.yaml` names a workspace in the list.

- **LOAD** switches to the selected workspace inside the running process:
  - every device is disconnected
  - the old workspace's modules are unloaded
  - the new workspace starts OFF; press INITIALIZE
- **RELOAD CODE** does the same with the current workspace, which is the quick way to try an edited `prod.py` or `config.yaml`.
- Every open page reloads after a switch.
- Both are refused while a task runs.
- Threads that workspace code starts itself are not stopped by a switch.

In Docker, mount the workspaces and point the picker at them:

```yaml
environment:
  MECADEMIC_WORKSPACES_ROOT: /workspaces
volumes:
  - ../:/workspaces:ro
```

---

## Camera feed in a custom view

A custom view can show a camera live. Register the feed in the view's `setup(hub, devices)`:

```python
def setup(hub, devices):
    camera = devices["camera"]                      # a gige_camera device
    hub.add_video("camera", lambda: camera.capture_frame_8bit(timeout_sec=2.0),
                  fps=15, quality=75, max_width=1280, device="camera")
```

Then show it in the page with a plain image:

```html
<img src="/api/data/video/camera.mjpg">
```

How the feed works:

- **Compressed once, on the server.** One thread grabs each frame and shrinks it by an integer factor to at most `max_width` pixels. It then compresses it to JPEG at `quality` (1–95) and sends the same bytes to every viewer as an MJPEG stream. For example, a 5 MP mono frame is ~5 MB raw and ~150 kB as a 1280-px JPEG at quality 75. Lower `quality` or `max_width` on a slow network; the manifest shows the size of each frame.
- **Only while someone watches.** The camera is read only while a page shows the feed (pass `always_on=True` to keep it running). The feed pauses while its `device` is released.
- **Shared camera.** `GigEVisionDevice` serialises its captures, so the feed and another reader take turns and each gets every other frame. To show what a `cv_process` device sees, stream its cache instead (`vision.video_source("raw")`): the camera keeps one reader.
- **8-bit, colour-correct frames.** `GigEVisionDevice.capture_frame_8bit()` scales 10–16-bit pixels by their pixel format. It turns Bayer mosaics into half-resolution RGB and BGR into RGB, and restarts the stream if an abort stopped it.
- **Reconnecting.** `/api/data` lists each video's size, measured fps, kB per frame and `stream_id`. The stream ends at INITIALIZE, so a page reopens it when the `stream_id` changes.
- **Snapshot.** `/api/data/video/<name>.jpg` returns one frame.

A complete example is in [`examples/gige_live_view`](examples/gige_live_view): one `gige_camera` (Spinnaker GenTL producer) and a page with the feed and its stats. Run it with:

```bash
python app.py --workspace examples/gige_live_view
```

Then press INITIALIZE and open **Custom view**. Switch the device to `type: "simulated_camera"` to see a moving test pattern without a camera.

The `cti_path` in these examples is the Windows install of the Spinnaker SDK. The Docker image installs the Linux producer from `ressources/spinnaker-*-amd64-pkg.tar.gz`, so in a container use `cti_path: "/opt/spinnaker/lib/spinnaker-gentl/Spinnaker_GenTL.cti"`. GigE cameras also need `network_mode: host` for discovery (see `docker-compose.yml`).

---

## Camera features

A `gige_camera` can set GenICam features from `config.yaml`. They are written at every INITIALIZE, in the order listed, after the camera connects and before its stream starts. That way, features the camera locks while streaming can be set too:

```yaml
camera:
  type: "gige_camera"
  cti_path: "C:/Program Files/Teledyne/Spinnaker/cti64/vs2015/Spinnaker_GenTL_v140.cti"
  features:
    PixelFormat: "BayerRG8"
    ExposureAuto: "Off"        # before ExposureTime: an auto mode overrides manual values
    ExposureTime: 20000.0      # µs
    Gain: 3.0                  # dB
```

Names are the camera's own GenICam names. They are case-sensitive and vary by vendor, and the vendor's viewer (SpinView, for example) lists them. A feature the camera doesn't have, or a value it refuses, fails INITIALIZE with a message that names the feature.

To change them at runtime, call these from task code, a manual action or a custom view:

```python
camera = devices["camera"]
camera.set_feature("ExposureTime", 5000.0)
camera.get_feature("ExposureTime")       # 5000.0
camera.describe_feature("ExposureTime")  # {value, type, writable, min, max, inc, unit, choices}
```

- **Values are converted** to the feature's type: a whole number for an integer feature, any number for a float feature, a string for an enumeration.
- **Features locked while streaming** (PixelFormat, Width, Height, OffsetX/Y and Binning on most cameras): `set_feature()` stops the stream, writes the value and restarts the stream. It first waits for the frame being fetched, so a `cv_process` reading the camera only skips a beat.
- **Errors go to the caller.** You get `KeyError` for an unknown feature, and `ValueError` for a refused value or a read-only feature. They never fault the camera or the cell.
- **A runtime change lasts until the next INITIALIZE**, which writes `features` from `config.yaml` again. Features not listed there keep whatever value the camera has.

### A features file the app writes

To tune features from the UI and keep them, point the camera at a features file instead of listing `features:`:

```yaml
camera:
  type: "gige_camera"
  cti_path: "C:/Program Files/Teledyne/Spinnaker/cti64/vs2015/Spinnaker_GenTL_v140.cti"
  features_file: "camera_features.yaml"   # next to config.yaml; created by the first Save
```

The file is a plain mapping of feature to value, applied in its order at every INITIALIZE, like `features:`. The app writes it with a generated header, so comments you add are not kept:

```yaml
# Features of `camera`, written by the app (Settings > Devices > camera > Features > Save).
# Applied in this order at every INITIALIZE. Edit it by hand, then INITIALIZE to reload it.
ExposureAuto: 'Off'
ExposureTime: 20000.0
```

- **One source per camera.** Setting both `features` and `features_file` is a config error. With inline `features:`, the dialog can apply changes but not save them.
- **The file is read at every INITIALIZE**, so a hand edit takes effect at the next INITIALIZE. A missing file means no features. Invalid YAML, or a feature the camera refuses, fails INITIALIZE with the file and feature named.
- **Hand edits are never overwritten.** If the file changed on disk since INITIALIZE read it, Save is refused until you INITIALIZE or Discard.
- **Docker:** keep the file inside `app_logic/`, the folder docker-compose mounts. A file elsewhere in the container is lost when the container is recreated.

### The Features dialog

Settings > Devices > *camera* > **Features…** lists every feature the camera exposes, grouped by its GenICam categories:

- **Filter** with the search box (name or display name), the visibility level (Beginner, Expert, Guru; your choice is remembered in the browser), and **Writable only**. **Refresh** reads the camera again.
- **Apply** writes the camera at once; the row is marked *unsaved*. Features the camera locks while streaming are tagged *stream restart*: Apply stops the stream, writes the value and restarts the stream.
- **Save** writes every unsaved change to the features file. An updated feature keeps its place; a new one goes last, in the order you applied them, so applying `ExposureAuto: Off` before `ExposureTime` keeps that order in the file.
- **Discard** puts the unsaved features back to their saved value, or to the value they had before. **Forget** removes a saved feature from the file on the next Save; the camera keeps its current value.
- **Unsaved changes stay on the server**, so closing the dialog loses nothing. INITIALIZE drops them and re-applies the file.
- **Locked while a task runs**, like the Variables tab and the I/O switches.

The dialog reads the camera only when it opens, after each action and on Refresh: each feature is one read over the camera's control channel, so it is never polled. Commands (AcquisitionStart, UserSetSave…) are not listed, because running them from a browser can stop the acquisition or overwrite the camera's saved settings.

### Trigger acquisition

By default a camera free-runs: it streams at its own frame rate, and a reader takes the next frame. `trigger` makes each frame start on a trigger instead:

```yaml
camera:
  type: "gige_camera"
  cti_path: "..."
  trigger: "hardware"            # off (default, free-run), software or hardware
  trigger_source: "Line0"        # hardware: the input line (Line0, Line1, ...)
  trigger_activation: "RisingEdge"   # hardware: RisingEdge, FallingEdge, AnyEdge, LevelHigh, LevelLow
```

- **`software`:** each capture fires `TriggerSoftware` and waits for that frame. Frames left over from an earlier trigger are dropped first, so the frame is always the one just requested. A `cv_process` triggers at its `rate_hz` while it runs, and `analyze_once()` or **Inspect once** takes one picture when it is stopped. The timing is deterministic, but software triggers don't line up with a pulsed light source.
- **`hardware`:** each frame starts on a pulse on the input line, for example a laser or LED driver's sync output, or a PLC or robot output. Synced to a pulsed light, every exposure lands while the light is on, which ends the black frames of [Black or flashing frames](#black-or-flashing-frames). A `cv_process` analyses every pulse as it comes, so `rate_hz` doesn't apply. Between pulses it shows *waiting for trigger*, and no pulse is never an error. Stopped, `analyze_once(timeout)` drops the frames of the pulses that came meanwhile (the camera buffers them, oldest first) and waits up to `timeout` for the next pulse, raising `TimeoutError` if none comes. Task code reading a `gige_camera` directly can do the same with `camera.discard_queued()` before `capture_frame_8bit()`. Keep the pulse rate within what the analysis keeps up with: frames the analysis doesn't take queue up in the camera's buffers.
- **At INITIALIZE**, before the features, the camera gets `TriggerSelector: FrameStart`, then `TriggerMode: Off`, `TriggerSource`, `TriggerActivation` and `TriggerMode: On`. These are the standard GenICam names. `trigger: off` writes `TriggerMode: Off`, so a camera left in trigger mode by another program free-runs again. A feature you list afterwards (`TriggerDelay`, `LineDebouncerTime`…) tunes the trigger further.
- **`simulated_camera`** accepts the same keys. With `trigger: hardware`, a simulated line pulses at its `fps`.

### Black or flashing frames

A camera's Live panel (Settings > Devices > camera > Show live data) shows the stream's health, without reading anything extra from the camera:

| Value | Meaning |
|---|---|
| `frame_brightness` | Mean level of the last frame, 0–255 |
| `frame_peak` | Level of the last frame's brightest pixels (its top 0.05%): a laser spot, a lamp, a lit part |
| `dark_frames` | Frames whose peak fell under half of the recent frames' peak, since the app started. Each one is also logged, at most every 10 s. Judging by the peak, not the mean, keeps this right on a dark scene with a small spot. A scene with no light (peak under 20) never counts, and once the light stays off for most of the last 30 frames, that becomes the new normal |
| `incomplete_frames` | Frames harvesters discarded because GigE packets went missing (since INITIALIZE) |

- **`dark_frames` climbs while the feed flashes black:** the camera itself delivered frames with the light off. The light flickers faster than the eye sees, and some exposures fall entirely in an off phase:
  - **A laser or LED driven by PWM or modulation:** run it in continuous (CW) mode, or use an `ExposureTime` of several modulation periods. If it pulses on purpose, trigger the camera from its driver's sync output with `trigger: hardware` (see [Trigger acquisition](#trigger-acquisition)).
  - **Lamps on the mains** flicker at 100 or 120 Hz. Use an exposure of at least one period (10 ms at 50 Hz, 8.33 ms at 60 Hz), or a multiple of it.
  - **Auto modes:** set `ExposureAuto` and `GainAuto` to `Off` (FLIR cameras default to `Continuous`). On a dark scene with a bright spot they hunt.
- **`incomplete_frames` climbs:** packets are lost on the way. The feed drops frames rather than showing black ones. Give the GigE NIC its own network, enable jumbo frames (`GevSCPSPacketSize`), add an inter-packet delay (`GevSCPD`), or raise the host's UDP receive buffers (`net.core.rmem_max`). In Docker, use `network_mode: host`.
- **Neither counter moves:** the camera's frames are fine and the problem is further on, in the encoding, the network to the browser or the browser itself.

`simulated_camera` accepts the same `features:` and `features_file:` keys and the same methods and dialog:

| Feature | Values | Effect |
|---|---|---|
| `ExposureTime` | µs, 100–1,000,000 (default 10000) | Scales the image brightness |
| `Gain` | dB, 0–24 (default 0) | Scales the image brightness |
| `PixelFormat` | `RGB8` (default) or `Mono8` | Colour or mono frames. Locked while streaming, like on a real camera |
| `Width`, `Height`, `DeviceModelName`, `DeviceTemperature` | read-only | Shown in the dialog (`DeviceTemperature` at Expert visibility) |

---

## Computer-vision processing

A `cv_process` device runs your own analysis on the frames of a camera device. It keeps the last raw image, the last processed image and the last result for task code, the custom view and Settings > Devices.

```yaml
devices:
  camera:
    type: "gige_camera"
    cti_path: "C:/Program Files/Teledyne/Spinnaker/cti64/vs2015/Spinnaker_GenTL_v140.cti"
  vision:
    type: "cv_process"
    camera: "camera"                     # another device: initialized before, shut down after
    analysis: "blob_analysis:analyze"    # "module:function", importable from the workspace
    analysis_params: {threshold: 175}    # passed to the function as `params`
    autostart: true                      # default false: start and stop it yourself
    rate_hz: 5                           # analysis rate ceiling (default 5)
    capture_timeout_s: 2.0               # seconds to wait for each frame (default 2)
    fault_on_error: false                # true: an exception in the analysis faults the cell
```

`camera` accepts any device with `capture_frame_8bit()`: today `gige_camera` and `simulated_camera`.

### The analysis function

```python
from devices.CVProcessDevice import AnalysisResult

def analyze(frame, params):
    ...
    return AnalysisResult(image=overlay, data={"x_px": 512.0, "y_px": 384.0}, ok=True)
```

- `frame` is 8-bit, mono `H×W` or RGB `H×W×3`, from the camera's `capture_frame_8bit()`. It is read-only, so copy it before drawing on it.
- `params` is `analysis_params`. A function that takes only `frame` is called without it.
- The return value is an `AnalysisResult`:
  - `image` is shown as the processed image (`None` shows the raw frame);
  - `data` holds JSON-serialisable measurements;
  - `ok` is an optional pass/fail verdict.

  A bare image, a bare dict, `(image, data)` or `None` work too.
- It runs on the device's own thread, at most `rate_hz` times per second.
- The module is looked up as written, then in the workspace's `app_logic` package, as task modules are. So `"blob_analysis:analyze"` also finds `app_logic/blob_analysis.py`, which is where it lives in the Docker image (`--workspace /webapp`, with `./app_logic` mounted).
- A wrong `analysis` path is a config error at startup. **Reload code** picks up your edits.

[`examples/gige_cv_analysis/blob_analysis.py`](examples/gige_cv_analysis/blob_analysis.py) is a prototype to copy. It finds the largest bright blob and returns its centre, area, bounding box and orientation, with an overlay. It uses only NumPy, Pillow and SciPy. OpenCV is not installed with the app; add `opencv-python-headless` to `requirements.txt` to use it.

### Starting and stopping

- `autostart: true` starts the analysis at every INITIALIZE.
- Otherwise, start and stop it with the `analysis_running` switch in the device's Live panel (Settings > Devices), or from code with `vision.start()` and `vision.stop()`. Like any I/O write, the switch is refused while a task runs.

### Using the results

| Method | Returns |
|---|---|
| `last_raw_image()` | The last frame acquired (a read-only NumPy array), or `None` |
| `last_processed_image()` | The image of the last successful analysis (read-only), or `None` |
| `last_result()` | `{seq, time, ok, data, analysis_ms}` of the last successful analysis, or `None` |
| `wait_for_result(after_seq=None, timeout=5.0)` | The next result newer than `after_seq` (default: newer than the current one). Raises `TimeoutError`, or `RuntimeError` on ABORT |
| `analyze_once(timeout=5.0)` | One fresh result: the next one while the analysis runs, otherwise one frame grabbed and analysed in the calling thread. Frames the camera buffered while nobody read are dropped first, so that frame is exposed after the call |
| `video_source(kind)` | A `grab` for `hub.add_video()`, `"raw"` or `"processed"`, read from the cache rather than the camera |
| `start()`, `stop()`, `running` | Control the continuous analysis |

In a task, `devices["vision"].analyze_once()["data"]` gives fresh measurements. To tune the camera between inspections, call `devices["camera"].set_feature("ExposureTime", ...)` (see [Camera features](#camera-features)). In a custom view:

```python
def setup(hub, devices):
    vision = devices["vision"]
    hub.add_video("processed", vision.video_source("processed"), fps=10, device="vision")
```

The Live panel shows the raw and processed images as thumbnails, with the state, rate, timing, errors and the one-line `data` values. Its `last_ok` point lights when the last verdict was OK.

### Editing params from the UI

List the params worth tuning live under `editable_params:` and the device gets a **Features…** dialog (Settings > Devices), like a camera's:

```yaml
  vision:
    ...
    params_file: "analysis_params.yaml"   # Save writes here; applied over analysis_params at every INITIALIZE
    editable_params:                      # a list of names, or name -> spec
      threshold: {min: 0, max: 255, group: Detection, description: "..."}
      channel: {choices: [luma, red, green, blue, max]}
      stretch: {}                         # type from its value in analysis_params
```

A spec may set `min`, `max`, `choices`, `unit`, `group`, `description`, `display_name`, and `type` (`bool`, `int`, `float`, `str`) for a param not set in `analysis_params`. **Apply** hands the new value to the analysis from the next frame, **Save** merges the unsaved changes into `params_file` (which then wins over `config.yaml`; delete it to go back), **Discard** restores the previous values, **Forget** drops a param from the file on the next Save. Changes are refused while a task runs.

### Errors, faults and abort

- **An exception in the analysis** is counted and shown in the Live panel (`errors`, `last_error`). The raw image keeps updating, and the processed image and result keep their last good values. With `fault_on_error: true` the device also faults, which faults the cell until **Clear faults**.
- **A capture error** faults the camera device, as for any reader of the camera. The analysis waits until the camera is healthy again.
- **ABORT** wakes task code blocked in `wait_for_result()` or `analyze_once()`. The analysis itself keeps running.
- **INITIALIZE** stops the analysis before the camera reconnects, then starts it again if `autostart` is set.

A complete example is in [`examples/gige_cv_analysis`](examples/gige_cv_analysis): a software-triggered camera (see [Trigger acquisition](#trigger-acquisition)) and the device above triggering it at its `rate_hz` and analysing each frame, a custom view with the raw and processed feeds side by side, an **Inspect once** manual action and a PROD cycle that locates the part. Run it with:

```bash
python app.py --workspace examples/gige_cv_analysis
```

Its `analysis_params` are set for a dim laser spot. Without a camera, the example uses a `simulated_camera`, software-triggered too; switch to the test-pattern params noted in its `config.yaml` to track the pattern's ball.

---

## State Machine

```
                  initialize()
    OFF ─────────► INITIALIZING ─────────► READY
                                             │
                                start_task() │
                                             ▼
                    FAULTED ◄─────────────  BUSY
                       │                     │
        clear_faults() │    stop() / abort() │
                       ▼                     ▼
                     READY ◄──────────────  READY
```

- **OFF** — controller created but not initialised.
- **INITIALIZING** — connecting to devices and running homing sequences.
- **READY** — all devices are connected and idle; tasks can be started.
- **BUSY** — a task is currently running.
- **FAULTED** — a device fault was detected; must be cleared before resuming.

All state transitions are protected by a `threading.Lock`.

---

## Stop vs. Abort

| | STOP | ABORT |
|---|---|---|
| Finishes current cycle | ✅ | ❌ |
| Runs home sequence after | ✅ | ❌ |
| Calls `ClearMotion()` on robots | ❌ | ✅ |
| Unblocks `WaitIdle()` immediately | ❌ | ✅ |
| **Use case** | Planned end-of-run | Emergency / device fault |

A device fault detected by the monitor thread automatically triggers an **abort**.

Task code that loops or waits on something other than a robot (a camera, a sensor) can poll both: `context.stop_requested()` (True after STOP or ABORT: end at a safe point) and `context.abort_requested()` (True after ABORT only: send no further move). Both are False outside a task.

---

## Build your own application logic

All user-facing task logic lives in the **`app_logic/`** folder. Each file exports a single function that the framework's `Task` thread calls automatically when the matching task is triggered from the web UI or REST API.

### Function signatures

| File | Function | Signature | Called by |
|---|---|---|---|
| `home.py` | `home()` | `home(devices)` or `home(devices, context)` | HOME task, and automatically before/after the PROD loop |
| `shipment.py` | `shipment()` | `shipment(devices)` or `shipment(devices, context)` | SHIPMENT task |
| `calib.py` | `calib()` | `calib(devices)` or `calib(devices, context)` | CALIBRATION task |
| `prod.py` | `prod_cycle()` | `prod_cycle(devices: Dict[str, Device], context: AppContext \| None = None)` | Each iteration of the PROD loop |

Every function receives `devices` — a dictionary mapping device names (as defined in `config.yaml`) to their `Device` instances. `prod_cycle` (and any other function that accepts it) also receives the app-wide `context`: step reporting, plus the optional params and variables.

`home`, `shipment` and `calib` receive `context` **only if they declare a second parameter**. Existing one-argument functions keep working unchanged — the second argument is passed only when the signature can accept it positionally.

---

### Reporting sequence steps

The UI shows what the cell is doing right now — in the sidebar on every tab, and in detail on the Production tab. Report steps from your task logic with the `context.step()` context manager:

```python
# app_logic/prod.py
def prod_cycle(devices, context):
    robot = devices["my_meca_robot"]

    with context.step("Pick part from feeder"):
        robot.api.MoveJoints(0, 0, 0, 0, 0, 0)
        robot.api.WaitIdle()

    with context.step("Inspect part"):
        ...

    with context.step("Place part in tray"):
        ...
```

Each step is timed automatically, closed even if the body raises, and closed by the controller if the run is aborted or a device faults. Steps may nest; the innermost one is shown as the current step, and timings are tracked per full path.

For a one-liner without a block, `context.set_step("Pick part")` is closed by the next `set_step()`, by `context.clear_step()`, or when the task ends. Prefer `step()` — it also records failures.

**Per-step timings** (average, last, min/max, and share of cycle time) accumulate automatically, so slow steps are visible without any configuration. Declaring the expected order under `sequences:` in `config.yaml` additionally gives "Step 3 of 7", a progress bar and greyed-out upcoming steps:

```yaml
sequences:
  prod_cycle:
    - Pick part from feeder
    - Inspect part
    - Place part in tray
```

A step the sequence does not contain is flagged **Off sequence** rather than reported at a wrong position. `context.declare_sequence([...])` sets the same thing at runtime when the order is computed.

> Step names must be **stable identifiers, not per-part data**. `f"Pick part {serial}"` creates a new timing bucket for every part; the backend caps this at 200 distinct names and warns, but the statistics stop being meaningful.

### Context: params & variables (optional)

Every task function receives the same `context` object (`core.AppContext`). Besides step reporting it gives access to **params** (tunable inputs, e.g. a move duration) and **variables** (runtime values carried between calls, e.g. a part counter). Both are declared in `app_logic/context.yaml` and edited from the **Variables** tab while no task is running.

The context file is **optional**. Without one the app runs normally:
- `context.get_param("x", default)` returns `default`.
- `context.set_variable(...)` raises a `ContextError` naming the missing entry.
- The Variables tab explains how to add a file.
- Steps, the Production tab and metrics are unaffected.

```yaml
# app_logic/context.yaml
settings:
  default_reset_events: none        # reset policy for entries without reset_on

params:
  move_time_s:
    type: float                     # int | float | bool | str
    default: 2
    editable_when_idle: true        # false = read-only in the UI
    description: Duration of one robot move.

variables:
  part_count:
    type: int
    default: 0
    editable_when_idle: false
    reset_on: prod_start            # initialize, prod_start, prod_stop, abort, fault, or none
    persist: true                   # keep the value across restarts
```

```python
def prod_cycle(devices, context):
    move_time_s = context.get_param("move_time_s", 0.4)
    ...
    context.set_variable("part_count", context.get_variable("part_count", 0) + 1)
```

- **Location.** `context.yaml` sits next to `config.yaml`. Alternatively, set any path with `context_file:` in `config.yaml`; a relative path resolves from config.yaml's folder. The file is read at startup.
- **Writes.** Task code can always write params and variables. `editable_when_idle` only governs edits from the UI, and UI edits are refused while the controller is BUSY.
- **Persistence.** `context.yaml` is never rewritten, so its comments are safe. Entries with `persist: true` are saved to `context.state.json` next to it (git-ignored) and restored on the next start. Delete that file to start over from the defaults.
- **Resets.** An entry returns to its `default` on any event listed in its `reset_on`. If it has no `reset_on`, `settings.default_reset_events` applies instead. The Variables tab can also reset one entry or everything.
- **Legacy files.** A workspace that still has `production_context.yaml` (or `production_context_file:`) keeps working, with a deprecation warning. Its `value` / `persist_scope` / `storage_scope` fields and its `sequences:` block are still read. To migrate, rename the file to `context.yaml` and move `sequences:` to `config.yaml`.

### Accessing devices

Retrieve a device by its `config.yaml` name and cast it to the specific type for auto-complete:

```python
from devices import MecaRobot

def home(devices: Dict[str, Device]):
    robot: MecaRobot = devices["my_meca_robot"]

    robot.api.MoveJoints(0, -60, 60, 0, 0, 0)
    robot.api.WaitIdle()
    robot.logger.info("Moved to home position")
```

Each device exposes:
- `device.api` — the low-level protocol/SDK object (e.g. `mecademicpy.Robot`, Asyril REST client, Modbus client, etc.).
- `device.logger` — per-device rotating logger that writes to `logs/devices/<device_name>.log`.

### How the PROD loop works

When the user starts the **PROD** task, the framework runs this sequence:

```
home(devices)            ← entry home
while not stopped:
    prod_cycle(devices, context)   ← your production logic
home(devices)            ← exit home (on graceful stop only)
```

- **Stop** — the loop finishes the current `prod_cycle`, runs `home()`, then returns to READY.
- **Abort** — `ClearMotion()` is called on every device immediately, any blocking call (e.g. `WaitIdle()`) raises an exception, and the loop exits **without** running `home()`.

You do **not** need to check for stop/abort signals inside your functions — the framework handles interruption for you.

### Error handling

- If an exception escapes from `prod_cycle` **during an abort**, it is treated as a clean exit (the framework knows `ClearMotion` caused it).
- If an exception escapes **without** an abort, the controller transitions to `FAULTED`.
- Exceptions in `home()`, `shipment()` and `calib()` **do** fault the controller.

### Example — a simple pick-and-place cycle

```python
# app_logic/prod.py
from typing import Dict
from devices import Device, MecaRobot

def prod_cycle(devices: Dict[str, Device], context=None):
    robot: MecaRobot = devices["my_meca_robot"]

    # Pick
    robot.api.MoveJoints(0, -60, 60, 0, 0, 0)
    robot.api.WaitIdle()
    robot.api.GripperClose()
    robot.api.WaitIdle()
    robot.logger.info("Picked part")

    # Place
    robot.api.MoveJoints(90, -60, 60, 0, 0, 0)
    robot.api.WaitIdle()
    robot.api.GripperOpen()
    robot.api.WaitIdle()
    robot.logger.info("Placed part")

    robot.logger.info("Cycle complete")
```

---

## Adding a New Device

1. **Create the driver class** in `devices/` extending `Device`. Its constructor takes the config keys as keyword arguments, plus `name`. Implement all abstract members:

   | Properties | Methods |
   |---|---|
   | `info` → `dict` | `initialize()` |
   | `connected` → `bool` | `shutdown()` |
   | `ready` → `bool` | `clear_fault()` |
   | `faulted` → `bool` | `abort()` |
   | `api` | |

2. **Register** the type in [`devices/registry.py`](devices/registry.py). The target is a string, so the driver's SDK is only imported when a config uses it:

   ```python
   register_device(DeviceSpec(
       "my_gripper", "devices.MyGripper:MyGripper",
       {
           "ip_address": _p("str", doc="gripper IP address"),     # required
           "port": _p("int", 502),                                # optional, default 502
           "mode": _p("str", "fast", choices=("fast", "gentle")),
       },
       aliases=("gripper",),
   ))
   ```

3. **Export** the class in [`devices/__init__.py`](devices/__init__.py), for type hints in workspace code.

4. **Declare** one or more instances under `devices:` in [`config.yaml`](app_logic/config.yaml).

A driver only needed by one workspace can stay in that workspace and use `type: "custom"` with `driver: "module:ClassName"` instead of steps 2–3.

**Linking to another device.** A key of type `"device"` (for example `"camera": _p("device")`) takes the name of another device in the config. Validation rejects a missing, disabled or invalid device and a dependency cycle. The constructor receives the device object itself, and the controller initializes the other device first and shuts it down last. It also stops the linked device before it re-initializes the other one at INITIALIZE. `cv_process` is the example.

**Optional members** (not abstract, so existing drivers keep working):

| Member | Purpose |
|---|---|
| `supports_reconnect = True` | Offer Disconnect/Connect in Settings > Devices. `connect()` defaults to `initialize()` and `disconnect()` to `shutdown()`, so these must work in any order and more than once. |
| `supports_monitoring = True`, `disconnect(keep_monitoring)`, `link` | Keep a read-only link while released (see `MecaRobot`) |
| `telemetry()` → `dict` | Values for the Live panel. It is polled from a web thread, so use cached values or the driver's own lock. |
| `io_points()` → `[{name, kind, value, writable}]`, `write_io(name, value)` | I/O points for the Live panel. `kind` is `di`, `do`, `ai` or `ao`. |
| `images()` → `[name, ...]`, `get_image(name)` → NumPy array or `None` | Thumbnails for the Live panel, served at `/api/devices/<id>/image/<name>.jpg`. Return a cached frame; never grab one from the hardware here. |
| `settings(visibility)`, `write_setting()`, `save_settings()`, `discard_settings()`, `forget_setting()` | The Features dialog. Cameras get them from `devices/CameraFeatures.py` (`FeatureSettingsMixin`), which only needs `set_feature`, `get_feature`, `describe_feature` and `feature_tree`. |

---

## Logging

Every component writes to its own **rotating log file** (5 MB max, 2 backup files):

| Source | Log file |
|---|---|
| Flask server | `logs/app/app.log` |
| ApplicationController | `logs/app/ApplicationController.log` |
| Each device | `logs/devices/<device_id>.log` |

All log files use the format: `<timestamp> | <level> | <message>`.

Logs are viewable in the browser via the **Logs** tab or the `/api/logs` endpoints.

The production history (see [Production history](#production-history)) is written next to them, under `logs/history/<workspace folder>/`.

---

## Tests

The `tests/` suite runs against simulated devices and a fake mecademicpy robot, so it needs no hardware:

```bash
pip install -r requirements-dev.txt
python -m pytest -q tests
```

---

## Architecture

```
┌─────────────────────────────────────────────────────────────┐
│  Browser (index.html + live.js + app.js)                    │
│  ─ one /api/events stream (status, devices, prod, notices)  │
│    falls back to polling the REST routes when it is down    │
│  ─ sends POST to /api/task/*, /api/initialize, …            │
└──────────────────────────┬──────────────────────────────────┘
                           │  HTTP (port 5000)
┌──────────────────────────▼──────────────────────────────────┐
│  Flask server  (app.py)                                     │
│  ─ routes map to ApplicationController methods              │
│  ─ LivePublisher + EventBus feed /api/events                │
│  ─ switches workspaces in-process (new controller)          │
└──────────────────────────┬──────────────────────────────────┘
                           │
┌──────────────────────────▼──────────────────────────────────┐
│  ApplicationController  (core/)                             │
│  ┌──────────────┐  ┌──────────┐  ┌───────────────────────┐  │
│  │ControllerState  │   Task   │  │  Monitor thread       │  |
│  │(state machine)  │ (thread) │  │  (fault polling 200ms)│  |
│  └──────────────┘  └──────────┘  └───────────────────────┘  │
│  ─ owns all Device instances                                │
│  ─ delegates task logic to app_logic/                       │
└──────────────────────────┬──────────────────────────────────┘
                           │
┌──────────────────────────▼──────────────────────────────────┐
│  Devices  (devices/)                                        │
│  MecaRobot · AsyrilEyePlus · PlanarMotor · ArduinoBoard     │
│  IoLogikE1212 · BrainboxesED · LMISensor · GigE · Thorlabs  │
│  SmarActMCS2 · TulipGripper · Zaber · SimulatedDevice       │
│  ─ types and config keys declared in devices/registry.py    │
│  ─ each extends abstract Device base class                  │
│  ─ each has a dedicated rotating log under logs/devices/    │
└─────────────────────────────────────────────────────────────┘
```

---

## Project Structure

```
app.py                        # Flask server — REST API, /api/events, workspace switching
requirements.txt              # Python dependencies
requirements-dev.txt          # + pytest and notebook tooling

core/
    ApplicationController.py  # Orchestrator: devices, tasks, monitor thread, device links
    ControllerState.py        # ControllerState enum (OFF → INITIALIZING → READY → BUSY → FAULTED)
    Task.py                   # Task thread — TaskType enum + execution logic
    AppContext.py             # The `context` passed to task functions (facade below)
    ContextStore.py           # Optional params/variables from context.yaml
    StepTracker.py            # Live step reporting, per-step timings, sequences, cycle timelines
    ProductionMetrics.py      # PROD cycle/run statistics
    History.py                # Production history on disk (JSON Lines, CSV export)
    DataHub.py                # Dynamic data for the optional custom view
    VideoStream.py            # Live camera feed: grab, reduce, JPEG, MJPEG
    EventBus.py               # Server-sent events fan-out
    LivePublisher.py          # Publishes changed state to the event bus
    Workspaces.py             # Workspace discovery and module purge for switching

devices/
    Device.py                 # Abstract base class — contract for all devices
    registry.py               # Device types, their config keys, and config validation
    SimulatedDevice.py        # Hardware-free stand-in
    SimulatedCamera.py        # Hardware-free camera (moving test pattern)
    GigEVisionDevice.py       # GigE Vision camera (harvesters / GenTL)
    CVProcessDevice.py        # Computer-vision analysis on a camera's frames
    CameraFeatures.py         # Camera features: features_file, Apply / Save / Discard (Features dialog)
    CameraDiagnostics.py      # Frame brightness and near-black frames, for a camera's Live panel
    MecaRobot.py              # Mecademic robot (mecademicpy)
    Asyril.py                 # Asyril Eye+ intelligent feeder
    PlanarMotor.py            # Planar motor system
    ArduinoBoard.py           # Arduino I/O via Firmata
    IoLogikE1212.py           # Moxa ioLogik E1212 remote I/O (Modbus TCP)
    LMISensor.py              # LMI Gocator 3D sensor (Ethernet ASCII)
    ThorlabsPowerMeter.py     # Thorlabs PM-series power meter (SCPI via PyVISA)
    SmarActMCS2.py            # SmarAct MCS2 linear stages (Ethernet ASCII)
    TulipGripper.py           # Percipio Tulip gripper (text protocol, Ethernet or USB serial)
    api/                      # Low-level device protocol implementations

app_logic/                    # The laser lens alignment demo
    config.yaml               # Devices, manual actions, step sequences
    context.yaml              # Poses, speeds, alignment settings; held_lens / next_slot
    home.py                   # HOME task — park above the lens holder
    shipment.py               # SHIPMENT task — park, then MoveJoints to the robot variable 'shipment', open the gripper if empty
    prod.py                   # PROD task — one lens per cycle: pick, calibrate, align, return
    calib.py                  # CALIBRATION task — calibrate the held lens only
    manual_actions.py         # Pick up / Drop off / Align once / target controls
    lens_cell.py              # Shared robot, gripper and alignment helpers
    beam_analysis.py          # The vision device's analysis: beam edge fit, targets, display
    beam_alignment.py         # Calibration and alignment algorithm (reads the analysis data)

templates/index.html          # Single-page web UI (Jinja2)
static/css/app.css            # Styles
static/js/live.js             # /api/events client
static/js/app.js              # UI logic (fallback polling when the stream is down)

tests/                        # pytest suite (simulated devices, no hardware)
examples/gige_live_view/      # Example workspace: a GigE camera's live feed in the custom view
examples/gige_cv_analysis/    # Example workspace: CV analysis (cv_process) with a prototype blob finder
examples/simulated_cell/      # Simulated pick / inspect / place template (used by the tests)

logs/
    app/                      # Rotating logs for Flask + ApplicationController
    devices/                  # Per-device rotating log files
    history/<workspace>/      # Production history (runs.jsonl, cycles-<date>.jsonl)
```

---

## REST API

### System

| Method | Endpoint | Description |
|---|---|---|
| `GET` | `/api/status` | Current `ControllerState` value |
| `GET` | `/api/info` | Static + live status of all devices |
| `GET` | `/api/state_values` | List all valid `ControllerState` enum values |
| `POST` | `/api/initialize` | Connect and home all devices → READY |
| `POST` | `/api/shutdown` | Graceful shutdown of all devices and threads → OFF |
| `POST` | `/api/clear_faults` | Reset faults on all devices that are not released |
| `GET` | `/api/system` | Active workspace and the problems found in its `config.yaml` |

### Devices

| Method | Endpoint | Description |
|---|---|---|
| `GET` | `/api/devices/types` | Every device type `config.yaml` accepts, with its keys |
| `POST` | `/api/devices/<id>/disconnect` | Release one device (a robot keeps a monitoring link). 409 while a task runs |
| `POST` | `/api/devices/<id>/connect` | Connect one device again |
| `POST` | `/api/devices/<id>/clear_fault` | Clear one device's fault |
| `GET` | `/api/devices/<id>/live` | Telemetry, I/O points and the images the device serves |
| `GET` | `/api/devices/<id>/image/<name>.jpg` | Latest image of a device (a `cv_process`'s `raw` or `processed`) as a JPEG; `?w=` caps the width (default 480, max 1920). 503 until the first frame |
| `GET` | `/api/devices/<id>/settings?visibility=Beginner` | A camera's features by category, each with its saved and unsaved state (the Features dialog). `visibility`: `Beginner`, `Expert` or `Guru` |
| `POST` | `/api/devices/<id>/settings` | Apply one feature now, unsaved: `{"name": "ExposureTime", "value": 5000}`. 400 for a refused value, 409 while a task runs |
| `POST` | `/api/devices/<id>/settings/save` | Write the unsaved features to the camera's `features_file` |
| `POST` | `/api/devices/<id>/settings/discard` | Put the unsaved features back on the camera |
| `POST` | `/api/devices/<id>/settings/forget` | Remove a saved feature from the file on the next save: `{"name": "Gain"}` |
| `POST` | `/api/devices/<id>/io` | Set a writable point: `{"name": "do3", "value": true}`. 409 while a task runs or the device is released |

`/api/info` entries also carry `link` (`control` / `monitoring` / `disconnected`), `detached`, `in_transition`, `supports_reconnect`, `supports_monitoring`, `has_live_data` and `has_settings`.

### Tasks

| Method | Endpoint | Description |
|---|---|---|
| `POST` | `/api/task/home` | Run the HOME sequence (single run) |
| `POST` | `/api/task/shipment` | Run the SHIPMENT sequence (single run) |
| `POST` | `/api/task/calibration` | Run the CALIBRATION sequence (single run) |
| `POST` | `/api/task/prod` | Start the PROD loop (runs until stopped) |
| `POST` | `/api/stop` | Graceful stop — finish current cycle, then home |
| `POST` | `/api/abort` | Immediate abort — clear motion on all robots |

### Logs

| Method | Endpoint | Description |
|---|---|---|
| `GET` | `/api/logs` | List available log files grouped by category |
| `GET` | `/api/logs/<category>/<file>` | Read last N lines of a log file (query: `?lines=200`) |

### Production

| Method | Endpoint | Description |
|---|---|---|
| `GET` | `/api/prod/metrics` | Cycle/run metrics, the live step, the declared sequence and per-step timings |
| `GET` | `/api/prod/runs` | Archived run summaries kept in memory, each with a snapshot of the context variables |
| `GET` | `/api/prod/timelines` | Last 30 cycle timelines with the row order and step averages (`?after_rev=N` answers `unchanged` when nothing finished) |
| `GET` | `/api/history/days` | Per-day cycle summary from the history on disk |
| `GET` | `/api/history/runs` | Archived runs from disk (`?limit=50`) |
| `GET` | `/api/history/runs.csv` | All runs as CSV (variables and step averages as columns) |
| `GET` | `/api/history/cycles.csv?date=YYYY-MM-DD` | Every cycle of one day as CSV (one column per top-level step) |

### Context

- `GET /api/context`
  - Returns params, variables, `enabled` (false without a context file), `locked` (true while BUSY), and the source and state file paths.
- `PATCH /api/context`
  - Sets values. Refused while BUSY, and for entries with `editable_when_idle: false`.
  - Example payload:
    ```json
    { "params": { "cycle_wait_s": { "value": 0.5 } } }
    ```
- `POST /api/context/reset`
  - Resets entries to their defaults.
  - Example payloads:
    ```json
    { "namespace": "all" }
    ```
    ```json
    { "namespace": "variables", "key": "part_count" }
    ```

### Workspaces

| Method | Endpoint | Description |
|---|---|---|
| `GET` | `/api/workspaces` | The workspaces the picker offers, the current one and the folder scanned |
| `POST` | `/api/workspaces/switch` | Load a workspace by folder name: `{"name": "mecademic_client_line1"}`. The current name reloads it. 409 while a task runs |

### Live events

`GET /api/events` is a `text/event-stream`. It starts with a snapshot of every source, then sends changes only, with a comment heartbeat every 5 s.

| Event | Data |
|---|---|
| `status` | Same as `/api/status` |
| `devices` | Same as `/api/info` |
| `prod` | Same as `/api/prod/metrics` |
| `context` | Same as `/api/context` |
| `notice` | `{level, message, time}`: device faulted, task failed, device released/connected... |
| `workspace` | `{name}` after a workspace switch |

### Camera feeds

| Method | Endpoint | Description |
|---|---|---|
| `GET` | `/api/data/video/<name>.mjpg` | Live MJPEG feed of a video registered with `hub.add_video()`; use it as an `<img>` source |
| `GET` | `/api/data/video/<name>.jpg` | One JPEG frame |

`GET /api/data` lists each video under `videos` with its URL, size, measured fps, kB per frame, viewers, errors and `stream_id`.
