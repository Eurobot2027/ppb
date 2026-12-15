# Recovery and native vision validation

Checked on **15 November 2026**, natively on the development host. No container
was started. Host Python was 3.14.4 and OpenCV 4.10.0 with ArUco; these are test
host versions, not mandatory Raspberry Pi versions.

## Software evidence

`python3 -m pytest -q tests`: **15 passed**. Checks include:

- Real OpenCV detection of a rendered ID-1 marker and absence on a blank image.
- Calibrated pose scale against known focal length/marker dimensions.
- Rejection of wrong calibration schema, dimensions, focal lengths, distortion
  shape and nonfinite values.
- Camera calibration from rendered, tilted checkerboard images with known
  intrinsics, plus rejection of mixed resolutions and insufficient boards.
- CLI output, valid detection followed by shutdown invalidation, and invalidation
  when actual input dimensions disagree with requested dimensions.
- Two framed JSON observations delivered through a real loopback TCP server.
- Dropping unsent data and retry spacing after a connection failure.
- Separate ROS front/external camera frames and rejection of unknown topics.

The initial sandbox run blocked socket transmission; the completed native test
run used local loopback access. It contacted no external device/service.

Additional checks: Python syntax parsing, console-entry module existence,
Markdown link targets, `git diff --check`, bundle checksum/prerequisites and
restoration into an isolated temporary local clone. The archive restoration was
tested twice for idempotency, all 24 missing commit objects were checked, HEAD
was unchanged, and `git fsck --full --no-reflogs` checked object integrity.

## What still needs validation

| Area | Remaining work |
| --- | --- |
| Pi + Camera | Picamera2 acquisition, sensor modes, image channel order on actual hardware, focus/exposure, frame latency/rate, thermals |
| Vision accuracy | Real lens/mount calibration, lighting/occlusion, distance/orientation error and square-marker ambiguity |
| ESP32 | Receiver firmware, resource limits, actual WiFi reconnects/latency, clock/age strategy, telemetry and command protocol |
| Motors/sensors/actuators | Board/pin/voltage choices, local loops, direction/gains, timeout and stop behavior |
| ROS/Gazebo | Native build/launch, plugin compatibility, TF/map alignment and Nav2/FSM behavior; ROS is absent from the test host |
| 2027 | Full game-rule review, season assets/configuration, mechanism/strategy and integrated match trials |

Software tests do not establish hardware reliability, rule compliance or an
autonomous 2027 robot. Use the [ordered bring-up plan](EUROBOT_2027.md).

## ROS 2 Humble follow-up

The new `camera/` ament package is `ppb_vision`. It was built successfully with
`colcon build --packages-select ppb_vision --symlink-install` in a native,
isolated RoboStack Humble environment in `/tmp`, without containers or system
package changes. This environment uses Humble rclpy 3.3.22 and OpenCV 5.0.0.

The complete suite passed: **16 tests**, including real ROS image/CameraInfo
publication, typed metric detections with the correct optical frame and scale,
the frame-capture service and stale-frame invalidation through a ROS executor.
The original standalone tests still pass. The installed launch graph was also
smoke-tested with image replay from outside the source tree.

This supersedes the earlier statement that ROS was absent for *vision* testing.
Gazebo/Nav2 and real Pi/libcamera/ESP32 hardware remain unverified. A desktop
Humble build does not establish a compatible Pi camera OS/Python/libcamera ABI;
follow [ROS2.md](../camera/ROS2.md) before deployment.

## ArUco route preview — 18 November 2026

`camera.pi_path` reuses the existing image-space A* code from `camera/cv_test.py`
through the shared `camera.path_planning` module. Desktop checks cover shortest
grid paths, blocked endpoints/corners, partial edge cells, real detection of
rendered markers, missing/duplicate IDs, MJPEG output and capture cleanup on
failure or player disconnect.

`python3 -m pytest -q -rs tests`: **28 passed, 1 skipped**. The full suite needed
loopback socket access outside the sandbox; the ROS integration module skipped
because this host has no `rclpy`. `git diff --check` passed. FFmpeg decoded three
consecutive annotated JPEGs, and a temporary Python package build loaded the CLI
from outside the source tree. The legacy demo's CLI help also loaded successfully.

No ROS adapter, entry point or launch configuration changed; no new Humble build
or ROS integration run was performed. Pi camera capture, WiFi latency, physical
obstacle clearance and robot navigation remain unvalidated for this new preview.

## Metric floor route on the Pi — 15 December 2026

Hardware: Raspberry Pi 5 with Camera Module 3 Wide (`imx708_wide`), Picamera2 at
640×480, camera hand-held/propped (no fixed mount). Laptop viewed the MJPEG stream
over SSH with `ffplay`.

**Calibration** (`camera.capture` + `camera.calibrate`): 8×6 inner-corner board,
measured square 0.0222 m. A first set gave RMS 2.8 px and was discarded; a retake
with blurred/cut-off frames removed used 20 images, RMS 0.098 px. The JSON lives
only on the Pi under the Git-ignored `camera/runs/pi-640x480-a2.json`. Autofocus was
not locked; recalibrate if focus drifts.

**Pose checks** (`camera.pi_vision`, marker side 0.095 m): depth 0.596 m against
~0.605 m tape; two flat markers 0.405 m apart computed as 0.405 m.

**Floor route** (`camera.pi_path --calibration`, reference ID 5 flat on the floor,
ID 1 flat on a 0.395 × 0.25 × 0.15 m box, ID 2 goal): robot-marker height shown
as 0.149 m; obstacle-free route 0.74 m against 0.74–0.745 m tape.

`python3 -m pytest -q tests/test_floor_planning.py tests/test_pi_path.py` on the Pi
(Python 3.13): **17 passed** after fixing a nested `pytest.approx` in the new test.
The full suite and ROS were not run. Not yet checked live: obstacle detours,
accuracy away from the reference marker, a fixed camera mount, and any robot
motion. Routes on the 8-neighbor grid appear as staircases on diagonals.
