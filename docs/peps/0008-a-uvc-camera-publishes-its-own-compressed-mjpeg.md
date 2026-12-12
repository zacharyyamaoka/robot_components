---
type: decision
id: "0008"
title: "A UVC camera publishes its own compressed MJPEG frame on a compressed port; decode and paint happen client side"
package: robot_components
status: accepted
date: 2026-12-11
decided_by: Zach
supersedes:
superseded_by:
related: ["[[Decisions/driver_obsbot/0006-a-camera-deployment-streams-continuously-while-it-runs|driver_obsbot 0006]]"]
tags: [decision]
---

# 0008 · A UVC camera publishes its own compressed MJPEG frame on a compressed port; decode and paint happen client side

## Context
RobotDx's camera page has to reach "Foxglove-level latency". Zach, 2026-12-11: "we're expecting it to be able to show
the state and achieve Foxglove level latency." The two UVC 1080p cameras (OBSBOT Tiny 4K, EMEET PIXY) already send
MJPEG over USB; the component published only `current_state`, a decoded bgr8 Image of 6.2 MB per frame, which a
browser viewer then had to re-encode before it could paint it.

## Options
- **Raw bgr8 Image only (before).** 6.2 MB a frame on the wire, a host-side decode plus a re-encode per viewer: the
  latency and CPU the page is trying to lose.
- **Re-encode a JPEG in the component.** Smaller on the wire, but still a decode and an encode per frame, on the
  deployment's CPU, and a second lossy generation.
- **Publish the camera's own MJPEG bytes on a new port (chosen).** No decode or encode on the way; ~100-300 kB a frame;
  the client decodes (a browser `<img>`/`createImageBitmap`, Foxglove's CompressedImage panel).

## Decision
`CameraComponent` gains `compressed = Out("sensor/CompressedImage")` (robot_msgs 0.39). Each tick it publishes the
driver's newest frame when the driver has `compressed()` returning a CompressedImage; None, or the frame already sent
(same object or same capture stamp), sends nothing. A driver without the method leaves the port silent.
`current_state` stays the decoded Image, so diagnostics and other readers are unchanged.
Code: `src/robot_components/camera.py` (`CameraComponent.compressed`, `_new_compressed`).

## Consequences
- A viewer subscribes to `compressed` and paints the bytes as they are; io-monitor codes against this port name and type.
- The hyperspectral component inherits the port and leaves it silent (its driver has no `compressed()`).
- Tests: `tests/test_camera_compressed.py`.
