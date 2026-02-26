## 2026-02-26 - [Robotics Transparency]
**Learning:** For vision-based robotics, the "user interface" is the debug stream. Adding visual overlays (crosshairs, bounding boxes, error vectors) transforms opaque robot behavior into intuitive, debuggable actions. This is a critical accessibility pattern for developers and operators.
**Action:** Always implement a `/debug_image` topic for any computer vision node, even if not explicitly requested.
