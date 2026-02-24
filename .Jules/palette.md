## 2024-05-21 - Visual Feedback for Headless Vision Nodes
**Learning:** Vision-based ROS nodes often run headless, making it impossible to know if they are tracking correctly without checking logs. Adding a debug image publisher significantly improves developer UX and demo capabilities.
**Action:** Always include a `debug_publisher` that overlays status text, bounding boxes, and target crosshairs on the processed image.
