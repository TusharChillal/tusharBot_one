## 2024-05-24 - Actionable Errors in Headless Apps
**Learning:** In headless hardware applications (like a ROS2 rover), the CLI logs are the primary UX surface. A generic `SerialException` provides no path forward when a device fails to connect.
**Action:** When catching hardware connection errors, proactively list available resources (e.g., `serial.tools.list_ports.comports()`) in the error log to help the user immediately debug and identify the correct connection string.
