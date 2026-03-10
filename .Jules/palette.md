## 2024-03-10 - Headless CLI Logs as the Primary UX Surface
**Learning:** For headless hardware applications (like ROS2 nodes), CLI error messages and application logs *are* the primary UX surface. A dead-end error (e.g., "connection failed") is hostile to developers and operators.
**Action:** When a hardware resource (like a serial port) is unavailable, always provide context and actionable alternatives (e.g., automatically listing available ports using `serial.tools.list_ports`) directly in the error log.
