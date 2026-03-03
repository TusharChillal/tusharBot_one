
## 2024-05-18 - Actionable Error Messages for Headless Applications
**Learning:** In headless robotics applications (like a Raspberry Pi running ROS2 nodes), standard GUI/UX paradigms don't apply. The primary user interface is the CLI error stream. When a hardware node fails to connect (e.g., serial port missing), a simple error stack trace is insufficient and creates a poor UX.
**Action:** Always provide actionable troubleshooting information in CLI logs for headless apps. If a specific device connection fails (like `/dev/ttyACM0`), programmatically list the available alternatives (like `/dev/ttyUSB0`) so the user can immediately fix their configuration without needing to run separate debugging commands (`ls /dev/tty*`).
