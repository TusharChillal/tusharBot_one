## 2024-05-24 - Hardware Application Error CLI UX
**Learning:** In headless hardware applications, the CLI error messages are often the primary UX surface for the user. When a hardware connection fails (e.g. serial port missing), giving actionable debugging steps significantly improves usability compared to a raw exception.
**Action:** When catching connection errors (like `serial.SerialException`), automatically print a list of available connected devices (e.g. using `serial.tools.list_ports`) to help the user identify the correct configuration.
