## 2024-05-24 - Headless UX CLI Diagnostics
**Learning:** For headless hardware applications like TusharBot, CLI error logs act as the primary UX surface. Users facing missing devices (e.g. `/dev/ttyACM0`) need immediate, actionable diagnostics rather than silent failures.
**Action:** Enhance fatal hardware connection errors by automatically scanning and logging available devices (e.g. `serial.tools.list_ports.comports()`) to reduce debugging friction for developers and operators.
