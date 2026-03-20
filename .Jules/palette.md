## 2024-05-24 - Headless CLI Actionability
**Learning:** Headless applications require clear, actionable error logs since there's no UI. When hardware connections fail (e.g. serial ports), simply logging "connection failed" is insufficient; the user needs context on what *is* available.
**Action:** Always capture and log available system resources (like listing `serial.tools.list_ports.comports()`) alongside the expected initialization errors to guide the operator toward the correct configuration.
