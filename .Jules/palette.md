
## 2025-01-28 - Actionable Error Logging in Headless Interfaces
**Learning:** Headless applications often fail silently or with generic errors (like "Connection failed") which leaves the operator guessing if the device is plugged in or just mapped to a different port (e.g., `/dev/ttyUSB0` instead of `/dev/ttyACM0`). Printing contextual system state directly in the error output serves as a crucial "CLI UX" pattern, making errors self-resolving for users who lack a visual UI.
**Action:** When handling expected initialization failures (like hardware connections), always fetch and print relevant system context (e.g., available ports, connected devices) alongside the error log rather than just printing the exception.
