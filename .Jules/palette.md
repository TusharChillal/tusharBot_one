## 2026-04-02 - Headless CLI UX for Hardware Errors
**Learning:** In headless robotics applications, initialization errors (like serial connection failures) are poor UX if they just fail without context. Providing actionable system state (e.g., listing available ports) transforms an opaque error into a troubleshooting step.
**Action:** When handling expected initialization errors in headless nodes, always print relevant contextual system information alongside the error log.
