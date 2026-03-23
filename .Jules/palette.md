## 2024-05-01 - Actionable CLI Error Messages in Headless Hardware Apps
**Learning:** Headless hardware applications lack visual UI, so operator UX relies on CLI error messages and logs. Providing context (like available serial ports) during connection failures makes these errors immediately actionable.
**Action:** When handling expected initialization errors (e.g., serial connection), print contextual system information alongside the error log.
