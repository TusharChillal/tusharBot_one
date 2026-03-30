## 2024-05-24 - Headless Hardware Application Error Logging
**Learning:** In a headless hardware application, operators rely on CLI logs instead of visual UIs. Expected initialization errors, like serial connection failures, must provide contextual system information to remain actionable.
**Action:** When handling connection failures (e.g., serial connection errors), always output context like the list of available ports to the error log, allowing operators to diagnose configuration or hardware issues rapidly.
