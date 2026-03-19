## 2024-05-18 - Actionable CLI Error Messages
**Learning:** For headless hardware applications lacking a visual UI, logging a stack trace on connection failures creates a poor experience. Developers and operators often need actionable context to debug quickly without trial and error.
**Action:** Always intercept expected initialization errors (e.g., serial connection failures) and print contextual system information (like available ports) alongside the error to transform dead-ends into guided troubleshooting steps.
