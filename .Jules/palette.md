## 2024-05-24 - Headless UI is Error Logs
**Learning:** For headless hardware applications, the primary UX and accessibility surface is often the CLI error messages and application logs rather than a visual UI.
**Action:** When an operation fails (like a serial connection), don't just log the error. Provide actionable context, such as listing all available alternatives (e.g., available serial ports), so the user can immediately fix their configuration without needing extra tools.
