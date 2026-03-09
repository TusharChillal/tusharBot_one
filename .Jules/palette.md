## 2024-05-18 - Headless Error Messages
**Learning:** For headless hardware applications, actionable CLI error messages are the primary UX surface instead of a visual UI.
**Action:** When catching connection errors (like serial or I2C failures), proactively fetch and log available hardware interfaces to help users debug without needing to switch contexts to run separate diagnostic commands.
