## 2024-03-22 - Actionable CLI Error Messages
**Learning:** The primary UX/accessibility surface for headless hardware applications relies on actionable CLI error messages and application logs. When expected initialization errors occur (e.g., serial connection failures), the error message alone is often insufficient.
**Action:** Always print contextual system information (such as available ports) alongside the error log to ensure CLI error messages remain actionable for operators.
