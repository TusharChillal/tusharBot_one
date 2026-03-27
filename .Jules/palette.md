## 2026-03-27 - [CLI Actionability for Hardware Connections]
**Learning:** Hardware applications acting headlessly rely on CLI logs as their primary UX surface. Generic error messages during initialization (like 'Serial connection failed') are effectively accessibility blockers for operators trying to debug hardware connections.
**Action:** When handling expected initialization errors (e.g., serial connection failures), always print contextual system information (such as available ports) alongside the error log to ensure CLI error messages remain actionable for operators.
