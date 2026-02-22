## 2026-02-22 - Parameterizing Hardware Interfaces
**Learning:** Hardcoded hardware paths (like `/dev/ttyACM0`) are a major DX pain point. Users often have different configurations. Failing silently or with a generic error when hardware is missing is frustrating.
**Action:** Always parameterize hardware connections. On failure, list *available* options to guide the user (e.g., "Connection failed. Available ports: ..."). This transforms a "broken" error into a helpful diagnostic tool.
