## 2025-05-15 - [Better Error Context for CLI]
**Learning:** Listing available serial ports when a connection fails transforms a frustrating error into an actionable hint. This is a huge UX win for hardware-related tools.
**Action:** When catching errors, always check if there's context (like available resources) that can be listed to help the user debug.
