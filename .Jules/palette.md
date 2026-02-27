# Palette's UX Journal

This journal tracks critical UX and accessibility learnings for the TusharBot One project.

## 2024-05-20 - Error Message Helpfulness
**Learning:** When hardware connections fail (like Serial ports), users often don't know what devices are actually available. Listing available options in the error message transforms a "dead end" error into a "diagnostic" tool.
**Action:** For all hardware connection failures, always enumerate available devices/ports in the error log to help the user debug immediately without needing external tools.
