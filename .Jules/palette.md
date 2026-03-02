## 2024-05-18 - CLI Error Messages as UX
**Learning:** In headless hardware applications, error logs are the primary user interface. A generic "connection failed" stack trace forces users to leave the app context to debug (e.g., running `dmesg` or `ls /dev/tty*` in terminal).
**Action:** Always intercept hardware connection errors to automatically run diagnostics (like listing available ports) and present actionable next steps directly in the log output. This turns a frustrating failure state into a helpful onboarding moment.
