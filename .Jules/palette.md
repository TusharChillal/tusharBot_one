# Palette's UX and Accessibility Journal

## 2024-05-18 - Hardware CLI UX Error Handling
**Learning:** For headless hardware applications like robotics where there's no visual UI, the primary UX surface is the CLI error logs. When hardware connections fail (e.g. serial ports), providing actionable alternatives (like listing available ports) directly in the error message significantly improves accessibility and developer experience.
**Action:** When catching hardware connection exceptions, always attempt to programmatically query and display available hardware resources instead of just logging the raw error.
