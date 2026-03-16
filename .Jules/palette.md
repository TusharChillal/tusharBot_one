# Palette's UX & Accessibility Journal

## 2025-02-17 - Actionable Hardware Errors
**Learning:** In headless or robotics applications, generic connection errors (e.g., "Serial connection failed") create a frustrating debugging experience. Since there is no visual UI, the CLI and logs become the primary UX surface. Providing actionable information directly in the error output, such as a list of available devices, significantly improves usability and reduces troubleshooting time.
**Action:** When handling connection failures to hardware components, always enumerate and log available devices (like serial ports) to guide the user towards a quick resolution, rather than just printing the exception.
