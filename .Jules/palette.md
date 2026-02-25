## 2024-10-25 - Visualizing the Invisible
**Learning:** Users running computer vision nodes often feel "blind" without visual feedback. Providing a debug image stream (even at low framerate) dramatically improves trust and simplifies troubleshooting.
**Action:** Automatically check if CV nodes expose a `/debug_image` topic and consider adding one for any perception-based node.
