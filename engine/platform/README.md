# engine/platform

Window, Vulkan device and swapchain via SDL3, file paths, high-resolution
timer. Empty until M2.

This is the only module allowed to read the wall clock (`<chrono>`,
`<ctime>`); `tools/lint/check_sim_rules.py` enforces that everywhere else.
