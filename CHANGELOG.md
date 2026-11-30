# DavCast Changelog

## Performance
- Idle loop skipping
- Faster matrix math (FTRV/FIPR)
- Faster memory access in the dynamic recompiler
- Faster graphics data transfer (TA store queues)
- Cycle counter kept in a register
- Sound emulation on its own thread
- CHD hunk cache with background read-ahead

## Display
- Vulkan rotation for portrait panels, no extra pass
- Vulkan is the default renderer, with OpenGL fallback
- Texture filtering defaults to the game's own setting
- 16x anisotropic filtering by default

## Settings
- New toggles: Idle Loop Skip, Fast Matrix Math (Advanced)
- On-screen Speed, CPU and GPU counters (Video)
- Defaults:
  - SH4 clock 150 MHz
  - Auto frame skip Maximum
  - VSync off
  - Shadows and fog on
  - One shared VMU, rumble pack in slot 2
  - DCNet off
  - ALSA audio

## Controls
- B works as Back in menus
- Fixed triggers on gamepads whose triggers are buttons

## Changes
- RetroAchievements hidden
- Config and mappings in /home/ark/.config/davcast/
- Data in /home/ark/.local/share/davcast/

## Notes
- If a game's video plays slowly, lower the SH4 clock for that game
