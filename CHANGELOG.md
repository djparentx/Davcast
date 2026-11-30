# DavCast Changelog

## Performance
- Idle loop skipping
- Faster matrix math (FTRV/FIPR)
- Faster memory access in the dynamic recompiler
- Faster graphics data transfer (TA store queues)
- Cycle counter kept in a register
- Sound emulation on its own thread
- CHD hunk cache with background read-ahead

## Speed (WinCE / Full MMU games)
- Direct MMU: one address window per guest ASID; main RAM pages mapped straight into it
- Direct loads: one-instruction guest loads through the window; faults map the page or fall back to the slow path
- Direct stores: same for stores, with store-queue writes handled directly
- Code protection in the windows: code pages read-only; a store to one discards its blocks and makes it writable
- Big blocks: a forward bra/bsr in the same 4K page continues the block (DAVCAST_BIG_BLOCKS=0 to disable)
- Short block exits: linked MMU blocks branch directly when the ASID matches (DAVCAST_SHORT_EXITS=0 to disable)
- Block link offset for MMU blocks
- Cycle counter kept in a register under the MMU too (DAVCAST_CC_REG=0 to disable)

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

## Fixes
- Savestate load crash: old blocks no longer relinked over the new main loop
- Urban Chaos scene-load hang: stale window pages after TLB updates
- Urban Chaos stutter: TLB rewrites with the same mapping no longer unmap pages
- DOA2 2 fps with big blocks: blocks only follow a bra on write-protected pages

## Controls
- B works as Back in menus
- Fixed triggers on gamepads whose triggers are buttons

## Changes
- RetroAchievements hidden
- Config and mappings in /home/ark/.config/davcast/
- Data in /home/ark/.local/share/davcast/
- davcast.log now written to /opt/davcast/davcast.log (falls back to $HOME)

## Notes
- If a game's video plays slowly, lower the SH4 clock for that game
