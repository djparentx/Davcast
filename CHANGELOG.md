# DavCast Changelog

## Performance
- Idle loop skipping
- Faster matrix math (FTRV/FIPR)
- Faster memory access in the dynamic recompiler
- Faster graphics data transfer (TA store queues)
- Cycle counter kept in a register
- Sound emulation on its own thread
- CHD hunk cache with background read-ahead
- Vulkan: depth is written by the vertex shader instead of per pixel, so the GPU's early depth/stencil tests work (not used for Naomi 2 or native depth interpolation)
- 2K2 World Series Baseball: about 35% → about 57% speed (21 → about 34.5 fps); GPU wait now about zero

## Speed (All games)
- On-chip RAM (1C000000–1FFFFFFF) is memfd-backed and mapped into the fast memory area on fault
  - Handles OIX 0 and 1
  - Unmapped on CCR ORA/OIX change, on reset and on deserialize
- MMU direct window used for self-modifying-code (temp) blocks
  - `memMmuDirect = (optimise || block->temp_block) && mmuDirect()`
  - `mmuDirectFault` falls back to `bm_GetStaleBlock`
- Operand cache address array stores (F4000000–F4FFFFFF) handled directly in `mmuDirectWrite<u32>`
- Inline `shop_sync_fpscr` (check mask 0x00240003), no call on the common path
- Store queue MMU memo cut from a larger table to 8 entries (`mmuSqMemo[vpn & 7]`)
- Dynarec changes in `core/rec-ARM64/rec_arm64.cpp`
  - `rewrite()` maps on-chip RAM pages on non-MMU faults and retries

## Speed (WinCE / Full MMU games)
- Direct MMU: one address window per guest ASID; main RAM pages mapped straight into it
- Direct loads: one-instruction guest loads through the window; faults map the page or fall back to the slow path
- Direct stores: same for stores, with store-queue writes handled directly
- Code protection in the windows: code pages read-only; a store to one discards its blocks and makes it writable
- Window pages that still map to the same RAM page are kept on a TLB flush
- 8-byte FP loads/stores as one instruction pair
- Fast pref (store queue flush) under the MMU
- Fewer register write-backs around memory accesses
- Instruction translation memo and inline dispatch fast path
- Faster block-entry checks (pc and FPU) under the MMU
- Block linking under the MMU; links stay valid across TLB changes (two link tags per exit)
- Linked blocks skip the target's pc check
- Big blocks: a forward bra/bsr in the same 4K page continues the block
- Short block exits: linked MMU blocks branch directly when the ASID matches
- Block link offset for MMU blocks
- Cycle counter kept in a register under the MMU too
- Self-modifying code cache: compiled variants are reused
- WinCE idle loop skipping

## Display
- Vulkan rotation for portrait panels, no extra pass
- Vulkan is the default renderer, with OpenGL fallback
- Texture filtering defaults to the game's own setting
- 16x anisotropic filtering by default

## Graphics (two-volume shadows)
- Shadows fixed in games that use two-volume shadowed polygons (e.g. 2K2 World Series Baseball): no more solid black shadows
- Vulkan: the second volume of a shadowed opaque/punch-through polygon is drawn inside the shadow (modifier volume) pass
- Vulkan: second-volume redraw is batched; polygons whose second volume matches the first are skipped
- Vulkan: second volume is shaded only on shadowed, visible pixels (mark pass, then colour pass with early depth/stencil tests)
- OpenGL: same second-volume shadow fix
- Vulkan: 2D overlays and HUD elements no longer disappear (e.g. the Spirit of Speed accelerator needle)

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
- Savestate load crash: old blocks no longer relinked over the new main loop

## Discs
- .m3u playlists: open multi-disc games, with Eject / Insert Disc N in the in-game menu
- Savestates remember the current .m3u disc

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
