# DavCast

<img src="shell/linux/flycast.png" alt="DavCast logo" width="150"/>

**DavCast** is a Sega Dreamcast, Naomi, Naomi 2 and Atomiswave emulator for RK3326 handhelds (R36S and similar) running DavOS.

Current version: **1.0.0**

## Fork notice

DavCast is a distinct, modified fork of [Flycast](https://github.com/flyinghead/flycast), based on Flycast 2.7. It is not affiliated with or endorsed by the Flycast project.

Modified by djparentx, November–December 2026. All changes from Flycast are listed below and in [CHANGELOG.md](CHANGELOG.md).

## License

DavCast is licensed under the GNU General Public License v2.0, the same license as Flycast. See [LICENSE](LICENSE).

Flycast is derived from [reicast](https://github.com/skmp/reicast-emulator). Credit for the original emulator goes to the Flycast and reicast authors.

## Build from source (Linux)

### Dependencies

- **C/C++ compiler toolchain** (e.g. `gcc`/`g++`)
- **CMake**
- **make**
- **libcurl** (development headers)
- **libudev** (development headers)
- **SDL2** (development headers)
- **Graphics API**: Vulkan, OpenGL ES

### Build a release tag

DavCast includes a profile-guided optimization (PGO) profile in `pgo/davcast-pgo.tar.gz`. It was recorded on an RK3326 handheld. The compiler reads it during the build; the built binary does not need it. It only works with gcc 14 (Debian Trixie) on aarch64 with the flags below; other compilers or versions ignore it with a warning.

```
$ git clone --recursive --branch v1.0.0 https://github.com/djparentx/Davcast.git
$ cd Davcast
$ mkdir pgo-data && tar -xzf pgo/davcast-pgo.tar.gz -C pgo-data
$ mkdir build && cd build
$ FLAGS="-Ofast -march=armv8-a+crc -mtune=cortex-a35 -ftree-vectorize -funsafe-math-optimizations -DNDEBUG -fprofile-use=$PWD/../pgo-data -fprofile-prefix-path=$PWD -fprofile-partial-training -fprofile-correction -Wno-error=coverage-mismatch"
$ cmake .. -DCMAKE_BUILD_TYPE=Release -DUSE_GLES=ON -DUSE_VULKAN=ON -DCMAKE_C_FLAGS="$FLAGS" -DCMAKE_CXX_FLAGS="$FLAGS"
$ make
```

To build without PGO, skip the `tar` step and leave out the `-fprofile-*` and `-Wno-error=coverage-mismatch` flags.

To use the tag in a build file or workflow, clone with `--branch v1.0.0` instead of `main`.

## Changes in 1.0.0

### Performance
- Idle loop skipping
- Faster matrix math (FTRV/FIPR)
- Faster memory access in the dynamic recompiler
- Faster graphics data transfer (TA store queues)
- Cycle counter kept in a register
- Sound emulation on its own thread
- CHD hunk cache with background read-ahead
- Vulkan: depth is written by the vertex shader instead of per pixel, so the GPU's early depth/stencil tests work (not used for Naomi 2 or native depth interpolation)

### Speed (All games)
- On-chip RAM mapped straight into fast memory, no slow path per access
- FPSCR sync inlined, no function call on the common path
- Smaller store queue address memo (8 entries)
- Compiled blocks start on a 32-byte boundary
- Profile-guided optimization (PGO)
- Double precision FPU ops compiled inline, no interpreter call

### Speed (WinCE / Full MMU games)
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
- Self-modifying code blocks use the direct MMU window
- Operand cache address array stores handled directly

### Per-game fixes
- Sega Rally 2 (USA): runs at 30 fps (built-in cheat)

### Display
- Vulkan rotation for portrait panels, no extra pass
- Vulkan is the default renderer, with OpenGL fallback
- Texture filtering defaults to the game's own setting
- 8x anisotropic filtering by default

### Graphics (two-volume shadows)
- Shadows fixed in games that use two-volume shadowed polygons (e.g. 2K2 World Series Baseball): no more solid black shadows
- Vulkan: the second volume of a shadowed opaque/punch-through polygon is drawn inside the shadow (modifier volume) pass
- Vulkan: second-volume redraw is batched; polygons whose second volume matches the first are skipped
- Vulkan: second volume is shaded only on shadowed, visible pixels (mark pass, then colour pass with early depth/stencil tests)
- OpenGL: same second-volume shadow fix
- Vulkan: 2D overlays and HUD elements no longer disappear (e.g. the Spirit of Speed accelerator needle)

### Settings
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

### Fixes
- Savestate load crash: old blocks no longer relinked over the new main loop
- Urban Chaos scene-load hang: stale window pages after TLB updates
- Urban Chaos stutter: TLB rewrites with the same mapping no longer unmap pages
- DOA2 2 fps with big blocks: blocks only follow a bra on write-protected pages

### Discs
- .m3u playlists: open multi-disc games, with Eject / Insert Disc N in the in-game menu
- Savestates remember the current .m3u disc

### Controls
- B works as Back in menus
- Fixed triggers on gamepads whose triggers are buttons

### BIOS
- BIOS files go in /rom/bios/dc/ or /roms2/bios/dc/

### Changes
- RetroAchievements hidden
- Config and mappings in /home/ark/.config/davcast/
- Data in /home/ark/.local/share/davcast/
- Game state files in /$directory/dreamcast/davcast/
- davcast.log now written to /opt/davcast/davcast.log (falls back to $HOME)
