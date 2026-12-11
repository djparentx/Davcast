/*
	This file is part of DavCast, based on Flycast.

    DavCast is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 2 of the License, or
    (at your option) any later version.

    DavCast is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with DavCast.  If not, see <https://www.gnu.org/licenses/>.
*/
#pragma once
#include "types.h"

struct RuntimeBlockInfo;
struct Sh4Context;

// Wait loop skipping.
// Detects the head of the Katana SDK style "wait with timeout" loop:
//     *counter -= 1;  if (*status == reg) exit;  if (*counter == 0) exit;  call something; loop
// Once a whole pass of the loop has been measured in the current timeslice, and the next pass
// starts from the same register and memory state, the remaining passes that fit in the
// timeslice are skipped: the counter is decremented and the cycles consumed as if they had run.
// Disabled by the Dynarec.IdleSkip option or DAVCAST_IDLESKIP=0.
namespace idleskip
{

struct IdleLoop
{
	u32 vaddr;
	u32 baseReg;		// sh4 register holding the pointer to the loop variables
	u32 counterOff;		// offset of the pointer to the counter
	u32 statusOff;		// offset of the pointer to the status
	u32 deadMask;		// registers written before being read by the loop head
	u8 liveRegs[16];	// the other registers: they must not change between passes
	u32 liveCount;
	// state of the previous pass
	bool valid;
	int cycles;
	int schedNext;		// changes at each timeslice end and when an event is scheduled
	int passCycles;		// length of one loop pass, 0 if not measured yet
	u32 counterPtr;
	u32 statusPtr;
	u32 counter;
	u32 status;
	u32 regs[16];
	u32 pr;
};

// Polling loop: one block branching to itself, or two blocks branching to each other, that only read memory,
// compute and branch (no memory writes). When the loop head sees exactly the same registers and memory values as
// on its previous visit, nothing can change until an interrupt: the time up to the next scheduler event is skipped.
// Disabled by the Dynarec.IdleSkip option or DAVCAST_POLLSKIP=0.
struct PollRead
{
	bool imm;		// address is addr + off, else r[reg] + off
	u8 reg;
	u8 size;
	u32 addr;
	u32 off;
};

struct PollLoop
{
	u32 head;
	u32 partner;		// == head for a one-block loop
	bool enabled;
	u32 readCount;
	PollRead reads[16];
	// head state on the previous visit
	bool valid;
	u32 regs[16];
	u32 T;
	u32 values[16];
};

// Spin loop (DAVCAST_SPINSKIP=1, off by default): a block that branches back to itself or to a block at most 1 KB
// before it is a loop back-edge. When the back-edge block is entered twice within SPIN_MAX_PASS cycles with exactly
// the same sh4 registers, the loop is spinning: the time up to the next scheduler event is skipped, as checkWince()
// does. The loop keeps running afterwards: only time is skipped, no guest state is changed. Works with and without
// the mmu, for loops that cross calls (the WinCE DirectDraw flip status poll). A back-edge that never repeats its
// state in SPIN_DISABLE_CHECKS visits is disabled.
// TEMPORARY test switches:
//   DAVCAST_SPINONLY=addr,...	only these back-edges (hex sh4 addresses)
//   DAVCAST_SPINDENY=addr,...	never these back-edges
//   DAVCAST_SPINPASS=N		longest pass in sh4 cycles (default 8192)
//   DAVCAST_SPINREPS=N		repeated passes in a row needed before skipping (default 1)
//   DAVCAST_SPINCAP=N		skip at most N sh4 cycles at a time (default 0: up to the next scheduler event)
//   DAVCAST_SPINSTACK=N		also compare N bytes at r15 (max 256, default 0): loops counting on the stack aren't waits
//   DAVCAST_SPINMINHIT=N		after 1024 visits, disable a loop whose repeats are under N% of its visits (default 0: off)
static constexpr u32 SPIN_STACK_WORDS = 64;
struct SpinState
{
	u32 r[16];
	float fr[16];
	u32 pr, gbr, fpul, macl, mach, sr, fpscr;
	u32 stk[SPIN_STACK_WORDS];	// keep last: the registers are compared up to here
};

struct SpinLoop
{
	u32 enabled;		// read by the generated code: keep first
	u32 vaddr;
	u32 checks;
	u32 hits;
	u32 visits;			// all visits (DAVCAST_SPINMINHIT)
	bool valid;
	u32 streak;			// consecutive repeated passes (DAVCAST_SPINREPS)
	u64 time;			// sh4 cycle time of the previous visit
	SpinState state;
	// TEMPORARY diagnostics, per /opt/davcast/davcast_spin.log interval
	u32 iVisits;
	u32 iHits;
	u32 iSkips;
	u32 iStkRej;		// same registers, different stack (DAVCAST_SPINSTACK)
	u64 iSkipped;		// cycles skipped
	u64 iPass;			// sum of the pass lengths of the repeats, in cycles
};

#ifndef LIBRETRO
// Called by the dynarec before compiling a block. Returns the descriptor to pass to check() if the block is a wait loop head.
IdleLoop *match(const RuntimeBlockInfo *block);
// Called by the generated code at the start of a matched block, after the block cycles have been subtracted
void check(IdleLoop *loop, Sh4Context *ctx);

// WinCE kernel idle loop. When the scheduler finds no thread to run, it calls OEMIdle with interrupts blocked,
// then enables them and looks again:
//     ldc r1,sr (SR.BL=1)   mov.b @r9,r0   tst r0,r0   bf resched   jsr @r8 (OEMIdle)   nop   bra loop
// The Dreamcast OEMIdle is empty (rts; nop), so the CPU spins until an interrupt. Nothing but the time changes
// until then: the time up to the next scheduler event is skipped.
bool matchWince(const RuntimeBlockInfo *block);
// Called by the generated code at the start of the "jsr @r8 (OEMIdle)" block
void checkWince(Sh4Context *ctx);
// Called by the dynarec before compiling each block (no mmu). Returns the descriptor to pass to checkPoll() if
// the block is the head of a polling loop.
PollLoop *matchPoll(const RuntimeBlockInfo *block);
// Called by the generated code at the start of the loop head, after the block cycles have been subtracted
void checkPoll(PollLoop *loop, Sh4Context *ctx);
// Called by the dynarec before compiling each block (with and without mmu). Returns the descriptor to pass to
// checkSpin() if the block is an enabled loop back-edge and DAVCAST_SPINSKIP=1.
SpinLoop *matchSpin(const RuntimeBlockInfo *block);
// Called by the generated code at the start of the back-edge block, after the block cycles have been subtracted,
// only while loop->enabled != 0
void checkSpin(SpinLoop *loop, Sh4Context *ctx);
#else
inline IdleLoop *match(const RuntimeBlockInfo *) { return nullptr; }
inline void check(IdleLoop *, Sh4Context *) {}
inline bool matchWince(const RuntimeBlockInfo *) { return false; }
inline void checkWince(Sh4Context *) {}
inline PollLoop *matchPoll(const RuntimeBlockInfo *) { return nullptr; }
inline void checkPoll(PollLoop *, Sh4Context *) {}
inline SpinLoop *matchSpin(const RuntimeBlockInfo *) { return nullptr; }
inline void checkSpin(SpinLoop *, Sh4Context *) {}
#endif

}
