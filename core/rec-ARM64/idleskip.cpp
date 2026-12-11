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
#ifndef LIBRETRO
#include "idleskip.h"
#include "hw/sh4/dyna/blockmanager.h"
#include "hw/sh4/dyna/shil.h"
#include "hw/sh4/sh4_if.h"
#include "hw/mem/addrspace.h"
#include "hw/sh4/sh4_mem.h"
#include "hw/sh4/sh4_sched.h"
#include "hw/sh4/modules/mmu.h"
#include "cfg/option.h"
#include <cstring>
#include "ui/perf_counters.h"
#include <cstdlib>
#include <unordered_map>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <vector>

namespace idleskip
{
// A loop pass costing more than this is not a wait loop
constexpr int MaxPassCycles = 400;

static std::unordered_map<u32, IdleLoop> loops;

static bool enabled()
{
	static const bool value = [] {
		const char *env = getenv("DAVCAST_IDLESKIP");
		return env == nullptr || env[0] != '0';
	}();
	return value;
}

static bool isGpr(const shil_param& p) {
	return p.is_r32i() && p._reg >= reg_r0 && p._reg <= reg_r15;
}

static bool same(const shil_param& a, const shil_param& b) {
	return a.is_r32i() && b.is_r32i() && a._reg == b._reg && a.version[0] == b.version[0];
}

// sh4 main RAM, any mirror or privileged area
static bool isRam(u32 addr) {
	return (addr & 0x1C000000) == 0x0C000000;
}

// direct main RAM read, addr must pass isRam()
static u32 ramRead32(u32 addr)
{
	u32 v;
	memcpy(&v, &mem_b[addr & RAM_MASK], sizeof(v));
	return v;
}

// readm dst <- base [+ imm]: returns the offset, or -1
static int loadOffset(const shil_opcode& op, const shil_param& base)
{
	if (op.op != shop_readm || op.size != 4 || !same(op.rs1, base) || !op.rd.is_r32i())
		return -1;
	if (op.rs3.is_null())
		return 0;
	if (op.rs3.is_imm() && op.rs3._imm <= 60 && (op.rs3._imm & 3) == 0)
		return (int)op.rs3._imm;
	return -1;
}

// The block that continues the loop:
//     mov.l @(off,Rb),Rp    (or mov.l @Rb,Rp)
//     mov.l @Rp,Rv
//     tst Rv,Rv
//     bt/bf
static bool isCounterTest(u32 addr, u32 baseReg, u32 counterOff)
{
	if (addr == 0xFFFFFFFF || !isRam(addr))
		return false;
	const u16 op0 = addrspace::read16(addr);
	const u16 op1 = addrspace::read16(addr + 2);
	const u16 op2 = addrspace::read16(addr + 4);
	const u16 op3 = addrspace::read16(addr + 6);
	u32 rp;
	if (counterOff == 0 && (op0 & 0xF00F) == 0x6002 && ((op0 >> 4) & 0xF) == baseReg)
		rp = (op0 >> 8) & 0xF;
	else if ((op0 & 0xF000) == 0x5000 && ((op0 >> 4) & 0xF) == baseReg && (op0 & 0xF) * 4 == counterOff)
		rp = (op0 >> 8) & 0xF;
	else
		return false;
	if ((op1 & 0xF00F) != 0x6002 || ((op1 >> 4) & 0xF) != rp)
		return false;
	const u32 rv = (op1 >> 8) & 0xF;
	if ((op2 & 0xF00F) != 0x2008 || ((op2 >> 4) & 0xF) != rv || ((op2 >> 8) & 0xF) != rv)
		return false;
	return (op3 & 0xF900) == 0x8900;	// bt, bf, bt/s, bf/s
}

IdleLoop *match(const RuntimeBlockInfo *block)
{
	if (!config::DynarecIdleSkip || !enabled() || (block->BlockType >> 3) != BET_CLS_COND || block->oplist.size() != 7 || !isRam(block->vaddr))
		return nullptr;
	const std::vector<shil_opcode>& ops = block->oplist;
	// readm P1 <- Rb [+ oc]
	const shil_param& base = ops[0].rs1;
	if (!isGpr(base) || base.version[0] != 0)
		return nullptr;
	const int counterOff = loadOffset(ops[0], base);
	if (counterOff < 0)
		return nullptr;
	const shil_param& p1 = ops[0].rd;
	// readm V <- P1
	if (loadOffset(ops[1], p1) != 0)
		return nullptr;
	const shil_param& v = ops[1].rd;
	// add V2 <- V, -1
	if (ops[2].op != shop_add || !same(ops[2].rs1, v) || !ops[2].rs2.is_imm() || ops[2].rs2._imm != 0xFFFFFFFF || !ops[2].rd.is_r32i())
		return nullptr;
	const shil_param& v2 = ops[2].rd;
	// writem P1, V2
	if (ops[3].op != shop_writem || ops[3].size != 4 || !same(ops[3].rs1, p1) || !same(ops[3].rs2, v2) || !ops[3].rs3.is_null())
		return nullptr;
	// readm P2 <- Rb [+ os]
	const int statusOff = loadOffset(ops[4], base);
	if (statusOff < 0 || statusOff == counterOff)
		return nullptr;
	const shil_param& p2 = ops[4].rd;
	// readm S <- P2
	if (loadOffset(ops[5], p2) != 0)
		return nullptr;
	const shil_param& s = ops[5].rd;
	// seteq T <- S, Rx
	const shil_opcode& cmp = ops[6];
	if (cmp.op != shop_seteq || !cmp.rd.is_r32i() || cmp.rd._reg != reg_sr_T)
		return nullptr;
	const shil_param& rx = same(cmp.rs1, s) ? cmp.rs2 : same(cmp.rs2, s) ? cmp.rs1 : shil_param();
	if (!isGpr(rx) || rx.version[0] != 0)
		return nullptr;
	// the other path must test the counter
	const u32 baseReg = base._reg - reg_r0;
	if (!isCounterTest(block->NextBlock, baseReg, counterOff) && !isCounterTest(block->BranchBlock, baseReg, counterOff))
		return nullptr;

	// registers written before being read: their value at the loop head doesn't matter
	u32 readMask = 0, deadMask = 0;
	for (const shil_opcode& op : ops)
	{
		for (const shil_param *p : { &op.rs1, &op.rs2, &op.rs3 })
			if (isGpr(*p) && !(deadMask & (1 << (p->_reg - reg_r0))))
				readMask |= 1 << (p->_reg - reg_r0);
		for (const shil_param *p : { &op.rd, &op.rd2 })
			if (isGpr(*p) && !(readMask & (1 << (p->_reg - reg_r0))))
				deadMask |= 1 << (p->_reg - reg_r0);
	}

	IdleLoop& loop = loops[block->vaddr];
	loop = IdleLoop();
	loop.vaddr = block->vaddr;
	loop.baseReg = baseReg;
	loop.counterOff = counterOff;
	loop.statusOff = statusOff;
	loop.deadMask = deadMask;
	loop.liveCount = 0;
	for (u32 i = 0; i < 16; i++)
		if (!(deadMask & (1 << i)))
			loop.liveRegs[loop.liveCount++] = i;
	loop.valid = false;
	return &loop;
}

void check(IdleLoop *loop, Sh4Context *ctx)
{
	const u32 base = ctx->r[loop->baseReg];
	const u32 counterAddr = base + loop->counterOff;
	const u32 statusAddr = base + loop->statusOff;
	if (!isRam(counterAddr) || !isRam(statusAddr) || !ctx->CpuRunning)
	{
		loop->valid = false;
		return;
	}
	const u32 counterPtr = ramRead32(counterAddr);
	const u32 statusPtr = ramRead32(statusAddr);
	if (!isRam(counterPtr) || !isRam(statusPtr))
	{
		loop->valid = false;
		return;
	}
	u32 counter = ramRead32(counterPtr);
	const u32 status = ramRead32(statusPtr);
	int cycles = ctx->cycle_counter;

	// Same loop, one pass later, nothing changed but the counter?
	bool samePass = loop->valid
			&& counterPtr == loop->counterPtr && statusPtr == loop->statusPtr
			&& status == loop->status && counter == loop->counter - 1
			&& ctx->pr == loop->pr;
	for (u32 i = 0; samePass && i < loop->liveCount; i++)
		if (ctx->r[loop->liveRegs[i]] != loop->regs[loop->liveRegs[i]])
			samePass = false;

	if (!samePass)
		loop->passCycles = 0;
	else if (ctx->sh4_sched_next == loop->schedNext && cycles < loop->cycles)
	{
		// whole pass inside one timeslice: measure it
		const int measured = loop->cycles - cycles;
		loop->passCycles = measured <= MaxPassCycles ? measured : 0;
	}
	// else: a timeslice ended during the pass. Keep the length measured earlier.

	const int passCycles = loop->passCycles;
	if (passCycles > 0 && counter > 1)
	{
		// Timeslice ends that can be skipped too: those before the next scheduler event,
		// when no interrupt is pending. They only do sh4_sched_next -= SH4_TIMESLICE (see UpdateSystem_INTC).
		const int slices = ctx->interrupt_pend == 0 && ctx->sh4_sched_next > 0 ? ctx->sh4_sched_next / SH4_TIMESLICE : 0;
		const s64 available = (s64)cycles + (s64)slices * SH4_TIMESLICE;
		if (available > 0)
		{
			// passes that fit, leaving at least one for the counter to reach 0 normally
			u64 n = (u64)available / (u64)passCycles;
			if (n > counter - 1)
				n = counter - 1;
			if (n > 0)
			{
				const s64 skipped = (s64)n * passCycles;
				// timeslice ends crossed, and the cycles left in the timeslice we land in
				const s64 crossed = skipped <= cycles ? 0 : (skipped - cycles + SH4_TIMESLICE - 1) / SH4_TIMESLICE;
				counter -= (u32)n;
				addrspace::write32(counterPtr, counter);
				cycles = (int)(cycles + crossed * SH4_TIMESLICE - skipped);
				ctx->cycle_counter = cycles;
				ctx->sh4_sched_next -= (int)(crossed * SH4_TIMESLICE);
				perf::addIdleSkip((u32)skipped);
			}
		}
	}
	loop->valid = true;
	loop->cycles = cycles;
	loop->schedNext = ctx->sh4_sched_next;
	loop->counterPtr = counterPtr;
	loop->statusPtr = statusPtr;
	loop->counter = counter;
	loop->status = status;
	for (u32 i = 0; i < loop->liveCount; i++)
		loop->regs[loop->liveRegs[i]] = ctx->r[loop->liveRegs[i]];
	loop->pr = ctx->pr;
}

static u16 ramRead16(u32 addr)
{
	u16 v;
	memcpy(&v, &mem_b[addr & RAM_MASK], sizeof(v));
	return v;
}

bool matchWince(const RuntimeBlockInfo *block)
{
	const u32 pc = block->vaddr;
	// kernel code in P1, main RAM
	if (!config::DynarecIdleSkip || (pc >> 29) != 4 || !isRam(pc) || !isRam(pc - 8) || !isRam(pc + 4))
		return false;
	return ramRead16(pc - 8) == 0x410e				// ldc r1,sr
			&& ramRead16(pc - 6) == 0x6090			// mov.b @r9,r0
			&& ramRead16(pc - 4) == 0x2008			// tst r0,r0
			&& (ramRead16(pc - 2) & 0xff00) == 0x8b00	// bf resched
			&& ramRead16(pc) == 0x480b				// jsr @r8
			&& ramRead16(pc + 2) == 0x0009			// nop
			&& (ramRead16(pc + 4) & 0xf000) == 0xa000;	// bra loop
}

void checkWince(Sh4Context *ctx)
{
	perf::onWinceIdle(perf::WiCall);
	if (!ctx->CpuRunning) {
		perf::onWinceIdle(perf::WiRun);
		return;
	}
	if (ctx->interrupt_pend != 0) {
		perf::onWinceIdle(perf::WiInt);
		return;
	}
	if (ctx->sh4_sched_next <= 0) {
		perf::onWinceIdle(perf::WiSched);
		return;
	}
	// interrupts blocked (the scheduler loop enables them before looking for a thread again)
	if ((ctx->sr.getFull() & 0x10000000) == 0) {
		perf::onWinceIdle(perf::WiBl);
		return;
	}
	// OEMIdle must be empty: rts; nop
	const u32 idle = ctx->r[8];
	if ((idle >> 29) != 4 || !isRam(idle) || ramRead16(idle) != 0x000b || ramRead16(idle + 2) != 0x0009) {
		perf::onWinceIdle(perf::WiOem);
		return;
	}
	// reschedule flag still clear
	const u32 flag = ctx->r[9];
	if (!isRam(flag) || mem_b[flag & RAM_MASK] != 0) {
		perf::onWinceIdle(perf::WiFlag);
		return;
	}
	// Skip the rest of this timeslice and the whole ones before the next scheduler event,
	// as if the loop had spun. They only do sh4_sched_next -= SH4_TIMESLICE (see UpdateSystem_INTC).
	const int cycles = ctx->cycle_counter > 0 ? ctx->cycle_counter : 0;
	const int slices = ctx->sh4_sched_next / SH4_TIMESLICE;
	const s64 skipped = (s64)cycles + (s64)slices * SH4_TIMESLICE;
	if (skipped <= 0) {
		perf::onWinceIdle(perf::WiSched);
		return;
	}
	ctx->cycle_counter -= cycles;
	ctx->sh4_sched_next -= slices * SH4_TIMESLICE;
	perf::onWinceIdle(perf::WiSkip);
	perf::addIdleSkip((u32)skipped);
}

static bool pollEnabled()
{
	static const bool value = [] {
		const char *env = getenv("DAVCAST_POLLSKIP");
		return env == nullptr || env[0] != '0';
	}();
	return value;
}

struct PollBlock
{
	u32 branch;
	u32 writtenMask;	// GPRs written by the block
	u32 readCount;
	PollRead reads[8];
};
static std::unordered_map<u32, PollBlock> pollBlocks;
static std::unordered_map<u32, PollLoop> pollLoops;

// Registers the block may write: GPRs, T, and the dynamic pc of a conditional jump
static bool pollDest(const shil_param& p, u32& writtenMask)
{
	if (p.is_null())
		return true;
	if (!p.is_r32i())
		return false;
	if (p._reg >= reg_r0 && p._reg <= reg_r15)
	{
		writtenMask |= 1 << (p._reg - reg_r0);
		return true;
	}
	return p._reg == reg_sr_T || p._reg == reg_pc_dyn;
}

static bool pollSource(const shil_param& p)
{
	return p.is_null() || p.is_imm() || (p.is_r32i() && ((p._reg >= reg_r0 && p._reg <= reg_r15) || p._reg == reg_sr_T));
}

static bool analyzePoll(const RuntimeBlockInfo *block, PollBlock& pb)
{
	if ((block->BlockType >> 3) != BET_CLS_COND || block->BranchBlock == 0xFFFFFFFF || !isRam(block->vaddr)
			|| block->oplist.empty() || block->oplist.size() > 12)
		return false;
	pb.branch = block->BranchBlock;
	pb.writtenMask = 0;
	pb.readCount = 0;
	for (const shil_opcode& op : block->oplist)
	{
		switch (op.op)
		{
		case shop_mov32: case shop_add: case shop_sub: case shop_and: case shop_or: case shop_xor:
		case shop_not: case shop_neg: case shop_ext_s8: case shop_ext_s16: case shop_shl: case shop_shr: case shop_sar:
		case shop_test: case shop_seteq: case shop_setge: case shop_setgt: case shop_setae: case shop_setab:
		case shop_jcond:
			if (!pollSource(op.rs1) || !pollSource(op.rs2) || !pollSource(op.rs3)
					|| !pollDest(op.rd, pb.writtenMask) || !pollDest(op.rd2, pb.writtenMask))
				return false;
			break;
		case shop_readm:
		{
			if ((op.size != 1 && op.size != 2 && op.size != 4) || pb.readCount == std::size(pb.reads))
				return false;
			PollRead& r = pb.reads[pb.readCount++];
			r.size = op.size;
			if (op.rs1.is_imm())
			{
				r.imm = true;
				r.addr = op.rs1._imm;
			}
			else if (op.rs1.is_r32i() && op.rs1._reg >= reg_r0 && op.rs1._reg <= reg_r15)
			{
				r.imm = false;
				r.reg = op.rs1._reg - reg_r0;
				r.addr = 0;
			}
			else
				return false;
			if (op.rs3.is_null())
				r.off = 0;
			else if (op.rs3.is_imm())
				r.off = op.rs3._imm;
			else
				return false;
			if (!pollDest(op.rd, pb.writtenMask))
				return false;
			break;
		}
		default:
			return false;
		}
	}
	return pb.readCount > 0;
}

PollLoop *matchPoll(const RuntimeBlockInfo *block)
{
	const u32 vaddr = block->vaddr;
	// loops using a previous version of this block
	for (auto& [head, loop] : pollLoops)
		if (loop.partner == vaddr && head != vaddr)
			loop.enabled = false;
	PollBlock pb;
	if (!config::DynarecIdleSkip || !pollEnabled() || !analyzePoll(block, pb))
	{
		pollBlocks.erase(vaddr);
		auto it = pollLoops.find(vaddr);
		if (it != pollLoops.end())
			it->second.enabled = false;
		return nullptr;
	}
	pollBlocks[vaddr] = pb;
	const PollBlock *partner = nullptr;
	if (pb.branch == vaddr)
		partner = &pollBlocks[vaddr];
	else
	{
		auto it = pollBlocks.find(pb.branch);
		if (it != pollBlocks.end() && it->second.branch == vaddr)
			partner = &it->second;
	}
	if (partner == nullptr)
		return nullptr;
	// read addresses must not change inside the loop
	const u32 written = pb.writtenMask | partner->writtenMask;
	PollLoop loop {};
	loop.head = vaddr;
	loop.partner = pb.branch;
	const u32 blockCount = pb.branch == vaddr ? 1 : 2;
	const PollBlock *blocks[2] = { &pb, partner };
	for (u32 b = 0; b < blockCount; b++)
	{
		for (u32 i = 0; i < blocks[b]->readCount; i++)
		{
			const PollRead& r = blocks[b]->reads[i];
			if (!r.imm && (written & (1 << r.reg)))
				return nullptr;
			loop.reads[loop.readCount++] = r;
		}
	}
	loop.enabled = true;
	loop.valid = false;
	PollLoop& stored = pollLoops[vaddr];
	stored = loop;
	return &stored;
}

static bool pollRead(const PollRead& r, const Sh4Context *ctx, u32& value)
{
	const u32 addr = (r.imm ? r.addr : ctx->r[r.reg]) + r.off;
	if (!isRam(addr) || (addr & (r.size - 1)) != 0)
		return false;
	switch (r.size)
	{
	case 1: value = mem_b[addr & RAM_MASK]; break;
	case 2: value = ramRead16(addr); break;
	default: value = ramRead32(addr); break;
	}
	return true;
}

void checkPoll(PollLoop *loop, Sh4Context *ctx)
{
	if (!loop->enabled || !ctx->CpuRunning)
	{
		loop->valid = false;
		return;
	}
	u32 values[16];
	for (u32 i = 0; i < loop->readCount; i++)
		if (!pollRead(loop->reads[i], ctx, values[i]))
		{
			loop->valid = false;
			return;
		}
	// Same registers and memory as on the previous visit: the loop is deterministic and writes nothing,
	// so it would come back here in the same state until an interrupt changes something
	bool same = loop->valid && ctx->sr.T == loop->T
			&& memcmp(ctx->r, loop->regs, sizeof(loop->regs)) == 0
			&& memcmp(values, loop->values, loop->readCount * sizeof(u32)) == 0;
	loop->valid = true;
	memcpy(loop->regs, ctx->r, sizeof(loop->regs));
	loop->T = ctx->sr.T;
	memcpy(loop->values, values, loop->readCount * sizeof(u32));
	if (!same || ctx->interrupt_pend != 0 || ctx->sh4_sched_next <= 0)
		return;
	// Skip the rest of this timeslice and the whole ones before the next scheduler event, as checkWince() does
	const int cycles = ctx->cycle_counter > 0 ? ctx->cycle_counter : 0;
	const int slices = ctx->sh4_sched_next / SH4_TIMESLICE;
	const s64 skipped = (s64)cycles + (s64)slices * SH4_TIMESLICE;
	if (skipped <= 0)
		return;
	ctx->cycle_counter -= cycles;
	ctx->sh4_sched_next -= slices * SH4_TIMESLICE;
	perf::addIdleSkip((u32)skipped);
}

// DavCast: spin loop skip (see idleskip.h)
static constexpr u32 SPIN_MAX_BACK = 1024;			// bytes between the back-edge block and the loop start
static constexpr u32 SPIN_DISABLE_CHECKS = 256;	// visits without a repeated state before giving up
static constexpr u32 SPIN_MINHIT_VISITS = 1024;	// visits before DAVCAST_SPINMINHIT judges a loop

static bool spinEnabled()
{
	static const bool value = [] {
		const char *env = getenv("DAVCAST_SPINSKIP");
		return env != nullptr && env[0] == '1';
	}();
	return value;
}

static std::unordered_map<u32, SpinLoop *> spinLoops;

static u32 envU32(const char *name, u32 def)
{
	const char *env = getenv(name);
	return env != nullptr && env[0] != 0 ? (u32)strtoul(env, nullptr, 0) : def;
}

static std::vector<u32> envAddrList(const char *name)
{
	std::vector<u32> list;
	const char *env = getenv(name);
	while (env != nullptr && *env != 0)
	{
		char *end;
		const u32 addr = (u32)strtoul(env, &end, 16);
		if (end == env)
			break;
		list.push_back(addr);
		env = *end == ',' ? end + 1 : end;
	}
	return list;
}

static const std::vector<u32>& spinOnly() { static const std::vector<u32> l = envAddrList("DAVCAST_SPINONLY"); return l; }
static const std::vector<u32>& spinDeny() { static const std::vector<u32> l = envAddrList("DAVCAST_SPINDENY"); return l; }
static u64 spinMaxPass() { static const u64 v = envU32("DAVCAST_SPINPASS", 8192); return v; }
static u32 spinReps() { static const u32 v = std::max<u32>(1, envU32("DAVCAST_SPINREPS", 1)); return v; }
static u32 spinCap() { static const u32 v = envU32("DAVCAST_SPINCAP", 0); return v; }
static u32 spinMinHit() { static const u32 v = envU32("DAVCAST_SPINMINHIT", 0); return v; }
static u32 spinStackWords() { static const u32 v = std::min<u32>(SPIN_STACK_WORDS, envU32("DAVCAST_SPINSTACK", 0) / 4); return v; }

static bool inList(const std::vector<u32>& list, u32 addr) {
	return std::find(list.begin(), list.end(), addr) != list.end();
}

// TEMPORARY diagnostics: every 5 s, the 24 back-edges that skipped the most cycles in the interval
static constexpr const char *SPIN_LOG_PATH = "/opt/davcast/davcast_spin.log";

static void spinDump()
{
	static FILE *file = fopen(SPIN_LOG_PATH, "w");
	static const auto start = std::chrono::steady_clock::now();
	static auto last = start;
	static u32 calls;
	if (file == nullptr || ++calls % 4096 != 0)
		return;
	const auto now = std::chrono::steady_clock::now();
	if (now - last < std::chrono::seconds(5))
		return;
	last = now;
	std::vector<SpinLoop *> loops;
	for (auto& it : spinLoops)
		if (it.second->iVisits != 0)
			loops.push_back(it.second);
	std::sort(loops.begin(), loops.end(), [](const SpinLoop *a, const SpinLoop *b) {
		return a->iSkipped != b->iSkipped ? a->iSkipped > b->iSkipped : a->iHits > b->iHits;
	});
	const double t = std::chrono::duration<double>(now - start).count();
	fprintf(file, "%7s %4s %8s %3s %9s %9s %9s %12s %9s %9s\n",
			"time_s", "rank", "addr", "on", "visits", "hits", "skips", "skipped_cyc", "avg_pass", "stkrej");
	for (size_t i = 0; i < loops.size() && i < 24; i++)
	{
		const SpinLoop *l = loops[i];
		fprintf(file, "%7.1f %4u %08x %3u %9u %9u %9u %12llu %9llu %9u\n", t, (unsigned)i + 1, l->vaddr, l->enabled,
				l->iVisits, l->iHits, l->iSkips, (unsigned long long)l->iSkipped,
				(unsigned long long)(l->iHits != 0 ? l->iPass / l->iHits : 0), l->iStkRej);
	}
	fflush(file);
	for (auto& it : spinLoops)
	{
		SpinLoop *l = it.second;
		l->iVisits = l->iHits = l->iSkips = l->iStkRej = 0;
		l->iSkipped = l->iPass = 0;
	}
}

SpinLoop *matchSpin(const RuntimeBlockInfo *block)
{
	if (!config::DynarecIdleSkip || !spinEnabled())
		return nullptr;
	const u32 pc = block->vaddr;
	auto isBack = [pc](u32 target) {
		return target != 0xFFFFFFFF && target <= pc && pc - target <= SPIN_MAX_BACK;
	};
	if (!isBack(block->BranchBlock) && !isBack(block->NextBlock))
		return nullptr;
	if ((!spinOnly().empty() && !inList(spinOnly(), pc)) || inList(spinDeny(), pc))
		return nullptr;
	SpinLoop *&loop = spinLoops[pc];
	if (loop == nullptr)
	{
		loop = new SpinLoop();
		loop->enabled = 1;
		loop->vaddr = pc;
		perf::onSpin(perf::SpHead);
	}
	return loop->enabled != 0 ? loop : nullptr;
}

// Copies spinStackWords() words at r15 into s.stk (zero when off). False if the stack isn't readable main ram.
static bool spinStack(const Sh4Context *ctx, SpinState& s)
{
	memset(s.stk, 0, sizeof(s.stk));
	const u32 words = spinStackWords();
	u32 va = ctx->r[15] & ~3u;
	u32 base = 0;
	for (u32 i = 0; i < words; i++, va += 4)
	{
		if (i == 0 || (va & 0xfff) == 0)
		{
			// one translation per 4 KB page; FAST_MMU lookups change no guest state
			u32 pa = va;
			if (mmu_enabled() && mmu_data_translation<MMU_TT_DREAD>(va, pa) != MmuError::NONE)
				return false;
			if ((pa & 0x1C000000) != 0x0C000000)	// main ram only: never read a register
				return false;
			base = pa & ~0xfffu;
		}
		s.stk[i] = addrspace::read32(base | (va & 0xfff));
	}
	return true;
}

static void spinCapture(const Sh4Context *ctx, SpinState& s)
{
	memcpy(s.r, ctx->r, sizeof(s.r));
	memcpy(s.fr, ctx->fr, sizeof(s.fr));
	s.pr = ctx->pr;
	s.gbr = ctx->gbr;
	s.fpul = ctx->fpul;
	s.macl = ctx->mac.l;
	s.mach = ctx->mac.h;
	s.sr = ctx->sr.getFull();
	s.fpscr = ctx->fpscr.full;
}

void checkSpin(SpinLoop *loop, Sh4Context *ctx)
{
	perf::onSpin(perf::SpCheck);
	spinDump();
	loop->iVisits++;
	loop->visits++;
	if (!ctx->CpuRunning)
	{
		loop->valid = false;
		return;
	}
	// sh4 cycle time now: start of this timeslice plus the cycles already used in it
	const u64 now = sh4_sched_now64() + (u64)(s64)(SH4_TIMESLICE - ctx->cycle_counter);
	SpinState state;
	spinCapture(ctx, state);
	const bool stackOk = spinStack(ctx, state);
	const bool regsSame = loop->valid && now - loop->time <= spinMaxPass()
			&& memcmp(&state, &loop->state, offsetof(SpinState, stk)) == 0;
	const bool stackSame = memcmp(state.stk, loop->state.stk, sizeof(state.stk)) == 0;
	if (regsSame && !stackSame)
		loop->iStkRej++;
	const bool same = regsSame && stackSame;
	const u64 pass = now - loop->time;
	loop->valid = stackOk;
	loop->time = now;
	loop->state = state;
	if (!same)
	{
		loop->streak = 0;
		if (loop->hits == 0 && ++loop->checks >= SPIN_DISABLE_CHECKS)
		{
			loop->enabled = 0;
			perf::onSpin(perf::SpDisable);
		}
		// too few repeats to pay for the check (DAVCAST_SPINMINHIT)
		else if (spinMinHit() != 0 && loop->visits >= SPIN_MINHIT_VISITS && (u64)loop->hits * 100 < (u64)loop->visits * spinMinHit())
		{
			loop->enabled = 0;
			perf::onSpin(perf::SpDisable);
		}
		return;
	}
	loop->hits++;
	loop->iHits++;
	loop->iPass += pass;
	perf::onSpin(perf::SpHit);
	if (++loop->streak < spinReps())
		return;
	if (ctx->interrupt_pend != 0 || ctx->sh4_sched_next <= 0)
		return;
	// Skip the rest of this timeslice and the whole ones before the next scheduler event, as checkWince() does.
	// With DAVCAST_SPINCAP, at most that many cycles: the rest of the timeslice first, then whole timeslices.
	int cycles = ctx->cycle_counter > 0 ? ctx->cycle_counter : 0;
	int slices = ctx->sh4_sched_next / SH4_TIMESLICE;
	if (spinCap() != 0)
	{
		cycles = std::min<int>(cycles, (int)spinCap());
		slices = std::min<int>(slices, (int)((spinCap() - (u32)cycles) / SH4_TIMESLICE));
	}
	const s64 skipped = (s64)cycles + (s64)slices * SH4_TIMESLICE;
	if (skipped <= 0)
		return;
	ctx->cycle_counter -= cycles;
	ctx->sh4_sched_next -= slices * SH4_TIMESLICE;
	// the time jumped: the next visit starts a new comparison
	loop->valid = false;
	loop->streak = 0;
	loop->iSkips++;
	loop->iSkipped += (u64)skipped;
	perf::onSpin(perf::SpSkip);
	perf::addIdleSkip((u32)skipped);
}

}
#endif
