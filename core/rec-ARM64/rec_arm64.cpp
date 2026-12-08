/*
	Copyright 2019 flyinghead

	This file is part of reicast.

    reicast is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 2 of the License, or
    (at your option) any later version.

    reicast is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with reicast.  If not, see <https://www.gnu.org/licenses/>.
 */

#include "types.h"

#if FEAT_SHREC == DYNAREC_JIT && HOST_CPU == CPU_ARM64

#ifndef _M_ARM64
#include <unistd.h>
#endif
#include <map>

#include <aarch64/macro-assembler-aarch64.h>
using namespace vixl::aarch64;

//#define NO_BLOCK_LINKING

#include "hw/sh4/sh4_opcode_list.h"

#include "hw/sh4/sh4_mmr.h"
#include "hw/sh4/sh4_interrupts.h"
#include "arm64_unwind.h"
#include "hw/sh4/sh4_core.h"
#include "hw/sh4/dyna/ngen.h"
#include "hw/sh4/sh4_mem.h"
#include "hw/sh4/sh4_rom.h"
#include "arm64_regalloc.h"
#include "hw/mem/addrspace.h"
#include "oslib/virtmem.h"
#include "emulator.h"
#include "blockmap.h"
#include "idleskip.h"
#include "inline_ops.h"
#include "hw/sh4/modules/mmuwin.h"
#include "ui/perf_counters.h"
#include "hw/sh4/sh4_cache.h"
#include <memory>
#include "cfg/option.h"

struct DynaRBI : RuntimeBlockInfo
{
	DynaRBI(Sh4Context& sh4ctx, Sh4CodeBuffer& codeBuffer)
	: sh4ctx(sh4ctx), codeBuffer(codeBuffer) {}
	u32 Relink() override;
	void MmuPatchTag(u32 cmpOffset, u32 tag, u32 tag2) override;

private:
	Sh4Context& sh4ctx;
	Sh4CodeBuffer& codeBuffer;
};

static u64 jmp_stack;
static Arm64UnwindInfo unwinder;

static void (*mainloop)(void *context);
static void (*handleException)();

struct DynaCode;

static DynaCode *arm64_intc_sched;
static DynaCode *arm64_no_update;
static DynaCode *blockCheckFail;
static DynaCode *checkBlockAddr;
static DynaCode *checkBlockFpuFail;
static DynaCode *checkBlockFpu;
static DynaCode *linkBlockGenericStub;
static DynaCode *mmuRevalidateStub;	// DavCast: lr = linked MMU exit's bl + 4
static DynaCode *linkBlockBranchStub;
static DynaCode *linkBlockNextStub;
static DynaCode *writeStoreQueue32;
static DynaCode *writeStoreQueue64;
static DynaCode *readMemorySlowStub[4];	// DavCast: 1, 2, 4, 8 bytes
static DynaCode *writeMemorySlowStub[4];
// DavCast: slow path stubs for the direct memory accesses (see GenReadMemoryDirect, rewrite())
// index: size (1, 2, 4, 8 bytes), sh4 address register, value register
constexpr int DirectRegCount = 9;		// w0 or w1, w19-w26
constexpr int DirectValueCount = 17;	// DirectRegCount, then s8-s15
static DynaCode *readDirectStub[4][DirectRegCount];
static DynaCode *writeDirectStub[4][DirectRegCount][DirectValueCount];
// DavCast: the same for accesses that faulted on area 7 (on-chip RAM, 7C000000-7FFFFFFF): the stub reads or writes
// OnChipRAM itself when the address is in area 7 and CCR.ORA is set, else it goes to the generic slow path.
// ocrReadStub/ocrWriteStub: address in w0 (and value in w1/x1), for accesses with a constant address.
static DynaCode *ocrReadDirectStub[4][DirectRegCount];
static DynaCode *ocrWriteDirectStub[4][DirectRegCount][DirectValueCount];
static DynaCode *ocrReadStub[4];
static DynaCode *ocrWriteStub[4];

// w0/w1 -> 0, w19-w26 -> 1-8, else -1
static int directRegIndex(u32 code, u32 base)
{
	if (code == base)
		return 0;
	if (code >= 19 && code <= 26)
		return code - 18;
	return -1;
}

// DavCast: SH4 cycle counter kept in w18 inside generated code.
// ctx.cycle_counter is only up to date around calls to C code
static bool ccInReg;
// lr of a stub calling C code is kept just below the context (Sh4RCB padding)
constexpr int StubLrOffset = -8;

// DavCast: slow path of a direct MMU store (GenWriteMemoryMmuDirect): translate (can raise the guest exception, then
// doesn't return) and write. Store queue writes go straight to the SQ buffer (start of Sh4Context), like writeStoreQueue.
// DAVCAST_P4FAST=0: operand cache address array stores (F4xxxxxx) take the full path (lookup, write32, WriteMem_P4)
static bool p4Fast()
{
	static const bool value = [] {
		const char *env = getenv("DAVCAST_P4FAST");
		return env == nullptr || env[0] != '0';
	}();
	return value;
}

template<typename T>
static void DYNACALL mmuDirectWrite(u32 vaddr, T data, u32 pc)
{
	// DavCast: TEMPORARY diagnostics
	callerstats::record(sizeof(T) == 1 ? callerstats::MmuDirectWrite8 : sizeof(T) == 2 ? callerstats::MmuDirectWrite16
			: sizeof(T) == 4 ? callerstats::MmuDirectWrite32 : callerstats::MmuDirectWrite64, __builtin_return_address(0), vaddr);
	if (sizeof(T) >= 4 && (vaddr >> 26) == 0x38)
	{
		memcpy((u8 *)&p_sh4rcb->cntx + (vaddr & 0x3f), &data, sizeof(T));
		return;
	}
	// DavCast: P4 isn't translated (fast_reg_lut), and F4000000-F4FFFFFF goes to WriteMem_P4 -> OC address array.
	// Cache flush loops (Spirit of Speed: 187K stores/s) take this path.
	if constexpr (sizeof(T) == 4)
	{
		if ((vaddr >> 24) == 0xF4 && p4Fast())
		{
			ocache.WriteAddressArray(vaddr, data);
			return;
		}
	}
	const u32 paddr = mmuDynarecLookup(vaddr, 1, pc);
	if constexpr (sizeof(T) == 1)
		addrspace::write8(paddr, data);
	else if constexpr (sizeof(T) == 2)
		addrspace::write16(paddr, data);
	else if constexpr (sizeof(T) == 4)
		addrspace::write32(paddr, data);
	else
		addrspace::write64(paddr, data);
}
static_assert(offsetof(Sh4RCB, cntx) - offsetof(Sh4RCB, _pad) >= 8, "no room below Sh4Context");

static int sizeIndex(u32 size) {
	return size == 1 ? 0 : size == 2 ? 1 : size == 4 ? 2 : 3;
}

// DAVCAST_FAST_FTRV=0: double precision ftrv/fipr, bit-identical to the interpreter
static bool fastFtrv()
{
	static const bool value = [] {
		const char *env = getenv("DAVCAST_FAST_FTRV");
		return env == nullptr || env[0] != '0';
	}();
	return value;
}

// DAVCAST_SMCFAST=0: self-modifying code (temp) blocks access memory through C++ (genMmuLookup + read/write calls)
// instead of the MMU window
static bool smcFast()
{
	static const bool value = [] {
		const char *env = getenv("DAVCAST_SMCFAST");
		return env == nullptr || env[0] != '0';
	}();
	return value;
}

// DAVCAST_FASTCHECK=0: block self-checks compare 8 bytes at a time with a branch after each
static bool fastCheck()
{
	static const bool value = [] {
		const char *env = getenv("DAVCAST_FASTCHECK");
		return env == nullptr || env[0] != '0';
	}();
	return value;
}

// DAVCAST_F4INLINE=0: operand cache address array stores call mmuDirectWrite
static bool f4Inline()
{
	static const bool value = [] {
		const char *env = getenv("DAVCAST_F4INLINE");
		return env == nullptr || env[0] != '0';
	}();
	return value;
}

// DavCast: MMU slow paths in a cold region at the top of the code buffer instead of after each block, so the hot
// code of consecutive blocks is packed together (DAVCAST_COLDSPLIT=0: slow paths after each block, as before)
static bool coldSplit()
{
	static const bool value = [] {
		const char *env = getenv("DAVCAST_COLDSPLIT");
		return env == nullptr || env[0] != '0';
	}();
	return value;
}

// DAVCAST_DBLFAST=0: double precision (PR=1) fadd, fsub, fmul, fdiv, fsqrt, fabs, fcmp/eq, fcmp/gt, float, ftrc,
// fcnvds and fcnvsd call the interpreter
static bool dblFast()
{
	static const bool value = [] {
		const char *env = getenv("DAVCAST_DBLFAST");
		return env == nullptr || env[0] != '0';
	}();
	return value;
}

// DAVCAST_FPSCRFAST=0: every FPSCR write calls Sh4Context::UpdateFPSCR
static bool fpscrFast()
{
	static const bool value = [] {
		const char *env = getenv("DAVCAST_FPSCRFAST");
		return env == nullptr || env[0] != '0';
	}();
	return value;
}

static void jitWriteProtect(Sh4CodeBuffer &codeBuffer, bool enable)
{
#ifdef TARGET_IPHONE
    if (enable)
    	virtmem::region_set_exec(codeBuffer.getBase(), codeBuffer.getSize());
    else
    	virtmem::region_unlock(codeBuffer.getBase(), codeBuffer.getSize());
#else
    JITWriteProtect(enable);
#endif
}

static void interpreter_fallback(Sh4Context *ctx, u16 op, OpCallFP *oph, u32 pc)
{
	CALLER_STAT(InterpreterFallback, op);	// DavCast: TEMPORARY diagnostics
	dynCounters[DcIfb]++;	// DavCast: TEMPORARY diagnostics
	try {
		oph(ctx, op);
	} catch (SH4ThrownException& ex) {
		if (pc & 1)
		{
			// Delay slot
			AdjustDelaySlotException(ex);
			pc--;
		}
		Do_Exception(pc, ex.expEvn);
		handleException();
	}
}

static void do_sqw_mmu_no_ex(u32 addr, Sh4Context *ctx, u32 pc)
{
	CALLER_STAT(SqwMmuNoEx, addr);	// DavCast: TEMPORARY diagnostics
	try {
		ctx->doSqWrite(addr, ctx);
	} catch (SH4ThrownException& ex) {
		if (pc & 1)
		{
			// Delay slot
			AdjustDelaySlotException(ex);
			pc--;
		}
		Do_Exception(pc, ex.expEvn);
		handleException();
	}
}

class Arm64Assembler : public MacroAssembler
{
	typedef void (MacroAssembler::*Arm64Op_RRO)(const Register&, const Register&, const Operand&);
	typedef void (MacroAssembler::*Arm64Op_RROF)(const Register&, const Register&, const Operand&, enum FlagsUpdate);
	typedef void (MacroAssembler::*Arm64Fop_RRR)(const VRegister&, const VRegister&, const VRegister&);

public:
	// DavCast: memory accesses of the block being compiled go through the MMU window (GenRead/WriteMemoryMmuDirect)
	bool memMmuDirect = false;
	// DavCast: TEMPORARY diagnostics: memory accesses of the block compiled to the C++ path (genMmuLookup + call)
	u32 slowMemOps = 0;
	// DavCast: lazy write-back: dirty register to store to the context before a call that can raise the guest exception
	struct Spill
	{
		Sh4RegType reg;
		u32 host;
		bool fp;
	};

	Arm64Assembler(Sh4Context& sh4ctx, Sh4CodeBuffer& codeBuffer)
	: Arm64Assembler(sh4ctx, codeBuffer, codeBuffer.get()) { }

	Arm64Assembler(Sh4Context& sh4ctx, Sh4CodeBuffer& codeBuffer, void *buffer)
	: Arm64Assembler(sh4ctx, codeBuffer, buffer, codeBuffer.getFreeSpace()) { }

	// DavCast: explicit capacity (cold region slow paths)
	Arm64Assembler(Sh4Context& sh4ctx, Sh4CodeBuffer& codeBuffer, void *buffer, size_t capacity)
	: MacroAssembler((u8 *)buffer, capacity), regalloc(this), sh4ctx(sh4ctx), codeBuffer(codeBuffer)
	{
		call_regs.push_back((const WRegister*)&w0);
		call_regs.push_back((const WRegister*)&w1);
		call_regs.push_back((const WRegister*)&w2);
		call_regs.push_back((const WRegister*)&w3);
		call_regs.push_back((const WRegister*)&w4);
		call_regs.push_back((const WRegister*)&w5);
		call_regs.push_back((const WRegister*)&w6);
		call_regs.push_back((const WRegister*)&w7);

		call_regs64.push_back((const XRegister*)&x0);
		call_regs64.push_back((const XRegister*)&x1);
		call_regs64.push_back((const XRegister*)&x2);
		call_regs64.push_back((const XRegister*)&x3);
		call_regs64.push_back((const XRegister*)&x4);
		call_regs64.push_back((const XRegister*)&x5);
		call_regs64.push_back((const XRegister*)&x6);
		call_regs64.push_back((const XRegister*)&x7);

		call_fregs.push_back(&s0);
		call_fregs.push_back(&s1);
		call_fregs.push_back(&s2);
		call_fregs.push_back(&s3);
		call_fregs.push_back(&s4);
		call_fregs.push_back(&s5);
		call_fregs.push_back(&s6);
		call_fregs.push_back(&s7);
	}

	void binaryOp_RRO(shil_opcode* op, Arm64Op_RRO arm_op, Arm64Op_RROF arm_op2)
	{
		Operand op3 = Operand(0);
		if (op->rs2.is_imm())
		{
			op3 = Operand(op->rs2._imm);
		}
		else if (op->rs2.is_r32i())
		{
			op3 = Operand(regalloc.MapRegister(op->rs2));
		}
		if (arm_op != NULL)
			((*this).*arm_op)(regalloc.MapRegister(op->rd), regalloc.MapRegister(op->rs1), op3);
		else
			((*this).*arm_op2)(regalloc.MapRegister(op->rd), regalloc.MapRegister(op->rs1), op3, LeaveFlags);
	}

	void binaryFop(shil_opcode* op, Arm64Fop_RRR arm_op)
	{
		VRegister reg1;
		VRegister reg2;
		if (op->rs1.is_imm())
		{
			Fmov(s0, reinterpret_cast<f32&>(op->rs1._imm));
			reg1 = s0;
		}
		else
		{
			reg1 = regalloc.MapVRegister(op->rs1);
		}
		if (op->rs2.is_imm())
		{
			Fmov(s1, reinterpret_cast<f32&>(op->rs2._imm));
			reg2 = s1;
		}
		else
		{
			reg2 = regalloc.MapVRegister(op->rs2);
		}
		((*this).*arm_op)(regalloc.MapVRegister(op->rd), reg1, reg2);
	}

	const Register& GenMemAddr(const shil_opcode& op, const Register* raddr = NULL)
	{
		const Register* ret_reg = raddr == NULL ? &w0 : raddr;

		if (op.rs3.is_imm())
		{
			if (regalloc.IsAllocg(op.rs1))
				Add(*ret_reg, regalloc.MapRegister(op.rs1), op.rs3._imm);
			else
			{
				Ldr(*ret_reg, sh4_context_mem_operand(op.rs1._reg));
				Add(*ret_reg, *ret_reg, op.rs3._imm);
			}
		}
		else if (op.rs3.is_r32i())
		{
			if (regalloc.IsAllocg(op.rs1) && regalloc.IsAllocg(op.rs3))
				Add(*ret_reg, regalloc.MapRegister(op.rs1), regalloc.MapRegister(op.rs3));
			else
			{
				Ldr(*ret_reg, sh4_context_mem_operand(op.rs1._reg));
				Ldr(w8, sh4_context_mem_operand(op.rs3._reg));
				Add(*ret_reg, *ret_reg, w8);
			}
		}
		else if (!op.rs3.is_null())
		{
			die("invalid rs3");
		}
		else if (op.rs1.is_reg())
		{
			if (regalloc.IsAllocg(op.rs1))
			{
				if (raddr == NULL)
					ret_reg = &regalloc.MapRegister(op.rs1);
				else
					Mov(*ret_reg, regalloc.MapRegister(op.rs1));
			}
			else
			{
				Ldr(*ret_reg, sh4_context_mem_operand(op.rs1._reg));
			}
		}
		else
		{
			verify(op.rs1.is_imm());
			Mov(*ret_reg, op.rs1._imm);
		}

		return *ret_reg;
	}

	void compileBlock(RuntimeBlockInfo* block, bool force_checks, bool optimise)
	{
		//printf("REC-ARM64 compiling %08x\n", block->addr);
		jitWriteProtect(codeBuffer, false);
		this->block = block;
		CheckBlock(force_checks, block);
		
		// run register allocator
		regalloc.DoAlloc(block);
		// DavCast: lazy write-back needs every memory access to go through a direct access with a slow path
		regalloc.mmuLazyWriteback = optimise && mmuDirect();
		// DavCast: self-modifying code (temp) blocks aren't optimised, but their memory accesses still go through the
		// MMU window (no lazy write-back: the register allocator writes back before each access)
		memMmuDirect = (optimise || (block->temp_block && smcFast())) && mmuDirect();
		slowMemOps = 0;

		// scheduler
		if (ccInReg)
		{
			Label cycles_remaining;
			Tbz(w18, 31, &cycles_remaining);
			Mov(w0, block->vaddr);
			GenCall(arm64_intc_sched);
			Bind(&cycles_remaining);
			Sub(w18, w18, block->guest_cycles);
		}
		else
		{
			Ldr(w1, sh4_context_mem_operand(&sh4ctx.cycle_counter));
			Cmp(w1, 0);
			Label cycles_remaining;
			B(&cycles_remaining, pl);
			Mov(w0, block->vaddr);
			GenCall(arm64_intc_sched);
			Mov(w1, w0);
			Bind(&cycles_remaining);

			Sub(w1, w1, block->guest_cycles);
			Str(w1, sh4_context_mem_operand(&sh4ctx.cycle_counter));
		}

		// DavCast: wait loop skip
		if (!mmu_enabled())
		{
			if (idleskip::IdleLoop *loop = idleskip::match(block))
			{
				Mov(x0, reinterpret_cast<uintptr_t>(loop));
				Mov(x1, x28);
				GenCallRuntime(idleskip::check);
			}
			else if (idleskip::PollLoop *poll = idleskip::matchPoll(block))
			{
				// DavCast: polling loop head
				Mov(x0, reinterpret_cast<uintptr_t>(poll));
				Mov(x1, x28);
				GenCallRuntime(idleskip::checkPoll);
			}
		}
		else if (idleskip::matchWince(block))
		{
			// DavCast: WinCE kernel idle loop (GenCallRuntime saves and reloads the cycle counter)
			Mov(x0, x28);
			GenCallRuntime(idleskip::checkWince);
		}
		// DavCast: spin loop skip (DAVCAST_SPINSKIP=1), loop back-edge blocks, with and without mmu.
		// The call is skipped once the loop has been disabled.
		if (idleskip::SpinLoop *spin = idleskip::matchSpin(block))
		{
			Label spinDone;
			Mov(x0, reinterpret_cast<uintptr_t>(spin));
			Ldr(w1, MemOperand(x0, offsetof(idleskip::SpinLoop, enabled)));
			Cbz(w1, &spinDone);
			Mov(x1, x28);
			GenCallRuntime(idleskip::checkSpin);
			Bind(&spinDone);
		}

		for (size_t i = 0; i < block->oplist.size(); i++)
		{
			shil_opcode& op  = block->oplist[i];
			const bool memOp = regalloc.mmuLazyWriteback
					&& (op.op == shop_readm || op.op == shop_writem || op.op == shop_pref);
			bool rdDirty[2] = { false, false };
			if (memOp && op.rd.is_reg())
				for (u32 r = 0; r < op.rd.count() && r < 2; r++)
					rdDirty[r] = regalloc.IsDirty((Sh4RegType)(op.rd._reg + r));
			regalloc.OpBegin(&op, i);
			curSpills.clear();
			if (memOp)
			{
				// DavCast: registers to write back before anything that can raise the guest exception for this op.
				// A destination is only included with the value it held before this op.
				regalloc.ForEachDirty([&](Sh4RegType reg, u32 host, bool fp) {
					if (op.rd.is_reg() && reg >= op.rd._reg && reg < (Sh4RegType)(op.rd._reg + op.rd.count())
							&& !rdDirty[reg - op.rd._reg])
						return;
					curSpills.push_back({ reg, host, fp });
				});
			}

			switch (op.op)
			{
			case shop_ifb:	// Interpreter fallback
			{
				// DavCast: double precision fpu ops inline when FPSCR.PR is set (checked at run time)
				Label ifbCall;
				Label ifbDone;
				const bool nativeDouble = dblFast() && block->fpu_cfg.PR && isNativeDoubleOp(op.rs3._imm);
				if (nativeDouble)
				{
					Ldr(w0, sh4_context_mem_operand(&sh4ctx.fpscr));
					Tbz(w0, 19, &ifbCall);	// PR
					GenDoubleOp(op.rs3._imm);
					B(&ifbDone);
					Bind(&ifbCall);
				}
				if (op.rs1._imm)	// if NeedPC()
				{
					Mov(w10, op.rs2._imm);
					Str(w10, sh4_context_mem_operand(&sh4ctx.pc));
				}

				Mov(x0, x28);
				Mov(w1, op.rs3._imm);
				if (!mmu_enabled())
				{
					GenCallRuntime(OpDesc[op.rs3._imm]->oph);
				}
				else
				{
					Mov(x2, reinterpret_cast<uintptr_t>(*OpDesc[op.rs3._imm]->oph));	// op handler
					Mov(w3, block->vaddr + op.guest_offs - (op.delay_slot ? 1 : 0));	// pc

					GenCallRuntime(interpreter_fallback);
				}
				if (nativeDouble)
					Bind(&ifbDone);
			}
				break;

			case shop_jcond:
			case shop_jdyn:
				{
					const Register rd = regalloc.MapRegister(op.rd);
					if (op.rs2.is_imm())
						Add(rd, regalloc.MapRegister(op.rs1), op.rs2._imm);
					else
						Mov(rd, regalloc.MapRegister(op.rs1));
					// Save it for the branching at the end of the block
					Mov(w29, rd);
				}
				break;

			case shop_mov32:
				verify(op.rd.is_reg());
				verify(op.rs1.is_reg() || op.rs1.is_imm());

				if (regalloc.IsAllocf(op.rd))
				{
					const VRegister rd = regalloc.MapVRegister(op.rd);
					if (op.rs1.is_imm())
						Fmov(rd, reinterpret_cast<f32&>(op.rs1._imm));
					else if (regalloc.IsAllocf(op.rs1))
						Fmov(rd, regalloc.MapVRegister(op.rs1));
					else
						Fmov(rd, regalloc.MapRegister(op.rs1));
				}
				else
				{
					const Register rd = regalloc.MapRegister(op.rd);
					if (op.rs1.is_imm())
						Mov(rd, op.rs1._imm);
					else if (regalloc.IsAllocg(op.rs1))
						Mov(rd, regalloc.MapRegister(op.rs1));
					else
						Fmov(rd, regalloc.MapVRegister(op.rs1));
				}
				break;

			case shop_mov64:
				{
					verify(op.rd.is_reg());
					verify(op.rs1.is_reg() || op.rs1.is_imm());

					if (!regalloc.IsAllocf(op.rd))
					{
						verify(!regalloc.IsAllocf(op.rs1));
						shil_param_to_host_reg(op.rs1, x15);
						host_reg_to_shil_param(op.rd, x15);
					}
					else
					{
						const VRegister& rd0 = regalloc.MapVRegister(op.rd, 0);
						const VRegister& rs0 = regalloc.MapVRegister(op.rs1, 0);
						const VRegister& rd1 = regalloc.MapVRegister(op.rd, 1);
						const VRegister& rs1 = regalloc.MapVRegister(op.rs1, 1);
						if (rd0.Is(rs1))
						{
							Fmov(w0, rd0);
							Fmov(rd0, rs0);
							Fmov(rd1, w0);
						}
						else
						{
							if (!rd0.Is(rs0))
								Fmov(rd0, rs0);
							if (!rd1.Is(rs1))
								Fmov(rd1, rs1);
						}
					}
				}
				break;

			case shop_readm:
				GenReadMemory(op, i, optimise);
				break;

			case shop_writem:
				GenWriteMemory(op, i, optimise);
				break;

			case shop_sync_sr:
				GenCallRuntime(UpdateSR);
				break;
			case shop_sync_fpscr:
				if (fpscrFast())
				{
					// DavCast: UpdateFPSCR only swaps banks (FR) and sets the host rounding mode (RM, DN). Without a change
					// of those bits it only copies fpscr to old_fpscr.
					Label update, done;
					Ldr(w9, sh4_context_mem_operand(&sh4ctx.fpscr));
					Ldr(w10, sh4_context_mem_operand(&sh4ctx.old_fpscr));
					Eor(w10, w9, w10);
					Mov(w11, 0x00240003);	// FR (bit 21), DN (bit 18), RM (bits 0-1)
					Tst(w10, w11);
					B(&update, ne);
					Str(w9, sh4_context_mem_operand(&sh4ctx.old_fpscr));
					B(&done);
					Bind(&update);
					Mov(x0, x28);
					GenCallRuntime(Sh4Context::UpdateFPSCR);
					Bind(&done);
				}
				else
				{
					Mov(x0, x28);
					GenCallRuntime(Sh4Context::UpdateFPSCR);
				}
				break;

			case shop_swaplb:
				{
					const Register rs1 = regalloc.MapRegister(op.rs1);
					const Register rd = regalloc.MapRegister(op.rd);
					Mov(w9, Operand(rs1, LSR, 16));
					Rev16(rd, rs1);
					Bfi(rd, w9, 16, 16);
				}
				break;

			case shop_neg:
				Neg(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1));
				break;
			case shop_not:
				Mvn(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1));
				break;

			case shop_and:
				binaryOp_RRO(&op, &MacroAssembler::And, NULL);
				break;
			case shop_or:
				binaryOp_RRO(&op, &MacroAssembler::Orr, NULL);
				break;
			case shop_xor:
				binaryOp_RRO(&op, &MacroAssembler::Eor, NULL);
				break;
			case shop_add:
				binaryOp_RRO(&op, NULL, &MacroAssembler::Add);
				break;
			case shop_sub:
				binaryOp_RRO(&op, NULL, &MacroAssembler::Sub);
				break;
			case shop_shl:
				if (op.rs2.is_imm())
					Lsl(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1), op.rs2._imm);
				else if (op.rs2.is_reg())
					Lsl(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1), regalloc.MapRegister(op.rs2));
				break;
			case shop_shr:
				if (op.rs2.is_imm())
					Lsr(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1), op.rs2._imm);
				else if (op.rs2.is_reg())
					Lsr(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1), regalloc.MapRegister(op.rs2));
				break;
			case shop_sar:
				if (op.rs2.is_imm())
					Asr(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1), op.rs2._imm);
				else if (op.rs2.is_reg())
					Asr(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1), regalloc.MapRegister(op.rs2));
				break;
			case shop_ror:
				if (op.rs2.is_imm())
					Ror(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1), op.rs2._imm);
				else if (op.rs2.is_reg())
					Ror(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1), regalloc.MapRegister(op.rs2));
				break;

			case shop_adc:
				{
					Register reg1;
					Operand op2 = Operand(0);
					Register reg3;
					if (op.rs1.is_imm())
					{
						Mov(w0, op.rs1.imm_value());
						reg1 = w0;
					}
					else
					{
						reg1 = regalloc.MapRegister(op.rs1);
					}
					if (op.rs2.is_imm())
						op2 = Operand(op.rs2.imm_value());
					else
						op2 = regalloc.MapRegister(op.rs2);
					if (op.rs3.is_imm())
					{
						Mov(w1, op.rs3.imm_value());
						reg3 = w1;
					}
					else
					{
						reg3 = regalloc.MapRegister(op.rs3);
					}
					Cmp(reg3, 1);	// C = rs3
					Adcs(regalloc.MapRegister(op.rd), reg1, op2); // (C,rd)=rs1+rs2+rs3(C)
					Cset(regalloc.MapRegister(op.rd2), cs);	// rd2 = C
				}
				break;
			case shop_sbc:
				{
					Register reg1;
					Operand op2 = Operand(0);
					Operand op3 = Operand(0);
					if (op.rs1.is_imm())
					{
						Mov(w0, op.rs1.imm_value());
						reg1 = w0;
					}
					else
					{
						reg1 = regalloc.MapRegister(op.rs1);
					}
					if (op.rs2.is_imm())
						op2 = Operand(op.rs2.imm_value());
					else
						op2 = regalloc.MapRegister(op.rs2);
					if (op.rs3.is_imm())
						op3 = Operand(op.rs3.imm_value());
					else
						op3 = regalloc.MapRegister(op.rs3);
					Cmp(wzr, op3);	// C = ~rs3
					Sbcs(regalloc.MapRegister(op.rd), reg1, op2); // (C,rd) = rs1 - rs2 - ~rs3(C)
					Cset(regalloc.MapRegister(op.rd2), cc);	// rd2 = ~C
				}
				break;
			case shop_negc:
				{
					Operand op1 = Operand(0);
					Operand op2 = Operand(0);
					if (op.rs1.is_imm())
						op1 = Operand(op.rs1.imm_value());
					else
						op1 = regalloc.MapRegister(op.rs1);
					if (op.rs2.is_imm())
						op2 = Operand(op.rs2.imm_value());
					else
						op2 = regalloc.MapRegister(op.rs2);
					Cmp(wzr, op2);	// C = ~rs2
					Sbcs(regalloc.MapRegister(op.rd), wzr, op1);	// (C,rd) = 0 - rs1 - ~rs2(C)
					Cset(regalloc.MapRegister(op.rd2), cc);			// rd2 = ~C
				}
				break;

			case shop_rocr:
				{
					Register reg1;
					Register reg2;
					if (op.rs1.is_imm())
					{
						Mov(w1, op.rs1.imm_value());
						reg1 = w1;
					}
					else
					{
						reg1 = regalloc.MapRegister(op.rs1);
					}
					if (op.rs2.is_imm())
					{
						Mov(w2, op.rs2.imm_value());
						reg2 = w2;
					}
					else
					{
						reg2 = regalloc.MapRegister(op.rs2);
					}
					Ubfx(w0, reg1, 0, 1);										// w0 = rs1[0] (new C)
					const Register rd = regalloc.MapRegister(op.rd);
					Mov(rd, Operand(reg1, LSR, 1));	// rd = rs1 >> 1
					Bfi(rd, reg2, 31, 1);				// rd |= C << 31
					Mov(regalloc.MapRegister(op.rd2), w0);						// rd2 = w0 (new C)
				}
				break;
			case shop_rocl:
				{
					Register reg1;
					Register reg2;
					if (op.rs1.is_imm())
					{
						Mov(w0, op.rs1.imm_value());
						reg1 = w0;
					}
					else
					{
						reg1 = regalloc.MapRegister(op.rs1);
					}
					if (op.rs2.is_imm())
					{
						Mov(w1, op.rs2.imm_value());
						reg2 = w1;
					}
					else
					{
						reg2 = regalloc.MapRegister(op.rs2);
					}
					Tst(reg1, 0x80000000);						// Z = ~rs1[31]
					Orr(regalloc.MapRegister(op.rd), reg2, Operand(reg1, LSL, 1)); // rd = rs1 << 1 | rs2(C)
					Cset(regalloc.MapRegister(op.rd2), ne);		// rd2 = ~Z(C)
				}
				break;

			case shop_shld:
			case shop_shad:
				{
					Register reg1;
					if (op.rs1.is_imm())
					{
						Mov(w0, op.rs1.imm_value());
						reg1 = w0;
					}
					else
					{
						reg1 = regalloc.MapRegister(op.rs1);
					}
					Label positive_shift, negative_shift, end;
					const Register rs2 = regalloc.MapRegister(op.rs2);
					Tbz(rs2, 31, &positive_shift);
					Cmn(rs2, 32);
					B(&negative_shift, ne);
					const Register rd = regalloc.MapRegister(op.rd);
					// rs2 == -32 => rd = 0 (logical) or 0/-1 (arith)
					if (op.op == shop_shld)
						// Logical shift
						//Lsr(rd, reg1, 31);
						Mov(rd, wzr);
					else
						// Arithmetic shift
						Asr(rd, reg1, 31);
					B(&end);

					Bind(&positive_shift);
					// rs2 >= 0 => left shift
					Lsl(rd, reg1, rs2);
					B(&end);

					Bind(&negative_shift);
					// rs2 < 0 => right shift
					Neg(w1, rs2);
					if (op.op == shop_shld)
						// Logical shift
						Lsr(rd, reg1, w1);
					else
						// Arithmetic shift
						Asr(rd, reg1, w1);
					Bind(&end);
				}
				break;

			case shop_test:
			case shop_seteq:
			case shop_setge:
			case shop_setgt:
			case shop_setae:
			case shop_setab:
				{
					const Register rs1 = regalloc.MapRegister(op.rs1);
					if (op.op == shop_test)
					{
						if (op.rs2.is_imm())
							Tst(rs1, op.rs2._imm);
						else
							Tst(rs1, regalloc.MapRegister(op.rs2));
					}
					else
					{
						if (op.rs2.is_imm())
							Cmp(rs1, op.rs2._imm);
						else
							Cmp(rs1, regalloc.MapRegister(op.rs2));
					}

					static const Condition shop_conditions[] = { eq, eq, ge, gt, hs, hi };

					Cset(regalloc.MapRegister(op.rd), shop_conditions[op.op - shop_test]);
				}
				break;
			case shop_setpeq:
				{
					Register reg1;
					Register reg2;
					if (op.rs1.is_imm())
					{
						Mov(w0, op.rs1.imm_value());
						reg1 = w0;
					}
					else
					{
						reg1 = regalloc.MapRegister(op.rs1);
					}
					if (op.rs2.is_imm())
					{
						Mov(w1, op.rs2.imm_value());
						reg2 = w1;
					}
					else
					{
						reg2 = regalloc.MapRegister(op.rs2);
					}
					Eor(w1, reg1, reg2);
					const Register rd = regalloc.MapRegister(op.rd);
					Mov(rd, wzr);
					Mov(w2, wzr);	// wzr not supported by csinc (?!)
					Tst(w1, 0xFF000000);
					Csinc(rd, rd, w2, ne);
					Tst(w1, 0x00FF0000);
					Csinc(rd, rd, w2, ne);
					Tst(w1, 0x0000FF00);
					Csinc(rd, rd, w2, ne);
					Tst(w1, 0x000000FF);
					Csinc(rd, rd, w2, ne);
				}
				break;

			case shop_mul_u16:
				{
					Register reg2;
					if (op.rs2.is_imm())
					{
						Mov(w0, op.rs2.imm_value());
						reg2 = w0;
					}
					else
					{
						reg2 = regalloc.MapRegister(op.rs2);
					}
					Uxth(w10, regalloc.MapRegister(op.rs1));
					Uxth(w11, reg2);
					Mul(regalloc.MapRegister(op.rd), w10, w11);
				}
				break;
			case shop_mul_s16:
				{
					Register reg2;
					if (op.rs2.is_imm())
					{
						Mov(w0, op.rs2.imm_value());
						reg2 = w0;
					}
					else
					{
						reg2 = regalloc.MapRegister(op.rs2);
					}
					Sxth(w10, regalloc.MapRegister(op.rs1));
					Sxth(w11, reg2);
					Mul(regalloc.MapRegister(op.rd), w10, w11);
				}
				break;
			case shop_mul_i32:
				{
					Register reg2;
					if (op.rs2.is_imm())
					{
						Mov(w0, op.rs2.imm_value());
						reg2 = w0;
					}
					else
					{
						reg2 = regalloc.MapRegister(op.rs2);
					}
					Mul(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1), reg2);
				}
				break;
			case shop_mul_u64:
			case shop_mul_s64:
				{
					Register reg2;
					if (op.rs2.is_imm())
					{
						Mov(w0, op.rs2.imm_value());
						reg2 = w0;
					}
					else
					{
						reg2 = regalloc.MapRegister(op.rs2);
					}
					const Register& rd_xreg = regalloc.MapRegister(op.rd).X();
					if (op.op == shop_mul_u64)
						Umull(rd_xreg, regalloc.MapRegister(op.rs1), reg2);
					else
						Smull(rd_xreg, regalloc.MapRegister(op.rs1), reg2);
					const Register& rd2_xreg = regalloc.MapRegister(op.rd2).X();
					Lsr(rd2_xreg, rd_xreg, 32);
				}
				break;

			case shop_pref:
				{
					Label not_sqw;
					if (op.rs1.is_imm())
						Mov(w0, op.rs1._imm);
					else
					{
						if (regalloc.IsAllocg(op.rs1))
							Lsr(w1, regalloc.MapRegister(op.rs1), 26);
						else
						{
							Ldr(w0, sh4_context_mem_operand(op.rs1._reg));
							Lsr(w1, w0, 26);
						}
						Cmp(w1, 0x38);
						B(&not_sqw, ne);
						if (regalloc.IsAllocg(op.rs1))
							Mov(w0, regalloc.MapRegister(op.rs1));
					}

					Mov(x1, x28);
					if (mmu_enabled())
					{
						// DavCast: memoized translation, no exception raised. On a translation error: translate
						// again and raise the exception (do_sqw_mmu_no_ex)
						Label sqDone;
						GenCallRuntime(sqWriteMmuFast);
						Tbnz(w0, 0, &sqDone);	// bool: only the low byte is defined
						GenSpills(curSpills);
						if (op.rs1.is_imm())
							Mov(w0, op.rs1._imm);
						else if (regalloc.IsAllocg(op.rs1))
							Mov(w0, regalloc.MapRegister(op.rs1));
						else
							Ldr(w0, sh4_context_mem_operand(op.rs1._reg));
						Mov(x1, x28);
						Mov(w2, block->vaddr + op.guest_offs - (op.delay_slot ? 1 : 0));	// pc
						GenCallRuntime(do_sqw_mmu_no_ex);
						Bind(&sqDone);
					}
					else if (mmu_enabled())
					{
						GenSpills(curSpills);
						Mov(w2, block->vaddr + op.guest_offs - (op.delay_slot ? 1 : 0));	// pc
						GenCallRuntime(do_sqw_mmu_no_ex);
					}
					else
					{
						Ldr(x9, sh4_context_mem_operand(&sh4ctx.doSqWrite));
						ccSave();
						Blr(x9);
						ccLoad();
					}
					Bind(&not_sqw);
				}
				break;

			case shop_ext_s8:
				Sxtb(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1));
				break;
			case shop_ext_s16:
				Sxth(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1));
				break;

			case shop_xtrct:
				{
					const Register rd = regalloc.MapRegister(op.rd);
					Register rs1;
					if (op.rs1.is_imm()) {
						rs1 = w1;
						Mov(rs1, op.rs1._imm);
					}
					else
					{
						rs1 = regalloc.MapRegister(op.rs1);
					}
					Register rs2;
					if (op.rs2.is_imm()) {
						rs2 = w2;
						Mov(rs2, op.rs2._imm);
					}
					else
					{
						rs2 = regalloc.MapRegister(op.rs2);
					}
					if (rd.Is(rs1))
					{
						verify(!rd.Is(rs2));
						Lsr(rd, rs1, 16);
						Lsl(w0, rs2, 16);
					}
					else
					{
						Lsl(rd, rs2, 16);
						Lsr(w0, rs1, 16);
					}
					Orr(rd, rd, w0);
				}
				break;

			//
			// FPU
			//

			case shop_fadd:
				binaryFop(&op, &MacroAssembler::Fadd);
				break;
			case shop_fsub:
				binaryFop(&op, &MacroAssembler::Fsub);
				break;
			case shop_fmul:
				binaryFop(&op, &MacroAssembler::Fmul);
				break;
			case shop_fdiv:
				binaryFop(&op, &MacroAssembler::Fdiv);
				break;

			case shop_fabs:
				Fabs(regalloc.MapVRegister(op.rd), regalloc.MapVRegister(op.rs1));
				break;
			case shop_fneg:
				Fneg(regalloc.MapVRegister(op.rd), regalloc.MapVRegister(op.rs1));
				break;
			case shop_fsqrt:
				Fsqrt(regalloc.MapVRegister(op.rd), regalloc.MapVRegister(op.rs1));
				break;

			case shop_fmac:
				Fmadd(regalloc.MapVRegister(op.rd), regalloc.MapVRegister(op.rs3), regalloc.MapVRegister(op.rs2), regalloc.MapVRegister(op.rs1));
				break;

			case shop_fsrra:
				Fsqrt(s0, regalloc.MapVRegister(op.rs1));
				Fmov(s1, 1.f);
				Fdiv(regalloc.MapVRegister(op.rd), s1, s0);
				break;

			case shop_fsetgt:
			case shop_fseteq:
				Fcmp(regalloc.MapVRegister(op.rs1), regalloc.MapVRegister(op.rs2));
				Cset(regalloc.MapRegister(op.rd), op.op == shop_fsetgt ? gt : eq);
				break;

			case shop_fsca:
				Mov(x1, reinterpret_cast<uintptr_t>(&sin_table));
				if (op.rs1.is_reg())
					Add(x1, x1, Operand(regalloc.MapRegister(op.rs1), UXTH, 3));
				else
					Add(x1, x1, Operand(op.rs1.imm_value() << 3));
				if (regalloc.IsAllocf(op.rd))
				{
					Ldp(regalloc.MapVRegister(op.rd, 0), regalloc.MapVRegister(op.rd, 1), MemOperand(x1));
				}
				else
				{
					Ldr(x2, MemOperand(x1));
					Str(x2, sh4_context_mem_operand(op.rd._reg));
				}
				break;

			// Double precision NEON, bit-identical to the canonical innerProduct() implementations
			// DavCast: single precision unless DAVCAST_FAST_FTRV=0
			case shop_fipr:
				if (config::DynarecFastMatrix && fastFtrv())
				{
					Add(x9, x28, op.rs1.reg_offset());
					Ld1(v0.V4S(), MemOperand(x9));
					if (op.rs1._reg != op.rs2._reg)
					{
						Add(x9, x28, op.rs2.reg_offset());
						Ld1(v1.V4S(), MemOperand(x9));
						Fmul(v0.V4S(), v0.V4S(), v1.V4S());
					}
					else
					{
						Fmul(v0.V4S(), v0.V4S(), v0.V4S());
					}
					Faddp(v0.V4S(), v0.V4S(), v0.V4S());
					Faddp(s0, v0.V2S());
					host_reg_to_shil_param(op.rd, s0);
					break;
				}
				Add(x9, x28, op.rs1.reg_offset());
				Ld1(v0.V4S(), MemOperand(x9));
				Fcvtl(v1.V2D(), v0.V2S());
				Fcvtl2(v2.V2D(), v0.V4S());
				if (op.rs1._reg != op.rs2._reg)
				{
					Add(x9, x28, op.rs2.reg_offset());
					Ld1(v5.V4S(), MemOperand(x9));
					Fcvtl(v3.V2D(), v5.V2S());
					Fcvtl2(v4.V2D(), v5.V4S());
					Fmul(v1.V2D(), v1.V2D(), v3.V2D());
					Fmul(v2.V2D(), v2.V2D(), v4.V2D());
				}
				else
				{
					Fmul(v1.V2D(), v1.V2D(), v1.V2D());
					Fmul(v2.V2D(), v2.V2D(), v2.V2D());
				}
				Faddp(d0, v1.V2D());
				Fadd(d0, d0, d2);
				Mov(d3, v2.V2D(), 1);
				Fadd(d0, d0, d3);
				Fcvt(s0, d0);
				host_reg_to_shil_param(op.rd, s0);
				break;

			case shop_ftrv:
				if (config::DynarecFastMatrix && fastFtrv())
				{
					Add(x9, x28, op.rs1.reg_offset());
					Ld1(v16.V4S(), MemOperand(x9));
					Add(x9, x28, op.rs2.reg_offset());
					Ld1(v0.V4S(), v1.V4S(), v2.V4S(), v3.V4S(), MemOperand(x9));
					Fmul(v18.V4S(), v0.V4S(), v16.S(), 0);
					Fmla(v18.V4S(), v1.V4S(), v16.S(), 1);
					Fmla(v18.V4S(), v2.V4S(), v16.S(), 2);
					Fmla(v18.V4S(), v3.V4S(), v16.S(), 3);
					Add(x9, x28, op.rd.reg_offset());
					St1(v18.V4S(), MemOperand(x9));
					break;
				}
				Add(x9, x28, op.rs1.reg_offset());
				Ld1(v0.V4S(), MemOperand(x9));
				Fcvtl(v16.V2D(), v0.V2S());
				Fcvtl2(v17.V2D(), v0.V4S());
				Add(x9, x28, op.rs2.reg_offset());
				Ld1(v0.V4S(), v1.V4S(), v2.V4S(), v3.V4S(), MemOperand(x9));
				Fcvtl(v4.V2D(), v0.V2S());
				Fcvtl2(v5.V2D(), v0.V4S());
				Fmul(v18.V2D(), v4.V2D(), d16, 0);
				Fmul(v19.V2D(), v5.V2D(), d16, 0);
				Fcvtl(v4.V2D(), v1.V2S());
				Fcvtl2(v5.V2D(), v1.V4S());
				Fmla(v18.V2D(), v4.V2D(), d16, 1);
				Fmla(v19.V2D(), v5.V2D(), d16, 1);
				Fcvtl(v4.V2D(), v2.V2S());
				Fcvtl2(v5.V2D(), v2.V4S());
				Fmla(v18.V2D(), v4.V2D(), d17, 0);
				Fmla(v19.V2D(), v5.V2D(), d17, 0);
				Fcvtl(v4.V2D(), v3.V2S());
				Fcvtl2(v5.V2D(), v3.V4S());
				Fmla(v18.V2D(), v4.V2D(), d17, 1);
				Fmla(v19.V2D(), v5.V2D(), d17, 1);
				Fcvtn(v0.V2S(), v18.V2D());
				Fcvtn2(v0.V4S(), v19.V2D());
				Add(x9, x28, op.rd.reg_offset());
				St1(v0.V4S(), MemOperand(x9));
				break;

			case shop_frswap:
				Add(x9, x28, op.rs1.reg_offset());
				Add(x10, x28, op.rd.reg_offset());
				Ld4(v0.V2D(), v1.V2D(), v2.V2D(), v3.V2D(), MemOperand(x9));
				Ld4(v4.V2D(), v5.V2D(), v6.V2D(), v7.V2D(), MemOperand(x10));
				St4(v4.V2D(), v5.V2D(), v6.V2D(), v7.V2D(), MemOperand(x9));
				St4(v0.V2D(), v1.V2D(), v2.V2D(), v3.V2D(), MemOperand(x10));
				break;

			case shop_cvt_f2i_t:
				{
					const VRegister& from = regalloc.MapVRegister(op.rs1);
					const Register& to = regalloc.MapRegister(op.rd);
					Fcvtzs(to, from);
					Mov(w0, 0x7FFFFF80);
					Cmp(to, w0);
					Mov(w0, 0x7FFFFFFF);
					Csel(to, w0, to, gt);
					Fcmp(from, from);
					Mov(w0, 0x80000000);
					Csel(to, to, w0, vc);
				}
				break;

			case shop_cvt_i2f_n:
			case shop_cvt_i2f_z:
				Scvtf(regalloc.MapVRegister(op.rd), regalloc.MapRegister(op.rs1));
				break;

			default:
				shil_chf[op.op](&op);
				break;
			}
			regalloc.OpEnd(&op);
		}
		regalloc.Cleanup();

		block->relink_offset = (u32)GetBuffer()->GetCursorOffset();
		block->relink_data = 0;
		block->mmuSlots = mmu_enabled();

		RelinkBlock(block);
		// DavCast: slow paths in the cold region if there is room for them (estimate), else after the block
		const bool cold = coldSplit() && !mmuSlowPaths.empty()
				&& GetBuffer()->GetCursorOffset() + COLD_HOT_MARGIN + mmuSlowPaths.size() * COLD_SLOW_PATH_MAX
						<= codeBuffer.getFreeSpace();
		if (!cold)
			GenMmuSlowPaths();

		Finalize();
		if (cold)
			GenMmuSlowPathsCold();
		jitWriteProtect(codeBuffer, true);
	}

	void canonStart(const shil_opcode *op)
	{
		CC_pars.clear();
	}

	void canonParam(const shil_opcode& op, const shil_param *prm, CanonicalParamType tp)
	{
		switch (tp)
		{

		case CPT_u32:
		case CPT_ptr:
		case CPT_f32:
		case CPT_sh4ctx:
		{
			CC_PS t = { tp, prm };
			CC_pars.push_back(t);
		}
		break;

		case CPT_u64rvL:
		case CPT_u32rv:
			host_reg_to_shil_param(*prm, w0);
			break;

		case CPT_u64rvH:
			Lsr(x10, x0, 32);
			host_reg_to_shil_param(*prm, w10);
			break;

		case CPT_f32rv:
			host_reg_to_shil_param(*prm, s0);
			break;
		}
	}

	void canonCall(const shil_opcode *op, void *function)
	{
		int regused = 0;
		int fregused = 0;

		// Args are pushed in reverse order by shil_canonical
		for (int i = CC_pars.size(); i-- > 0;)
		{
			verify(fregused < (int)call_fregs.size() && regused < (int)call_regs.size());
			const shil_param& prm = *CC_pars[i].prm;
			switch (CC_pars[i].type)
			{
			// push the params
			case CPT_u32:
				shil_param_to_host_reg(prm, *call_regs[regused++]);
				break;

			case CPT_f32:
				if (prm.is_reg())
					Fmov(*call_fregs[fregused], regalloc.MapVRegister(prm));
				else if (prm.is_imm())
					Fmov(*call_fregs[fregused], reinterpret_cast<const f32&>(prm._imm));
				else
					verify(prm.is_null());
				fregused++;
				break;

			case CPT_ptr:
				verify(prm.is_reg());
				// push the ptr itself
				Mov(*call_regs64[regused++], reinterpret_cast<uintptr_t>(prm.reg_ptr(sh4ctx)));
				break;

			case CPT_sh4ctx:
				Mov(*call_regs64[regused++], reinterpret_cast<uintptr_t>(&sh4ctx));
				break;

			case CPT_u32rv:
			case CPT_u64rvL:
			case CPT_u64rvH:
			case CPT_f32rv:
				// return values are handled in canonParam()
				break;
			}
		}
		GenCallRuntime((void (*)())function);
		for (const CC_PS& ccParam : CC_pars)
		{
			const shil_param& prm = *ccParam.prm;
			if (ccParam.type == CPT_ptr && prm.count() == 2 && regalloc.IsAllocf(prm) && (op->rd._reg == prm._reg || op->rd2._reg == prm._reg))
			{
				// fsca rd param is a pointer to a 64-bit reg so reload the regs if allocated
				Ldr(regalloc.MapVRegister(prm, 0), sh4_context_mem_operand(prm._reg));
				Ldr(regalloc.MapVRegister(prm, 1), sh4_context_mem_operand((Sh4RegType)(prm._reg + 1)));
			}
		}
	}

	MemOperand sh4_context_mem_operand(void *p)
	{
		u32 offset = (u8*)p - (u8*)&sh4ctx;
		verify((offset & 3) == 0 && offset <= 16380);	// FIXME 64-bit regs need multiple of 8 up to 32760
		return MemOperand(x28, offset);
	}
	MemOperand sh4_context_mem_operand(Sh4RegType reg)
	{
		u32 offset = getRegOffset(reg);
		verify((offset & 3) == 0 && offset <= 16380);	// FIXME 64-bit regs need multiple of 8 up to 32760
		return MemOperand(x28, offset);
	}

	void GenReadMemorySlow(u32 size)
	{
		Instruction *start_instruction = GetCursorAddress<Instruction *>();

		switch (size)
		{
		case 1:
			GenCallRuntime(addrspace::read8SX32);
			break;

		case 2:
			GenCallRuntime(addrspace::read16SX32);
			break;

		case 4:
			GenCallRuntime(addrspace::read32);
			break;

		case 8:
			GenCallRuntime(addrspace::read64);
			break;

		default:
			die("1..8 bytes");
			break;
		}
		EnsureCodeSize(start_instruction, read_memory_rewrite_size + (ccInReg ? 2 : 0));	// DavCast: + w18 store and load
	}

	void GenWriteMemorySlow(u32 size)
	{
		Instruction *start_instruction = GetCursorAddress<Instruction *>();

		switch (size)
		{
		case 1:
			Uxtb(w1, w1);
			GenCallRuntime(addrspace::write8);
			break;

		case 2:
			Uxth(w1, w1);
			GenCallRuntime(addrspace::write16);
			break;

		case 4:
			GenCallRuntime(addrspace::write32);
			break;

		case 8:
			GenCallRuntime(addrspace::write64);
			break;

		default:
			die("1..8 bytes");
			break;
		}
		EnsureCodeSize(start_instruction, write_memory_rewrite_size + (ccInReg ? 2 : 0));	// DavCast: + w18 store and load
	}

	void Mov_2ops(const Register& rd, uint64_t imm)
	{
		int ops = MoveImmediateHelper(this, rd, imm);
		verify(ops == 1 || ops == 2);
		if (ops == 1)
			Nop();
	}

	// DavCast: MMU block exit to a static target, fixed size so it can be relinked in place.
	// Unlinked: set pc, call the link stub (or no_update). Linked: branch to the target block; for translated targets
	// only if one of its two link tags (ASID | TLB epoch) is mmuLinkTag, else bl mmuRevalidateStub.
	// Short exits: a link that enters after the target's pc check doesn't store the pc, the target
	// stores it itself where it's needed (block check fail).
	// *cmpOffset: host offset from the block's code of the tag movz (the bl is MMU_TAG_BL_OFFSET bytes later), 0: none
	static constexpr int MMU_EXIT_SLOT = 17;	// instructions
	void GenMmuExit(RuntimeBlockInfo *block, u32 target, RuntimeBlockInfo *linked, u32 tag, u32 tag2, u32 *cmpOffset,
			DynaCode *linkStub, bool noLink)
	{
		ptrdiff_t start = GetBuffer()->GetCursorOffset();
		*cmpOffset = 0;
		const bool linkedMmu = linked != nullptr && mmu_enabled();
		if (!(linkedMmu && linked->mmuLinkOffset != 0))
		{
			Mov_2ops(w29, target);
			Str(w29, sh4_context_mem_operand(&sh4ctx.pc));
		}
		if (linkedMmu)
		{
			DynaCode *entry = (DynaCode *)((u8 *)linked->code + linked->mmuLinkOffset);
			if (fast_reg_lut[target >> 29] == 0)
			{
				// DavCast: pc-relative load of mmuLinkTag (adrp + ldr) instead of a 64-bit address mov + ldr.
				// The code is generated in place, so the RX address of the adrp is known here.
				{
					const uintptr_t tagAddr = reinterpret_cast<uintptr_t>(&mmuLinkTag);
					const uintptr_t pcRx = reinterpret_cast<uintptr_t>(CC_RW2RX(GetCursorAddress<void *>()));
					const int64_t pageDelta = (int64_t)(tagAddr >> 12) - (int64_t)(pcRx >> 12);
					verify(pageDelta >= -(1 << 20) && pageDelta < (1 << 20));
					vixl::ExactAssemblyScope scope(this, 2 * kInstructionSize);
					adrp(x0, pageDelta);
					ldr(w0, MemOperand(x0, tagAddr & 0xfff));
				}
				// block code offset: compiling, the buffer starts at the block; relinking, at code + relink_offset
				const uintptr_t base = block->code == nullptr ? 0
						: GetBuffer()->GetStartAddress<uintptr_t>() - reinterpret_cast<uintptr_t>(block->code);
				const ptrdiff_t cmpAt = GetBuffer()->GetCursorOffset();
				*cmpOffset = (u32)(base + cmpAt);
				// fixed layout: movz/movk tag, cmp, movz/movk tag2, ccmp (tag2 if the first differs), b.ne over the b,
				// b entry, bl mmuRevalidateStub (rdv_MmuRevalidate finds the exit by the bl at the first movz +
				// MMU_TAG_BL_OFFSET, MmuPatchTag rewrites both tags). A b.eq can't reach every block (+-1 MB)
				{
					vixl::ExactAssemblyScope scope(this, 7 * kInstructionSize);
					movz(w1, tag & 0xffff);
					movk(w1, tag >> 16, 16);
					cmp(w0, w1);
					movz(w2, tag2 & 0xffff);
					movk(w2, tag2 >> 16, 16);
					ccmp(w0, w2, ZFlag, ne);
					b(2, ne);
				}
				GenBranch(entry);
				verify(GetBuffer()->GetCursorOffset() == cmpAt + MMU_TAG_BL_OFFSET);
				GenCall(mmuRevalidateStub);
			}
			else
			{
				GenBranch(entry);
			}
		}
		else if (mmu_enabled() && sh4ctx.CpuRunning && !noLink)
			GenCall(linkStub);
		else
			GenBranch(arm64_no_update);
		while (GetBuffer()->GetCursorOffset() - start < MMU_EXIT_SLOT * 4)
			Nop();
		verify(GetBuffer()->GetCursorOffset() - start == MMU_EXIT_SLOT * 4);
	}

	u32 RelinkBlock(RuntimeBlockInfo *block)
	{
		ptrdiff_t start_offset = GetBuffer()->GetCursorOffset();
		// The CpuRunning tests are needed when transitioning to disabled mmu
		switch (block->BlockType)
		{

		case BET_StaticJump:
		case BET_StaticCall:
			// next_pc = block->BranchBlock;
			if (block->mmuSlots)
			{
				GenMmuExit(block, block->BranchBlock, block->pBranchBlock, block->mmuBranchTag, block->mmuBranchTag2, &block->mmuBranchCmp,
						linkBlockGenericStub, block->temp_block || block->mmuNoLinkBranch);
				break;
			}
#ifndef NO_BLOCK_LINKING
			if (block->pBranchBlock != NULL)
			{
				GenBranch((DynaCode *)block->pBranchBlock->code);
				Nop();
				Nop();
				Nop();
			}
			else
			{
				if (!mmu_enabled() && sh4ctx.CpuRunning)
				{
					GenCall(linkBlockGenericStub);
					Nop();
					Nop();
					Nop();
				}
				else
#else
			{
#endif
				{
					Mov_2ops(w29, block->BranchBlock);
					Str(w29, sh4_context_mem_operand(&sh4ctx.pc));
					GenBranch(arm64_no_update);
				}
			}
			break;

		case BET_Cond_0:
		case BET_Cond_1:
			{
				// next_pc = next_pc_value;
				// if (*jdyn == 0)
				//   next_pc = branch_pc_value;

				if (block->has_jcond)
					Ldr(w11, sh4_context_mem_operand(&sh4ctx.jdyn));
				else
					Ldr(w11, sh4_context_mem_operand(&sh4ctx.sr.T));

				Cmp(w11, block->BlockType & 1);

				Label branch_not_taken;

				B(ne, &branch_not_taken);
				if (block->mmuSlots)
				{
					GenMmuExit(block, block->BranchBlock, block->pBranchBlock, block->mmuBranchTag, block->mmuBranchTag2, &block->mmuBranchCmp,
							linkBlockBranchStub, block->temp_block || block->mmuNoLinkBranch);
					Bind(&branch_not_taken);
					GenMmuExit(block, block->NextBlock, block->pNextBlock, block->mmuNextTag, block->mmuNextTag2, &block->mmuNextCmp,
							linkBlockNextStub, block->temp_block || block->mmuNoLinkNext);
					break;
				}
#ifndef NO_BLOCK_LINKING
				if (block->pBranchBlock != NULL)
				{
					GenBranch((DynaCode *)block->pBranchBlock->code);
					Nop();
					Nop();
					Nop();
				}
				else
				{
					if (!mmu_enabled() && sh4ctx.CpuRunning)
					{
						GenCall(linkBlockBranchStub);
						Nop();
						Nop();
						Nop();
					}
					else
#else
				{
#endif
					{
						Mov_2ops(w29, block->BranchBlock);
						Str(w29, sh4_context_mem_operand(&sh4ctx.pc));
						GenBranch(arm64_no_update);
					}
				}

				Bind(&branch_not_taken);

#ifndef NO_BLOCK_LINKING
				if (block->pNextBlock != NULL)
				{
					GenBranch((DynaCode *)block->pNextBlock->code);
					Nop();
					Nop();
					Nop();
				}
				else
				{
					if (!mmu_enabled() && sh4ctx.CpuRunning)
					{
						GenCall(linkBlockNextStub);
						Nop();
						Nop();
						Nop();
					}
					else
#else
				{
#endif
					{
						Mov_2ops(w29, block->NextBlock);
						Str(w29, sh4_context_mem_operand(&sh4ctx.pc));
						GenBranch(arm64_no_update);
					}
				}
			}
			break;

		case BET_DynamicJump:
		case BET_DynamicCall:
		case BET_DynamicRet:
			// next_pc = *jdyn;

			Str(w29, sh4_context_mem_operand(&sh4ctx.pc));
			if (!mmu_enabled() && sh4ctx.CpuRunning)
			{
				ptrdiff_t start = GetBuffer()->GetCursorOffset();
				// TODO Call no_update instead (and check CpuRunning less frequently?)
				Sub(x2, x28, offsetof(Sh4RCB, cntx));	// 3 ops
				if (RAM_SIZE == 32_MB)
					Ubfx(w1, w29, 1, 24);
				else
					Ubfx(w1, w29, 1, 23);
				Ldr(x15, MemOperand(x2, x1, LSL, 3));	// Get block entry point
				Br(x15);
				// sadly no any easy way to check this at compile time
				verify(GetBuffer()->GetCursorOffset() - start == 6 * 4);
			}
			else
			{
				GenBranch(arm64_no_update);
				for (int i = 0 ; i < 5; i++)
					Nop();
			}

			break;

		case BET_DynamicIntr:
		case BET_StaticIntr:
			if (block->BlockType == BET_StaticIntr)
				// next_pc = next_pc_value;
				Mov(w29, block->NextBlock);
			// else next_pc = *jdyn (already in w29)

			Str(w29, sh4_context_mem_operand(&sh4ctx.pc));

			GenCallRuntime(UpdateINTC);

			Ldr(w29, sh4_context_mem_operand(&sh4ctx.pc));
			GenBranch(arm64_no_update);

			break;

		default:
			die("Invalid block end type");
		}

		return GetBuffer()->GetCursorOffset() - start_offset;
	}

	void Finalize(bool rewrite = false)
	{
		Label code_end;
		Bind(&code_end);

		FinalizeCode();

		if (!rewrite)
		{
			block->code = GetBuffer()->GetStartAddress<DynarecCodeEntryPtr>();
			block->host_code_size = GetBuffer()->GetSizeInBytes();
			block->host_opcodes = GetLabelAddress<u32*>(&code_end) - GetBuffer()->GetStartAddress<u32*>();

			codeBuffer.advance(block->host_code_size);
		}

		// Flush and invalidate caches
		virtmem::flush_cache(
			CC_RW2RX(GetBuffer()->GetStartAddress<void*>()), CC_RW2RX(GetBuffer()->GetEndAddress<void*>()),
			GetBuffer()->GetStartAddress<void*>(), GetBuffer()->GetEndAddress<void*>());
#if 0
		if (rewrite && block != NULL)
		{
			INFO_LOG(DYNAREC, "BLOCK %08x", block->vaddr);
			Instruction* instr_start = (Instruction*)block->code;
//			Instruction* instr_end = GetLabelAddress<Instruction*>(&code_end);
			Instruction* instr_end = (Instruction*)((u8 *)block->code + block->host_code_size);
			Decoder decoder;
			Disassembler disasm;
			decoder.AppendVisitor(&disasm);
			Instruction* instr;
			for (instr = instr_start; instr < instr_end; instr += kInstructionSize) {
				decoder.Decode(instr);
				INFO_LOG(DYNAREC, "VIXL  %p:  %s",
						   reinterpret_cast<void*>(instr),
						   disasm.GetOutput());
			}
		}
#endif
	}

	void GenMainloop()
	{
		Label no_update;
		Label intc_sched;
		Label end_mainloop;
		ccInReg = true;

		// int arm64_intc_sched(u32 pc, int cycle_counter)
		blockmap::onStubRegion("start", CC_RW2RX(GetCursorAddress<void *>()));	// DavCast: TEMPORARY diagnostics
		arm64_intc_sched = GetCursorAddress<DynaCode *>();
		verify((void *)arm64_intc_sched == codeBuffer.getBase());
		B(&intc_sched);

		// Not yet compiled block stub
		// WARNING: this function must be at a fixed address, or transitioning to mmu will fail (switch)
		rdv_SetFailedToFindBlockHandler((void (*)())CC_RW2RX(GetCursorAddress<uintptr_t>()));
		if (mmu_enabled())
		{
			GenCallRuntime(rdv_FailedToFindBlock_pc);
		}
		else
		{
			Mov(w0, w29);
			GenCallRuntime(rdv_FailedToFindBlock);
		}
		Br(x0);

		//
		// void mainloop(void *context)
		//
		mainloop = (void (*)(void *))CC_RW2RX(GetCursorAddress<uintptr_t>());
		// For stack unwinding purposes, we pretend that the entire code block is just one function, with the same
		// unwinding instructions everywhere. This isn't true until the end of the following prolog, but exceptions
		// can only be thrown by called functions so this is good enough.
		unwinder.start(codeBuffer.getBase());

		// Save registers
		Stp(x19, x20, MemOperand(sp, -160, PreIndex));
		unwinder.allocStack(0, 160);
		unwinder.saveReg(0, x19, 160);
		unwinder.saveReg(0, x20, 152);
		Stp(x21, x22, MemOperand(sp, 16));
		unwinder.saveReg(0, x21, 144);
		unwinder.saveReg(0, x22, 136);
		Stp(x23, x24, MemOperand(sp, 32));
		unwinder.saveReg(0, x23, 128);
		unwinder.saveReg(0, x24, 120);
		Stp(x25, x26, MemOperand(sp, 48));
		unwinder.saveReg(0, x25, 112);
		unwinder.saveReg(0, x26, 104);
		Stp(x27, x28, MemOperand(sp, 64));
		unwinder.saveReg(0, x27, 96);
		unwinder.saveReg(0, x28, 88);
		Stp(d14, d15, MemOperand(sp, 80));
		unwinder.saveReg(0, d14, 80);
		unwinder.saveReg(0, d15, 72);
		Stp(d8, d9, MemOperand(sp, 96));
		unwinder.saveReg(0, d8, 64);
		unwinder.saveReg(0, d9, 56);
		Stp(d10, d11, MemOperand(sp, 112));
		unwinder.saveReg(0, d10, 48);
		unwinder.saveReg(0, d11, 40);
		Stp(d12, d13, MemOperand(sp, 128));
		unwinder.saveReg(0, d12, 32);
		unwinder.saveReg(0, d13, 24);
		Stp(x29, x30, MemOperand(sp, 144));
		unwinder.saveReg(0, x29, 16);
		unwinder.saveReg(0, x30, 8);

		Sub(x0, x0, sizeof(Sh4Context));
		Label reenterLabel;
		if (mmu_enabled())
		{
			// Push context
			Stp(x0, x1, MemOperand(sp, -16, PreIndex));
			unwinder.allocStack(0, 16);

			Ldr(x0, reinterpret_cast<uintptr_t>(&jmp_stack));
			Mov(x1, sp);
			Str(x1, MemOperand(x0));

			Bind(&reenterLabel);
			Ldr(x28, MemOperand(sp));	// Set context
			if (mmuwin::enabled())
				loadMmuWinBase();	// DavCast: x27 is the direct MMU window, the LUT is addressed directly
			else
				Mov(x27, reinterpret_cast<uintptr_t>(mmuAddressLUT));
		}
		else
		{
			// Use x28 as sh4 context pointer
			Mov(x28, x0);
			// DavCast: x27 is the base of the sh4 memory space for fast memory accesses
			Add(x27, x28, sizeof(Sh4Context));
		}
		Label do_interrupts;

		ccLoad();

		// w29 is next_pc
		Ldr(w29, MemOperand(x28, offsetof(Sh4Context, pc)));

		//
		// void arm64_no_update()
		//
		blockmap::onStubRegion("no_update", CC_RW2RX(GetCursorAddress<void *>()));	// DavCast: TEMPORARY diagnostics
		Bind(&no_update);				// next_pc _MUST_ be on w29
		if (mmu_enabled())
			GenDynCounter(DcDispatch);	// DavCast: TEMPORARY diagnostics

		Ldr(w0, MemOperand(x28, offsetof(Sh4Context, CpuRunning)));
		Cbz(w0, &end_mainloop);
		if (!mmu_enabled())
		{
			Sub(x2, x28, offsetof(Sh4RCB, cntx));
			if (RAM_SIZE == 32_MB)
				Ubfx(w1, w29, 1, 24);	// 24+1 bits: 32 MB
			else if (RAM_SIZE == 16_MB)
				Ubfx(w1, w29, 1, 23);	// 23+1 bits: 16 MB
			else
				die("Unsupported RAM_SIZE");
			Ldr(x0, MemOperand(x2, x1, LSL, 3));
		}
		else
		{
#ifdef FAST_MMU
			// DavCast: inline dispatch fast path under Full MMU.
			// Resolves the target without leaving JIT code when the pc is in P1/P2/P4 (identity)
			// or hits the instruction translation memo. Anything else uses the C++ slow path.
			Label slowPath;
			Label havePaddr;
			Label notMemo;
			Tbnz(w29, 0, &slowPath);			// odd pc: WinCE syscall hooks / address error
			Lsr(w1, w29, 12);					// vpn
			And(w2, w1, MMU_INSTR_MEMO_SIZE - 1);
			Mov(x4, reinterpret_cast<uintptr_t>(mmuInstrMemo));
			Add(x4, x4, Operand(x2, LSL, 3));	// sizeof(MmuInstrMemoEntry) == 8
			Ldp(w2, w3, MemOperand(x4));		// w2 = vpn tag, w3 = ppn base
			Cmp(w2, w1);
			B(&notMemo, ne);
			And(w2, w29, 0xfff);
			Orr(w0, w3, w2);
			B(&havePaddr);
			Bind(&notMemo);
			Lsr(w1, w29, 29);					// region: P1=4, P2=5, P4=7 are identity-mapped
			Mov(w2, 0xB0);
			Lsr(w2, w2, w1);
			Tbz(w2, 0, &slowPath);
			Mov(w0, w29);
			Bind(&havePaddr);
			Sub(x2, x28, offsetof(Sh4RCB, cntx));
			Ubfx(w1, w0, 1, __builtin_ctz(FPCB_SIZE));
			Ldr(x0, MemOperand(x2, x1, LSL, 3));
			Br(x0);
			Bind(&slowPath);
#endif
			Mov(w0, w29);
			GenCallRuntime(bm_GetCodeByVAddr);
		}
		Br(x0);

		blockmap::onStubRegion("end_mainloop", CC_RW2RX(GetCursorAddress<void *>()));	// DavCast: TEMPORARY diagnostics
		Bind(&end_mainloop);
		ccSave();
		if (mmu_enabled())
			// Pop context
			Add(sp, sp, 16);
		// Restore registers
		Ldp(x29, x30, MemOperand(sp, 144));
		Ldp(d12, d13, MemOperand(sp, 128));
		Ldp(d10, d11, MemOperand(sp, 112));
		Ldp(d8, d9, MemOperand(sp, 96));
		Ldp(d14, d15, MemOperand(sp, 80));
		Ldp(x27, x28, MemOperand(sp, 64));
		Ldp(x25, x26, MemOperand(sp, 48));
		Ldp(x23, x24, MemOperand(sp, 32));
		Ldp(x21, x22, MemOperand(sp, 16));
		Ldp(x19, x20, MemOperand(sp, 160, PostIndex));
		Ret();

		//
		// int arm64_intc_sched(u32 pc, u32 cycle_counter)
		//
		blockmap::onStubRegion("intc_sched", CC_RW2RX(GetCursorAddress<void *>()));	// DavCast: TEMPORARY diagnostics
		Bind(&intc_sched);	// w0 is pc, w1 is cycle_counter (DavCast: in w18 if ccInReg, updated on return)

		Str(w0, sh4_context_mem_operand(&sh4ctx.pc));
		// Add timeslice to cycle counter
		if (ccInReg)
		{
			Add(w18, w18, SH4_TIMESLICE);
			Str(w18, sh4_context_mem_operand(&sh4ctx.cycle_counter));
		}
		else
		{
			Add(w1, w1, SH4_TIMESLICE);
			Str(w1, sh4_context_mem_operand(&sh4ctx.cycle_counter));
		}
		Ldr(w0, sh4_context_mem_operand(&sh4ctx.CpuRunning));
		Cbz(w0, &end_mainloop);
		Mov(x29, lr);				// Save link register in case we return
		GenCallRuntime(UpdateSystem_INTC);	// reloads w18 if ccInReg
		Cbnz(w0, &do_interrupts);
		Mov(lr, x29);
		if (!ccInReg)
			Ldr(w0, sh4_context_mem_operand(&sh4ctx.cycle_counter));
		Ret();

		Bind(&do_interrupts);
		Ldr(w29, sh4_context_mem_operand(&sh4ctx.pc));
		B(&no_update);

		//
		// Exception handler
		//
		Label handleExceptionLabel;
		blockmap::onStubRegion("exception", CC_RW2RX(GetCursorAddress<void *>()));	// DavCast: TEMPORARY diagnostics
		Bind(&handleExceptionLabel);
		if (mmu_enabled())
		{
			Ldr(x0, reinterpret_cast<uintptr_t>(&jmp_stack));
			Ldr(x1, MemOperand(x0));
			Mov(sp, x1);
			B(&reenterLabel);
		}

		// MMU Block check: SR.FD == 1 (FPU enabled)
		// w0: vaddr
		checkBlockFpu = GetCursorAddress<DynaCode *>();
		Label fpu_enabled;
		Ldr(w10, sh4_context_mem_operand(&sh4ctx.sr.status));
		Tbz(w10, 15, &fpu_enabled);			// test SR.FD bit

		// DavCast: entry point for inlined FPU checks (w0: vaddr), only reached when SR.FD == 1
		checkBlockFpuFail = GetCursorAddress<DynaCode *>();
		Mov(w1, Sh4Ex_FpuDisabled);	// exception code
		GenCallRuntime(Do_Exception);
		Ldr(w29, sh4_context_mem_operand(&sh4ctx.pc));
		B(&no_update);
		Bind(&fpu_enabled);
		Ret();

		// MMU Block check: pc == vaddr
		// w0: vaddr, w1: addr
		checkBlockAddr = GetCursorAddress<DynaCode *>();
		Ldr(w2, sh4_context_mem_operand(&sh4ctx.pc));
		Cmp(w2, w0);
		Mov(w0, w1);
		Label blockCheckFailLabel;
		B(&blockCheckFailLabel, ne);
		Ret();

		// Block check fail
		// w0: addr
		blockmap::onStubRegion("blockcheckfail", CC_RW2RX(GetCursorAddress<void *>()));	// DavCast: TEMPORARY diagnostics
		Bind(&blockCheckFailLabel);
		GenCallRuntime(rdv_BlockCheckFail);
		if (mmu_enabled())
		{
			Label jumpblockLabel;
			Cbnz(x0, &jumpblockLabel);
			Ldr(w0, sh4_context_mem_operand(&sh4ctx.pc));
			GenCallRuntime(bm_GetCodeByVAddr);
			Bind(&jumpblockLabel);
		}
		Br(x0);

		// Block linking stubs
		blockmap::onStubRegion("linkstubs", CC_RW2RX(GetCursorAddress<void *>()));	// DavCast: TEMPORARY diagnostics
		linkBlockBranchStub = GetCursorAddress<DynaCode *>();
		Label linkBlockShared;
		Mov(w1, 1);
		B(&linkBlockShared);

		linkBlockNextStub = GetCursorAddress<DynaCode *>();
		Mov(w1, 0);
		B(&linkBlockShared);

		linkBlockGenericStub = GetCursorAddress<DynaCode *>();
		Mov(w1, w29);	// djump/pc -> in case we need it ..

		Bind(&linkBlockShared);
		Sub(x0, lr, 4);	// go before the call
		GenCallRuntime(rdv_LinkBlock);	// returns an RX addr
		Br(x0);

		// DavCast: linked MMU exit with a stale link tag. rdv_MmuRevalidate returns the target's RX link entry,
		// or nullptr: no_update with the pc it stored
		blockmap::onStubRegion("mmureval", CC_RW2RX(GetCursorAddress<void *>()));	// DavCast: TEMPORARY diagnostics
		mmuRevalidateStub = GetCursorAddress<DynaCode *>();
		Sub(x0, lr, 4);
		GenCallRuntime(rdv_MmuRevalidate);
		Label revalNoUpdate;
		Cbz(x0, &revalNoUpdate);
		Br(x0);
		Bind(&revalNoUpdate);
		Ldr(w29, sh4_context_mem_operand(&sh4ctx.pc));
		B(&no_update);

		// Store Queue write handlers
		Label writeStoreQueue32Label;
		blockmap::onStubRegion("storequeue", CC_RW2RX(GetCursorAddress<void *>()));	// DavCast: TEMPORARY diagnostics
		Bind(&writeStoreQueue32Label);
		Lsr(x7, x0, 26);
		Cmp(x7, 0x38);
		GenStubTailCall(addrspace::write32, Condition::ne);
		And(x0, x0, 0x3f);
		Str(w1, MemOperand(x28, x0));
		Ret();

		Label writeStoreQueue64Label;
		Bind(&writeStoreQueue64Label);
		Lsr(x7, x0, 26);
		Cmp(x7, 0x38);
		GenStubTailCall(addrspace::write64, Condition::ne);
		And(x0, x0, 0x3f);
		Str(x1, MemOperand(x28, x0));
		Ret();

		blockmap::onStubRegion("slowpaths", CC_RW2RX(GetCursorAddress<void *>()));	// DavCast: TEMPORARY diagnostics
		// DavCast: out-of-line slow path stubs for faulting fast memory accesses (see rewrite())
		// Called with bl from the block: w0 is the sh4 address, w1/x1 the value to write.
		// Tail branch so the handler returns directly to the block.
		Label readMemorySlowLabel[4];
		Label writeMemorySlowLabel[4];
		Bind(&readMemorySlowLabel[0]);
		GenStubTailCall(addrspace::read8SX32);
		Bind(&readMemorySlowLabel[1]);
		GenStubTailCall(addrspace::read16SX32);
		Bind(&readMemorySlowLabel[2]);
		GenStubTailCall(addrspace::read32);
		Bind(&readMemorySlowLabel[3]);
		GenStubTailCall(addrspace::read64);
		Bind(&writeMemorySlowLabel[0]);
		Uxtb(w1, w1);
		GenStubTailCall(addrspace::write8);
		Bind(&writeMemorySlowLabel[1]);
		Uxth(w1, w1);
		GenStubTailCall(addrspace::write16);
		Bind(&writeMemorySlowLabel[2]);
		GenStubTailCall(addrspace::write32);
		Bind(&writeMemorySlowLabel[3]);
		GenStubTailCall(addrspace::write64);

		blockmap::onStubRegion("directstubs", CC_RW2RX(GetCursorAddress<void *>()));	// DavCast: TEMPORARY diagnostics
		// DavCast: slow path stubs for the direct memory accesses.
		// Called with bl from the block. Move the address to w0 and the value to w1/x1,
		// then tail branch so the handler returns directly to the block.
		static const Register directRegs[DirectRegCount] = { w0, w19, w20, w21, w22, w23, w24, w25, w26 };
		static const Register valueRegs[DirectRegCount] = { w1, w19, w20, w21, w22, w23, w24, w25, w26 };
		static const VRegister valueFRegs[DirectValueCount - DirectRegCount] = { vixl::aarch64::s8, vixl::aarch64::s9, vixl::aarch64::s10, vixl::aarch64::s11, vixl::aarch64::s12, vixl::aarch64::s13, vixl::aarch64::s14, vixl::aarch64::s15 };
		memset(readDirectStub, 0, sizeof(readDirectStub));
		memset(writeDirectStub, 0, sizeof(writeDirectStub));
		for (int a = 0; a < DirectRegCount; a++)
		{
			for (int size = 0; size < 4; size++)
			{
				readDirectStub[size][a] = GetCursorAddress<DynaCode *>();
				if (a != 0)
					Mov(w0, directRegs[a]);
				B(&readMemorySlowLabel[size]);
			}
			for (int size = 0; size < 4; size++)
			{
				for (int v = 0; v < DirectValueCount; v++)
				{
					if (size == 3 && v != 0)
						continue;	// 64-bit values are always in x1
					if (size != 2 && v >= DirectRegCount)
						continue;	// float values are always 32-bit
					writeDirectStub[size][a][v] = GetCursorAddress<DynaCode *>();
					if (a != 0)
						Mov(w0, directRegs[a]);
					if (v >= DirectRegCount)
						Fmov(w1, valueFRegs[v - DirectRegCount]);
					else if (v != 0)
						Mov(w1, valueRegs[v]);
					if (size == 2)
						B(&writeStoreQueue32Label);
					else if (size == 3)
						B(&writeStoreQueue64Label);
					else
						B(&writeMemorySlowLabel[size]);
				}
			}
		}

		blockmap::onStubRegion("ocrstubs", CC_RW2RX(GetCursorAddress<void *>()));	// DavCast: TEMPORARY diagnostics
		// DavCast: on-chip RAM access, address in w0, value in w1/x1. Uses x2, x3 only.
		//   offset = ((addr >> (CCR.OIX ? 13 : 1)) & 0x1000) | (addr & 0xfff)	(see onChipRamOffset)
		// Not area 7 or CCR.ORA clear: generic slow path (store queue check for 32/64-bit writes, like the direct stubs)
		Label ocrReadLabel[4];
		Label ocrWriteLabel[4];
		for (int write = 0; write < 2; write++)
		{
			for (int size = 0; size < 4; size++)
			{
				Label& fallback = write ? (size == 2 ? writeStoreQueue32Label : size == 3 ? writeStoreQueue64Label : writeMemorySlowLabel[size])
						: readMemorySlowLabel[size];
				Bind(write ? &ocrWriteLabel[size] : &ocrReadLabel[size]);
				Lsr(w2, w0, 26);
				Cmp(w2, 0x1f);
				B(&fallback, ne);
				Mov(x2, reinterpret_cast<uintptr_t>(&CCN_CCR.reg_data));
				Ldr(w2, MemOperand(x2));
				Tbz(w2, 5, &fallback);		// CCR.ORA
				Label oix1, offsetDone;
				Tbnz(w2, 7, &oix1);		// CCR.OIX
				Lsr(w3, w0, 1);
				B(&offsetDone);
				Bind(&oix1);
				Lsr(w3, w0, 13);
				Bind(&offsetDone);
				And(w3, w3, 0x1000);
				Bfxil(w3, w0, 0, 12);
				Mov(x2, reinterpret_cast<uintptr_t>(getOnChipRam()));
				const MemOperand mem(x2, x3);
				if (!write)
				{
					switch (size)
					{
					case 0: Ldrsb(w0, mem); break;
					case 1: Ldrsh(w0, mem); break;
					case 2: Ldr(w0, mem); break;
					case 3: Ldr(x0, mem); break;
					}
				}
				else
				{
					switch (size)
					{
					case 0: Strb(w1, mem); break;
					case 1: Strh(w1, mem); break;
					case 2: Str(w1, mem); break;
					case 3: Str(x1, mem); break;
					}
				}
				Ret();
			}
		}
		blockmap::onStubRegion("ocrdirectstubs", CC_RW2RX(GetCursorAddress<void *>()));	// DavCast: TEMPORARY diagnostics
		memset(ocrReadDirectStub, 0, sizeof(ocrReadDirectStub));
		memset(ocrWriteDirectStub, 0, sizeof(ocrWriteDirectStub));
		for (int a = 0; a < DirectRegCount; a++)
		{
			for (int size = 0; size < 4; size++)
			{
				ocrReadDirectStub[size][a] = GetCursorAddress<DynaCode *>();
				if (a != 0)
					Mov(w0, directRegs[a]);
				B(&ocrReadLabel[size]);
			}
			for (int size = 0; size < 4; size++)
			{
				for (int v = 0; v < DirectValueCount; v++)
				{
					if (size == 3 && v != 0)
						continue;	// 64-bit values are always in x1
					if (size != 2 && v >= DirectRegCount)
						continue;	// float values are always 32-bit
					ocrWriteDirectStub[size][a][v] = GetCursorAddress<DynaCode *>();
					if (a != 0)
						Mov(w0, directRegs[a]);
					if (v >= DirectRegCount)
						Fmov(w1, valueFRegs[v - DirectRegCount]);
					else if (v != 0)
						Mov(w1, valueRegs[v]);
					B(&ocrWriteLabel[size]);
				}
			}
		}

		blockmap::onStubRegion("end", CC_RW2RX(GetCursorAddress<void *>()));	// DavCast: TEMPORARY diagnostics
		FinalizeCode();
		codeBuffer.advance(GetBuffer()->GetSizeInBytes());

		size_t unwindSize = unwinder.end(codeBuffer.getSize() - 128, (ptrdiff_t)CC_RW2RX(0));
		verify(unwindSize <= 128);

		arm64_no_update = GetLabelAddress<DynaCode *>(&no_update);
		handleException = (void (*)())CC_RW2RX(GetLabelAddress<uintptr_t>(&handleExceptionLabel));
		blockCheckFail = GetLabelAddress<DynaCode *>(&blockCheckFailLabel);
		writeStoreQueue32 = GetLabelAddress<DynaCode *>(&writeStoreQueue32Label);
		writeStoreQueue64 = GetLabelAddress<DynaCode *>(&writeStoreQueue64Label);
		for (int i = 0; i < 4; i++)
		{
			readMemorySlowStub[i] = GetLabelAddress<DynaCode *>(&readMemorySlowLabel[i]);
			writeMemorySlowStub[i] = GetLabelAddress<DynaCode *>(&writeMemorySlowLabel[i]);
			ocrReadStub[i] = GetLabelAddress<DynaCode *>(&ocrReadLabel[i]);
			ocrWriteStub[i] = GetLabelAddress<DynaCode *>(&ocrWriteLabel[i]);
		}
		
		// Flush and invalidate caches
		virtmem::flush_cache(
			CC_RW2RX(GetBuffer()->GetStartAddress<void*>()), CC_RW2RX(GetBuffer()->GetEndAddress<void*>()),
			GetBuffer()->GetStartAddress<void*>(), GetBuffer()->GetEndAddress<void*>());
	}

	// Only used by rewrite(): replaces the faulting str with a single call
	void GenWriteStoreQueue(u32 size)
	{
		if (size == 4)
			GenCall(writeStoreQueue32);
		else
			GenCall(writeStoreQueue64);
	}

	// DavCast: only used by rewrite(): replaces the ubfx and the faulting ldr/str of a direct access
	void GenDirectStubCall(DynaCode *stub, bool read, bool fp, u32 size, u32 rt)
	{
		GenCall(stub);
		if (!read || rt == 0)
			Nop();
		else if (fp)
			Fmov(SRegister(rt), w0);
		else if (size == 8)
			Mov(XRegister(rt), x0);
		else
			Mov(WRegister(rt), w0);
	}

	// Only used by rewrite(): replaces the faulting ldr/str with a single call to the slow path stub
	void GenMemorySlowStubCall(bool read, u32 size)
	{
		const int index = size == 1 ? 0 : size == 2 ? 1 : size == 4 ? 2 : 3;
		GenCall(read ? readMemorySlowStub[index] : writeMemorySlowStub[index]);
	}

private:
	// Runtime branches/calls need to be adjusted if rx space is different to rw space.
	// Therefore can't mix GenBranch with GenBranchRuntime!

	// DavCast: lazy write-back: store the dirty registers of the current memory op (they stay valid in their host registers)
	void GenSpills(const std::vector<Spill>& spills)
	{
		for (const Spill& sp : spills)
		{
			if (sp.fp)
				Str(VRegister(sp.host, 32), sh4_context_mem_operand(sp.reg));
			else
				Str(Register(sp.host, 32), sh4_context_mem_operand(sp.reg));
		}
	}

	// DavCast: with the cycle counter in w18, store it before calling C code and reload it after
	void ccSave()
	{
		if (ccInReg)
			Str(w18, sh4_context_mem_operand(&sh4ctx.cycle_counter));
	}
	void ccLoad()
	{
		if (ccInReg)
			Ldr(w18, sh4_context_mem_operand(&sh4ctx.cycle_counter));
	}

	// DavCast: end of a stub called with bl from the block: tail branch to the C handler, so it returns to the block.
	// With the cycle counter in w18, call it instead so w18 can be saved and reloaded, then return.
	template <typename R, typename... P>
	void GenStubTailCall(R (*target)(P...), Condition cond = al)
	{
		if (!ccInReg)
		{
			GenBranchRuntime(target, cond);
			return;
		}
		Label skip;
		if (cond != al)
			B(&skip, (Condition)((u32)cond ^ 1));
		Str(x30, MemOperand(x28, StubLrOffset));
		GenCallRuntime(target);
		Ldr(x30, MemOperand(x28, StubLrOffset));
		Ret();
		if (cond != al)
			Bind(&skip);
	}

	template <typename R, typename... P>
	void GenCallRuntime(R (*function)(P...))
	{
		ccSave();
		GenCallRuntimeNoSync(function);
		ccLoad();
	}

	// DavCast: double precision ops done inline (GenDoubleOp)
	static bool isNativeDoubleOp(u32 op)
	{
		if ((op & 0xF000) != 0xF000)
			return false;
		if ((op & 0xF) <= 5)
			return true;	// fadd fsub fmul fdiv fcmp/eq fcmp/gt
		switch (op & 0xFF)
		{
		case 0x5D:	// fabs
		case 0x6D:	// fsqrt
		case 0x2D:	// float
		case 0x3D:	// ftrc
		case 0xBD:	// fcnvds
		case 0xAD:	// fcnvsd
			return true;
		default:
			return false;
		}
	}

	// DRn is fr[2n] (high word) : fr[2n+1] (low word)
	void LoadDR(const VRegister& d, u32 n)
	{
		Ldr(x0, sh4_context_mem_operand(&sh4ctx.fr[n * 2]));
		Ror(x0, x0, 32);
		Fmov(d, x0);
	}
	void StoreDR(u32 n, const VRegister& d)
	{
		Fmov(x0, d);
		Ror(x0, x0, 32);
		Str(x0, sh4_context_mem_operand(&sh4ctx.fr[n * 2]));
	}

	// DavCast: the PR=1 part of the sh4_fpu.cpp handlers, same host instructions (the FPCR rounding mode and flush to
	// zero are set from FPSCR by UpdateFPSCR). Registers are all flushed before an ifb op: x0-x2, d0, d1 are free.
	void GenDoubleOp(u32 op)
	{
		const u32 n = (op >> 9) & 7;
		const u32 m = (op >> 5) & 7;
		if ((op & 0xF) <= 5)
		{
			LoadDR(d0, n);
			LoadDR(d1, m);
			switch (op & 0xF)
			{
			case 0: Fadd(d0, d0, d1); break;
			case 1: Fsub(d0, d0, d1); break;
			case 2: Fmul(d0, d0, d1); break;
			case 3: Fdiv(d0, d0, d1); break;
			case 4:
			case 5:
				Fcmp(d0, d1);
				Cset(w1, (op & 0xF) == 4 ? eq : gt);
				Str(w1, sh4_context_mem_operand(&sh4ctx.sr.T));
				return;
			}
			StoreDR(n, d0);
			return;
		}
		switch (op & 0xFF)
		{
		case 0x5D:	// fabs: fr_hex(n & 0xE) &= 0x7FFFFFFF
			Ldr(w1, sh4_context_mem_operand(&sh4ctx.fr[n * 2]));
			And(w1, w1, 0x7FFFFFFF);
			Str(w1, sh4_context_mem_operand(&sh4ctx.fr[n * 2]));
			break;
		case 0x6D:	// fsqrt
			LoadDR(d0, n);
			Fsqrt(d0, d0);
			StoreDR(n, d0);
			break;
		case 0x2D:	// float: (double)(int)fpul
			Ldr(w1, sh4_context_mem_operand(&sh4ctx.fpul));
			Scvtf(d0, w1);
			StoreDR(n, d0);
			break;
		case 0x3D:	// ftrc: NaN gives 0x80000000, else (u32)(s32)f
			LoadDR(d0, n);
			Fcvtzs(w1, d0);
			Fcmp(d0, d0);
			Mov(w2, 0x80000000);
			Csel(w1, w1, w2, vc);
			Str(w1, sh4_context_mem_operand(&sh4ctx.fpul));
			break;
		case 0xBD:	// fcnvds: fpul = (float)DRn
			LoadDR(d0, n);
			Fcvt(s0, d0);
			Str(s0, sh4_context_mem_operand(&sh4ctx.fpul));
			break;
		case 0xAD:	// fcnvsd: DRn = (double)(float)fpul
			Ldr(s0, sh4_context_mem_operand(&sh4ctx.fpul));
			Fcvt(d0, s0);
			StoreDR(n, d0);
			break;
		default:
			die("GenDoubleOp: unsupported op");
		}
	}

	// DavCast: xd = 4K page of p (adrp), returns p's offset in the page. Generated in place: the RX address of the
	// cursor is known. The data is in the binary, within +-4 GB of the code buffer.
	u32 AdrpPage(const Register& xd, const void *p)
	{
		const uintptr_t addr = reinterpret_cast<uintptr_t>(p);
		const uintptr_t pcRx = reinterpret_cast<uintptr_t>(CC_RW2RX(GetCursorAddress<void *>()));
		const int64_t pageDelta = (int64_t)(addr >> 12) - (int64_t)(pcRx >> 12);
		verify(pageDelta >= -(1 << 20) && pageDelta < (1 << 20));
		vixl::ExactAssemblyScope scope(this, kInstructionSize);
		adrp(xd, pageDelta);
		return (u32)(addr & 0xfff);
	}

	// DavCast: TEMPORARY diagnostics, dynCounters[counter]++ (x1, x2)
	void GenDynCounter(DynCounter counter)
	{
		const u32 lo = AdrpPage(x1, &dynCounters[counter]);
		Ldr(w2, MemOperand(x1, lo));
		Add(w2, w2, 1);
		Str(w2, MemOperand(x1, lo));
	}

	// DavCast: generated code loads guest memory through the direct MMU window (x27)
	static bool mmuDirect() {
		return mmu_enabled() && mmuwin::enabled();
	}
	void loadMmuWinBase() {
		static_assert(offsetof(Sh4Context, mmuWinBase) % 8 == 0, "mmuWinBase alignment");
		Ldr(x27, MemOperand(x28, offsetof(Sh4Context, mmuWinBase)));
	}

	template <typename R, typename... P>
	void GenCallRuntimeNoSync(R (*function)(P...))
	{
		ptrdiff_t offset = reinterpret_cast<uintptr_t>(function) - reinterpret_cast<uintptr_t>(CC_RW2RX(GetBuffer()->GetStartAddress<void*>()));
		verify((offset & 3) == 0);
		if (offset < -128 * 1024 * 1024 || offset > 128 * 1024 * 1024)
		{
			Mov(x4, reinterpret_cast<uintptr_t>(function));
			Blr(x4);
		}
		else
		{
			Label function_label;
			BindToOffset(&function_label, offset);
			Bl(&function_label);
		}
		// DavCast: the ASID (and so the window) can change in any call
		if (mmuDirect())
			loadMmuWinBase();
	}

	void GenCall(DynaCode *function)
	{
		ptrdiff_t offset = reinterpret_cast<uintptr_t>(function) - GetBuffer()->GetStartAddress<uintptr_t>();
		verify(offset >= -128 * 1024 * 1024 && offset <= 128 * 1024 * 1024);
		verify((offset & 3) == 0);
		Label function_label;
		BindToOffset(&function_label, offset);
		Bl(&function_label);
	}

   template <typename R, typename... P>
	void GenBranchRuntime(R (*target)(P...), Condition cond = al)
	{
		ptrdiff_t offset = reinterpret_cast<uintptr_t>(target) - reinterpret_cast<uintptr_t>(CC_RW2RX(GetBuffer()->GetStartAddress<void*>()));
		verify((offset & 3) == 0);
		if (offset < -128 * 1024 * 1024 || offset > 128 * 1024 * 1024)
		{
			if (cond == al)
			{
				Mov(x4, reinterpret_cast<uintptr_t>(target));
				Br(x4);
			}
			else
			{
				Label skip_target;
				Condition inverse_cond = (Condition)((u32)cond ^ 1);
				
				B(&skip_target, inverse_cond);
				Mov(x4, reinterpret_cast<uintptr_t>(target));
				Br(x4);
				Bind(&skip_target);
			}
		}
		else
		{
			Label target_label;
			BindToOffset(&target_label, offset);
			if (cond == al)
				B(&target_label);
			else
				B(&target_label, cond);
		}
	}

	void GenBranch(DynaCode *code, Condition cond = al)
	{
		ptrdiff_t offset = reinterpret_cast<uintptr_t>(code) - GetBuffer()->GetStartAddress<uintptr_t>();
		verify(offset >= -128 * 1024 * 1024 && offset < 128 * 1024 * 1024);
		verify((offset & 3) == 0);
		Label code_label;
		BindToOffset(&code_label, offset);
		if (cond == al)
			B(&code_label);
		else
			B(&code_label, cond);
	}

	void genMmuLookup(const shil_opcode& op, u32 write)
	{
		if (mmu_enabled())
		{
			Label inCache;
			Label done;

			Lsr(w1, w0, 12);
			if (mmuDirect())
			{
				// DavCast: x27 is the direct MMU window
				Mov(x2, reinterpret_cast<uintptr_t>(mmuAddressLUT));
				Ldr(w1, MemOperand(x2, x1, LSL, 2));
			}
			else
				Ldr(w1, MemOperand(x27, x1, LSL, 2));
			Cbnz(w1, &inCache);
			Mov(w1, write);
			Mov(w2, block->vaddr + op.guest_offs - (op.delay_slot ? 2 : 0));	// pc
			GenCallRuntime(mmuDynarecLookup);
			B(&done);
			Bind(&inCache);
			And(w0, w0, 0xFFF);
			Orr(w0, w0, w1);
			Bind(&done);
		}
	}

	void GenReadMemory(const shil_opcode& op, size_t opid, bool optimise)
	{
		if (GenReadMemoryImmediate(op))
			return;

		if (optimise && !mmu_enabled() && addrspace::virtmemEnabled())
		{
			GenReadMemoryDirect(op);
			return;
		}
		if (memMmuDirect)
		{
			GenReadMemoryMmuDirect(op);
			return;
		}
		GenMemAddr(op, &w0);
		genMmuLookup(op, 0);
		slowMemOps++;	// DavCast: TEMPORARY diagnostics

		if (!optimise || !GenReadMemoryFast(op, opid))
			GenReadMemorySlow(op.size);

		if (op.size < 8)
			host_reg_to_shil_param(op.rd, w0);
		else
			host_reg_to_shil_param(op.rd, x0);
	}

	bool GenReadMemoryImmediate(const shil_opcode& op)
	{
		if (!op.rs1.is_imm())
			return false;
		void *ptr;
		bool isram;
		u32 addr;
		if (!rdv_readMemImmediate(op.rs1._imm, op.size, ptr, isram, addr, block))
			return false;

		if (isram)
		{
			Ldr(x1, reinterpret_cast<uintptr_t>(ptr));	// faster than Mov
			if (regalloc.IsAllocAny(op.rd))
			{
				switch (op.size)
				{
				case 1:
					Ldrsb(regalloc.MapRegister(op.rd), MemOperand(x1));
					break;

				case 2:
					Ldrsh(regalloc.MapRegister(op.rd), MemOperand(x1));
					break;

				case 4:
					if (op.rd.is_r32f())
						Ldr(regalloc.MapVRegister(op.rd), MemOperand(x1));
					else
						Ldr(regalloc.MapRegister(op.rd), MemOperand(x1));
					break;

				case 8:
					Ldp(regalloc.MapVRegister(op.rd, 0), regalloc.MapVRegister(op.rd, 1), MemOperand(x1));
					break;

				default:
					die("Invalid size");
					break;
				}
			}
			else
			{
				switch (op.size)
				{
				case 1:
					Ldrsb(w1, MemOperand(x1));
					break;

				case 2:
					Ldrsh(w1, MemOperand(x1));
					break;

				case 4:
					Ldr(w1, MemOperand(x1));
					break;

				case 8:
					Ldr(x1, MemOperand(x1));
					break;

				default:
					die("Invalid size");
					break;
				}
				if (op.size == 8)
					Str(x1, sh4_context_mem_operand(op.rd._reg));
				else
					Str(w1, sh4_context_mem_operand(op.rd._reg));
			}
		}
		else
		{
			// Not RAM
			if (op.size == 8)
			{
				// Need to call the handler twice
				Mov(w0, addr);
				GenCallRuntime((void (*)())ptr);
				if (regalloc.IsAllocf(op.rd))
					Fmov(regalloc.MapVRegister(op.rd, 0), w0);
				else
					Str(w0, sh4_context_mem_operand(op.rd._reg));

				Mov(w0, addr + 4);
				GenCallRuntime((void (*)())ptr);
				if (regalloc.IsAllocf(op.rd))
					Fmov(regalloc.MapVRegister(op.rd, 1), w0);
				else
					Str(w0, sh4_context_mem_operand((Sh4RegType)(op.rd._reg + 1)));
			}
			else if (!mmu_enabled() && (addr >> 26) == 0x1f)
			{
				// DavCast: on-chip RAM: generated stub instead of the C handler (sign extends 8/16-bit values)
				Mov(w0, addr);
				GenCall(ocrReadStub[sizeIndex(op.size)]);
				blockmap::onOcrSite("imm", addr, op.size, false);	// DavCast: TEMPORARY diagnostics
				if (regalloc.IsAllocg(op.rd))
					Mov(regalloc.MapRegister(op.rd), w0);
				else
				{
					verify(regalloc.IsAllocf(op.rd));
					Fmov(regalloc.MapVRegister(op.rd), w0);
				}
			}
			else
			{
				Mov(w0, addr);

				switch(op.size)
				{
				case 1:
					GenCallRuntime((void (*)())ptr);
					Sxtb(w0, w0);
					break;

				case 2:
					GenCallRuntime((void (*)())ptr);
					Sxth(w0, w0);
					break;

				case 4:
					GenCallRuntime((void (*)())ptr);
					break;

				default:
					die("Invalid size");
					break;
				}

				if (regalloc.IsAllocg(op.rd))
					Mov(regalloc.MapRegister(op.rd), w0);
				else
				{
					verify(regalloc.IsAllocf(op.rd));
					Fmov(regalloc.MapVRegister(op.rd), w0);
				}
			}
		}

		return true;
	}

	bool GenReadMemoryFast(const shil_opcode& op, size_t opid)
	{
		// Direct memory access. Need to handle SIGSEGV and rewrite block as needed. See rewrite()
		if (!addrspace::virtmemEnabled())
			return false;

		// DavCast: no nop padding. On fault, rewrite() replaces the ldr with a call to a slow path stub.
		// Without mmu, x27 holds the memory base (x28 + sizeof(Sh4Context)) so the add isn't needed.
		const Register base = mmu_enabled() ? x28 : x27;
		Ubfx(x1, x0, 0, 29);
		if (mmu_enabled())
			Add(x1, x1, sizeof(Sh4Context), LeaveFlags);

		switch (op.size)
		{
		case 1:
			Ldrsb(w0, MemOperand(base, x1));
			break;

		case 2:
			Ldrsh(w0, MemOperand(base, x1));
			break;

		case 4:
			Ldr(w0, MemOperand(base, x1));
			break;

		case 8:
			Ldr(x0, MemOperand(base, x1));
			break;
		}

		return true;
	}

	// DavCast: direct memory read with the MMU on, through the window of the current ASID:
	//     ldr  wDst/sDst/xDst, [x27, wAddr, uxtw]
	// A fault maps the page (rewrite) or sends the load to its slow path at the end of the block
	// (full translation, can raise the guest exception), which branches back after the load.
	void GenReadMemoryMmuDirect(const shil_opcode& op)
	{
		const Register& raddr = GenMemAddr(op);
		const MemOperand mem(x27, raddr.W(), UXTW);
		const bool allocg = op.size < 8 && regalloc.IsAllocg(op.rd);
		const bool allocf = op.size == 4 && !allocg && regalloc.IsAllocf(op.rd);
		// DavCast: 8-byte load into an allocated FP pair: add x9 + ldp, no trip through x0
		const bool pair = op.size == 8 && regalloc.IsAllocf(op.rd);
		auto sp = std::make_unique<MmuSlowPath>();
		sp->spills = curSpills;
		sp->addr = raddr.W();
		sp->size = op.size;
		sp->pc = block->vaddr + op.guest_offs - (op.delay_slot ? 2 : 0);
		sp->destKind = allocg ? 1 : allocf ? 2 : pair ? 3 : 0;
		if (allocg)
			sp->gdest = regalloc.MapRegister(op.rd).W();
		if (allocf)
			sp->fdest = regalloc.MapVRegister(op.rd);
		if (pair)
		{
			sp->fdest = regalloc.MapVRegister(op.rd, 0);
			sp->fdest2 = regalloc.MapVRegister(op.rd, 1);
			Add(x9, x27, Operand(raddr.W(), UXTW));
		}
		if (pair)
		{
			vixl::ExactAssemblyScope scope(this, kInstructionSize);
			sp->fastOffset = (u32)GetBuffer()->GetCursorOffset();
			ldp(sp->fdest, sp->fdest2, MemOperand(x9));
		}
		else
		{
			vixl::ExactAssemblyScope scope(this, kInstructionSize);
			sp->fastOffset = (u32)GetBuffer()->GetCursorOffset();
			switch (op.size)
			{
			case 1:
				ldrsb(allocg ? sp->gdest : w0, mem);
				break;
			case 2:
				ldrsh(allocg ? sp->gdest : w0, mem);
				break;
			case 4:
				if (allocg)
					ldr(sp->gdest, mem);
				else if (allocf)
					ldr(sp->fdest, mem);
				else
					ldr(w0, mem);
				break;
			case 8:
				ldr(x0, mem);
				break;
			default:
				die("1..8 bytes");
				break;
			}
		}
		Bind(&sp->back);
		mmuSlowPaths.push_back(std::move(sp));
		if (pair)
			;	// loaded in place
		else if (op.size == 8)
			host_reg_to_shil_param(op.rd, x0);
		else if (!allocg && !allocf)
			host_reg_to_shil_param(op.rd, w0);
	}

	// DavCast: direct memory write with the MMU on, through the window of the current ASID:
	//     str  wVal/sVal/xVal, [x27, wAddr, uxtw]
	// Pages holding protected code are mapped read-only in the windows: a fault unprotects the code page (discards its
	// blocks) and makes the window page writable, maps the page, or sends the store to its slow path (mmuDirectWrite).
	void GenWriteMemoryMmuDirect(const shil_opcode& op)
	{
		const Register& raddr = GenMemAddr(op);
		const MemOperand mem(x27, raddr.W(), UXTW);
		const bool allocg = op.size < 8 && regalloc.IsAllocg(op.rs2);
		const bool allocf = op.size == 4 && !allocg && regalloc.IsAllocf(op.rs2);
		// DavCast: 8-byte store of an allocated FP pair: add x9 + stp, no trip through x1
		const bool pair = op.size == 8 && regalloc.IsAllocf(op.rs2);
		if (pair)
			Add(x9, x27, Operand(raddr.W(), UXTW));
		else if (op.size == 8)
			shil_param_to_host_reg(op.rs2, x1);
		else if (!allocg && !allocf)
			shil_param_to_host_reg(op.rs2, w1);
		auto sp = std::make_unique<MmuSlowPath>();
		sp->spills = curSpills;
		sp->write = true;
		sp->addr = raddr.W();
		sp->size = op.size;
		sp->pc = block->vaddr + op.guest_offs - (op.delay_slot ? 2 : 0);
		sp->destKind = allocg ? 1 : allocf ? 2 : pair ? 3 : 0;
		if (allocg)
			sp->gdest = regalloc.MapRegister(op.rs2).W();
		if (allocf)
			sp->fdest = regalloc.MapVRegister(op.rs2);
		if (pair)
		{
			sp->fdest = regalloc.MapVRegister(op.rs2, 0);
			sp->fdest2 = regalloc.MapVRegister(op.rs2, 1);
			vixl::ExactAssemblyScope scope(this, kInstructionSize);
			sp->fastOffset = (u32)GetBuffer()->GetCursorOffset();
			stp(sp->fdest, sp->fdest2, MemOperand(x9));
		}
		else
		{
			vixl::ExactAssemblyScope scope(this, kInstructionSize);
			sp->fastOffset = (u32)GetBuffer()->GetCursorOffset();
			switch (op.size)
			{
			case 1:
				strb(allocg ? sp->gdest : w1, mem);
				break;
			case 2:
				strh(allocg ? sp->gdest : w1, mem);
				break;
			case 4:
				if (allocg)
					str(sp->gdest, mem);
				else if (allocf)
					str(sp->fdest, mem);
				else
					str(w1, mem);
				break;
			case 8:
				str(x1, mem);
				break;
			default:
				die("1..8 bytes");
				break;
			}
		}
		Bind(&sp->back);
		mmuSlowPaths.push_back(std::move(sp));
	}

	// Slow paths after the block (DAVCAST_COLDSPLIT=0, or not enough room for the cold region)
	void GenMmuSlowPaths()
	{
		for (auto& sp : mmuSlowPaths)
		{
			Bind(&sp->slow);
			const u32 slowOffset = (u32)GetBuffer()->GetCursorOffset();
			if (block->mmuSlowStart == 0)
				block->mmuSlowStart = slowOffset;
			block->mmuDirect.push_back({ sp->fastOffset, slowOffset, 0, sp->write });
			EmitMmuSlowPath(*sp, &sp->back);
		}
		mmuSlowPaths.clear();
	}

	struct MmuSlowPath;	// DavCast: declared below

	// DavCast: estimate used to decide if the slow paths of a block fit in the cold region
	static constexpr size_t COLD_SLOW_PATH_MAX = 512;
	static constexpr size_t COLD_HOT_MARGIN = 8 * 1024;

	// DavCast: slow paths in the cold region, after the hot code is finalized (DAVCAST_COLDSPLIT).
	// Pass 1 writes them right after the hot code to measure their size, pass 2 writes them again at the cold top.
	// Pass 1 is overwritten by later blocks. Each slow path branches back to the hot code with an absolute target.
	void GenMmuSlowPathsCold()
	{
		u8 *code = (u8 *)block->code;
		std::vector<u32> backOffsets;
		for (auto& sp : mmuSlowPaths)
			backOffsets.push_back((u32)(GetLabelAddress<u8 *>(&sp->back) - code));

		u8 *pass1 = (u8 *)codeBuffer.get();
		const u32 size1 = emitColdSlowPaths(pass1, codeBuffer.getFreeSpace(), code, backOffsets, nullptr);
		const u32 size = (size1 + 15) & ~15u;
		u8 *cold = (u8 *)codeBuffer.allocCold(size);
		std::vector<u32> slowOffsets;
		const u32 size2 = emitColdSlowPaths(cold, size, code, backOffsets, &slowOffsets);
		verify(size2 == size1);
		for (size_t i = 0; i < mmuSlowPaths.size(); i++)
			block->mmuDirect.push_back({ mmuSlowPaths[i]->fastOffset, slowOffsets[i], 0, mmuSlowPaths[i]->write });
		block->mmuColdSize = size;
		mmuSlowPaths.clear();
	}

	// Writes the slow paths at 'buffer' (capacity bytes), returns their size. slowOffsets: offset of each slow path from
	// the block code start.
	u32 emitColdSlowPaths(u8 *buffer, size_t capacity, u8 *code, const std::vector<u32>& backOffsets,
			std::vector<u32> *slowOffsets)
	{
		Arm64Assembler as(sh4ctx, codeBuffer, buffer, capacity);
		for (size_t i = 0; i < mmuSlowPaths.size(); i++)
		{
			if (slowOffsets != nullptr)
				slowOffsets->push_back((u32)(buffer + as.GetBuffer()->GetCursorOffset() - code));
			Label back;
			as.BindToOffset(&back, (ptrdiff_t)(code + backOffsets[i]) - (ptrdiff_t)buffer);
			as.EmitMmuSlowPath(*mmuSlowPaths[i], &back);
		}
		as.FinalizeCode();
		const u32 size = (u32)as.GetBuffer()->GetSizeInBytes();
		virtmem::flush_cache(CC_RW2RX(buffer), CC_RW2RX(buffer + size), buffer, buffer + size);
		return size;
	}

	// One slow path, ending with a branch to 'back' (bound in this assembler)
	void EmitMmuSlowPath(MmuSlowPath& slowPath, Label *back)
	{
		MmuSlowPath *sp = &slowPath;
		{
			if (!sp->addr.Is(w0))
				Mov(w0, sp->addr);
			if (sp->write)
			{
				if (sp->size >= 4)
				{
					// DavCast: store queue write, straight to sq_buffer at the start of Sh4Context (like mmuDirectWrite)
					Label notSq;
					Lsr(w9, sp->addr, 26);
					Cmp(w9, 0x38);
					B(&notSq, ne);
					And(w9, sp->addr, 0x3f);
					if (sp->destKind == 1)
						Str(sp->gdest, MemOperand(x28, x9));
					else if (sp->destKind == 2)
						Str(sp->fdest, MemOperand(x28, x9));
					else if (sp->destKind == 3)
					{
						Add(x9, x28, x9);
						Stp(sp->fdest, sp->fdest2, MemOperand(x9));
					}
					else if (sp->size == 8)
						Str(x1, MemOperand(x28, x9));
					else
						Str(w1, MemOperand(x28, x9));
					B(back);
					Bind(&notSq);
				}
				// DavCast: cache flush loops (Spirit of Speed) store to the operand cache address array
				if (sp->size == 4 && p4Fast() && f4Inline())
				{
					Label call;
					if (sp->destKind == 1)
						Mov(w10, sp->gdest);
					else if (sp->destKind == 2)
						Fmov(w10, sp->fdest);
					else
						Mov(w10, w1);
					davcast::genOcAddressWrite(*this, sp->addr, w10, ocache.lineData(), Sh4OCache::lineSize(),
							Sh4OCache::validOffset(), Sh4OCache::dirtyOffset(), Sh4OCache::addressOffset(), &call);
					// x11, x12: free, the line is written
					GenDynCounter(DcF4Inline);	// DavCast: TEMPORARY diagnostics
					B(back);
					Bind(&call);
				}
				GenSpills(sp->spills);
				// value: w1/x1 still holds it, or the allocated register
				if (sp->destKind == 1)
					Mov(w1, sp->gdest);
				else if (sp->destKind == 2)
					Fmov(w1, sp->fdest);
				else if (sp->destKind == 3)
				{
					Fmov(w1, sp->fdest);
					Fmov(w15, sp->fdest2);
					Bfi(x1, x15, 32, 32);
				}
				Mov(w2, sp->pc);
				switch (sp->size)
				{
				case 1:
					GenCallRuntime(mmuDirectWrite<u8>);
					break;
				case 2:
					GenCallRuntime(mmuDirectWrite<u16>);
					break;
				case 4:
					GenCallRuntime(mmuDirectWrite<u32>);
					break;
				case 8:
					GenCallRuntime(mmuDirectWrite<u64>);
					break;
				}
				B(back);
				return;
			}
			GenSpills(sp->spills);
			Mov(w1, 0);
			Mov(w2, sp->pc);
			GenCallRuntime(mmuDynarecLookup);
			switch (sp->size)
			{
			case 1:
				GenCallRuntime(addrspace::read8SX32);
				break;
			case 2:
				GenCallRuntime(addrspace::read16SX32);
				break;
			case 4:
				GenCallRuntime(addrspace::read32);
				break;
			case 8:
				GenCallRuntime(addrspace::read64);
				break;
			}
			if (sp->destKind == 1)
				Mov(sp->gdest, w0);
			else if (sp->destKind == 2)
				Fmov(sp->fdest, w0);
			else if (sp->destKind == 3)
			{
				Fmov(sp->fdest, w0);
				Lsr(x0, x0, 32);
				Fmov(sp->fdest2, w0);
			}
			B(back);
		}
	}

	// DavCast: direct memory read without mmu, from and to the allocated registers.
	//     ubfx x1, xAddr, #0, #29
	//     ldr  wDst/sDst, [x27, x1]
	// On fault, rewrite() replaces these 2 instructions with:
	//     bl   readDirectStub[size][addr]	(moves the address to w0 and calls the read handler)
	//     mov  wDst, w0 / fmov sDst, w0 / nop
	// Both instructions must stay together: no pool can be emitted between them.
	void GenReadMemoryDirect(const shil_opcode& op)
	{
		const Register& raddr = GenMemAddr(op);
		const MemOperand mem(x27, x1);
		const bool allocg = op.size < 8 && regalloc.IsAllocg(op.rd);
		const bool allocf = op.size == 4 && !allocg && regalloc.IsAllocf(op.rd);
		{
			vixl::ExactAssemblyScope scope(this, 2 * kInstructionSize);
			ubfx(x1, raddr.X(), 0, 29);
			switch (op.size)
			{
			case 1:
				ldrsb(allocg ? regalloc.MapRegister(op.rd) : w0, mem);
				break;
			case 2:
				ldrsh(allocg ? regalloc.MapRegister(op.rd) : w0, mem);
				break;
			case 4:
				if (allocg)
					ldr(regalloc.MapRegister(op.rd), mem);
				else if (allocf)
					ldr(regalloc.MapVRegister(op.rd), mem);
				else
					ldr(w0, mem);
				break;
			case 8:
				ldr(x0, mem);
				break;
			default:
				die("1..8 bytes");
				break;
			}
		}
		if (op.size == 8)
			host_reg_to_shil_param(op.rd, x0);
		else if (!allocg && !allocf)
			host_reg_to_shil_param(op.rd, w0);
	}

	// DavCast: direct memory write without mmu, from the allocated registers.
	//     ubfx x7, xAddr, #0, #29
	//     str  wVal/sVal, [x27, x7]
	// On fault, rewrite() replaces these 2 instructions with:
	//     bl   writeDirectStub[size][addr][value]	(moves the address to w0, the value to w1 and calls the write handler)
	//     nop
	void GenWriteMemoryDirect(const shil_opcode& op)
	{
		const Register& raddr = GenMemAddr(op);
		const MemOperand mem(x27, x7);
		const bool allocg = op.size < 8 && regalloc.IsAllocg(op.rs2);
		const bool allocf = op.size == 4 && !allocg && regalloc.IsAllocf(op.rs2);
		if (op.size == 8)
			shil_param_to_host_reg(op.rs2, x1);
		else if (!allocg && !allocf)
			shil_param_to_host_reg(op.rs2, w1);
		vixl::ExactAssemblyScope scope(this, 2 * kInstructionSize);
		ubfx(x7, raddr.X(), 0, 29);
		switch (op.size)
		{
		case 1:
			strb(allocg ? regalloc.MapRegister(op.rs2) : w1, mem);
			break;
		case 2:
			strh(allocg ? regalloc.MapRegister(op.rs2) : w1, mem);
			break;
		case 4:
			if (allocg)
				str(regalloc.MapRegister(op.rs2), mem);
			else if (allocf)
				str(regalloc.MapVRegister(op.rs2), mem);
			else
				str(w1, mem);
			break;
		case 8:
			str(x1, mem);
			break;
		default:
			die("1..8 bytes");
			break;
		}
	}

	void GenWriteMemory(const shil_opcode& op, size_t opid, bool optimise)
	{
		if (GenWriteMemoryImmediate(op))
			return;

		if (optimise && !mmu_enabled() && addrspace::virtmemEnabled())
		{
			GenWriteMemoryDirect(op);
			return;
		}
		if (memMmuDirect)
		{
			GenWriteMemoryMmuDirect(op);
			return;
		}
		GenMemAddr(op, &w0);
		genMmuLookup(op, 1);
		slowMemOps++;	// DavCast: TEMPORARY diagnostics

		if (op.size != 8)
			shil_param_to_host_reg(op.rs2, w1);
		else
			shil_param_to_host_reg(op.rs2, x1);
		if (optimise && GenWriteMemoryFast(op, opid))
			return;

		GenWriteMemorySlow(op.size);
	}

	bool GenWriteMemoryImmediate(const shil_opcode& op)
	{
		if (!op.rs1.is_imm())
			return false;

		void *ptr;
		bool isram;
		u32 addr;
		if (!rdv_writeMemImmediate(op.rs1._imm, op.size, ptr, isram, addr, block))
			return false;

		if (isram)
		{
			Register reg2;
			if (op.rs2.is_imm())
			{
				Mov(w1, op.rs2._imm);
				reg2 = w1;
			}
			else if (regalloc.IsAllocg(op.rs2))
			{
				reg2 = regalloc.MapRegister(op.rs2);
			}
			else if (op.size == 8)
			{
				shil_param_to_host_reg(op.rs2, x1);
				reg2 = x1;
			}
			else if (regalloc.IsAllocf(op.rs2))
			{
				Fmov(w1, regalloc.MapVRegister(op.rs2));
				reg2 = w1;
			}
			else
				die("Invalid rs2 param");

			Ldr(x0, reinterpret_cast<uintptr_t>(ptr));
			switch (op.size)
			{
			case 1:
				Strb(reg2, MemOperand(x0));
				break;

			case 2:
				Strh(reg2, MemOperand(x0));
				break;

			case 4:
				Str(reg2, MemOperand(x0));
				break;

			case 8:
				Str(reg2, MemOperand(x0));
				break;

			default:
				die("Invalid size");
				break;
			}
		}
		else
		{
			// Not RAM
			Mov(w0, addr);
			shil_param_to_host_reg(op.rs2, x1);
			if (!mmu_enabled() && (addr >> 26) == 0x1f)
			{
				// DavCast: on-chip RAM: generated stub instead of the C handler (8-byte write in one store)
				GenCall(ocrWriteStub[sizeIndex(op.size)]);
				blockmap::onOcrSite("imm", addr, op.size, true);	// DavCast: TEMPORARY diagnostics
			}
			else if (op.size == 8)
			{
				// Need to call the handler twice
				GenCallRuntime((void (*)())ptr);

				Mov(w0, addr + 4);
				shil_param_to_host_reg(op.rs2, x1);
				Lsr(x1, x1, 32);
				GenCallRuntime((void (*)())ptr);
			}
			else
			{
				if (op.size == 1)
					Uxtb(w1, w1);
				else if (op.size == 2)
					Uxth(w1, w1);
				GenCallRuntime((void (*)())ptr);
			}
		}

		return true;
	}

	bool GenWriteMemoryFast(const shil_opcode& op, size_t opid)
	{
		// Direct memory access. Need to handle SIGSEGV and rewrite block as needed. See rewrite()
		if (!addrspace::virtmemEnabled())
			return false;

		// DavCast: no nop padding. On fault, rewrite() replaces the str with a call to a slow path stub.
		// Without mmu, x27 holds the memory base (x28 + sizeof(Sh4Context)) so the add isn't needed.
		const Register base = mmu_enabled() ? x28 : x27;
		Ubfx(x7, x0, 0, 29);
		if (mmu_enabled())
			Add(x7, x7, sizeof(Sh4Context), LeaveFlags);

		switch(op.size)
		{
		case 1:
			Strb(w1, MemOperand(base, x7));
			break;

		case 2:
			Strh(w1, MemOperand(base, x7));
			break;

		case 4:
			Str(w1, MemOperand(base, x7));
			break;

		case 8:
			Str(x1, MemOperand(base, x7));
			break;
		}

		return true;
	}

	void EnsureCodeSize(Instruction *start_instruction, int code_size)
	{
		while (GetCursorAddress<Instruction *>() - start_instruction < code_size * kInstructionSize)
			Nop();
		verify (GetCursorAddress<Instruction *>() - start_instruction == code_size * kInstructionSize);
	}

	void CheckBlock(bool force_checks, RuntimeBlockInfo* block)
	{
		if (mmu_enabled())
		{
			// Verify that pc == block->vaddr (DavCast: inlined, no stub call on success)
			Label pcOk;
			Ldr(w2, sh4_context_mem_operand(&sh4ctx.pc));
			Mov(w0, block->vaddr);
			Cmp(w2, w0);
			B(&pcOk, eq);
			Mov(w0, block->addr);
			GenBranch(blockCheckFail);
			Bind(&pcOk);
			// DavCast: MMU links enter here (the linking exit has set pc to this block's vaddr)
			block->mmuLinkOffset = (u32)GetBuffer()->GetCursorOffset();
		}

		if (force_checks)
		{
			// Verify that the block hasn't been modified
			Label blockcheck_fail;
			s32 sz = block->sh4_code_size;
			u8* ptr = GetMemPtr(block->addr, sz);
			if (ptr != NULL && fastCheck())
				davcast::genCodeCompare(*this, ptr, sz, &blockcheck_fail);
			else if (ptr != NULL)
			{
				Ldr(x9, reinterpret_cast<uintptr_t>(ptr));

				while (sz > 0)
				{
					if (sz >= 8)
					{
						Ldr(x10, MemOperand(x9, 8, PostIndex));
						Ldr(x11, *(u64*)ptr);
						Cmp(x10, x11);
						sz -= 8;
						ptr += 8;
					}
					else if (sz >= 4)
					{
						Ldr(w10, MemOperand(x9, 4, PostIndex));
						Ldr(w11, *(u32*)ptr);
						Cmp(w10, w11);
						sz -= 4;
						ptr += 4;
					}
					else
					{
						Ldrh(w10, MemOperand(x9, 2, PostIndex));
						Mov(w11, *(u16*)ptr);
						Cmp(w10, w11);
						sz -= 2;
						ptr += 2;
					}
					B(ne, &blockcheck_fail);
				}
			}

			Label blockcheck_success;
			B(&blockcheck_success);
			Bind(&blockcheck_fail);
			if (mmu_enabled())
			{
				// DavCast: links can enter without setting the pc (short exits), rdv_BlockCheckFail needs it
				Mov(w1, block->vaddr);
				Str(w1, sh4_context_mem_operand(&sh4ctx.pc));
			}
			Mov(w0, block->addr);
			GenBranch(blockCheckFail);

			Bind(&blockcheck_success);
		}

		if (mmu_enabled() && block->has_fpu_op)
		{
			// Verify that the FPU is enabled (DavCast: inlined, no stub call when enabled)
			Label fpuOk;
			Ldr(w10, sh4_context_mem_operand(&sh4ctx.sr.status));
			Tbz(w10, 15, &fpuOk);
			Mov(w0, block->vaddr);
			GenBranch(checkBlockFpuFail);
			Bind(&fpuOk);
		}
	}

	void shil_param_to_host_reg(const shil_param& param, const Register& reg)
	{
		if (param.is_imm())
		{
			Mov(reg, param._imm);
		}
		else if (param.is_reg())
		{
			if (param.is_r64f() && !regalloc.IsAllocf(param))
			{
				Ldr(reg, sh4_context_mem_operand(param._reg));
			}
			else if (param.is_r32f() || param.is_r64f())
			{
				if (regalloc.IsAllocf(param))
					Fmov(reg.W(), regalloc.MapVRegister(param, 0));
				else
					Ldr(reg.W(), sh4_context_mem_operand(param._reg));
				if (param.is_r64f())
				{
					Fmov(w15, regalloc.MapVRegister(param, 1));
					Bfm(reg, x15, 32, 31);
				}
			}
			else
			{
				if (regalloc.IsAllocg(param))
					Mov(reg.W(), regalloc.MapRegister(param));
				else
					Ldr(reg.W(), sh4_context_mem_operand(param._reg));
			}
		}
		else
		{
			verify(param.is_null());
		}
	}

	void host_reg_to_shil_param(const shil_param& param, const CPURegister& reg)
	{
		if (reg.Is64Bits())
		{
			if (regalloc.IsAllocf(param))
			{
				verify(param.count() == 2);
				Fmov(regalloc.MapVRegister(param, 0), reg.W());
				Lsr(reg.X(), reg.X(), 32);
				Fmov(regalloc.MapVRegister(param, 1), reg.W());
			}
			else
			{
				Str((const Register&)reg, sh4_context_mem_operand(param._reg));
			}
		}
		else if (regalloc.IsAllocg(param))
		{
			if (reg.IsRegister())
				Mov(regalloc.MapRegister(param), (const Register&)reg);
			else
				Fmov(regalloc.MapRegister(param), (const VRegister&)reg);
		}
		else if (regalloc.IsAllocf(param))
		{
			if (reg.IsVRegister())
				Fmov(regalloc.MapVRegister(param), (const VRegister&)reg);
			else
				Fmov(regalloc.MapVRegister(param), (const Register&)reg);
		}
		else
		{
			Str(reg, sh4_context_mem_operand(param._reg));
		}
	}

	struct CC_PS
	{
		CanonicalParamType type;
		const shil_param *prm;
	};
	std::vector<CC_PS> CC_pars;
	std::vector<const WRegister*> call_regs;
	std::vector<const XRegister*> call_regs64;
	std::vector<const VRegister*> call_fregs;
	Arm64RegAlloc regalloc;
	RuntimeBlockInfo* block = NULL;
	// DavCast: direct MMU loads and stores waiting for their slow path, emitted at the end of the block
	std::vector<Spill> curSpills;	// for the memory op being compiled
	struct MmuSlowPath
	{
		std::vector<Spill> spills;
		Label slow;
		Label back;
		u32 fastOffset;
		bool write = false;	// store: destKind, gdest, fdest describe the value
		Register addr;
		u32 size;
		u32 pc;
		int destKind;	// 0: w0/x0, 1: allocated w register, 2: allocated s register, 3: allocated s register pair (8 bytes)
		Register gdest;
		VRegister fdest;
		VRegister fdest2;	// destKind 3: high half
	};
	std::vector<std::unique_ptr<MmuSlowPath>> mmuSlowPaths;
	const int read_memory_rewrite_size = 5;	// ubfx, add, ldr for fast access. calling a handler can use more than 3 depending on offset
	const int write_memory_rewrite_size = 5; // ubfx, add, str
	Sh4Context& sh4ctx;
	Sh4CodeBuffer& codeBuffer;
};

class Arm64Dynarec : public Sh4Dynarec
{
public:
	Arm64Dynarec() {
		sh4Dynarec = this;
	}

	void init(Sh4Context& sh4ctx, Sh4CodeBuffer& codeBuffer) override
	{
		INFO_LOG(DYNAREC, "Initializing the ARM64 dynarec");
		this->sh4ctx = &sh4ctx;
		this->codeBuffer = &codeBuffer;
	}

	void reset() override
	{
		unwinder.clear();
		::mainloop = nullptr;

		if (sh4ctx->CpuRunning)
		{
			// Force the dynarec out of mainloop() to regenerate it
			sh4ctx->CpuRunning = 0;
			restarting = true;
		}
		else
			generate_mainloop();
	}

	void mainloop(void* v_cntx) override
	{
		try {
			do {
				restarting = false;
				generate_mainloop();

				::mainloop(v_cntx);
				if (restarting && !emu.restartCpu())
					restarting = false;
			} while (restarting);
		} catch (const SH4ThrownException&) {
			ERROR_LOG(DYNAREC, "SH4ThrownException in mainloop");
			throw FlycastException("Fatal: Unhandled SH4 exception");
		}
	}

	void compile(RuntimeBlockInfo* block, bool smc_checks, bool optimise) override
	{
		verify(codeBuffer->getFreeSpace() >= 16 * 1024);

		// DavCast: DAVCAST_BALIGN=16|32|64 pads the code buffer so that each block starts on that boundary
		static const u32 blockAlign = [] {
			const char *env = getenv("DAVCAST_BALIGN");
			const u32 value = env != nullptr ? (u32)atoi(env) : 0;
			return value == 16 || value == 32 || value == 64 ? value : 0;
		}();
		if (blockAlign != 0)
		{
			const u32 misaligned = (u32)((uintptr_t)CC_RW2RX(codeBuffer->get()) & (blockAlign - 1));
			if (misaligned != 0)
				codeBuffer->advance(blockAlign - misaligned);
		}

		compiler = new Arm64Assembler(*sh4ctx, *codeBuffer);

		compiler->compileBlock(block, smc_checks, optimise);
		const u32 slowMemOps = compiler->slowMemOps;	// DavCast: TEMPORARY diagnostics

		delete compiler;
		compiler = nullptr;
		blockmap::onBlock(block, CC_RW2RX((void *)block->code), slowMemOps);
	}

	void canonStart(const shil_opcode *op) override
	{
		compiler->canonStart(op);
	}

	void canonParam(const shil_opcode *op, const shil_param *par, CanonicalParamType tp) override
	{
		compiler->canonParam(*op, par, tp);
	}

	void canonCall(const shil_opcode *op, void *function) override
	{
		compiler->canonCall(op, function);
	}

	void canonFinish(const shil_opcode *op) override {
	}

	void generate_mainloop()
	{
		if (::mainloop != nullptr)
			return;
		jitWriteProtect(*codeBuffer, false);
		compiler = new Arm64Assembler(*sh4ctx, *codeBuffer);
		const void *mainloopStart = CC_RW2RX(codeBuffer->get());

		compiler->GenMainloop();

		delete compiler;
		compiler = nullptr;
		jitWriteProtect(*codeBuffer, true);
		blockmap::onMainloop(mainloopStart, CC_RW2RX(codeBuffer->get()));
	}

	RuntimeBlockInfo* allocateBlock() override
	{
		generate_mainloop();
		return new DynaRBI(*sh4ctx, *codeBuffer);
	}

	void handleException(host_context_t &context) override
	{
		context.pc = (uintptr_t)::handleException;
	}

	// DavCast: fault on a direct MMU load or store (GenReadMemoryMmuDirect, GenWriteMemoryMmuDirect). Map the page (or make
	// it writable) and retry, or continue at the access's slow path. An access that keeps hitting something other than main
	// RAM is rewritten to branch to its slow path.
	bool mmuDirectFault(host_context_t &context, void *faultAddress)
	{
		if (!mmu_enabled() || !mmuwin::enabled())
			return false;
		RuntimeBlockInfoPtr block = bm_GetBlock((void *)context.pc);
		// DavCast: the running block can have been discarded by a store to its own code page (self-modifying code)
		// earlier in this run: its code stays valid until the deleted blocks are cleaned up
		if (block == nullptr)
			block = bm_GetStaleBlock((void *)context.pc);
		if (block == nullptr || block->mmuDirect.empty())
			return false;
		u8 *code = (u8 *)block->code;
		const u32 offset = (u32)((u8 *)CC_RX2RW((void *)context.pc) - code);
		for (auto& site : block->mmuDirect)
		{
			if (site.fastOffset != offset)
				continue;
			const u64 winOffset = (u64)((u8 *)faultAddress - sh4ctx->mmuWinBase);
			mmuwin::FaultResult res = winOffset < 0x100000000ull ? mmuwin::mapOnFault((u32)winOffset, site.write) : mmuwin::FaultResult::NotRam;
			if (res == mmuwin::FaultResult::Mapped)
				return true;
			if (res == mmuwin::FaultResult::NotRam && ++site.ioHits == 4)
			{
				// b slow
				u32 *insn = (u32 *)(code + site.fastOffset);
				const s32 dist = ((s32)site.slowOffset - (s32)site.fastOffset) / 4;
				jitWriteProtect(*codeBuffer, false);
				*insn = 0x14000000 | ((u32)dist & 0x03FFFFFF);
				jitWriteProtect(*codeBuffer, true);
				virtmem::flush_cache(CC_RW2RX((void *)insn), CC_RW2RX((void *)(insn + 1)), insn, insn + 1);
			}
			context.pc = (uintptr_t)CC_RW2RX((void *)(code + site.slowOffset));
			return true;
		}
		return false;
	}

	bool rewrite(host_context_t &context, void *faultAddress) override
	{
		if (mmuDirectFault(context, faultAddress))
		{
			perf::onFault(perf::FaultWin);	// DavCast: TEMPORARY diagnostics
			return true;
		}
		constexpr u32 STR_LDR_MASK = 0xFFE0EC00;

		static const u32 armv8_mem_ops[] = {
				0x38E06800,		// Ldrsb
				0x78E06800,		// Ldrsh
				0xB8606800,		// Ldr w
				0xF8606800,		// Ldr x
				0x38206800,		// Strb
				0x78206800,		// Strh
				0xB8206800,		// Str w
				0xF8206800,		// Str x
				0xBC606800,		// Ldr s (DavCast)
				0xBC206800,		// Str s (DavCast)
		};
		static const bool read_ops[] = {
				true,
				true,
				true,
				true,
				false,
				false,
				false,
				false,
				true,
				false,
		};
		static const u32 op_sizes[] = {
				1,
				2,
				4,
				8,
				1,
				2,
				4,
				8,
				4,
				4,
		};

		if (codeBuffer == nullptr)
			// init() not called yet
			return false;
		//LOGI("Sh4Dynarec::rewrite pc %zx\n", context.pc);
		u32 *code_ptr = (u32 *)CC_RX2RW(context.pc);
		if ((u8 *)code_ptr < (u8 *)codeBuffer->getBase()
				|| (u8 *)code_ptr >= (u8 *)codeBuffer->getBase() + codeBuffer->getSize())
			return false;
		jitWriteProtect(*codeBuffer, false);
		u32 armv8_op = *code_ptr;
		bool is_read = false;
		bool is_fp = false;
		u32 size = 0;
		bool found = false;
		u32 masked = armv8_op & STR_LDR_MASK;
		for (u32 i = 0; i < std::size(armv8_mem_ops); i++)
		{
			if (masked == armv8_mem_ops[i])
			{
				size = op_sizes[i];
				is_read = read_ops[i];
				is_fp = i >= 8;
				found = true;
				break;
			}
		}
		verify(found);

		// DavCast: direct access (GenReadMemoryDirect, GenWriteMemoryDirect): ubfx xIndex, xAddr, #0, #29 just before
		const u32 rt = armv8_op & 0x1F;
		const u32 rm = (armv8_op >> 16) & 0x1F;
		const u32 prev_op = (u8 *)code_ptr > (u8 *)codeBuffer->getBase() ? code_ptr[-1] : 0;
		if ((prev_op & 0xFFFFFC00) == 0xD3407000 && (prev_op & 0x1F) == rm)
		{
			const int addrIdx = directRegIndex((prev_op >> 5) & 0x1F, 0);
			verify(addrIdx >= 0);
			// DavCast: without mmu the faulting host address is x27 + (sh4 address & 0x1fffffff), x27 being the
			// memory base just after the context. 1C000000-1FFFFFFF: area 7 (or P4 through the mask): on-chip RAM stub,
			// which checks the full address itself.
			const uintptr_t ramBase = reinterpret_cast<uintptr_t>(sh4ctx) + sizeof(Sh4Context);
			const uintptr_t hostAddr = reinterpret_cast<uintptr_t>(faultAddress);
			const bool area7 = !mmu_enabled() && hostAddr >= ramBase + 0x1C000000 && hostAddr < ramBase + 0x20000000;
			// DavCast: on-chip RAM page mapped into the fast memory area: retry the access, no stub
			if (area7)
			{
				const char *reason = "";
				if (ocrMapPage((u8 *)(hostAddr & ~(uintptr_t)0xfff), (u32)(hostAddr - ramBase), &reason))
				{
					jitWriteProtect(*codeBuffer, true);
					return true;
				}
				blockmap::onOcrNoMap((u32)(hostAddr - ramBase), reason);	// DavCast: TEMPORARY diagnostics
			}
			DynaCode *stub;
			if (is_read)
			{
				stub = (area7 ? ocrReadDirectStub : readDirectStub)[sizeIndex(size)][addrIdx];
			}
			else
			{
				const int valueIdx = is_fp ? (rt >= 8 && rt <= 15 ? DirectRegCount + rt - 8 : -1)
						: size == 8 ? (rt == 1 ? 0 : -1) : directRegIndex(rt, 1);
				verify(valueIdx >= 0);
				stub = (area7 ? ocrWriteDirectStub : writeDirectStub)[sizeIndex(size)][addrIdx][valueIdx];
			}
			if (area7)
			{
				perf::onOcrRewrite();
				blockmap::onOcrSite("fault", (u32)(hostAddr - ramBase), size, !is_read);	// DavCast: TEMPORARY diagnostics
			}
			verify(stub != nullptr);
			u32 *code_rewrite = code_ptr - 1;
			Arm64Assembler *assembler = new Arm64Assembler(*sh4ctx, *codeBuffer, code_rewrite);
			assembler->GenDirectStubCall(stub, is_read, is_fp, size, rt);
			assembler->Finalize(true);
			delete assembler;
			context.pc = (uintptr_t)CC_RW2RX(code_rewrite);
			jitWriteProtect(*codeBuffer, true);

			return true;
		}

		// DavCast: only the faulting ldr/str is replaced, by a call to an out-of-line slow path stub.
		// w0 still holds the sh4 address (and w1/x1 the value to write), the preceding ubfx/add only wrote x1/x7.
		u32 *code_rewrite = code_ptr;
		Arm64Assembler *assembler = new Arm64Assembler(*sh4ctx, *codeBuffer, code_rewrite);
		if (is_read)
			assembler->GenMemorySlowStubCall(true, size);
		else if (!is_read && size >= 4 && (context.x0 >> 26) == 0x38)
			assembler->GenWriteStoreQueue(size);
		else
			assembler->GenMemorySlowStubCall(false, size);
		assembler->Finalize(true);
		delete assembler;
		context.pc = (uintptr_t)CC_RW2RX(code_rewrite);
		jitWriteProtect(*codeBuffer, true);

		return true;
	}

private:
	Arm64Assembler* compiler = nullptr;
	bool restarting = false;
	Sh4Context *sh4ctx = nullptr;
	Sh4CodeBuffer *codeBuffer = nullptr;
};

static Arm64Dynarec instance;

// DavCast: movz w1, #tag & 0xffff / movk w1, #tag >> 16, lsl #16 at code + cmpOffset, the same for tag2 in w2 after
// the cmp (see GenMmuExit)
void DynaRBI::MmuPatchTag(u32 cmpOffset, u32 tag, u32 tag2)
{
	u32 *insn = (u32 *)((u8 *)code + cmpOffset);
	verify((insn[0] & 0xFFE0001F) == 0x52800001 && (insn[1] & 0xFFE0001F) == 0x72A00001);
	verify((insn[3] & 0xFFE0001F) == 0x52800002 && (insn[4] & 0xFFE0001F) == 0x72A00002);
	jitWriteProtect(codeBuffer, false);
	insn[0] = 0x52800001 | ((tag & 0xffff) << 5);
	insn[1] = 0x72A00001 | ((tag >> 16) << 5);
	insn[3] = 0x52800002 | ((tag2 & 0xffff) << 5);
	insn[4] = 0x72A00002 | ((tag2 >> 16) << 5);
	jitWriteProtect(codeBuffer, true);
	virtmem::flush_cache(CC_RW2RX((void *)insn), CC_RW2RX((void *)(insn + 5)), insn, insn + 5);
}

u32 DynaRBI::Relink()
{
#ifndef NO_BLOCK_LINKING
	//printf("DynaRBI::Relink %08x\n", this->addr);
	jitWriteProtect(codeBuffer, false);
	Arm64Assembler *compiler = new Arm64Assembler(sh4ctx, codeBuffer, (u8 *)this->code + this->relink_offset);

	u32 code_size = compiler->RelinkBlock(this);
	compiler->Finalize(true);
	// DavCast: direct MMU slow paths follow the relink code
	verify(mmuSlowStart == 0 || relink_offset + compiler->GetBuffer()->GetSizeInBytes() <= mmuSlowStart);
	delete compiler;
	jitWriteProtect(codeBuffer, true);

	return code_size;
#else
	return 0;
#endif
}

void Arm64RegAlloc::Preload(u32 reg, eReg nreg)
{
	assembler->Ldr(Register(nreg, 32), assembler->sh4_context_mem_operand((Sh4RegType)reg));
}
void Arm64RegAlloc::Writeback(u32 reg, eReg nreg)
{
	assembler->Str(Register(nreg, 32), assembler->sh4_context_mem_operand((Sh4RegType)reg));
}
void Arm64RegAlloc::Preload_FPU(u32 reg, eFReg nreg)
{
	assembler->Ldr(VRegister(nreg, 32), assembler->sh4_context_mem_operand((Sh4RegType)reg));
}
void Arm64RegAlloc::Writeback_FPU(u32 reg, eFReg nreg)
{
	assembler->Str(VRegister(nreg, 32), assembler->sh4_context_mem_operand((Sh4RegType)reg));
}
#endif	// FEAT_SHREC == DYNAREC_JIT
