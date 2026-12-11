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
#include "blockmap.h"
#include "hw/sh4/dyna/blockmanager.h"
#include "hw/sh4/dyna/shil.h"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <set>
#include <string>

namespace blockmap
{
static constexpr const char *MAP_PATH = "/opt/davcast/davcast_blocks.map";
static constexpr const char *DUMP_PATH = "/opt/davcast/davcast_blocks.dump";

static bool envEnabled(const char *name)
{
	const char *env = getenv(name);
	return env != nullptr && env[0] == '1';
}

static FILE *mapFile()
{
	static FILE *file = [] {
		FILE *f = envEnabled("DAVCAST_DIAG_BLOCKMAP") ? fopen(MAP_PATH, "w") : nullptr;
		if (f != nullptr)
			fprintf(f, "# M <mainloop_start> <mainloop_end>\n"
					"# S <stub_region_start> <name>\n"
					"# O <imm|fault> <sh4_addr> <size> <r|w>\n"
					"# R <pc> <free_kb> <space|pc>\n"
					"# O nomap <addr29> <reason>\n"
					"# C <ccr_value> (only when the value changes)\n"
					"# B <rx_start> <rx_end> <guest_pc> <guest_ops> <shil_ops> <readm_const> <readm_reg> <writem_const> <writem_reg>"
					" <fpu> <helper> <ifb> <block_type> <temp> <helper_names> <branch_pc> <next_pc> <slow_mem>\n");
		return f;
	}();
	return file;
}

static FILE *dumpFile()
{
	static FILE *file = [] {
		return envEnabled("DAVCAST_DIAG_BLOCKDUMP") ? fopen(DUMP_PATH, "w") : nullptr;
	}();
	return file;
}

static bool isFpu(shilop op)
{
	switch (op)
	{
	case shop_fadd: case shop_fsub: case shop_fmul: case shop_fdiv:
	case shop_fabs: case shop_fneg: case shop_fsqrt: case shop_fmac:
	case shop_fsrra: case shop_fsca: case shop_fipr: case shop_ftrv:
	case shop_fseteq: case shop_fsetgt: case shop_frswap:
	case shop_cvt_f2i_t: case shop_cvt_i2f_n: case shop_cvt_i2f_z:
		return true;
	default:
		return false;
	}
}

// Ops compiled natively by Arm64Assembler::compileBlock(). Anything else calls a C++ helper.
static bool isNative(shilop op)
{
	switch (op)
	{
	case shop_adc: case shop_add: case shop_and: case shop_cvt_f2i_t: case shop_cvt_i2f_n: case shop_cvt_i2f_z:
	case shop_ext_s16: case shop_ext_s8: case shop_fabs: case shop_fadd: case shop_fdiv: case shop_fipr:
	case shop_fmac: case shop_fmul: case shop_fneg: case shop_frswap: case shop_fsca: case shop_fseteq:
	case shop_fsetgt: case shop_fsqrt: case shop_fsrra: case shop_fsub: case shop_ftrv: case shop_ifb:
	case shop_jcond: case shop_jdyn: case shop_mov32: case shop_mov64: case shop_mul_i32: case shop_mul_s16:
	case shop_mul_s64: case shop_mul_u16: case shop_mul_u64: case shop_neg: case shop_negc: case shop_not:
	case shop_or: case shop_pref: case shop_readm: case shop_rocl: case shop_rocr: case shop_ror:
	case shop_sar: case shop_sbc: case shop_setab: case shop_setae: case shop_seteq: case shop_setge:
	case shop_setgt: case shop_setpeq: case shop_shad: case shop_shl: case shop_shld: case shop_shr:
	case shop_sub: case shop_swaplb: case shop_sync_fpscr: case shop_sync_sr: case shop_test:
	case shop_writem: case shop_xor: case shop_xtrct:
		return true;
	default:
		return false;
	}
}

void periodicFlush()
{
	FILE *f = mapFile();
	if (f != nullptr)
		fflush(f);
}

void onMainloop(const void *start, const void *end)
{
	FILE *f = mapFile();
	if (f == nullptr)
		return;
	fprintf(f, "M %016llx %016llx\n", (unsigned long long)(uintptr_t)start, (unsigned long long)(uintptr_t)end);
}

void onStubRegion(const char *name, const void *start)
{
	FILE *f = mapFile();
	if (f == nullptr)
		return;
	fprintf(f, "S %016llx %s\n", (unsigned long long)(uintptr_t)start, name);
}

void onOcrSite(const char *kind, u32 addr, u32 size, bool write)
{
	FILE *f = mapFile();
	if (f == nullptr)
		return;
	fprintf(f, "O %s %08x %u %c\n", kind, addr, size, write ? 'w' : 'r');
}

void onCacheReset(u32 pc, u32 freeKb, const char *reason)
{
	FILE *f = mapFile();
	if (f == nullptr)
		return;
	fprintf(f, "R %08x %u %s\n", pc, freeKb, reason);
}

void onOcrNoMap(u32 addr29, const char *reason)
{
	FILE *f = mapFile();
	if (f == nullptr)
		return;
	fprintf(f, "O nomap %08x %s\n", addr29, reason);
}

void onCcrWrite(u32 value)
{
	FILE *f = mapFile();
	if (f == nullptr)
		return;
	// only changes of value: games rewrite the same value hundreds of times per second
	static u32 lastValue = 0xFFFFFFFF;
	if (value == lastValue)
		return;
	lastValue = value;
	fprintf(f, "C %08x\n", value);
}

static CodeStats totals;

const CodeStats& codeStats()
{
	return totals;
}

void onBlock(const RuntimeBlockInfo *block, const void *rxCode, u32 slowMemOps)
{
	totals.blocks++;
	totals.hostBytes += block->host_code_size + block->mmuColdSize;
	totals.guestOps += block->guest_opcodes;
	if (block->mmuSlowStart != 0 && block->host_code_size > block->mmuSlowStart)
		totals.slowBytes += block->host_code_size - block->mmuSlowStart;
	totals.slowBytes += block->mmuColdSize;	// DavCast: slow paths in the cold region (DAVCAST_COLDSPLIT)
	FILE *f = mapFile();
	if (f == nullptr)
		return;
	u32 readmConst = 0, readmReg = 0, writemConst = 0, writemReg = 0, fpu = 0, helper = 0, ifb = 0;
	std::set<std::string> helperNames;
	for (const shil_opcode& op : block->oplist)
	{
		if (op.op == shop_readm)
			(op.rs1.is_imm() ? readmConst : readmReg)++;
		else if (op.op == shop_writem)
			(op.rs1.is_imm() ? writemConst : writemReg)++;
		else if (op.op == shop_ifb)
			ifb++;
		if (isFpu(op.op))
			fpu++;
		if (!isNative(op.op))
		{
			helper++;
			helperNames.insert(shil_opcode_name(op.op));
		}
	}
	std::string names;
	for (const std::string& name : helperNames)
		names += (names.empty() ? "" : ",") + name;
	if (names.empty())
		names = "-";

	const uintptr_t start = (uintptr_t)rxCode;
	fprintf(f, "B %016llx %016llx %08x %4u %4u %3u %3u %3u %3u %3u %3u %3u %08x %u %s %08x %08x %u\n",
			(unsigned long long)start, (unsigned long long)(start + block->host_code_size),
			block->vaddr, block->guest_opcodes, (u32)block->oplist.size(),
			readmConst, readmReg, writemConst, writemReg, fpu, helper, ifb,
			(u32)block->BlockType, block->temp_block ? 1 : 0, names.c_str(), block->BranchBlock, block->NextBlock, slowMemOps);
	// DavCast: the block's MMU slow paths in the cold region (DAVCAST_COLDSPLIT): rx start, rx end, sh4 vaddr
	if (block->mmuColdSize != 0 && !block->mmuDirect.empty())
	{
		u32 coldOffset = block->mmuDirect[0].slowOffset;
		for (const auto& site : block->mmuDirect)
			coldOffset = std::min(coldOffset, site.slowOffset);
		const uintptr_t cold = start + coldOffset;
		fprintf(f, "K %016llx %016llx %08x\n", (unsigned long long)cold, (unsigned long long)(cold + block->mmuColdSize),
				block->vaddr);
	}

	FILE *d = dumpFile();
	if (d == nullptr)
		return;
	fprintf(d, "BLOCK %08x rx %016llx size %u\n", block->vaddr, (unsigned long long)start, block->host_code_size);
	for (const shil_opcode& op : block->oplist)
		fprintf(d, "  SHIL %s\n", op.dissasm().c_str());
	const u32 *code = (const u32 *)block->code;
	for (u32 i = 0; i < block->host_code_size / 4; i++)
		fprintf(d, "%s%08x", i % 8 == 0 ? "\n  HOST " : " ", code[i]);
	fprintf(d, "\nEND\n");
	fflush(d);
}

}
#endif
