/*
	DavCast: arm64 instruction sequences used by rec_arm64.cpp, kept here so they can be tested on their own.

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
#include <aarch64/macro-assembler-aarch64.h>
#include <cstdint>
#include <cstring>

namespace davcast
{
// Branches to fail if the sz bytes (even) at ptr differ from what they are now: block self-check. Compares pairs of
// 64-bit words and chains the results with ccmp into one branch. Uses x9-x13.
static inline void genCodeCompare(vixl::aarch64::MacroAssembler& masm, const uint8_t *ptr, int32_t sz,
		vixl::aarch64::Label *fail)
{
	using namespace vixl::aarch64;
	if (sz <= 0)
		return;
	bool first = true;
	auto compare = [&masm, &first](const Register& a, const Register& b) {
		if (first)
			masm.Cmp(a, b);
		else
			masm.Ccmp(a, b, NoFlag, eq);	// already different: stays "ne"
		first = false;
	};
	auto load64 = [](const uint8_t *p) {
		uint64_t v;
		memcpy(&v, p, sizeof(v));
		return v;
	};
	masm.Ldr(x9, reinterpret_cast<uintptr_t>(ptr));
	for (; sz >= 16; sz -= 16, ptr += 16)
	{
		masm.Ldp(x10, x12, MemOperand(x9, 16, PostIndex));
		masm.Ldr(x11, load64(ptr));
		masm.Ldr(x13, load64(ptr + 8));
		compare(x10, x11);
		compare(x12, x13);
	}
	if (sz >= 8)
	{
		masm.Ldr(x10, MemOperand(x9, 8, PostIndex));
		masm.Ldr(x11, load64(ptr));
		compare(x10, x11);
		sz -= 8;
		ptr += 8;
	}
	if (sz >= 4)
	{
		uint32_t v;
		memcpy(&v, ptr, sizeof(v));
		masm.Ldr(w10, MemOperand(x9, 4, PostIndex));
		masm.Ldr(w11, v);
		compare(w10, w11);
		sz -= 4;
		ptr += 4;
	}
	if (sz >= 2)
	{
		uint16_t v;
		memcpy(&v, ptr, sizeof(v));
		masm.Ldrh(w10, MemOperand(x9, 2, PostIndex));
		masm.Mov(w11, v);
		compare(w10, w11);
	}
	masm.B(fail, ne);
}

// 32-bit store to the operand cache address array (F4xxxxxx), non-associative form, of a line that isn't valid and
// dirty: the same as Sh4OCache::WriteAddressArray. Anything else branches to other with addr and value unchanged.
// lines: the first cache line. value must not be w9, w11 or w12. Uses x9, x11, w12 and the flags.
static inline void genOcAddressWrite(vixl::aarch64::MacroAssembler& masm, const vixl::aarch64::Register& addr,
		const vixl::aarch64::Register& value, const void *lines, uint32_t lineSize, uint32_t validOffset,
		uint32_t dirtyOffset, uint32_t addressOffset, vixl::aarch64::Label *other)
{
	using namespace vixl::aarch64;
	masm.Lsr(w9, addr, 24);
	masm.Cmp(w9, 0xF4);
	masm.B(other, ne);
	masm.Tbnz(addr, 3, other);		// associative
	masm.Ubfx(w9, addr, 5, 9);		// line index
	masm.Mov(x11, reinterpret_cast<uintptr_t>(lines));
	masm.Mov(w12, lineSize);
	masm.Umaddl(x9, w9, w12, x11);
	masm.Ldrb(w11, MemOperand(x9, validOffset));
	masm.Ldrb(w12, MemOperand(x9, dirtyOffset));
	masm.And(w11, w11, w12);
	masm.Cbnz(w11, other);			// write-back needed
	masm.Ubfx(w11, value, 10, 19);
	masm.Str(w11, MemOperand(x9, addressOffset));
	masm.And(w11, value, 1);
	masm.Strb(w11, MemOperand(x9, validOffset));
	masm.Ubfx(w11, value, 1, 1);
	masm.Strb(w11, MemOperand(x9, dirtyOffset));
}
}	// namespace davcast
