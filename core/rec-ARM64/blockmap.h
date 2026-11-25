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

// TEMPORARY diagnostics, remove after optimization.
// DAVCAST_DIAG_BLOCKMAP=1 writes one line per compiled SH4 block to /opt/davcast/davcast_blocks.map
// DAVCAST_DIAG_BLOCKDUMP=1 also writes each block's SHIL ops and host code to /opt/davcast/davcast_blocks.dump
namespace blockmap
{
#ifndef LIBRETRO
// Called after the main loop has been (re)generated: everything compiled before is gone
void onMainloop(const void *start, const void *end);
// Called after a block has been compiled
void onBlock(const RuntimeBlockInfo *block, const void *rxCode);
#else
inline void onMainloop(const void *, const void *) {}
inline void onBlock(const RuntimeBlockInfo *, const void *) {}
#endif
}
