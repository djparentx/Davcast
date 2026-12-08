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

// Threaded sound: runs the AICA (ARM7 + sample generation) on its own thread, in batches.
// The SH4 thread starts a batch from the AICA scheduler event and waits for it at the next event
// or before any SH4-side access to the AICA.
namespace aica
{
// Defined in aica.cpp. Applies the SPU interrupt state on the SH4 side.
void applyDeferredSh4Ints();

namespace thread
{
#ifndef LIBRETRO
// Number of samples per batch (DAVCAST_AICA_BATCH, default 128)
u32 batchSize();
// True when called from the AICA thread
bool onAicaThread();
// Waits until the AICA thread is idle, then applies deferred SPU interrupt changes.
// No-op on the AICA thread.
void sync();
// Maximum number of batches in flight (DAVCAST_AICAQ, default 1)
u32 queueDepth();
// Called by the AICA scheduler event before kick(). With DAVCAST_AICAQ=1 (default) it is sync().
// Otherwise it waits only until fewer than DAVCAST_AICAQ batches are in flight, and does a full sync()
// when the SPU interrupt state must be applied.
void syncForUpdate();
// Queues a batch of samples on the AICA thread. Must be called after sync() or syncForUpdate().
void kick(u32 samples);
// Waits for the AICA thread and terminates it
void stop();
// Called by the AICA thread when the SPU interrupt state must be updated on the SH4 side
void requestSh4IntUpdate();
// SH4 side: reads the next CDDA sector ahead of time so that the AICA thread never touches the disc
void prefetchCdda();
// AICA thread: gets the prefetched CDDA sector. Returns false if threaded sound isn't running.
bool takeCdda(s16 *sector);
#else
inline bool onAicaThread() { return false; }
inline void sync() {}
inline void stop() {}
inline void requestSh4IntUpdate() {}
#endif
}
}
