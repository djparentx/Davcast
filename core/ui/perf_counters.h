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
#include <chrono>
#include <string>
#include "types.h"

// Performance counters for the on-screen diagnostics overlay.
// Modeled on DavStation's System::UpdatePerformanceCounters().
namespace perf
{
using Clock = std::chrono::steady_clock;

inline double elapsedMs(Clock::time_point start) {
	return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

// TEMPORARY diagnostics: GL renderer event counters, averaged per rendered frame
enum GlStat {
	GlDraw,			// glDrawElements / glDrawArrays calls
	GlPoly,			// polygon params walked by the draw lists
	GlPolySkip,		// polygon params skipped (merged, too small or depth never)
	GlProgram,		// glUseProgram calls that reached the driver
	GlTexBind,		// glBindTexture calls that reached the driver
	GlTexParam,		// glTexParameteri calls that reached the driver
	GlTexParamF,	// uncached glTexParameterf calls
	GlUniform,		// glUniform calls in SetGPState
	GlState,		// other state calls that reached the driver (blend, depth, stencil, cull, enable)
	GlStatCount
};

#ifndef LIBRETRO
// emulation thread, once per emulated vblank
void onVblank();
// render thread, once per rendered frame
void onFrame();
void addPresentTime(double ms);
void addSyncWait(double ms);

float getSpeed();
float getEmuCpuUsage();
float getEmuCpuTime();
float getRendCpuUsage();
float getRendCpuTime();
float getMinFrameTime();
float getAvgFrameTime();
float getMaxFrameTime();
float getPresentAvg();
float getPresentMax();
float getSyncWaitAvg();

// TEMPORARY diagnostics, remove after optimization
bool diagFinishEnabled();
void addFinishTime(double ms);
void addProcessTime(double ms);
void addRenderTime(double ms);
void addOsdTime(double ms);
void addTexUpdate(double ms);
void addTexUpload(double ms);
void onRenderedFrame();
void addEmuRenderWait(double ms);
void addEmuAudioWait(double ms);
void onTaFrame(bool skipped);
void onBlockCompiled();
void onCacheFlush();
void onBlockCheckFail();
// emulation thread: a faulting area 7 access was rewritten to call an on-chip RAM stub
void onOcrRewrite();
// emulation thread: CCN_CCR written by the guest
void onCcrWrite();
// host SIGSEGV handled by the fault handler. FaultRewrite: any fault handled by the dynarec (rewrite()), FaultWin: the
// part of it handled by the MMU window (mmuDirectFault)
enum FaultKind { FaultSmc, FaultVram, FaultFpcb, FaultRewrite, FaultWin, FaultKindCount };
void onFault(FaultKind kind);
// mmap / mprotect called by the MMU window (mmuwin.cpp)
void onMmuWinSyscall();
// mprotect called by virtmem::region_lock / region_unlock (code and texture protection)
void onRegionProtect();
// store queue translation memo miss (sqWriteMmuFast)
void onSqMemoMiss();
// emulation thread: sh4 cycles skipped by the wait loop skip
void addIdleSkip(u32 cycles);
// TEMPORARY diagnostics: WinCE kernel idle loop (idleskip::checkWince) calls, rejects by check, skips
enum WinceIdle { WiCall, WiRun, WiInt, WiSched, WiBl, WiOem, WiFlag, WiSkip, WiCount };
void onWinceIdle(WinceIdle kind);
// TEMPORARY diagnostics: spin loop skip (idleskip::checkSpin). SpHead and SpDisable are logged as totals.
enum SpinStat { SpHead, SpCheck, SpHit, SpSkip, SpDisable, SpCount };
void onSpin(SpinStat kind);
// TEMPORARY diagnostics: AICA batch queue (DAVCAST_AICAQ): batches in flight at each AICA event, waits for room
void onAicaQueue(u32 inFlight);
void onAicaQueueWait();
// TEMPORARY diagnostics: audio output. onAudioPush: samples (44.1 KHz frames) accepted by the backend and the
// samples still queued in it afterwards. setAudioInfo: backend name, output rate and buffer size, logged once.
void onAudioPush(u32 samples, u32 queued);
void onAudioUnderrun();
void setAudioInfo(const char *backend, u32 rate, u32 bufferSize);
void addAicaWait(double ms);
void setAicaCpuNs(u64 ns);
// render thread, GL renderer: count one GL event
void glStat(GlStat stat);
std::string getDiagText();
#else
inline void onVblank() {}
inline void addSyncWait(double) {}
inline bool diagFinishEnabled() { return false; }
inline void addFinishTime(double) {}
inline void addProcessTime(double) {}
inline void addRenderTime(double) {}
inline void addOsdTime(double) {}
inline void addTexUpdate(double) {}
inline void addTexUpload(double) {}
inline void onRenderedFrame() {}
inline void addEmuRenderWait(double) {}
inline void addEmuAudioWait(double) {}
inline void onTaFrame(bool) {}
inline void onBlockCompiled() {}
inline void onCacheFlush() {}
inline void onBlockCheckFail() {}
inline void onOcrRewrite() {}
inline void onCcrWrite() {}
enum FaultKind { FaultSmc, FaultVram, FaultFpcb, FaultRewrite, FaultWin, FaultKindCount };
inline void onFault(FaultKind) {}
inline void onMmuWinSyscall() {}
inline void onRegionProtect() {}
inline void onSqMemoMiss() {}
inline void addIdleSkip(u32) {}
enum WinceIdle { WiCall, WiRun, WiInt, WiSched, WiBl, WiOem, WiFlag, WiSkip, WiCount };
inline void onWinceIdle(WinceIdle) {}
enum SpinStat { SpHead, SpCheck, SpHit, SpSkip, SpDisable, SpCount };
inline void onSpin(SpinStat) {}
inline void onAicaQueue(u32) {}
inline void onAicaQueueWait() {}
inline void onAudioPush(u32, u32) {}
inline void onAudioUnderrun() {}
inline void setAudioInfo(const char *, u32, u32) {}
inline void glStat(GlStat) {}
#endif
}