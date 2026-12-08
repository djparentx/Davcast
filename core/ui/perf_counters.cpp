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
#include "perf_counters.h"
#include "types.h"
#include "hw/sh4/sh4_sched.h"
#include "hw/sh4/modules/mmu_stats.h"
#include "hw/sh4/sh4_mmr.h"
#include "hw/mem/caller_stats.h"
#include "hw/sh4/dyna/blockmanager.h"
#include "hw/sh4/modules/mmu.h"
#if HOST_CPU == CPU_ARM64
#include "rec-ARM64/blockmap.h"
#endif
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <string>
#include <unistd.h>
#ifndef _WIN32
#include <time.h>
#endif

namespace perf
{
static constexpr double UPDATE_INTERVAL_MS = 1000.0;

// TEMPORARY diagnostics, remove after optimization
static constexpr const char *DIAG_LOG_PATH = "/opt/davcast/davcast_diag.log";
static constexpr const char *BENCH_LOG_PATH = "/opt/davcast/bench.log";
static constexpr const char *CPU_FREQ_PATH = "/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq";
static constexpr const char *GPU_FREQ_PATH = "/sys/class/devfreq/ff400000.gpu/cur_freq";
static constexpr const char *DMC_FREQ_PATH = "/sys/class/devfreq/dmc/cur_freq";

// Written by the emulation thread
static std::atomic<u64> emuCpuNs { 0 };
static std::atomic<u64> sh4Cycles { 0 };
static std::atomic<u32> vblankCount { 0 };

// Render thread accumulators
static bool started;
static Clock::time_point intervalStart;
static Clock::time_point lastFrame;
static u32 framesRun;
static float minFrameAcc, avgFrameAcc, maxFrameAcc;
static double presentAcc, presentMaxAcc;
static u32 presentCount;
static double syncWaitAcc;
static u64 lastEmuCpuNs, lastRendCpuNs, lastSh4Cycles;
static u32 lastVblankCount;

// Published values
static float speed;
static float emuCpuUsage, emuCpuTime;
static float rendCpuUsage, rendCpuTime;
static float minFrameTime, avgFrameTime, maxFrameTime;
static float presentAvg, presentMax;
static float syncWaitAvg;

// TEMPORARY diagnostics: render thread accumulators
static double finishAcc, processAcc, renderAcc, osdAcc, texUpdateAcc, texUploadAcc;
static u32 texUpdateCount, renderedFrames;
// TEMPORARY diagnostics: emulation thread accumulators
static std::atomic<u64> emuRenderWaitNs { 0 };
static std::atomic<u64> emuAudioWaitNs { 0 };
static std::atomic<u32> taFrames { 0 };
static std::atomic<u32> taSkipped { 0 };
static std::atomic<u32> blocksCompiled { 0 };
static std::atomic<u32> cacheFlushes { 0 };
static std::atomic<u32> blockCheckFails { 0 };
static std::atomic<u32> ocrRewrites { 0 };
static std::atomic<u32> ccrWrites { 0 };
static std::atomic<u32> faults[FaultKindCount];
static std::atomic<u32> winceIdle[WiCount];
static u32 winceIdleSec[WiCount];
static std::atomic<u32> spinStats[SpCount];
static u32 spinStatsSec[SpCount];
static u32 spinHeads;		// totals
static std::atomic<u32> aqSum, aqCount, aqWaits;
static float aqInFlight;
static u32 aqWaitsSec;
static std::atomic<u64> audioPushed;
static std::atomic<u32> audioQueued, audioUnderruns;
static u32 audioQueuedPrev, audioConsumedSec, audioUnderrunsSec, audioQueuedNow;
static std::mutex audioInfoMutex;
static std::string audioInfo;
static bool audioInfoLogged;
static u32 spinDisabled;
static std::atomic<u32> mmuWinSyscalls { 0 };
static std::atomic<u32> regionProtects { 0 };
static std::atomic<u32> sqMemoMisses { 0 };
static std::atomic<u64> idleSkipCycles { 0 };
static std::atomic<u64> aicaWaitNs { 0 };
static std::atomic<u32> aicaWaits { 0 };
static std::atomic<u64> aicaCpuNs { 0 };
static u64 lastAicaCpuNs;
// TEMPORARY diagnostics: GL renderer counters (render thread)
static u32 glStatAcc[GlStatCount];
static float glStatAvg[GlStatCount];
// TEMPORARY diagnostics: published values
static float fps;
static float finishAvg, processAvg, renderAvg, osdAvg, texUpdateAvg, texUploadAvg, texUpdatesPerFrame;
static float emuRenderWaitPct, emuAudioWaitPct;
static u32 taFramesSec, taSkippedSec, renderedSec, compiledSec, flushesSec, checkFailsSec, ocrSitesSec, ccrWritesSec;
static u32 faultsSec[FaultKindCount], mmuWinSyscallsSec, regionProtectsSec, sqMemoMissesSec;
static u32 dynCountersSec[DcCount], dynCountersLast[DcCount], fullTableSize;
static u32 cpuMHz, gpuMHz, dmcMHz;
static float aicaCpuPct, aicaWaitPct;
static u32 aicaWaitsSec;
static float idleSkipPct;
// TEMPORARY diagnostics: MMU translation counters, per second
static MmuStats lastMmuStats;
static u32 mmuBmvSec, mmuItrSec, mmuDtrSec, mmuSqSec, mmuH4kSec, mmuH64kSec, mmuH1mSec, mmuMissSec, mmuWinceSec;
static float mmuLruPct, mmuChainAvg;
static FILE *diagLog;
static bool diagLogTried;
static Clock::time_point diagStart;

static u64 threadCpuNs()
{
#ifndef _WIN32
	timespec ts;
	if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts) == 0)
		return (u64)ts.tv_sec * 1000000000ull + (u64)ts.tv_nsec;
#endif
	return 0;
}

static u64 msToNs(double ms) {
	return (u64)(ms * 1000000.0);
}

// Reads a frequency from sysfs and converts it to MHz
static u32 readFreqMHz(const char *path, u32 divider)
{
	FILE *f = fopen(path, "r");
	if (f == nullptr)
		return 0;
	unsigned long long value = 0;
	if (fscanf(f, "%llu", &value) != 1)
		value = 0;
	fclose(f);
	return (u32)(value / divider);
}

bool diagFinishEnabled()
{
	static const bool enabled = [] {
		const char *env = getenv("DAVCAST_DIAG_FINISH");
		return env != nullptr && env[0] == '1';
	}();
	return enabled;
}

static void writeDiagLog()
{
	if (!diagLogTried)
	{
		diagLogTried = true;
		diagLog = fopen(DIAG_LOG_PATH, "w");
		if (diagLog != nullptr)
		{
			diagStart = Clock::now();
			fprintf(diagLog, "glFinish before swap: %s\n", diagFinishEnabled() ? "ON" : "OFF");
			fprintf(diagLog, "%7s %6s %6s %8s %8s %6s %7s %6s %7s %8s %8s %7s %7s %8s %8s %6s %5s %7s %7s %6s %6s %5s %5s %5s %5s %5s %5s %6s %6s %6s %6s %6s %6s %6s %6s %6s %6s %6s %6s %6s %6s %6s %6s %8s %8s %8s %7s %6s %8s %7s %7s %6s %7s %7s %6s %6s %6s %6s %6s %6s %7s %7s %7s %7s %8s %8s %8s %7s %7s %7s %7s %7s %7s %6s %6s %7s %7s %8s %7s %7s %7s %7s %7s %7s %7s %7s %7s %7s %6s %5s %7s %7s %7s %5s %6s %7s %6s %6s\n",
					"time_s", "fps", "speed%", "frm_avg", "frm_max",
					"emu%", "emu_ms", "rend%", "rend_ms",
					"pres_avg", "pres_max", "sync_ms", "finish",
					"process", "render", "osd",
					"tex_n", "tex_ms", "upld_ms",
					"rwait%", "await%",
					"ta_f", "skip", "rend_f",
					"comp", "flush", "chkf", "idle%",
					"cpuMHz", "gpuMHz", "dmcMHz",
					"aica%", "aicaw%", "aicw/s",
					"draws", "polys", "pskip", "prog", "texb", "texp", "texpf", "unif", "state",
					"bmv/s", "itr/s", "dtr/s", "sq/s", "lru%", "h4k/s", "h64k/s", "h1m/s", "chain", "miss/s", "wince/s", "ocrs", "ccrw/s", "ocrmap",
					"smc/s", "vram/s", "fpcb/s", "win/s", "rewr/s", "wsys/s", "prot/s", "sqmiss/s",
					"disp/s", "reval/s", "rvfail/s", "link/s", "utlb/s", "epoch/s", "asid/s", "ftab", "ifb/s",
					"pgw/s", "reprot/s", "rpblk/s", "repw/s", "memom/s", "f4in/s",
					"wcall/s", "wrun/s", "wint/s", "wsch/s", "wbl/s", "woem/s", "wflag/s", "wskip/s",
					"sphead", "spdis", "spchk/s", "sphit/s", "spskp/s", "aqin", "aqw/s", "aplay/s", "aqueue", "aund/s");
		}
	}
	if (diagLog == nullptr)
		return;
	{
		std::lock_guard<std::mutex> lock(audioInfoMutex);
		if (!audioInfoLogged && !audioInfo.empty())
		{
			fprintf(diagLog, "%s\n", audioInfo.c_str());
			audioInfoLogged = true;
		}
	}
	const double t = std::chrono::duration<double>(Clock::now() - diagStart).count();
	fprintf(diagLog, "%7.1f %6.1f %6.1f %8.2f %8.2f %6.1f %7.2f %6.1f %7.2f %8.2f %8.2f %7.2f %7.2f %8.2f %8.2f %6.2f %5.1f %7.2f %7.2f %6.1f %6.1f %5u %5u %5u %5u %5u %5u %6.1f %6u %6u %6u %6.1f %6.1f %6u %6.0f %6.0f %6.0f %6.0f %6.0f %6.0f %6.0f %6.0f %6.0f %8u %8u %8u %7u %6.1f %8u %7u %7u %6.2f %7u %7u %6u %6u %6u %6u %6u %6u %7u %7u %7u %7u %8u %8u %8u %7u %7u %7u %7u %7u %7u %6u %6u %7u %7u %8u %7u %7u %7u %7u %7u %7u %7u %7u %7u %7u %6u %5u %7u %7u %7u %5.2f %6u %7u %6u %6u\n",
			t, fps, speed, avgFrameTime, maxFrameTime,
			emuCpuUsage, emuCpuTime, rendCpuUsage, rendCpuTime,
			presentAvg, presentMax, syncWaitAvg, finishAvg,
			processAvg, renderAvg, osdAvg,
			texUpdatesPerFrame, texUpdateAvg, texUploadAvg,
			emuRenderWaitPct, emuAudioWaitPct,
			taFramesSec, taSkippedSec, renderedSec,
			compiledSec, flushesSec, checkFailsSec, idleSkipPct,
			cpuMHz, gpuMHz, dmcMHz,
			aicaCpuPct, aicaWaitPct, aicaWaitsSec,
			glStatAvg[GlDraw], glStatAvg[GlPoly], glStatAvg[GlPolySkip], glStatAvg[GlProgram], glStatAvg[GlTexBind],
			glStatAvg[GlTexParam], glStatAvg[GlTexParamF], glStatAvg[GlUniform], glStatAvg[GlState],
			mmuBmvSec, mmuItrSec, mmuDtrSec, mmuSqSec, mmuLruPct, mmuH4kSec, mmuH64kSec, mmuH1mSec,
			mmuChainAvg, mmuMissSec, mmuWinceSec, ocrSitesSec, ccrWritesSec, ocrMappedPages(),
			faultsSec[FaultSmc], faultsSec[FaultVram], faultsSec[FaultFpcb], faultsSec[FaultWin],
			faultsSec[FaultRewrite] >= faultsSec[FaultWin] ? faultsSec[FaultRewrite] - faultsSec[FaultWin] : 0,
			mmuWinSyscallsSec, regionProtectsSec, sqMemoMissesSec,
			dynCountersSec[DcDispatch], dynCountersSec[DcReval], dynCountersSec[DcRevalFail],
			dynCountersSec[DcLink], dynCountersSec[DcUtlb], dynCountersSec[DcEpoch],
			dynCountersSec[DcAsid], fullTableSize, dynCountersSec[DcIfb],
			dynCountersSec[DcPageWrite], dynCountersSec[DcReprot], dynCountersSec[DcReprotBlk], dynCountersSec[DcRewrite],
			dynCountersSec[DcMemoMiss], dynCountersSec[DcF4Inline],
			winceIdleSec[WiCall], winceIdleSec[WiRun], winceIdleSec[WiInt], winceIdleSec[WiSched],
			winceIdleSec[WiBl], winceIdleSec[WiOem], winceIdleSec[WiFlag], winceIdleSec[WiSkip],
			spinHeads, spinDisabled, spinStatsSec[SpCheck], spinStatsSec[SpHit], spinStatsSec[SpSkip],
			aqInFlight, aqWaitsSec, audioConsumedSec, audioQueuedNow, audioUnderrunsSec);
	fflush(diagLog);
}

#include <linux/perf_event.h>
#include <sys/ioctl.h>
#include <sys/syscall.h>

// Hardware counters of the calling (emulation) thread: cycles + 6 raw ARMv8 PMU events in one group.
// Raw events: 0x08 inst retired, 0x01 L1I refill, 0x02 L1I TLB refill, 0x10 branch mispredict, 0x17 L2D refill, 0x03 L1D refill
namespace
{
constexpr int PMU_EVENTS = 7;
const u64 pmuRaw[PMU_EVENTS] = { 0, 0x08, 0x01, 0x02, 0x10, 0x17, 0x03 };
int pmuFd[PMU_EVENTS] = { -1, -1, -1, -1, -1, -1, -1 };
bool pmuOpen = false;

void pmuStart()
{
	for (int i = 0; i < PMU_EVENTS; i++)
	{
		perf_event_attr attr{};
		attr.size = sizeof(attr);
		attr.type = i == 0 ? PERF_TYPE_HARDWARE : PERF_TYPE_RAW;
		attr.config = i == 0 ? PERF_COUNT_HW_CPU_CYCLES : pmuRaw[i];
		attr.disabled = i == 0;
		attr.exclude_hv = 1;
		attr.read_format = PERF_FORMAT_GROUP | PERF_FORMAT_TOTAL_TIME_ENABLED | PERF_FORMAT_TOTAL_TIME_RUNNING;
		pmuFd[i] = (int)syscall(SYS_perf_event_open, &attr, 0, -1, i == 0 ? -1 : pmuFd[0], 0);
		if (pmuFd[i] < 0)
		{
			for (int j = 0; j < i; j++)
				close(pmuFd[j]);
			return;
		}
	}
	ioctl(pmuFd[0], PERF_EVENT_IOC_RESET, PERF_IOC_FLAG_GROUP);
	ioctl(pmuFd[0], PERF_EVENT_IOC_ENABLE, PERF_IOC_FLAG_GROUP);
	pmuOpen = true;
}

// values[PMU_EVENTS]; false if the counters are unavailable or the group was not scheduled for the whole interval
bool pmuStop(u64 *values)
{
	if (!pmuOpen)
		return false;
	ioctl(pmuFd[0], PERF_EVENT_IOC_DISABLE, PERF_IOC_FLAG_GROUP);
	u64 buf[3 + PMU_EVENTS];	// nr, time_enabled, time_running, values
	const ssize_t n = read(pmuFd[0], buf, sizeof(buf));
	if (n < (ssize_t)sizeof(buf) || buf[0] != PMU_EVENTS || buf[1] == 0 || buf[2] != buf[1])
		return false;
	for (int i = 0; i < PMU_EVENTS; i++)
		values[i] = buf[3 + i];
	return true;
}
}

// DAVCAST_BENCH=<seconds>: unattended benchmark. Turns fast-forward on (no vsync, no audio throttle), waits 5 s for the
// JIT to warm up, measures emulated sh4 cycles and emulation thread CPU time over <seconds>, appends one line to
// BENCH_LOG_PATH and exits. Combine with Dreamcast.AutoLoadState=yes to start from a savestate. Emulation thread only.
static void benchTick()
{
	static const double seconds = [] {
		const char *env = getenv("DAVCAST_BENCH");
		return env != nullptr ? atof(env) : 0.0;
	}();
	if (seconds <= 0.0)
		return;
	static constexpr double WARMUP_S = 5.0;
	static Clock::time_point t0;
	static bool begun = false, measuring = false;
	static u64 cycles0, cpu0;

	const Clock::time_point now = Clock::now();
	if (!begun)
	{
		begun = true;
		t0 = now;
		settings.input.fastForwardMode = true;
		return;
	}
	const double elapsed = std::chrono::duration<double>(now - t0).count();
	if (!measuring)
	{
		if (elapsed < WARMUP_S)
			return;
		measuring = true;
		t0 = now;
		cycles0 = sh4_sched_now64();
		cpu0 = threadCpuNs();
		pmuStart();
		return;
	}
	if (elapsed < seconds)
		return;
	const double cycles = (double)(sh4_sched_now64() - cycles0);
	const double cpuS = (double)(threadCpuNs() - cpu0) / 1e9;
	u64 pmu[PMU_EVENTS];
	const bool havePmu = pmuStop(pmu);
#if HOST_CPU == CPU_ARM64
	const blockmap::CodeStats& cs = blockmap::codeStats();
#else
	const struct { u64 blocks = 0, hostBytes = 0, guestOps = 0, slowBytes = 0; } cs;
#endif
	const char *align = getenv("DAVCAST_BALIGN");
	FILE *f = fopen(BENCH_LOG_PATH, "a");
	if (f != nullptr)
	{
		const std::string &path = settings.content.path;
		const size_t slash = path.find_last_of('/');
		fprintf(f, "%-40s wall %6.2f s  speed %7.1f %%  emu_cpu %6.2f s  emu_busy %5.1f %%",
				path.substr(slash == std::string::npos ? 0 : slash + 1).c_str(), elapsed,
				cycles / ((double)SH4_MAIN_CLOCK * elapsed) * 100.0, cpuS, cpuS / elapsed * 100.0);
		if (havePmu && pmu[1] != 0)
		{
			const double kinst = (double)pmu[1] / 1000.0;
			fprintf(f, "  ipc %5.3f  l1i %5.1f  itlb %5.2f  brmis %5.1f  l2 %5.1f  l1d %5.1f",
					(double)pmu[1] / (double)pmu[0], pmu[2] / kinst, pmu[3] / kinst, pmu[4] / kinst, pmu[5] / kinst, pmu[6] / kinst);
		}
		else
			fprintf(f, "  ipc    n/a  l1i   n/a  itlb   n/a  brmis   n/a  l2   n/a  l1d   n/a");
		fprintf(f, "  blocks %6llu  B/guest_op %5.1f  slow %4.1f %%  balign %s\n", (unsigned long long)cs.blocks,
				cs.guestOps != 0 ? (double)cs.hostBytes / (double)cs.guestOps : 0.0,
				cs.hostBytes != 0 ? (double)cs.slowBytes / (double)cs.hostBytes * 100.0 : 0.0, align != nullptr ? align : "0");
		fclose(f);
	}
	_exit(0);
}

void onVblank()
{
	benchTick();
	emuCpuNs.store(threadCpuNs(), std::memory_order_relaxed);
	sh4Cycles.store(sh4_sched_now64(), std::memory_order_relaxed);
	vblankCount.fetch_add(1, std::memory_order_relaxed);
}

static void resetBaseline(Clock::time_point now)
{
	intervalStart = now;
	lastFrame = now;
	framesRun = 0;
	minFrameAcc = avgFrameAcc = maxFrameAcc = 0.f;
	presentAcc = presentMaxAcc = 0.0;
	presentCount = 0;
	syncWaitAcc = 0.0;
	lastEmuCpuNs = emuCpuNs.load(std::memory_order_relaxed);
	lastSh4Cycles = sh4Cycles.load(std::memory_order_relaxed);
	lastVblankCount = vblankCount.load(std::memory_order_relaxed);
	lastRendCpuNs = threadCpuNs();

	finishAcc = processAcc = renderAcc = osdAcc = texUpdateAcc = texUploadAcc = 0.0;
	texUpdateCount = renderedFrames = 0;
	for (u32& acc : glStatAcc)
		acc = 0;
}

void onFrame()
{
	const Clock::time_point now = Clock::now();
	if (!started)
	{
		resetBaseline(now);
		started = true;
		return;
	}
	const float frameTime = (float)std::chrono::duration<double, std::milli>(now - lastFrame).count();
	lastFrame = now;
	minFrameAcc = framesRun == 0 ? frameTime : std::min(minFrameAcc, frameTime);
	avgFrameAcc += frameTime;
	maxFrameAcc = std::max(maxFrameAcc, frameTime);
	framesRun++;

	const double intervalMs = std::chrono::duration<double, std::milli>(now - intervalStart).count();
	if (intervalMs < UPDATE_INTERVAL_MS)
		return;
	// Reset, state load or new emulation thread: the counters went backwards. Start a new interval.
	if (sh4Cycles.load(std::memory_order_relaxed) < lastSh4Cycles || emuCpuNs.load(std::memory_order_relaxed) < lastEmuCpuNs)
	{
		resetBaseline(now);
		return;
	}

	const float framesRunf = (float)std::max(framesRun, 1u);
	minFrameTime = minFrameAcc;
	avgFrameTime = avgFrameAcc / framesRunf;
	maxFrameTime = maxFrameAcc;

	// Emulation speed: emulated SH4 cycles vs real SH4 clock over the interval
	const u64 cycles = sh4Cycles.load(std::memory_order_relaxed);
	speed = (float)((double)(cycles - lastSh4Cycles) / ((double)SH4_MAIN_CLOCK * intervalMs / 1000.0) * 100.0);

	// Emulation thread CPU usage
	const u64 emuNs = emuCpuNs.load(std::memory_order_relaxed);
	const u32 vblanks = vblankCount.load(std::memory_order_relaxed);
	const u32 vblanksRun = std::max(vblanks - lastVblankCount, 1u);
	const double emuDeltaMs = (double)(emuNs - lastEmuCpuNs) / 1000000.0;
	emuCpuUsage = (float)(emuDeltaMs / intervalMs * 100.0);
	emuCpuTime = (float)(emuDeltaMs / vblanksRun);

	// Render thread CPU usage
	const u64 rendNs = threadCpuNs();
	const double rendDeltaMs = (double)(rendNs - lastRendCpuNs) / 1000000.0;
	rendCpuUsage = (float)(rendDeltaMs / intervalMs * 100.0);
	rendCpuTime = (float)(rendDeltaMs / framesRunf);

	presentAvg = (float)(presentAcc / std::max(presentCount, 1u));
	presentMax = (float)presentMaxAcc;
	syncWaitAvg = (float)(syncWaitAcc / framesRunf);

	// TEMPORARY diagnostics
	const double intervalSec = intervalMs / 1000.0;
	fps = (float)(framesRun / intervalSec);
	finishAvg = (float)(finishAcc / framesRunf);
	processAvg = (float)(processAcc / framesRunf);
	renderAvg = (float)(renderAcc / framesRunf);
	osdAvg = (float)(osdAcc / framesRunf);
	texUpdateAvg = (float)(texUpdateAcc / framesRunf);
	texUploadAvg = (float)(texUploadAcc / framesRunf);
	texUpdatesPerFrame = (float)texUpdateCount / framesRunf;
	emuRenderWaitPct = (float)((double)emuRenderWaitNs.exchange(0, std::memory_order_relaxed) / 1000000.0 / intervalMs * 100.0);
	emuAudioWaitPct = (float)((double)emuAudioWaitNs.exchange(0, std::memory_order_relaxed) / 1000000.0 / intervalMs * 100.0);
	taFramesSec = (u32)(taFrames.exchange(0, std::memory_order_relaxed) / intervalSec + 0.5);
	taSkippedSec = (u32)(taSkipped.exchange(0, std::memory_order_relaxed) / intervalSec + 0.5);
	renderedSec = (u32)(renderedFrames / intervalSec + 0.5);
	const float renderedFramesf = (float)std::max(renderedFrames, 1u);
	for (int i = 0; i < GlStatCount; i++)
		glStatAvg[i] = (float)glStatAcc[i] / renderedFramesf;

	compiledSec = (u32)(blocksCompiled.exchange(0, std::memory_order_relaxed) / intervalSec + 0.5);
	flushesSec = (u32)(cacheFlushes.exchange(0, std::memory_order_relaxed) / intervalSec + 0.5);
	checkFailsSec = (u32)(blockCheckFails.exchange(0, std::memory_order_relaxed) / intervalSec + 0.5);
	ocrSitesSec = (u32)(ocrRewrites.exchange(0, std::memory_order_relaxed) / intervalSec + 0.5);
	ccrWritesSec = (u32)(ccrWrites.exchange(0, std::memory_order_relaxed) / intervalSec + 0.5);
	for (int i = 0; i < FaultKindCount; i++)
		faultsSec[i] = (u32)(faults[i].exchange(0, std::memory_order_relaxed) / intervalSec + 0.5);
	for (int i = 0; i < WiCount; i++)
		winceIdleSec[i] = (u32)(winceIdle[i].exchange(0, std::memory_order_relaxed) / intervalSec + 0.5);
	spinHeads += spinStats[SpHead].exchange(0, std::memory_order_relaxed);
	spinDisabled += spinStats[SpDisable].exchange(0, std::memory_order_relaxed);
	{
		const u32 n = aqCount.exchange(0, std::memory_order_relaxed);
		const u32 sum = aqSum.exchange(0, std::memory_order_relaxed);
		aqInFlight = n != 0 ? (float)sum / n : 0.f;
		aqWaitsSec = (u32)(aqWaits.exchange(0, std::memory_order_relaxed) / intervalSec + 0.5);
	}
	{
		// samples played by the device in the interval = samples pushed - growth of the backend queue
		const s64 pushed = (s64)audioPushed.exchange(0, std::memory_order_relaxed);
		audioQueuedNow = audioQueued.load(std::memory_order_relaxed);
		const s64 consumed = pushed - ((s64)audioQueuedNow - (s64)audioQueuedPrev);
		audioQueuedPrev = audioQueuedNow;
		audioConsumedSec = consumed > 0 ? (u32)(consumed / intervalSec + 0.5) : 0;
		audioUnderrunsSec = (u32)(audioUnderruns.exchange(0, std::memory_order_relaxed) / intervalSec + 0.5);
	}
	for (int i : { SpCheck, SpHit, SpSkip })
		spinStatsSec[i] = (u32)(spinStats[i].exchange(0, std::memory_order_relaxed) / intervalSec + 0.5);
	mmuWinSyscallsSec = (u32)(mmuWinSyscalls.exchange(0, std::memory_order_relaxed) / intervalSec + 0.5);
	regionProtectsSec = (u32)(regionProtects.exchange(0, std::memory_order_relaxed) / intervalSec + 0.5);
	sqMemoMissesSec = (u32)(sqMemoMisses.exchange(0, std::memory_order_relaxed) / intervalSec + 0.5);
	// emulation thread counters, only written by the emulation thread: per second from the difference with the last read
	for (int i = 0; i < DcCount; i++)
	{
		const u32 value = ((volatile u32 *)dynCounters)[i];
		dynCountersSec[i] = (u32)((u32)(value - dynCountersLast[i]) / intervalSec + 0.5);
		dynCountersLast[i] = value;
	}
#ifdef FAST_MMU
	fullTableSize = mmuFullTableSize();
#endif
	// sh4 cycles are counted at 200 MHz whatever the Sh4Clock setting
	idleSkipPct = (float)(idleSkipCycles.exchange(0, std::memory_order_relaxed) / (200e6 * intervalSec) * 100.0);
	aicaWaitPct = (float)((double)aicaWaitNs.exchange(0, std::memory_order_relaxed) / 1000000.0 / intervalMs * 100.0);
	aicaWaitsSec = (u32)(aicaWaits.exchange(0, std::memory_order_relaxed) / intervalSec + 0.5);
	const u64 aicaNs = aicaCpuNs.load(std::memory_order_relaxed);
	aicaCpuPct = aicaNs >= lastAicaCpuNs ? (float)((double)(aicaNs - lastAicaCpuNs) / 1000000.0 / intervalMs * 100.0) : 0.f;
	lastAicaCpuNs = aicaNs;
	cpuMHz = readFreqMHz(CPU_FREQ_PATH, 1000);
	gpuMHz = readFreqMHz(GPU_FREQ_PATH, 1000000);
	dmcMHz = readFreqMHz(DMC_FREQ_PATH, 1000000);
	{
		const MmuStats cur = mmuStats;	// racy copy of emu thread counters, fine for diagnostics
		auto rate = [&](u64 now, u64 prev) { return (u32)((now >= prev ? now - prev : 0) / intervalSec + 0.5); };
		auto delta = [](u64 now, u64 prev) { return now >= prev ? (double)(now - prev) : 0.0; };
		mmuBmvSec = rate(cur.bmv, lastMmuStats.bmv);
		mmuItrSec = rate(cur.itr, lastMmuStats.itr);
		mmuDtrSec = rate(cur.dtr, lastMmuStats.dtr);
		mmuSqSec = rate(cur.sq, lastMmuStats.sq);
		mmuH4kSec = rate(cur.h4k, lastMmuStats.h4k);
		mmuH64kSec = rate(cur.h64k, lastMmuStats.h64k);
		mmuH1mSec = rate(cur.h1m, lastMmuStats.h1m);
		mmuMissSec = rate(cur.miss, lastMmuStats.miss);
		mmuWinceSec = rate(cur.wince, lastMmuStats.wince);
		const double hit = delta(cur.lruHit, lastMmuStats.lruHit);
		const double miss = delta(cur.lruMiss, lastMmuStats.lruMiss);
		mmuLruPct = hit + miss > 0 ? (float)(hit / (hit + miss) * 100.0) : 0.f;
		const double calls = delta(cur.hashCalls, lastMmuStats.hashCalls);
		mmuChainAvg = calls > 0 ? (float)(delta(cur.chain, lastMmuStats.chain) / calls) : 0.f;
		lastMmuStats = cur;
	}
	writeDiagLog();
	callerstats::periodicDump();	// DavCast: TEMPORARY diagnostics
#if HOST_CPU == CPU_ARM64
	blockmap::periodicFlush();	// DavCast: TEMPORARY diagnostics
#endif

	resetBaseline(now);
}

void addPresentTime(double ms)
{
	presentAcc += ms;
	presentMaxAcc = std::max(presentMaxAcc, ms);
	presentCount++;
}

void addSyncWait(double ms)
{
	syncWaitAcc += ms;
}

// TEMPORARY diagnostics: render thread
void addFinishTime(double ms) { finishAcc += ms; }
void addProcessTime(double ms) { processAcc += ms; }
void addRenderTime(double ms) { renderAcc += ms; }
void addOsdTime(double ms) { osdAcc += ms; }
void addTexUpdate(double ms)
{
	texUpdateAcc += ms;
	texUpdateCount++;
}
void addTexUpload(double ms) { texUploadAcc += ms; }
void onRenderedFrame() { renderedFrames++; }

// TEMPORARY diagnostics: emulation thread
void addEmuRenderWait(double ms) { emuRenderWaitNs.fetch_add(msToNs(ms), std::memory_order_relaxed); }
void addEmuAudioWait(double ms) { emuAudioWaitNs.fetch_add(msToNs(ms), std::memory_order_relaxed); }
void onTaFrame(bool skipped)
{
	taFrames.fetch_add(1, std::memory_order_relaxed);
	if (skipped)
		taSkipped.fetch_add(1, std::memory_order_relaxed);
}
void onBlockCompiled() { blocksCompiled.fetch_add(1, std::memory_order_relaxed); }
void onCacheFlush() { cacheFlushes.fetch_add(1, std::memory_order_relaxed); }
void onBlockCheckFail() { blockCheckFails.fetch_add(1, std::memory_order_relaxed); }
void onOcrRewrite() { ocrRewrites.fetch_add(1, std::memory_order_relaxed); }
void onCcrWrite() { ccrWrites.fetch_add(1, std::memory_order_relaxed); }
void onFault(FaultKind kind) { faults[kind].fetch_add(1, std::memory_order_relaxed); }
void onWinceIdle(WinceIdle kind) { winceIdle[kind].fetch_add(1, std::memory_order_relaxed); }
void onSpin(SpinStat kind) { spinStats[kind].fetch_add(1, std::memory_order_relaxed); }
void onAicaQueue(u32 inFlight) {
	aqSum.fetch_add(inFlight, std::memory_order_relaxed);
	aqCount.fetch_add(1, std::memory_order_relaxed);
}
void onAicaQueueWait() { aqWaits.fetch_add(1, std::memory_order_relaxed); }
void onAudioPush(u32 samples, u32 queued) {
	audioPushed.fetch_add(samples, std::memory_order_relaxed);
	audioQueued.store(queued, std::memory_order_relaxed);
}
void onAudioUnderrun() { audioUnderruns.fetch_add(1, std::memory_order_relaxed); }
void setAudioInfo(const char *backend, u32 rate, u32 bufferSize) {
	std::lock_guard<std::mutex> lock(audioInfoMutex);
	audioInfo = std::string("# audio backend ") + backend + " rate " + std::to_string(rate) + " buffer " + std::to_string(bufferSize);
	audioInfoLogged = false;
}
void onMmuWinSyscall() { mmuWinSyscalls.fetch_add(1, std::memory_order_relaxed); }
void onRegionProtect() { regionProtects.fetch_add(1, std::memory_order_relaxed); }
void onSqMemoMiss() { sqMemoMisses.fetch_add(1, std::memory_order_relaxed); }
void addIdleSkip(u32 cycles) { idleSkipCycles.fetch_add(cycles, std::memory_order_relaxed); }

// TEMPORARY diagnostics: threaded sound
void addAicaWait(double ms)
{
	aicaWaitNs.fetch_add(msToNs(ms), std::memory_order_relaxed);
	aicaWaits.fetch_add(1, std::memory_order_relaxed);
}
void setAicaCpuNs(u64 ns) { aicaCpuNs.store(ns, std::memory_order_relaxed); }

// TEMPORARY diagnostics: GL renderer
void glStat(GlStat stat) { glStatAcc[stat]++; }

std::string getDiagText()
{
	char text[800];
	snprintf(text, sizeof(text),
			"\nFinish: %.2fms%s"
			"\nProcess: %.2fms  Render: %.2fms  OSD: %.2fms"
			"\nTex: %.1f/frame  %.2fms  upload %.2fms"
			"\nEmu waits: render %.1f%%  audio %.1f%%"
			"\nFrames/s: TA %u  skip %u  rend %u"
			"\nDynarec/s: comp %u  flush %u  chkfail %u  idle %.1f%%"
			"\nMHz: CPU %u  GPU %u  DMC %u"
			"\nAICA: thread %.1f%%  wait %.1f%%  %u/s"
			"\nGL/frame: draw %.0f  poly %.0f  skip %.0f"
			"\nGL/frame: prog %.0f  tex %.0f  texp %.0f  texpf %.0f  unif %.0f  state %.0f",
			finishAvg, diagFinishEnabled() ? "" : " (off)",
			processAvg, renderAvg, osdAvg,
			texUpdatesPerFrame, texUpdateAvg, texUploadAvg,
			emuRenderWaitPct, emuAudioWaitPct,
			taFramesSec, taSkippedSec, renderedSec,
			compiledSec, flushesSec, checkFailsSec, idleSkipPct,
			cpuMHz, gpuMHz, dmcMHz,
			aicaCpuPct, aicaWaitPct, aicaWaitsSec,
			glStatAvg[GlDraw], glStatAvg[GlPoly], glStatAvg[GlPolySkip],
			glStatAvg[GlProgram], glStatAvg[GlTexBind], glStatAvg[GlTexParam], glStatAvg[GlTexParamF],
			glStatAvg[GlUniform], glStatAvg[GlState]);
	return text;
}

float getSpeed() { return speed; }
float getEmuCpuUsage() { return emuCpuUsage; }
float getEmuCpuTime() { return emuCpuTime; }
float getRendCpuUsage() { return rendCpuUsage; }
float getRendCpuTime() { return rendCpuTime; }
float getMinFrameTime() { return minFrameTime; }
float getAvgFrameTime() { return avgFrameTime; }
float getMaxFrameTime() { return maxFrameTime; }
float getPresentAvg() { return presentAvg; }
float getPresentMax() { return presentMax; }
float getSyncWaitAvg() { return syncWaitAvg; }
}