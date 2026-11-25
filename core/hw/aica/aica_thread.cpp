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
#include "aica_thread.h"
#include "hw/arm7/arm7.h"
#include "hw/gdrom/gdrom_if.h"
#include "oslib/oslib.h"
#include "ui/perf_counters.h"
#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <thread>
#ifndef _WIN32
#include <time.h>
#endif

namespace aica::thread
{
static constexpr int CDDA_SIZE = 2352 / 2;

static std::thread worker;
static std::mutex mutex;
static std::condition_variable startCond;
static std::condition_variable doneCond;
static u32 pendingSamples;
static bool busy;
static bool quit;
static std::atomic<bool> running { false };
static std::atomic<bool> sh4IntUpdate { false };
static thread_local bool isAicaThread;

static s16 cddaNext[CDDA_SIZE];
static bool cddaNextReady;

u32 batchSize()
{
	static const u32 size = [] {
		const char *env = getenv("DAVCAST_AICA_BATCH");
		int value = env != nullptr ? atoi(env) : 0;
		if (value <= 0)
			value = 128;
		return (u32)std::clamp(value, 1, 512);
	}();
	return size;
}

bool onAicaThread() {
	return isAicaThread;
}

static u64 threadCpuNs()
{
#ifndef _WIN32
	timespec ts;
	if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts) == 0)
		return (u64)ts.tv_sec * 1000000000ull + (u64)ts.tv_nsec;
#endif
	return 0;
}

static void workerLoop()
{
	ThreadName _("DavCast-aica");
	isAicaThread = true;
	std::unique_lock<std::mutex> lock(mutex);
	while (true)
	{
		startCond.wait(lock, [] { return pendingSamples != 0 || quit; });
		if (quit)
			break;
		const u32 samples = pendingSamples;
		lock.unlock();

		arm::run(samples);
		perf::setAicaCpuNs(threadCpuNs());

		lock.lock();
		pendingSamples = 0;
		busy = false;
		doneCond.notify_all();
	}
}

void sync()
{
	if (isAicaThread || !running)
		return;
	{
		std::unique_lock<std::mutex> lock(mutex);
		if (busy)
		{
			const perf::Clock::time_point waitStart = perf::Clock::now();
			doneCond.wait(lock, [] { return !busy; });
			perf::addAicaWait(perf::elapsedMs(waitStart));
		}
	}
	if (sh4IntUpdate.exchange(false))
		applyDeferredSh4Ints();
}

void kick(u32 samples)
{
	if (!running)
	{
		quit = false;
		busy = false;
		pendingSamples = 0;
		worker = std::thread(workerLoop);
		running = true;
	}
	std::lock_guard<std::mutex> lock(mutex);
	pendingSamples = samples;
	busy = true;
	startCond.notify_one();
}

void stop()
{
	if (!running)
		return;
	sync();
	{
		std::lock_guard<std::mutex> lock(mutex);
		quit = true;
		startCond.notify_one();
	}
	worker.join();
	running = false;
	cddaNextReady = false;
}

void requestSh4IntUpdate() {
	sh4IntUpdate = true;
}

void prefetchCdda()
{
	if (!cddaNextReady)
	{
		libCore_CDDA_Sector(cddaNext);
		cddaNextReady = true;
	}
}

bool takeCdda(s16 *sector)
{
	if (!isAicaThread)
		return false;
	if (cddaNextReady)
	{
		memcpy(sector, cddaNext, sizeof(cddaNext));
		cddaNextReady = false;
	}
	else
	{
		memset(sector, 0, sizeof(cddaNext));
	}
	return true;
}

}
#endif
