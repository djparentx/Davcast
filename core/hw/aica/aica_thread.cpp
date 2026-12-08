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
// DavCast: queue of batches (DAVCAST_AICAQ). queued: batches not started yet, running: one being run.
static constexpr u32 MAX_QUEUE = 8;
static u32 queue[MAX_QUEUE];
static u32 queueHead;
static u32 queued;
static bool runningBatch;
static bool quit;
static std::atomic<bool> running { false };
static std::atomic<bool> sh4IntUpdate { false };
static thread_local bool isAicaThread;

// CDDA sectors read ahead by the SH4 thread, consumed by the AICA thread (single producer, single consumer)
static constexpr u32 CDDA_RING = 4;
static s16 cddaRing[CDDA_RING][CDDA_SIZE];
static std::atomic<u32> cddaHead { 0 };	// next sector to consume
static std::atomic<u32> cddaTail { 0 };	// next sector to fill

// Maximum number of batches started and not finished when the SH4 thread starts a new one
// (DAVCAST_AICAQ, default 1: the SH4 thread waits for the previous batch, as before)
u32 queueDepth()
{
	static const u32 depth = [] {
		const char *env = getenv("DAVCAST_AICAQ");
		int value = env != nullptr ? atoi(env) : 1;
		return (u32)std::clamp(value, 1, (int)MAX_QUEUE);
	}();
	return depth;
}

// Batches started and not finished. Called with the mutex held.
static u32 outstanding() {
	return queued + (runningBatch ? 1 : 0);
}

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
		startCond.wait(lock, [] { return queued != 0 || quit; });
		if (quit)
			break;
		const u32 samples = queue[queueHead];
		queueHead = (queueHead + 1) % MAX_QUEUE;
		queued--;
		runningBatch = true;
		lock.unlock();

		arm::run(samples);
		perf::setAicaCpuNs(threadCpuNs());

		lock.lock();
		runningBatch = false;
		doneCond.notify_all();
	}
}

void sync()
{
	if (isAicaThread || !running)
		return;
	{
		std::unique_lock<std::mutex> lock(mutex);
		if (outstanding() != 0)
		{
			const perf::Clock::time_point waitStart = perf::Clock::now();
			doneCond.wait(lock, [] { return outstanding() == 0; });
			perf::addAicaWait(perf::elapsedMs(waitStart));
		}
	}
	if (sh4IntUpdate.exchange(false))
		applyDeferredSh4Ints();
}

void syncForUpdate()
{
	const u32 depth = queueDepth();
	if (depth <= 1 || isAicaThread || !running)
	{
		sync();
		return;
	}
	{
		std::unique_lock<std::mutex> lock(mutex);
		perf::onAicaQueue(outstanding());
		// leave room for the batch about to be started
		if (outstanding() > depth - 1)
		{
			const perf::Clock::time_point waitStart = perf::Clock::now();
			doneCond.wait(lock, [depth] { return outstanding() <= depth - 1; });
			perf::addAicaWait(perf::elapsedMs(waitStart));
			perf::onAicaQueueWait();
		}
	}
	// The SPU interrupt state can only be applied when the AICA thread is idle: wait for all the batches
	if (sh4IntUpdate.load())
		sync();
}

void kick(u32 samples)
{
	if (!running)
	{
		quit = false;
		queued = 0;
		queueHead = 0;
		runningBatch = false;
		worker = std::thread(workerLoop);
		running = true;
	}
	std::lock_guard<std::mutex> lock(mutex);
	verify(queued < MAX_QUEUE);
	queue[(queueHead + queued) % MAX_QUEUE] = samples;
	queued++;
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
	cddaHead = 0;
	cddaTail = 0;
}

void requestSh4IntUpdate() {
	sh4IntUpdate = true;
}

void prefetchCdda()
{
	// Sectors needed by the batches that can be in flight: one per 588 samples, plus one for a sector boundary.
	// One sector when there is no queue, as before.
	const u32 depth = queueDepth();
	u32 ahead = 1;
	if (depth > 1)
		ahead = std::min(CDDA_RING, (depth * batchSize() + CDDA_SIZE / 2 - 1) / (CDDA_SIZE / 2) + 1);
	while (cddaTail.load(std::memory_order_relaxed) - cddaHead.load(std::memory_order_acquire) < ahead)
	{
		const u32 tail = cddaTail.load(std::memory_order_relaxed);
		libCore_CDDA_Sector(cddaRing[tail % CDDA_RING]);
		cddaTail.store(tail + 1, std::memory_order_release);
	}
}

bool takeCdda(s16 *sector)
{
	if (!isAicaThread)
		return false;
	const u32 head = cddaHead.load(std::memory_order_relaxed);
	if (head != cddaTail.load(std::memory_order_acquire))
	{
		memcpy(sector, cddaRing[head % CDDA_RING], sizeof(cddaRing[0]));
		cddaHead.store(head + 1, std::memory_order_release);
	}
	else
	{
		memset(sector, 0, sizeof(cddaRing[0]));
	}
	return true;
}

}
#endif
