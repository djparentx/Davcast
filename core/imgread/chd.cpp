#include "common.h"
#include "stdclass.h"
#include "oslib/storage.h"
#include "oslib/i18n.h"
#include "chd.h"
#include "oslib/oslib.h"
#include <condition_variable>
#include <cstdlib>
#include <mutex>
#include <thread>

struct CHDDisc : Disc
{
	// tracks are padded to a multiple of this many frames
	static constexpr u32 CD_TRACK_PADDING = 4;
	// lead out, lead in and pregap between 2 sessions of MIL-CDs
	static constexpr u32 SESSION_GAP = 11400;

	chd_file *chd = nullptr;

	u32 hunkbytes = 0;
	u32 sph = 0;
	u32 totalHunks = 0;

	void tryOpen(const char* file);
	bool readHunk(u32 hunk, u32 offset, u8 *dst, u32 size);

	~CHDDisc() override
	{
		if (workerRunning)
		{
			{
				std::lock_guard<std::mutex> lock(cacheMutex);
				quit = true;
			}
			cond.notify_all();
			worker.join();
		}
		for (CachedHunk& c : cache)
			delete[] c.mem;
		delete[] spare[0];
		delete[] spare[1];

		if (chd)
			chd_close(chd);
	}

private:
	// DavCast: cache of decoded hunks, and a thread that decodes the next hunk before it is read.
	// DAVCAST_CHD_PREFETCH=0: one hunk, no thread (as before)
	static constexpr u32 NoHunk = 0xFFFFFFFF;
	static constexpr u32 CacheSize = 4;
	struct CachedHunk
	{
		u32 hunk = NoHunk;
		u8 *mem = nullptr;
		u64 lastUse = 0;
	};
	CachedHunk cache[CacheSize];
	u32 cacheCount = 1;
	u64 useCounter = 0;
	u8 *spare[2] {};			// decode buffers: [0] reading thread, [1] worker
	bool prefetch = false;
	std::mutex readMutex;		// one reading thread at a time (spare[0], readerHunk)
	std::mutex cacheMutex;		// everything below, and the cache
	std::mutex chdMutex;		// chd_read: libchdr is not thread safe
	std::condition_variable cond;
	std::thread worker;
	bool workerRunning = false;
	bool quit = false;
	u32 requested = NoHunk;		// next hunk for the worker
	u32 readerHunk = NoHunk;	// hunk being decoded by the reading thread
	u32 workerHunk = NoHunk;	// hunk being decoded by the worker

	void initCache();
	CachedHunk *find(u32 hunk);
	CachedHunk *install(u32 hunk, int spareIndex);
	void request(u32 hunk);
	void workerLoop();
};

struct CHDTrack : TrackFile
{
	CHDDisc* disc;
	s32 Offset;
	u32 fmt;
	bool swap_bytes;

	CHDTrack(CHDDisc* disc, s32 Offset, u32 fmt, bool swap_bytes)
	{
		this->disc = disc;
		this->Offset = Offset;
		this->fmt = fmt;
		this->swap_bytes = swap_bytes;
	}

	bool Read(u32 FAD, u8* dst, SectorFormat* sector_type, u8* subcode, SubcodeFormat* subcode_type) override
	{
		u32 fad_offs = FAD + Offset;
		u32 hunk=(fad_offs)/disc->sph;
		u32 hunk_ofs = fad_offs%disc->sph;

		if (!disc->readHunk(hunk, hunk_ofs * (2352+96), dst, fmt))
			return false;

		if (swap_bytes)
		{
			for (u32 i = 0; i < fmt; i += 2)
			{
				u8 b = dst[i];
				dst[i] = dst[i + 1];
				dst[i + 1] = b;
			}
		}
		switch (fmt)
		{
		case 2048:
			*sector_type = SECFMT_2048_MODE1;
			break;
		case 2336:
			*sector_type = SECFMT_2336_MODE2;
			break;
		case 2352:
		default:
			*sector_type = SECFMT_2352;
			break;
		}

		//While space is reserved for it, the images contain no actual subcodes
		//memcpy(subcode,disc->hunk_mem+hunk_ofs*(2352+96)+2352,96);
		*subcode_type = SUBFMT_NONE;

		return true;
	}
};

void CHDDisc::initCache()
{
	const char *env = getenv("DAVCAST_CHD_PREFETCH");
	prefetch = env == nullptr || env[0] != '0';
	cacheCount = prefetch ? CacheSize : 1;
	for (u32 i = 0; i < cacheCount; i++)
		cache[i].mem = new u8[hunkbytes];
	spare[0] = new u8[hunkbytes];
	if (prefetch)
		spare[1] = new u8[hunkbytes];
}

// cacheMutex must be held
CHDDisc::CachedHunk *CHDDisc::find(u32 hunk)
{
	for (u32 i = 0; i < cacheCount; i++)
		if (cache[i].hunk == hunk)
			return &cache[i];
	return nullptr;
}

// cacheMutex must be held. Puts the hunk decoded in spare[spareIndex] in place of the least recently used one.
CHDDisc::CachedHunk *CHDDisc::install(u32 hunk, int spareIndex)
{
	CachedHunk *entry = find(hunk);
	if (entry == nullptr)
	{
		entry = &cache[0];
		for (u32 i = 1; i < cacheCount; i++)
			if (cache[i].lastUse < entry->lastUse)
				entry = &cache[i];
	}
	std::swap(entry->mem, spare[spareIndex]);
	entry->hunk = hunk;
	entry->lastUse = ++useCounter;
	return entry;
}

// cacheMutex must be held. Asks the worker to decode this hunk.
void CHDDisc::request(u32 hunk)
{
	if (!prefetch || hunk >= totalHunks || hunk == requested || hunk == workerHunk || hunk == readerHunk
			|| find(hunk) != nullptr)
		return;
	requested = hunk;
	if (!workerRunning)
	{
		worker = std::thread(&CHDDisc::workerLoop, this);
		workerRunning = true;
	}
	cond.notify_all();
}

void CHDDisc::workerLoop()
{
	ThreadName _("DavCast-chd");
	std::unique_lock<std::mutex> lock(cacheMutex);
	for (;;)
	{
		cond.wait(lock, [this]() { return quit || requested != NoHunk; });
		if (quit)
			return;
		const u32 hunk = requested;
		requested = NoHunk;
		if (hunk == readerHunk || find(hunk) != nullptr)
			continue;
		workerHunk = hunk;
		lock.unlock();
		chd_error err;
		{
			std::lock_guard<std::mutex> chdLock(chdMutex);
			err = chd_read(chd, hunk, spare[1]);
		}
		lock.lock();
		workerHunk = NoHunk;
		if (err == CHDERR_NONE)
			install(hunk, 1);
		cond.notify_all();
	}
}

// Copies size bytes at offset in the decoded hunk to dst
bool CHDDisc::readHunk(u32 hunk, u32 offset, u8 *dst, u32 size)
{
	std::lock_guard<std::mutex> readLock(readMutex);
	std::unique_lock<std::mutex> lock(cacheMutex);
	for (;;)
	{
		if (CachedHunk *entry = find(hunk))
		{
			entry->lastUse = ++useCounter;
			memcpy(dst, entry->mem + offset, size);
			request(hunk + 1);
			return true;
		}
		if (hunk != workerHunk)
			break;
		// the worker is decoding it
		cond.wait(lock);
	}
	readerHunk = hunk;
	lock.unlock();
	chd_error err;
	{
		std::lock_guard<std::mutex> chdLock(chdMutex);
		err = chd_read(chd, hunk, spare[0]);
	}
	lock.lock();
	readerHunk = NoHunk;
	if (err != CHDERR_NONE)
		return false;
	CachedHunk *entry = install(hunk, 0);
	memcpy(dst, entry->mem + offset, size);
	request(hunk + 1);
	return true;
}

static u32 getSectorSize(const std::string& type)
{
	if (type == "AUDIO")
		return 2352;	// PCM Audio
	else if (type == "MODE1" || type == "MODE1/2048")
		return 2048;	// CDROM Mode1 Data (cooked)
	else if (type == "MODE1_RAW" || type == "MODE1/2352")
		return 2352;	// CDROM Mode1 Data (raw)
	else if (type == "MODE2" || type == "MODE2/2336")
		return 2336;	// CDROM XA Mode2 Data
	else if (type == "MODE2_RAW" || type == "MODE2/2352" || type == "CDI/2352")
		return 2352;	// CDROM XA Mode2 Data

	throw FlycastException(strprintf(i18n::T("chd: track type %s is not supported"), type.c_str()));
}

void CHDDisc::tryOpen(const char* file)
{
	hostfs::File *fp = hostfs::storage().openFile(file, "rb");
	if (fp == nullptr)
	{
		WARN_LOG(COMMON, "Cannot open file '%s' errno %d", file, errno);
		throw FlycastException(strprintf(i18n::T("Cannot open CHD file %s"), file));
	}

	chd_error err = chd_open_file(fp, CHD_OPEN_READ, nullptr, &chd);

	if (err != CHDERR_NONE)
		// libchdr closes the file even in case of error (well, except in one case)
		throw FlycastException(strprintf(i18n::T("Invalid CHD file %s"), file));

	INFO_LOG(GDROM, "chd: parsing file %s", file);

	const chd_header* head = chd_get_header(chd);

	hunkbytes = head->hunkbytes;
	totalHunks = head->totalhunks;
	initCache();

	sph = hunkbytes/(2352+96);

	if (hunkbytes % (2352 + 96) != 0)
		throw FlycastException(strprintf(i18n::T("Invalid hunkbytes for CHD file %s"), file));

	u32 tag;
	u8 flags;
	char temp[512];
	u32 temp_len;
	u32 total_frames = 150;

	u32 Offset = 0;
	bool isGdrom = head->version < 5;	// MIL-CDs only supported starting with CHD v5
	bool needAudioSwap = false;

	for(;;)
	{
		char type[16], subtype[16], pgtype[16], pgsub[16];
		int tkid=-1, frames=0, pregap=0, postgap=0, padframes=0;

		err = chd_get_metadata(chd, CDROM_TRACK_METADATA2_TAG, (u32)tracks.size(), temp, sizeof(temp), &temp_len, &tag, &flags);
		if (err == CHDERR_NONE)
		{
			//"TRACK:%d TYPE:%s SUBTYPE:%s FRAMES:%d PREGAP:%d PGTYPE:%s PGSUB:%s POSTGAP:%d"
			sscanf(temp, CDROM_TRACK_METADATA2_FORMAT, &tkid, type, subtype, &frames, &pregap, pgtype, pgsub, &postgap);
		}
		else if (CHDERR_NONE== (err = chd_get_metadata(chd, CDROM_TRACK_METADATA_TAG, (u32)tracks.size(), temp, sizeof(temp), &temp_len, &tag, &flags)) )
		{
			//CDROM_TRACK_METADATA_FORMAT	"TRACK:%d TYPE:%s SUBTYPE:%s FRAMES:%d"
			sscanf(temp, CDROM_TRACK_METADATA_FORMAT, &tkid, type, subtype, &frames);
		}
		else
		{
			err = chd_get_metadata(chd, GDROM_OLD_METADATA_TAG, (u32)tracks.size(), temp, sizeof(temp), &temp_len, &tag, &flags);
			if (err != CHDERR_NONE)
			{
				err = chd_get_metadata(chd, GDROM_TRACK_METADATA_TAG, (u32)tracks.size(), temp, sizeof(temp), &temp_len, &tag, &flags);
				if (err == CHDERR_NONE)
					needAudioSwap = true;
			}

			if (err != CHDERR_NONE)
				break;
			//GDROM_TRACK_METADATA_FORMAT	"TRACK:%d TYPE:%s SUBTYPE:%s FRAMES:%d PAD:%d PREGAP:%d PGTYPE:%s PGSUB:%s POSTGAP:%d"
			sscanf(temp, GDROM_TRACK_METADATA_FORMAT, &tkid, type, subtype, &frames, &padframes, &pregap, pgtype, pgsub, &postgap);
			isGdrom = true;
		}

		if (tkid != (int)tracks.size() + 1)
			throw FlycastException(i18n::Ts("Unexpected track number"));

		if (strcmp(subtype, "NONE") != 0 || pregap != 0 || postgap != 0)
			throw FlycastException(i18n::Ts("Unsupported subtype or pre/postgap"));

		DEBUG_LOG(GDROM, "%s", temp);
		Track t;
		t.StartFAD = total_frames;
		total_frames += frames;
		t.EndFAD = total_frames - 1 - padframes;
		t.CTRL = strcmp(type,"AUDIO") == 0 ? 0 : 4;

		u32 sectorSize = getSectorSize(type);
		t.file = new CHDTrack(this, Offset - t.StartFAD, sectorSize,
							  // audio tracks are byteswapped in recent CHDv5+
							  !t.isDataTrack() && needAudioSwap);

		// CHD files are padded, so we have to respect the offset
		int padded = (frames + CD_TRACK_PADDING - 1) / CD_TRACK_PADDING;
		Offset += padded * CD_TRACK_PADDING;

		tracks.push_back(t);
	}

	if (isGdrom)
	{
		if (total_frames != 549300)
			WARN_LOG(GDROM, "WARNING: chd: Total GD-Rom frames is wrong: %u frames (549300 expected) in %zu tracks", total_frames, tracks.size());
		if (tracks.size() < 3)
			throw FlycastException(i18n::Ts("Invalid CHD: less than 3 tracks"));
		FillGDSession();
	}
	else
	{
		if (tracks.empty())
			throw FlycastException(i18n::Ts("Invalid CHD: no track found"));

		Session ses;
		ses.FirstTrack = 1;
		ses.StartFAD = tracks[0].StartFAD;
		sessions.push_back(ses);
		DEBUG_LOG(GDROM, "session 1: FAD %d", ses.StartFAD);

		if (tracks.size() > 1)
		{
			type = CdRom_XA;
			ses.FirstTrack = tracks.size();
			// session 1 lead-out: 01:30:00, session 2 lead-in: 01:00:00, pregap: 00:02:00
			tracks.back().StartFAD += SESSION_GAP;
			tracks.back().EndFAD += SESSION_GAP;
			((CHDTrack *)tracks.back().file)->Offset -= SESSION_GAP;
			ses.StartFAD = tracks.back().StartFAD;
			sessions.push_back(ses);
			DEBUG_LOG(GDROM, "session 2: track %d FAD %d", ses.FirstTrack, ses.StartFAD);

			EndFAD = LeadOut.StartFAD = total_frames + SESSION_GAP - 1;
		}
		else
		{
			// Single-track CD-ROMs aren't supported with the exception of naomi mj1/cdp-10002b.chd
			type = CdRom;
			EndFAD = LeadOut.StartFAD = total_frames - 1;
		}
	}
}


Disc* chd_parse(const char* file, std::vector<u8> *digest)
{
#ifdef LIBRETRO
	if (!strstr(&file[strlen(file) - 3], "chd"))
		return nullptr;
#else
	if (get_file_extension(file) != "chd")
		return nullptr;
#endif

	CHDDisc* rv = new CHDDisc();

	try {
		rv->tryOpen(file);
		if (digest != nullptr)
		{
			digest->resize(sizeof(chd_get_header(rv->chd)->sha1));
			memcpy(digest->data(), chd_get_header(rv->chd)->sha1, digest->size());
		}
		return rv;
	} catch (...) {
		delete rv;
		throw;
	}
}
