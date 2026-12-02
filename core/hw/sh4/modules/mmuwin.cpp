// DavCast: direct guest memory with the MMU on, see mmuwin.h
#include "mmuwin.h"

#ifdef DAVCAST_MMUWIN
#include "mmu.h"
#include "hw/sh4/sh4_if.h"
#include "hw/sh4/sh4_mem.h"
#include "hw/sh4/dyna/blockmanager.h"
#include "log/Log.h"
#include "ui/perf_counters.h"
#include <sys/mman.h>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace virtmem {
extern int vmem_fd;	// linux/posix_vmem.cpp: main RAM, VRAM, ARAM file (main RAM at offset 0)
}
using virtmem::vmem_fd;

namespace mmuwin
{
u8 *base;

static constexpr u32 MaxWindows = 32;
static constexpr u64 WindowSize = 0x100000000ull;	// 4 GB
static constexpr u32 UserPages = 0x80000000u >> 12;
static constexpr u32 PageSize = 4096;
static constexpr u32 WinPages = (u32)(WindowSize >> 12);

struct Window
{
	u8 *mem = nullptr;
	int asid = -1;			// -1: free
	u64 lastUse = 0;
	std::vector<u64> mapped;	// one bit per user page
	std::vector<u32> paddr;		// physical page of each mapped user page
	std::vector<u64> rw;		// one bit per window page (user and P1/P2): mapped writable
};
static Window windows[MaxWindows];
static Window *current;
static u64 useClock;
// Code protection: a window page is writable only if its physical page holds no protected blocks. Every writable
// window page is listed under its physical page, so bm_LockPage can make them read-only again (onRamLock).
// Entry: window index << 20 | window page. Entries may be stale, they are checked before use.
static std::vector<u32> writers[RAM_SIZE_MAX / PageSize];
// window with nothing mapped, used if a window can't be reserved: every direct access goes to its slow path
static u8 *emptyWin;

// UTLB entries as they were last seen, to know what a rewritten entry covered
struct Shadow
{
	bool valid;
	bool shared;
	u32 asid;
	u32 vaddr;
	u32 size;
	u32 paddr;
};
static Shadow shadow[64];

bool enabled()
{
	return vmem_fd >= 0;
}

static bool isMapped(const Window& w, u32 page) {
	return (w.mapped[page >> 6] >> (page & 63)) & 1;
}
static void setMapped(Window& w, u32 page) {
	w.mapped[page >> 6] |= 1ull << (page & 63);
}
static bool isRw(const Window& w, u32 wpage) {
	return (w.rw[wpage >> 6] >> (wpage & 63)) & 1;
}
static void clearRw(Window& w, u32 wpage) {
	w.rw[wpage >> 6] &= ~(1ull << (wpage & 63));
}

static bool mapRam(u8 *dst, u32 paddr, u32 size, int prot)
{
	perf::onMmuWinSyscall();	// DavCast: TEMPORARY diagnostics
	void *p = mmap(dst, size, prot, MAP_SHARED | MAP_FIXED, vmem_fd, (off_t)(paddr & RAM_MASK));
	return p == dst;
}

// physical page (main RAM offset) of a window page, or -1 if it isn't mapped
static u32 windowPagePaddr(const Window& w, u32 wpage)
{
	if (wpage < UserPages)
		return isMapped(w, wpage) ? w.paddr[wpage] & RAM_MASK : (u32)-1;
	const u32 vaddr = wpage << 12;
	if ((vaddr & 0xDC000000) == 0x8C000000)	// 8C-8F, AC-AF
		return vaddr & RAM_MASK;
	return (u32)-1;
}

static void addWriter(Window& w, u32 wpage, u32 paddr)
{
	std::vector<u32>& list = writers[(paddr & RAM_MASK) / PageSize];
	const u32 entry = (u32)(&w - windows) << 20 | wpage;
	for (u32 e : list)
		if (e == entry)
			return;
	if (list.size() >= 32)
	{
		// drop the stale entries
		const u32 ppage = (paddr & RAM_MASK) & ~(PageSize - 1);
		size_t n = 0;
		for (u32 e : list)
		{
			const Window& ew = windows[e >> 20];
			const u32 ep = e & 0xFFFFF;
			if (ew.asid >= 0 && isRw(ew, ep) && windowPagePaddr(ew, ep) == ppage)
				list[n++] = e;
		}
		list.resize(n);
	}
	list.push_back(entry);
}

// map a main RAM page in a window: writable if no protected code is on it
static bool mapPage(Window& w, u32 wpage, u32 paddr)
{
	paddr &= ~(PageSize - 1);
	const bool code = bm_PageHasProtectedBlocks(paddr & RAM_MASK);
	if (!mapRam(w.mem + ((u64)wpage << 12), paddr, PageSize, code ? PROT_READ : PROT_READ | PROT_WRITE))
		return false;
	if (code)
		clearRw(w, wpage);
	else
	{
		w.rw[wpage >> 6] |= 1ull << (wpage & 63);
		addWriter(w, wpage, paddr);
	}
	return true;
}

// a store faulted on a read-only window page: unprotect the code page (discards its blocks), make the page writable
static bool makeWritable(Window& w, u32 wpage, u32 paddr)
{
	paddr &= RAM_MASK & ~(PageSize - 1);
	if (bm_PageHasProtectedBlocks(paddr))
		bm_RamWriteAccess(paddr);
	perf::onMmuWinSyscall();	// DavCast: TEMPORARY diagnostics
	if (mprotect(w.mem + ((u64)wpage << 12), PageSize, PROT_READ | PROT_WRITE) != 0)
		return false;
	w.rw[wpage >> 6] |= 1ull << (wpage & 63);
	addWriter(w, wpage, paddr);
	return true;
}

static void unmapRange(u8 *dst, u64 size)
{
	perf::onMmuWinSyscall();	// DavCast: TEMPORARY diagnostics
	mmap(dst, size, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED | MAP_NORESERVE, -1, 0);
}

// P1 and P2 main RAM mirrors, untranslated. Read-only: a store makes its page writable (makeWritable).
static void mapStatic(Window& w)
{
	for (u32 region : { 0x8C000000u, 0xAC000000u })
		for (u32 offset = 0; offset < 0x04000000; offset += RAM_SIZE)
			if (!mapRam(w.mem + region + offset, 0, RAM_SIZE, PROT_READ))
				WARN_LOG(SH4, "mmuwin: P1/P2 RAM mapping failed at %08x", region + offset);
}

static void emptyWindow(Window& w)
{
	if (w.mem == nullptr)
		return;
	unmapRange(w.mem, WindowSize);
	std::fill(w.mapped.begin(), w.mapped.end(), 0);
	std::fill(w.rw.begin(), w.rw.end(), 0);
	mapStatic(w);
}

static Window *getWindow(u32 asid)
{
	Window *freeWin = nullptr;
	Window *lru = nullptr;
	for (Window& w : windows)
	{
		if (w.asid == (int)asid)
			return &w;
		if (w.asid < 0)
		{
			if (freeWin == nullptr)
				freeWin = &w;
		}
		else if (lru == nullptr || w.lastUse < lru->lastUse)
			lru = &w;
	}
	Window *w = freeWin != nullptr ? freeWin : lru;
	if (w->mem == nullptr)
	{
		perf::onMmuWinSyscall();	// DavCast: TEMPORARY diagnostics
		void *p = mmap(nullptr, WindowSize, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
		if (p == MAP_FAILED)
		{
			ERROR_LOG(SH4, "mmuwin: can't reserve a 4 GB window");
			return nullptr;
		}
		w->mem = (u8 *)p;
		w->mapped.assign(UserPages / 64, 0);
		w->paddr.assign(UserPages, 0);
		w->rw.assign(WinPages / 64, 0);
		mapStatic(*w);
	}
	else if (w->asid >= 0)
	{
		emptyWindow(*w);
	}
	w->asid = asid;
	return w;
}

static u8 *getEmptyWindow()
{
	if (emptyWin == nullptr)
	{
		perf::onMmuWinSyscall();	// DavCast: TEMPORARY diagnostics
		void *p = mmap(nullptr, WindowSize, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
		if (p != MAP_FAILED)
			emptyWin = (u8 *)p;
		else
			ERROR_LOG(SH4, "mmuwin: can't reserve the empty window");
	}
	return emptyWin;
}

static void select(u32 asid)
{
	current = getWindow(asid);
	if (current != nullptr)
	{
		current->lastUse = ++useClock;
		base = current->mem;
	}
	else
		base = nullptr;
	p_sh4rcb->cntx.mmuWinBase = base != nullptr ? base : getEmptyWindow();
}

static void readShadow(u32 entry, Shadow& s)
{
	const TLB_Entry& e = UTLB[entry];
	s.valid = e.Data.V == 1;
	s.shared = e.Data.SH == 1;
	s.asid = e.Address.ASID;
	const u32 sz = e.Data.SZ1 * 2 + e.Data.SZ0;
	s.size = ~mmu_mask[sz] + 1;
	s.vaddr = (e.Address.VPN << 10) & mmu_mask[sz];
	s.paddr = ((e.Data.PPN << 10) & mmu_mask[sz]) & 0x1FFFFFFF;
}

// FAST_MMU translates with the newest cached entry for a page (fastmmu.cpp cache_entry/find_entry, V not checked,
// entries replaced in a UTLB slot stay cached), so a UTLB write can only change the translation of the pages the new
// entry covers, and only where it maps them to another physical page: those are unmapped from the window(s) the entry
// applies to (all if shared). The data LUT of the current ASID is cleared the same way, so stores (still through the
// LUT) and direct loads agree. Pages that keep their physical page stay mapped (WinCE refills the same mappings often).
static void unmapEntry(const Shadow& s)
{
	if (s.vaddr >= 0x80000000u || s.size < PageSize)
		return;	// 1K entries aren't cached by FAST_MMU
	const u32 first = s.vaddr >> 12;
	const u32 last = (u32)std::min<u64>(((u64)s.vaddr + s.size) >> 12, UserPages);
	if (s.shared || s.asid == CCN_PTEH.ASID)
		for (u32 page = first; page < last; page++)
		{
			const u32 lut = mmuAddressLUT[page];
			if (lut != 0 && (lut & 0x1FFFFFFF) != s.paddr + ((page - first) << 12))
				mmuAddressLUT[page] = 0;
		}
	for (Window& w : windows)
	{
		if (w.asid < 0 || (!s.shared && w.asid != (int)s.asid))
			continue;
		u32 runStart = 0;
		u32 runLen = 0;
		for (u32 page = first; page <= last; page++)
		{
			const bool stale = page < last && isMapped(w, page) && w.paddr[page] != s.paddr + ((page - first) << 12);
			if (stale)
			{
				w.mapped[page >> 6] &= ~(1ull << (page & 63));
				clearRw(w, page);
				if (runLen == 0)
					runStart = page;
				runLen++;
			}
			else if (runLen != 0)
			{
				unmapRange(w.mem + ((u64)runStart << 12), (u64)runLen << 12);
				runLen = 0;
			}
		}
	}
}

void reset()
{
	if (!enabled() || !mmu_enabled())
	{
		for (Window& w : windows)
			if (w.asid >= 0)
			{
				emptyWindow(w);
				w.asid = -1;
			}
		current = nullptr;
		base = nullptr;
		p_sh4rcb->cntx.mmuWinBase = nullptr;
		return;
	}
	for (Window& w : windows)
		if (w.asid >= 0)
		{
			emptyWindow(w);
			w.asid = -1;
		}
	for (u32 i = 0; i < 64; i++)
		readShadow(i, shadow[i]);
	select(CCN_PTEH.ASID);
}

void setAsid(u32 asid)
{
	if (base == nullptr)
		return;
	select(asid);
}

void onLutFill(u32 vaddr, u32 paddr)
{
	if (current == nullptr)
		return;
	paddr &= 0x1FFFFFFF;
	const u32 page = vaddr >> 12;
	u8 *dst = current->mem + (vaddr & ~(PageSize - 1));
	if ((paddr & 0x1C000000) != 0x0C000000)
	{
		// not main RAM
		if (isMapped(*current, page))
		{
			current->mapped[page >> 6] &= ~(1ull << (page & 63));
			clearRw(*current, page);
			unmapRange(dst, PageSize);
		}
		return;
	}
	if (isMapped(*current, page))
	{
		// a mapped page must still translate to the same physical page
		if (current->paddr[page] != (paddr & ~(PageSize - 1)))
		{
			if (mapPage(*current, page, paddr))
				current->paddr[page] = paddr & ~(PageSize - 1);
		}
		return;
	}
	if (!mapPage(*current, page, paddr))
	{
		WARN_LOG(SH4, "mmuwin: page mapping failed vaddr %08x paddr %08x", vaddr, paddr);
		return;
	}
	setMapped(*current, page);
	current->paddr[page] = paddr & ~(PageSize - 1);
}

FaultResult mapOnFault(u32 vaddr, bool write)
{
	if (current == nullptr)
		return FaultResult::NotRam;
	const u32 page = vaddr >> 12;
	if (vaddr >= 0x80000000u)
	{
		// P1/P2 RAM is always mapped (read-only until stored to), the rest isn't RAM
		const u32 paddr = windowPagePaddr(*current, page);
		if (write && paddr != (u32)-1 && !isRw(*current, page) && makeWritable(*current, page, paddr))
			return FaultResult::Mapped;
		return FaultResult::NotRam;
	}
	if (isMapped(*current, page))
	{
		if (write && !isRw(*current, page) && makeWritable(*current, page, current->paddr[page]))
			return FaultResult::Mapped;
		return FaultResult::NotRam;
	}
	u32 paddr;
	if ((write ? mmu_data_translation<MMU_TT_DWRITE>(vaddr, paddr) : mmu_data_translation<MMU_TT_DREAD>(vaddr, paddr)) != MmuError::NONE)
		return FaultResult::Miss;
	paddr &= 0x1FFFFFFF;
	if ((paddr & 0x1C000000) != 0x0C000000)
		return FaultResult::NotRam;
	if (!mapPage(*current, page, paddr))
		return FaultResult::NotRam;
	setMapped(*current, page);
	current->paddr[page] = paddr & ~(PageSize - 1);
	return FaultResult::Mapped;
}

void onUtlbWrite(u32 entry)
{
	if (base == nullptr || entry >= 64)
		return;
	readShadow(entry, shadow[entry]);
	unmapEntry(shadow[entry]);
}

// DavCast: TLB flush, called after the FAST_MMU cache is emptied: a translation now gives what the WinCE page
// tables give (mmu_peek_translation), or misses. The current ASID's window keeps the pages that would translate to the
// same physical page (unmapped in runs otherwise), the other windows are emptied (the page tables are the current
// process's).
static void flushKeepCurrent(Window& w)
{
	u32 runStart = 0;
	u32 runLen = 0;
	for (u32 word = 0; word <= UserPages / 64; word++)
	{
		const u64 bits = word < UserPages / 64 ? w.mapped[word] : 0;
		if (bits == 0)
		{
			if (runLen != 0)
			{
				unmapRange(w.mem + ((u64)runStart << 12), (u64)runLen << 12);
				runLen = 0;
			}
			continue;
		}
		for (u32 bit = 0; bit < 64; bit++)
		{
			const u32 page = word * 64 + bit;
			bool stale = false;
			if ((bits >> bit) & 1)
			{
				u32 paddr;
				stale = !mmu_peek_translation(page << 12, paddr) || (paddr & 0x1FFFF000) != w.paddr[page];
				if (stale)
				{
					w.mapped[word] &= ~(1ull << bit);
					clearRw(w, page);
				}
			}
			if (stale)
			{
				if (runLen == 0)
					runStart = page;
				runLen++;
			}
			else if (runLen != 0)
			{
				unmapRange(w.mem + ((u64)runStart << 12), (u64)runLen << 12);
				runLen = 0;
			}
		}
	}
}

void flushAll()
{
	if (base == nullptr)
		return;
	for (Window& w : windows)
		if (w.asid >= 0)
		{
			if (&w == current && w.asid == (int)CCN_PTEH.ASID)
			{
				flushKeepCurrent(w);
				continue;
			}
			bool any = false;
			for (u64 bits : w.mapped)
				if (bits != 0)
				{
					any = true;
					break;
				}
			if (!any)
				continue;
			unmapRange(w.mem, 0x80000000u);
			std::fill(w.mapped.begin(), w.mapped.end(), 0);
			std::fill(w.rw.begin(), w.rw.begin() + UserPages / 64, 0);
		}
	for (u32 i = 0; i < 64; i++)
		readShadow(i, shadow[i]);
}

void onRamLock(u32 addr, u32 size)
{
	if (base == nullptr)
		return;
	addr &= RAM_MASK & ~(PageSize - 1);
	for (u32 a = addr; a < addr + size && a < RAM_SIZE; a += PageSize)
	{
		std::vector<u32>& list = writers[a / PageSize];
		for (u32 e : list)
		{
			Window& w = windows[e >> 20];
			const u32 wpage = e & 0xFFFFF;
			if (w.asid < 0 || !isRw(w, wpage) || windowPagePaddr(w, wpage) != a)
				continue;
			perf::onMmuWinSyscall();	// DavCast: TEMPORARY diagnostics
			mprotect(w.mem + ((u64)wpage << 12), PageSize, PROT_READ);
			clearRw(w, wpage);
		}
		list.clear();
	}
}

}	// namespace mmuwin
#endif
