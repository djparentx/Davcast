// DavCast: one-frame dump of what the TA parser hands to the renderer
#include "framedump.h"
#include "ta_ctx.h"
#include "pvr_regs.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace framedump
{

static const char *TriggerPath = "/opt/davcast/dump_now";
static const char *DumpPath = "/opt/davcast/davcast_frame.txt";
constexpr size_t MaxBadVertices = 2000;

static bool enabled()
{
	static const bool on = [] {
		const char *env = getenv("DAVCAST_DIAG_FRAMEDUMP");
		return env != nullptr && env[0] == '1';
	}();
	return on;
}

// same test as is_vertex_inf() in ta_util.cpp: such vertices are removed from the index
static bool isBad(const Vertex& v)
{
	return std::isnan(v.x) || fabsf(v.x) > 1e25f
			|| std::isnan(v.y) || fabsf(v.y) > 1e25f
			|| std::isnan(v.z) || v.z > 3.4e37f;
}

static u32 floatBits(float f)
{
	u32 u;
	memcpy(&u, &f, sizeof(u));
	return u;
}

static void dumpList(FILE *f, const char *name, const std::vector<PolyParam>& list, const rend_context& ctx)
{
	fprintf(f, "\n%s: %zu polys\n", name, list.size());
	fprintf(f, "%6s %6s %4s %4s %4s %4s %3s %10s %10s %10s %10s %12s %12s\n",
			"poly", "idx", "vtx", "dmod", "cull", "zwd", "tex", "x_min", "x_max", "y_min", "y_max", "z_min", "z_max");
	for (size_t p = 0; p < list.size(); p++)
	{
		const PolyParam& pp = list[p];
		float xmin = INFINITY, xmax = -INFINITY, ymin = INFINITY, ymax = -INFINITY, zmin = INFINITY, zmax = -INFINITY;
		u32 nvtx = 0;
		for (u32 i = 0; i < pp.count; i++)
		{
			const u32 ix = pp.first + i < ctx.idx.size() ? ctx.idx[pp.first + i] : ~0u;
			if (ix == ~0u || ix >= ctx.verts.size())
				continue;
			const Vertex& v = ctx.verts[ix];
			nvtx++;
			xmin = std::min(xmin, v.x); xmax = std::max(xmax, v.x);
			ymin = std::min(ymin, v.y); ymax = std::max(ymax, v.y);
			zmin = std::min(zmin, v.z); zmax = std::max(zmax, v.z);
		}
		if (nvtx == 0)
		{
			fprintf(f, "%6zu %6u %4u %4u %4u %4u %3u %10s %10s %10s %10s %12s %12s\n", p, pp.first, 0u,
					(u32)pp.isp.DepthMode, (u32)pp.isp.CullMode, (u32)pp.isp.ZWriteDis, (u32)pp.pcw.Texture,
					"-", "-", "-", "-", "-", "-");
			continue;
		}
		fprintf(f, "%6zu %6u %4u %4u %4u %4u %3u %10.1f %10.1f %10.1f %10.1f %12.5g %12.5g\n", p, pp.first, nvtx,
				(u32)pp.isp.DepthMode, (u32)pp.isp.CullMode, (u32)pp.isp.ZWriteDis, (u32)pp.pcw.Texture,
				xmin, xmax, ymin, ymax, zmin, zmax);
	}
}

void onFrame(const rend_context& ctx)
{
	if (!enabled())
		return;
	FILE *trigger = fopen(TriggerPath, "r");
	if (trigger == nullptr)
		return;
	fclose(trigger);
	remove(TriggerPath);

	FILE *f = fopen(DumpPath, "w");
	if (f == nullptr)
		return;

	// vertices: overall depth range and the ones removed as invalid
	float zmin = INFINITY, zmax = -INFINITY;
	size_t bad = 0;
	for (size_t i = 4; i < ctx.verts.size(); i++)
	{
		const Vertex& v = ctx.verts[i];
		if (isBad(v))
		{
			bad++;
			continue;
		}
		zmin = std::min(zmin, v.z);
		zmax = std::max(zmax, v.z);
	}

	fprintf(f, "DavCast frame dump\n");
	fprintf(f, "%-22s %.6g (0x%08x)\n", "ISP_BACKGND_D now", ISP_BACKGND_D.f, ISP_BACKGND_D.i);
	fprintf(f, "%-22s %.6g %.6g %.6g %.6g\n", "background poly z", ctx.verts[0].z, ctx.verts[1].z, ctx.verts[2].z, ctx.verts[3].z);
	fprintf(f, "%-22s %.6g\n", "fZ_max", ctx.fZ_max);
	fprintf(f, "%-22s %.6g (0x%08x)\n", "FPU_CULL_VAL", FPU_CULL_VAL, floatBits(FPU_CULL_VAL));
	fprintf(f, "%-22s 0x%08x\n", "FPU_PERP_VAL", (u32)FPU_PERP_VAL);
	fprintf(f, "%-22s 0x%08x\n", "FOG_DENSITY", PvrReg(FOG_DENSITY_addr, u32));
	fprintf(f, "%-22s 0x%08x\n", "FOG_COL_RAM", PvrReg(FOG_COL_RAM_addr, u32));
	fprintf(f, "%-22s 0x%08x\n", "FOG_COL_VERT", PvrReg(FOG_COL_VERT_addr, u32));
	fprintf(f, "%-22s x %d y %d w %d h %d\n", "tile clip", ctx.tileClip.origin.x, ctx.tileClip.origin.y, ctx.tileClip.size.x, ctx.tileClip.size.y);
	fprintf(f, "%-22s x %d y %d w %d h %d\n", "framebuffer clip", ctx.fbClip.origin.x, ctx.fbClip.origin.y, ctx.fbClip.size.x, ctx.fbClip.size.y);
	fprintf(f, "%-22s %d\n", "render to texture", ctx.isRTT ? 1 : 0);
	fprintf(f, "%-22s %zu\n", "vertices", ctx.verts.size());
	fprintf(f, "%-22s %zu\n", "indices", ctx.idx.size());
	fprintf(f, "%-22s %.6g %.6g\n", "vertex z min max", zmin, zmax);
	fprintf(f, "%-22s %zu\n", "vertices removed", bad);
	fprintf(f, "%-22s %zu\n", "render passes", ctx.render_passes.size());
	fprintf(f, "%-22s %zu\n", "sorted triangles", ctx.sortedTriangles.size());

	fprintf(f, "%-22s scale_factor %u intensity_shadow %u (0x%08x)\n", "FPU_SHAD_SCALE",
			(u32)FPU_SHAD_SCALE.scale_factor, (u32)FPU_SHAD_SCALE.intensity_shadow, (u32)FPU_SHAD_SCALE.full);
	fprintf(f, "%-22s %zu\n", "modvol triangles", ctx.modtrig.size());
	fprintf(f, "%-22s %zu\n", "modvols opaque", ctx.global_param_mvo.size());
	fprintf(f, "%-22s %zu\n", "modvols translucent", ctx.global_param_mvo_tr.size());
	for (size_t i = 0; i < ctx.render_passes.size(); i++)
	{
		const RenderPass& rp = ctx.render_passes[i];
		fprintf(f, "pass %zu: op_end %u mvo_end %u pt_end %u tr_end %u mvo_tr_end %u sorted_tr_end %u autosort %d z_clear %d mv_op_tr_shared %d\n",
				i, rp.op_count, rp.mvo_count, rp.pt_count, rp.tr_count, rp.mvo_tr_count, rp.sorted_tr_count,
				rp.autosort ? 1 : 0, rp.z_clear ? 1 : 0, rp.mv_op_tr_shared ? 1 : 0);
	}

	// polys flagged Shadow / Volume (two-volume) in each list
	const std::vector<PolyParam> *lists[3] = { &ctx.global_param_op, &ctx.global_param_pt, &ctx.global_param_tr };
	const char *listNames[3] = { "opaque", "punch-through", "translucent" };
	for (int l = 0; l < 3; l++)
	{
		size_t shadow = 0, volume = 0, both = 0;
		for (const PolyParam& pp : *lists[l])
		{
			shadow += pp.pcw.Shadow;
			volume += pp.pcw.Volume;
			both += pp.pcw.Shadow & pp.pcw.Volume;
		}
		fprintf(f, "%-22s polys %zu shadow %zu volume %zu shadow+volume %zu\n", listNames[l], lists[l]->size(), shadow, volume, both);
	}

	// modifier volume params (first 64 of each list)
	const std::vector<ModifierVolumeParam> *mvLists[2] = { &ctx.global_param_mvo, &ctx.global_param_mvo_tr };
	const char *mvNames[2] = { "modvol opaque", "modvol translucent" };
	for (int l = 0; l < 2; l++)
	{
		fprintf(f, "\n%s (first 64)\n%6s %8s %6s %5s %5s %5s\n", mvNames[l], "idx", "first", "count", "cull", "dmod", "vlast");
		for (size_t i = 0; i < mvLists[l]->size() && i < 64; i++)
		{
			const ModifierVolumeParam& mv = (*mvLists[l])[i];
			fprintf(f, "%6zu %8u %6u %5u %5u %5u\n", i, mv.first, mv.count,
					(u32)mv.isp.CullMode, (u32)mv.isp.DepthMode, (u32)mv.isp.VolumeLast);
		}
	}

	dumpList(f, "opaque", ctx.global_param_op, ctx);
	dumpList(f, "punch-through", ctx.global_param_pt, ctx);
	dumpList(f, "translucent", ctx.global_param_tr, ctx);

	fprintf(f, "\nremoved vertices (first %zu)\n", MaxBadVertices);
	fprintf(f, "%8s %14s %14s %14s\n", "vertex", "x", "y", "z");
	size_t listed = 0;
	for (size_t i = 4; i < ctx.verts.size() && listed < MaxBadVertices; i++)
	{
		const Vertex& v = ctx.verts[i];
		if (!isBad(v))
			continue;
		fprintf(f, "%8zu %14.6g %14.6g %14.6g\n", i, v.x, v.y, v.z);
		listed++;
	}
	fclose(f);
}

}
