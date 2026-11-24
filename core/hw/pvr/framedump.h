// DavCast: one-frame dump of what the TA parser hands to the renderer
#pragma once

struct rend_context;

namespace framedump
{
// DAVCAST_DIAG_FRAMEDUMP=1: when /opt/davcast/dump_now exists, the next parsed frame is written to
// /opt/davcast/davcast_frame.txt and dump_now is deleted. Called on the render thread after Renderer::Process.
void onFrame(const rend_context& ctx);
}
