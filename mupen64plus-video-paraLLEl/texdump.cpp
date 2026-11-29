// The analysis-only texture dump of the paraLLEl-RDP glue (texdump.hpp says what it writes).
#include "texdump.hpp"

#define XXH_INLINE_ALL
#include "xxhash.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <unordered_map>
#include <vector>

using namespace Vulkan;

namespace RDP
{
namespace TexDump
{
bool active;

namespace
{
std::string out_dir, script_path;
bool dump, frame_log;
unsigned script_frame = 3;
bool script_done;

uint8_t *dram;
uint32_t dram_mask;
uint32_t frame;

// The RDP state a texture fetch depends on, as the last raw command words.
struct Image { uint32_t fmt, size, width, addr; } image;
struct Tile { uint32_t w0, w1, lo, hi; } tiles[8];
uint32_t other_modes[2], combine[2];

// What the loads so far put in TMEM, by this file's own reading of the three load commands. It
// only keys the cache of draws already seen: the texels dumped are the GPU's TMEM, read back.
uint8_t shadow[0x1000];
uint32_t word_src[512]; // the RDRAM address each 64-bit TMEM word was loaded from
uint64_t tile_key[8];
bool tile_key_valid[8], tile_key_fed[8];

struct Usage { uint32_t frames, draws, last_frame; };
std::unordered_map<uint64_t, Usage> usage;
std::unordered_map<uint64_t, uint32_t> blobs;
struct LoadAgg { uint32_t loads, frames, first, last; };
std::map<std::string, LoadAgg> loads;
// The RDRAM the game renders to: the colour image, and the depth image when depth is on, each as
// far down as the scissor reaches, marked when a primitive is drawn there. A mark lapses when
// nothing has been drawn there for TARGET_LIFE frames, so memory that was a render target once
// and holds textures now is read as textures.
struct Target { uint32_t lo, hi, last; };
std::vector<Target> targets;
const uint32_t TARGET_LIFE = 60;
struct { uint32_t addr, width, bytes; } colour;
uint32_t depth_addr, scissor_lines;
bool target_marked; // the current images are marked for this frame
FILE *f_tmem, *f_draws, *f_frames;
uint32_t reads, shadow_misses;

// With a script, the dump is of the script's commands alone.
bool in_script;
inline bool recording() { return dump && (script_path.empty() || in_script); }

inline uint8_t rd8(uint32_t a) { return dram[(a & dram_mask) ^ 3]; }
inline void wr8(uint32_t a, uint8_t v) { dram[(a & dram_mask) ^ 3] = v; }

FILE *open_out(const char *name, const char *mode)
{
	std::string p = out_dir + "/" + name;
	FILE *f = fopen(p.c_str(), mode);
	if (!f)
	{
		fprintf(stderr, "[texdump] cannot open %s\n", p.c_str());
		abort();
	}
	return f;
}

void touched()
{
	memset(tile_key_valid, 0, sizeof(tile_key_valid));
}

struct Meta { uint32_t offset, stride, size, fmt, palette; };
Meta meta_of(const Tile &t)
{
	Meta m;
	m.offset = (t.w0 & 511) << 3;
	m.stride = ((t.w0 >> 9) & 511) << 3;
	m.size = (t.w0 >> 19) & 3;
	m.fmt = (t.w0 >> 21) & 7;
	m.palette = (t.w1 >> 20) & 15;
	return m;
}

inline bool split_halves(const Meta &m) { return m.size == 3 || m.fmt == 1; }

// One loaded row: `bytes` from RDRAM `src` to TMEM byte `dst`, the two halves of each 64-bit word
// swapped on an odd row (as the RDP stores it; a fetch undoes it). A 32-bit or YUV tile takes its
// texels' first 16 bits in the low half of TMEM and their last 16 in the high half.
void shadow_row(const Meta &m, uint32_t src, uint32_t dst, uint32_t bytes, bool odd)
{
	uint32_t flip = odd ? 4 : 0;
	if (split_halves(m))
	{
		for (uint32_t k = 0; k < bytes; k += 4)
		{
			uint32_t p = ((dst + (k >> 1)) & 0x7fe) ^ flip;
			shadow[p] = rd8(src + k);
			shadow[p + 1] = rd8(src + k + 1);
			shadow[0x800 | p] = rd8(src + k + 2);
			shadow[0x800 | (p + 1)] = rd8(src + k + 3);
		}
		for (uint32_t k = 0; k < bytes; k += 16)
			word_src[((dst + (k >> 1)) & 0x7ff) >> 3] = src + k;
	}
	else
	{
		for (uint32_t k = 0; k < bytes; k++)
			shadow[((dst + k) & 0xfff) ^ flip] = rd8(src + k);
		for (uint32_t k = 0; k < bytes; k += 8)
			word_src[((dst + k) & 0xfff) >> 3] = src + k;
	}
}

void log_load(const char *op, unsigned tile, const Meta &m, uint32_t sl, uint32_t tl, uint32_t sh, uint32_t th)
{
	if (!recording())
		return;
	char line[160];
	snprintf(line, sizeof(line), "%s\t%06x\t%u\t%u\t%u\t%u\t%u\t%u\t%u\t%u\t%u\t%u\t%u\t%u\t%u", op, image.addr,
	         image.fmt, image.size, image.width, tile, m.fmt, m.size, m.stride >> 3, m.offset >> 3, m.palette, sl,
	         tl, sh, th);
	if (f_frames)
		fprintf(f_frames, "%u\t%s\n", frame, line);
	auto &a = loads[line];
	if (!a.loads)
		a.first = frame;
	if (!a.loads || a.last != frame)
		a.frames++;
	a.loads++;
	a.last = frame;
}

void load(uint32_t op, const uint32_t *w)
{
	unsigned tile = (w[1] >> 24) & 7;
	Meta m = meta_of(tiles[tile]);
	uint32_t sl = (w[0] >> 12) & 0xfff, tl = w[0] & 0xfff, sh = (w[1] >> 12) & 0xfff, th = w[1] & 0xfff;
	uint32_t ibits = 4u << image.size;
	touched();

	if (op == 0x33) // LoadBlock: sh - sl + 1 texels in one run, the row rising with dxt (th)
	{
		log_load("block", tile, m, sl, tl, sh, th);
		uint32_t count = (sh - sl + 1) & 0xfff;
		if (!count || count > 2048)
			return;
		uint32_t bytes = (count * ibits + 7) >> 3;
		uint32_t src = image.addr + (((tl * image.width + sl) * ibits) >> 3);
		// Each step takes 64 bits of RDRAM: a 64-bit word of TMEM, or 32 bits in each half of a
		// split tile.
		uint32_t advance = split_halves(m) ? 4 : 8;
		for (uint32_t i = 0; i * 8 < bytes; i++)
		{
			uint32_t t = (i * th) >> 11;
			shadow_row(m, src + i * 8, m.offset + i * advance + t * m.stride, 8, t & 1);
		}
	}
	else if (op == 0x34) // LoadTile: rows tl..th of columns sl..sh
	{
		log_load("tile", tile, m, sl, tl, sh, th);
		uint32_t s0 = sl >> 2, t0 = tl >> 2, t1 = th >> 2;
		uint32_t width = ((sh >> 2) - s0 + 1) & 0xfff;
		if (t1 < t0 || !width || image.size == 0)
			return;
		uint32_t row_bytes = (((width * (4u << m.size)) + 63) >> 6) << 3;
		for (uint32_t r = 0; r <= t1 - t0; r++)
			shadow_row(m, image.addr + ((((t0 + r) * image.width + s0) * ibits) >> 3), m.offset + r * m.stride,
			           row_bytes, r & 1);
	}
	else // LoadTLUT: entries sl..sh, each 16-bit entry written to all four quarters of its word
	{
		log_load("tlut", tile, m, sl, tl, sh, th);
		uint32_t s0 = sl >> 2;
		uint32_t count = ((sh >> 2) - s0 + 1) & 0xfff;
		uint32_t src = image.addr + ((s0 * ibits) >> 3);
		for (uint32_t i = 0; i < count && i < 256; i++)
		{
			uint32_t d = (m.offset + 8 * i) & 0xff8;
			for (uint32_t q = 0; q < 8; q += 2)
			{
				shadow[d + q] = rd8(src + 2 * i);
				shadow[d + q + 1] = rd8(src + 2 * i + 1);
			}
			word_src[d >> 3] = src + 2 * i;
		}
	}
}

// Returns once every command enqueued so far has run on the GPU. A flush with nothing to read
// back enqueues no fence (Renderer::submit_to_queue), so wait on one of our own behind it on the
// renderer's queue.
void wait_idle(CommandProcessor &fe, Device &device)
{
	fe.wait_for_timeline(fe.signal_timeline());
	Fence fence;
	device.submit_empty(CommandBuffer::Type::AsyncCompute, &fence);
	fence->wait();
}

// The GPU's TMEM as big-endian bytes.
void read_tmem(CommandProcessor &fe, Device &device, uint8_t *out)
{
	wait_idle(fe, device);
	const uint8_t *gpu = static_cast<const uint8_t *>(fe.get_tmem());
	for (unsigned i = 0; i < 0x1000; i++)
		out[i] = gpu[i ^ 3];
	reads++;
}

// How many TLUT entries from `first` came from one table in RDRAM, in order.
uint32_t tlut_run(uint32_t first, uint32_t max)
{
	uint32_t base = word_src[256 + first], n = 0;
	if (!base)
		return 0;
	while (n < max && word_src[256 + first + n] == base + 2 * n)
		n++;
	return n;
}

// One axis of a tile in texels: its mask's power of two where it wraps or mirrors, else the tile
// size's span, the smaller of the two where it clamps under a mask.
uint32_t extent(uint32_t lo, uint32_t hi, uint32_t mask, bool clamp)
{
	uint32_t span = (((hi >> 2) - (lo >> 2)) & 0x3ff) + 1;
	if (!mask)
		return span;
	uint32_t wrap = 1u << (mask > 10 ? 10 : mask);
	return clamp && span < wrap ? span : wrap;
}

// The TMEM bytes a tile's texels and TLUT entries can come from: [lo, hi) for the texels (and the
// same bytes of the high half for a 32-bit or YUV tile), [tlut_lo, tlut_hi) for the TLUT. Texels
// past the end of TMEM (of its low half, under a TLUT or split) are left out, not wrapped.
struct Region { uint32_t w, h, lo, hi, tlut_lo, tlut_hi; bool split; };
Region region_of(const Tile &t, bool tlut)
{
	Meta m = meta_of(t);
	uint32_t w = extent((t.lo >> 12) & 0xfff, (t.hi >> 12) & 0xfff, (t.w1 >> 4) & 15, t.w1 & (1u << 9));
	uint32_t h = extent(t.lo & 0xfff, t.hi & 0xfff, (t.w1 >> 14) & 15, t.w1 & (1u << 19));
	if (h > 256)
		h = 256;
	Region r;
	r.w = w;
	r.h = h;
	r.split = split_halves(m);
	uint32_t limit = (tlut || r.split) ? 0x800 : 0x1000;
	uint32_t row = (((w * (r.split ? 16 : 4u << m.size)) + 63) >> 6) << 3;
	r.lo = m.offset;
	r.hi = m.stride ? m.offset + m.stride * (h - 1) + row : m.offset + row;
	if (r.hi > limit)
		r.hi = limit;
	if (r.lo > r.hi)
		r.lo = r.hi;
	r.tlut_lo = r.tlut_hi = 0;
	if (tlut)
	{
		r.tlut_lo = m.size == 0 ? 0x800 + m.palette * 128 : 0x800;
		r.tlut_hi = m.size == 0 ? r.tlut_lo + 128 : 0x1000;
	}
	return r;
}

// `tmem` with everything outside the region zeroed, so one texture is one image whatever else
// TMEM holds.
void masked(const Region &r, const uint8_t *tmem, uint8_t *out)
{
	memset(out, 0, 0x1000);
	memcpy(out + r.lo, tmem + r.lo, r.hi - r.lo);
	if (r.split)
		memcpy(out + 0x800 + r.lo, tmem + 0x800 + r.lo, r.hi - r.lo);
	memcpy(out + r.tlut_lo, tmem + r.tlut_lo, r.tlut_hi - r.tlut_lo);
}

void mark_target(uint32_t lo, uint32_t bytes)
{
	for (auto &t : targets)
		if (t.lo == lo)
		{
			if (frame - t.last > TARGET_LIFE)
				t.hi = lo;
			if (t.hi < lo + bytes)
				t.hi = lo + bytes;
			t.last = frame;
			return;
		}
	targets.push_back({ lo, lo + bytes, frame });
}

// A primitive is drawn: its colour image, and its depth image if it tests or writes depth, are
// rendered to down to the scissor's last line.
void rendered_to()
{
	if (target_marked)
		return;
	target_marked = true;
	mark_target(colour.addr, colour.width * scissor_lines * colour.bytes);
	if (other_modes[1] & 0x30)
		mark_target(depth_addr, colour.width * scissor_lines * 2);
}

// Whether RDRAM `addr` is inside an image the game is rendering to: texels loaded from there are
// a frame fed back (a fade, a blur), not a texture anyone drew.
bool rendered(uint32_t addr)
{
	for (auto &t : targets)
		if (addr >= t.lo && addr < t.hi && frame - t.last <= TARGET_LIFE)
			return true;
	return false;
}

void draw_tile(CommandProcessor &fe, Device &device, unsigned op, unsigned tile, unsigned role)
{
	tile &= 7;
	Meta m = meta_of(tiles[tile]);
	Region r = region_of(tiles[tile], other_modes[0] & 0x8000u);
	uint32_t src = word_src[(m.offset >> 3) & 511];
	bool fed_back = src && rendered(src);
	uint8_t image[0x1000];
	if (!tile_key_valid[tile] || tile_key_fed[tile] != fed_back)
	{
		// The tile size's origin only scrolls the texture, and the shifts only scale it.
		uint32_t k[6] = { tiles[tile].w0, tiles[tile].w1 & ~0x3c0fu, r.w, r.h, other_modes[0] & 0xc000u,
			              fed_back ? src : 0 };
		if (fed_back) // keyed by where it was rendered: its texels are new every frame
			tile_key[tile] = XXH64(k, sizeof(k), 1);
		else
		{
			masked(r, shadow, image);
			tile_key[tile] = XXH64(image, sizeof(image), XXH64(k, sizeof(k), 0));
		}
		tile_key_valid[tile] = true;
		tile_key_fed[tile] = fed_back;
	}
	uint64_t key = tile_key[tile];
	auto it = usage.find(key);
	if (it != usage.end())
	{
		Usage &u = it->second;
		u.draws++;
		if (u.last_frame != frame)
		{
			u.frames++;
			u.last_frame = frame;
		}
		return;
	}
	usage[key] = { 1, 1, frame };

	int blob = -1;
	bool same = true;
	if (!fed_back)
	{
		uint8_t tmem[0x1000];
		read_tmem(fe, device, tmem);
		// Compared inside the tile's region: elsewhere TMEM may hold a fed-back frame, which the
		// shadow read from RDRAM before the renderer had drawn it.
		uint8_t expect[0x1000];
		masked(r, shadow, expect);
		masked(r, tmem, image);
		same = !memcmp(image, expect, sizeof(image));
		if (!same)
			shadow_misses++;
		uint64_t h = XXH64(image, sizeof(image), 0);
		auto b = blobs.find(h);
		if (b == blobs.end())
		{
			b = blobs.emplace(h, uint32_t(blobs.size())).first;
			fwrite(image, 1, sizeof(image), f_tmem);
			fflush(f_tmem);
		}
		blob = int(b->second);
	}
	bool ci4 = m.size == 0;
	uint32_t tlut_first = ci4 ? m.palette * 16 : 0;
	fprintf(f_draws, "%016llx\t%u\t%02x\t%u\t%u\t%08x\t%08x\t%06x\t%06x\t%08x\t%08x\t%d\t%u\t%06x\t%06x\t%u\t%u\t%u\t%u\t%u\n",
	        (unsigned long long)key, frame, op, tile, role, tiles[tile].w0, tiles[tile].w1, tiles[tile].lo,
	        tiles[tile].hi, other_modes[0], other_modes[1], blob, same ? 1 : 0, src,
	        word_src[256 + tlut_first], tlut_run(tlut_first, ci4 ? 16 : 256), r.lo, r.hi, r.tlut_lo, r.tlut_hi);
	fflush(f_draws);
}

// Which combiner inputs name the two texels (TEXEL0/TEXEL1 and their alphas), per cycle.
void combiner_texels(bool second, bool &t0, bool &t1)
{
	uint32_t a = combine[0], b = combine[1];
	uint32_t rgb_a = second ? (a >> 5) & 15 : (a >> 20) & 15, rgb_b = second ? (b >> 24) & 15 : (b >> 28) & 15;
	uint32_t rgb_c = second ? a & 31 : (a >> 15) & 31, rgb_d = second ? (b >> 6) & 7 : (b >> 15) & 7;
	uint32_t al_a = second ? (b >> 21) & 7 : (a >> 12) & 7, al_b = second ? (b >> 3) & 7 : (b >> 12) & 7;
	uint32_t al_c = second ? (b >> 18) & 7 : (a >> 9) & 7, al_d = second ? b & 7 : (b >> 9) & 7;
	t0 = rgb_a == 1 || rgb_b == 1 || rgb_c == 1 || rgb_c == 8 || rgb_d == 1 || al_a == 1 || al_b == 1 || al_c == 1 ||
	     al_d == 1;
	t1 = rgb_a == 2 || rgb_b == 2 || rgb_c == 2 || rgb_c == 9 || rgb_d == 2 || al_a == 2 || al_b == 2 || al_c == 2 ||
	     al_d == 2;
}

// A textured primitive: the tiles its pixels can fetch from. One-cycle mode runs the second
// cycle's combiner; in two-cycle mode the second cycle's TEXEL0 is the next tile's texel.
void draw(CommandProcessor &fe, Device &device, unsigned op, unsigned tile, unsigned levels)
{
	unsigned cycle = (other_modes[0] >> 20) & 3;
	if (cycle == 3)
		return;
	bool first = false, next = false;
	if (cycle == 2)
		first = true;
	else
	{
		bool a0, a1, b0, b1;
		combiner_texels(true, b0, b1);
		if (cycle == 0)
		{
			first = b0;
			next = b1;
		}
		else
		{
			combiner_texels(false, a0, a1);
			first = a0 || b1;
			next = a1 || b0;
		}
	}
	if (other_modes[0] & (1u << 16)) // texture LOD: a tile a level, and one more under detail or sharpen
	{
		unsigned last = levels + ((other_modes[0] >> 17) & 3 ? 1 : 0);
		if (first || next)
			for (unsigned l = 0; l <= last && l < 8; l++)
				draw_tile(fe, device, op, tile + l, l ? 2 : 0);
		return;
	}
	if (first)
		draw_tile(fe, device, op, tile, 0);
	if (next)
		draw_tile(fe, device, op, tile + 1, 1);
}

void write_tables()
{
	std::string part = out_dir + "/usage.tsv.part", final_name = out_dir + "/usage.tsv";
	FILE *f = fopen(part.c_str(), "w");
	if (!f)
		return;
	fprintf(f, "#frames\t%u\treads\t%u\tshadow_misses\t%u\n", frame, reads, shadow_misses);
	for (auto &u : usage)
		fprintf(f, "%016llx\t%u\t%u\n", (unsigned long long)u.first, u.second.frames, u.second.draws);
	fclose(f);
	rename(part.c_str(), final_name.c_str());

	part = out_dir + "/loads.tsv.part";
	final_name = out_dir + "/loads.tsv";
	f = fopen(part.c_str(), "w");
	if (!f)
		return;
	fprintf(f, "#op\timage\timage_fmt\timage_size\timage_width\ttile\tfmt\tsize\tline\ttmem\tpalette\tsl\ttl\tsh\tth\t"
	           "loads\tframes\tfirst_frame\tlast_frame\n");
	for (auto &l : loads)
		fprintf(f, "%s\t%u\t%u\t%u\t%u\n", l.first.c_str(), l.second.loads, l.second.frames, l.second.first,
		        l.second.last);
	fclose(f);
	rename(part.c_str(), final_name.c_str());
}

uint32_t get32(FILE *f)
{
	uint32_t v = 0;
	if (fread(&v, 4, 1, f) != 1)
	{
		fprintf(stderr, "[texdump] script: short read\n");
		abort();
	}
	return v;
}

// M64P_TEXDUMP_SCRIPT: records of a tag byte and little-endian u32s.
//   'P' addr len bytes   write big-endian bytes into RDRAM
//   'C' n words          RDP commands, each through the dump and the renderer as a game's are
//   'R' addr len         wait for the renderer, then append RDRAM's bytes (big-endian) to <script>.out
//   'T'                  wait for the renderer, then append the GPU's TMEM (4096 bytes) to <script>.out
void run_script(CommandProcessor &fe, Device &device)
{
	FILE *in = fopen(script_path.c_str(), "rb");
	std::string out_path = script_path + ".out";
	FILE *out = fopen((out_path + ".part").c_str(), "wb");
	if (!in || !out)
	{
		fprintf(stderr, "[texdump] script: cannot open %s or its .out\n", script_path.c_str());
		abort();
	}
	unsigned ops = 0;
	for (int tag; (tag = fgetc(in)) != EOF; ops++)
	{
		if (tag == 'P')
		{
			uint32_t addr = get32(in), len = get32(in);
			for (uint32_t i = 0; i < len; i++)
				wr8(addr + i, uint8_t(fgetc(in)));
		}
		else if (tag == 'C')
		{
			std::vector<uint32_t> words(get32(in));
			for (auto &w : words)
				w = get32(in);
			for (size_t i = 0; i < words.size();)
			{
				unsigned op = (words[i] >> 24) & 63, n = cmd_len_lut[op] * 2;
				if (i + n > words.size())
				{
					fprintf(stderr, "[texdump] script: a command runs past its record\n");
					abort();
				}
				in_script = true;
				command(fe, device, &words[i]);
				in_script = false;
				if (op >= 8)
					fe.enqueue_command(n, &words[i]);
				i += n;
			}
		}
		else if (tag == 'R')
		{
			uint32_t addr = get32(in), len = get32(in);
			wait_idle(fe, device);
			for (uint32_t i = 0; i < len; i++)
				fputc(rd8(addr + i), out);
		}
		else if (tag == 'T')
		{
			uint8_t tmem[0x1000];
			read_tmem(fe, device, tmem);
			fwrite(tmem, 1, sizeof(tmem), out);
		}
		else
		{
			fprintf(stderr, "[texdump] script: no record '%c'\n", tag);
			abort();
		}
	}
	fclose(in);
	fclose(out);
	rename((out_path + ".part").c_str(), out_path.c_str());
	fprintf(stderr, "[texdump] script: %u records of %s run at frame %u\n", ops, script_path.c_str(), frame);
}
}

void init(uint8_t *rdram, uint32_t rdram_size)
{
	const char *dir = getenv("M64P_TEXDUMP");
	const char *script = getenv("M64P_TEXDUMP_SCRIPT");
	dump = dir && *dir;
	active = dump || (script && *script);
	if (!active)
		return;
	dram = rdram;
	dram_mask = rdram_size - 1;
	frame = 0;
	script_done = !(script && *script);
	script_path.clear();
	script_frame = 3;
	if (!script_done)
	{
		script_path = script;
		if (const char *at = getenv("M64P_TEXDUMP_SCRIPT_FRAME"))
			script_frame = unsigned(strtoul(at, nullptr, 0));
	}
	memset(shadow, 0, sizeof(shadow));
	memset(word_src, 0, sizeof(word_src));
	memset(tiles, 0, sizeof(tiles));
	touched();
	usage.clear();
	blobs.clear();
	loads.clear();
	targets.clear();
	colour = {};
	depth_addr = scissor_lines = 0;
	target_marked = false;
	reads = shadow_misses = 0;
	if (dump)
	{
		out_dir = dir;
		const char *fl = getenv("M64P_TEXDUMP_FRAMELOG");
		frame_log = fl && *fl && *fl != '0';
		f_tmem = open_out("tmem.bin", "wb");
		f_draws = open_out("draws.tsv", "w");
		fprintf(f_draws, "#key\tframe\top\ttile\trole\ttile_w0\ttile_w1\tsize_lo\tsize_hi\tother_modes_w0\t"
		                 "other_modes_w1\tblob\tshadow_same\ttexel_src\ttlut_src\ttlut_run\tkeep_lo\tkeep_hi\ttlut_lo\ttlut_hi\n");
		f_frames = frame_log ? open_out("loads-frames.tsv", "w") : nullptr;
	}
	fprintf(stderr, "[texdump] on: dump %s, script %s\n", dump ? out_dir.c_str() : "-",
	        script_done ? "-" : script_path.c_str());
}

void deinit()
{
	if (!active)
		return;
	if (dump)
	{
		write_tables();
		fclose(f_tmem);
		fclose(f_draws);
		if (f_frames)
			fclose(f_frames);
		f_tmem = f_draws = f_frames = nullptr;
		fprintf(stderr, "[texdump] %u frames, %zu draw keys, %zu TMEM images, %u reads, %u not as the shadow\n", frame,
		        usage.size(), blobs.size(), reads, shadow_misses);
	}
	active = false;
}

void poll(CommandProcessor &fe, Device &device)
{
	if (script_done || frame < script_frame)
		return;
	script_done = true;
	run_script(fe, device);
}

void command(CommandProcessor &fe, Device &device, const uint32_t *w)
{
	unsigned op = (w[0] >> 24) & 63;
	if ((op >= 0x08 && op <= 0x0f) || op == 0x24 || op == 0x25 || op == 0x36)
		rendered_to();
	switch (op)
	{
	case 0x0a: case 0x0b: case 0x0e: case 0x0f:
		if (recording())
			draw(fe, device, op, (w[0] >> 16) & 7, (w[0] >> 19) & 7);
		break;
	case 0x24: case 0x25:
		if (recording())
			draw(fe, device, op, (w[1] >> 24) & 7, 0);
		break;
	case 0x29:
		frame++;
		target_marked = false;
		if (dump && frame % 600 == 0)
			write_tables();
		break;
	case 0x2d:
		scissor_lines = ((w[1] & 0xfff) + 3) >> 2;
		target_marked = false;
		break;
	case 0x2f:
		if ((other_modes[0] ^ w[0]) & 0xc000u)
			touched();
		other_modes[0] = w[0];
		other_modes[1] = w[1];
		target_marked = false;
		break;
	case 0x30: case 0x33: case 0x34:
		load(op, w);
		break;
	case 0x32:
	{
		Tile &t = tiles[(w[1] >> 24) & 7];
		t.lo = w[0] & 0xffffffu;
		t.hi = w[1] & 0xffffffu;
		tile_key_valid[(w[1] >> 24) & 7] = false;
		break;
	}
	case 0x35:
	{
		Tile &t = tiles[(w[1] >> 24) & 7];
		t.w0 = w[0];
		t.w1 = w[1];
		tile_key_valid[(w[1] >> 24) & 7] = false;
		break;
	}
	case 0x3e:
		depth_addr = w[1] & 0x00ffffffu;
		target_marked = false;
		break;
	case 0x3f:
		colour.addr = w[1] & 0x00ffffffu;
		colour.width = (w[0] & 0x3ff) + 1;
		colour.bytes = (4u << ((w[0] >> 19) & 3)) >> 3;
		target_marked = false;
		break;
	case 0x3c:
		combine[0] = w[0];
		combine[1] = w[1];
		break;
	case 0x3d:
		image.fmt = (w[0] >> 21) & 7;
		image.size = (w[0] >> 19) & 3;
		image.width = (w[0] & 0x3ff) + 1;
		image.addr = w[1] & 0x00ffffffu;
		break;
	default:
		break;
	}
}
}
}
