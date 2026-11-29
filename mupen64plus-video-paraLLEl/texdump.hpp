#ifndef PARALLEL_TEXDUMP_HPP
#define PARALLEL_TEXDUMP_HPP

// An analysis-only dump of the textures a game draws with, for retro-trainer's PLAN OPS-04. Off
// and inert unless one of these is in the environment when the RDP starts:
//
// M64P_TEXDUMP=<dir>  (the dir must exist) writes there, for this run:
//   tmem.bin          the distinct 4 KB TMEM images textures were drawn from, back to back, as
//                     big-endian bytes read back from the GPU's TMEM (odd rows stored as the RDP
//                     stores them, the halves of each 64-bit word swapped), each zeroed outside
//                     the bytes its tile's texels and TLUT can come from (texdump.cpp, region_of);
//   draws.tsv         one line per distinct (tile descriptor, tile size, TLUT mode, TMEM) a textured
//                     primitive fetched from: the raw SetTile, SetTileSize and SetOtherModes words,
//                     its TMEM image's index in tmem.bin, whether this file's own reading of the
//                     loads gave the same TMEM, the RDRAM addresses its texels and TLUT came from,
//                     and the byte ranges of TMEM its image kept. A tile loaded from a colour or
//                     depth image the game drew to in the last 60 frames, within the lines its
//                     scissor reached (a frame fed back), gets one line per place it was loaded
//                     from and no image (blob -1);
//   usage.tsv         per draws.tsv key, the frames and primitives that drew with it;
//   loads.tsv         each distinct LoadBlock, LoadTile and LoadTLUT with the texture image and
//                     the tile it loaded (address, format, size, tile parameters) and how often;
//   loads-frames.tsv  with M64P_TEXDUMP_FRAMELOG=1, every load of every frame, the frame first.
//   A frame is a SyncFull. The dump changes no RDP command and no RDRAM, but it waits on the
//   renderer the first time a draw key is seen, and a game that reads a frame buffer the renderer
//   is still drawing (retro-trainer's cores/README.md, "Determinism") can then read it sooner or
//   later than it would have: a replay with the dump on can part from one without.
//
// M64P_TEXDUMP_SCRIPT=<file>  runs a script of RDRAM writes, RDP commands and read-backs once, at
//   the first command list after frame M64P_TEXDUMP_SCRIPT_FRAME (default 3), and writes what it
//   read to <file>.out (texdump.cpp, run_script). It draws over the game's RDRAM and RDP state:
//   a run to ask this RDP how it decodes a texture, and then thrown away. With both set, the dump
//   is of the script's commands alone.

#include "rdp_device.hpp"
#include "device.hpp"

namespace RDP
{
extern const unsigned cmd_len_lut[64]; // each RDP command's length in 64-bit words (rdp.cpp)

namespace TexDump
{
extern bool active;
void init(uint8_t *rdram, uint32_t rdram_size);
void deinit();
// Before a command list is read: runs the script when it is due.
void poll(CommandProcessor &frontend, Vulkan::Device &device);
// Each RDP command, before the renderer gets it.
void command(CommandProcessor &frontend, Vulkan::Device &device, const uint32_t *words);
}
}

#endif
