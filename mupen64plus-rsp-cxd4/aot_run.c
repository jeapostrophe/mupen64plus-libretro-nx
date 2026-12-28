/******************************************************************************\
* retro-trainer PLAN RT-150: running the programs an image holds (host.h).     *
* License: CC0, as the rest of CXD4.                                           *
\******************************************************************************/

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

/*
 * run_task looks here where a program can begin or change: as a task starts, after a DMA into IMEM, and where a JR goes.
 * A program runs only while IMEM holds its words, compared with the ROM's whenever they may have changed, so changed code
 * can't run as old code. Whatever no program covers, or a jump none knows, is interpreted until the next such place.
 */
struct aot_span { uint32_t at, rom, size; };
static struct {
    struct { const struct aot_span* spans; uint32_t count; } programs[RSP_AOT_PROGRAMS];
    uint32_t count;
    rsp_aot_run run;
    const unsigned char* rom;
    int unchecked;              /* IMEM may have changed since `there` was found */
    int there[RSP_AOT_PROGRAMS];
    int began;                  /* a program ran in this task */
    uint64_t tasks, interpreted; /* tasks a program ran in, and the instructions interpreted in all */
} aot;

static void aot_break(void) { SP_BREAK(); }

static struct rsp_host aot_host = {
    SR, VR, VACC, cf_ne, cf_co, cf_clip, cf_comp, cf_vce, &DivIn, &DivOut, &DPH, NULL, CR, MFC0_count, &MF_SP_STATUS_TIMEOUT, &imem_written,
    SP_CP0_MF, SP_CP0_MT, aot_break
};

#ifdef RT_TRACE
static void check_begins(void);
static void check_ends(void);
#endif

/* The two symbols of the image now open (host.h) and the game's ROM, its words in the host's order as IMEM's are; or
 * NULLs, for none. Answers why the image's programs won't be run, or NULL. */
const char* rsp_aot_image(const uint32_t* meta, void* run, const void* rom, uint32_t rom_size)
{
    uint32_t i, j;

#ifdef RT_TRACE
    check_ends();
#endif
    memset(&aot, 0, sizeof(aot));
    if (meta == NULL || run == NULL)
        return "it has none";
    if (meta[0] != RSP_AOT_MAGIC || meta[1] != RSP_AOT_VERSION)
        return "they are of another version";
    if (meta[2] > RSP_AOT_PROGRAMS)
        return "they are too many";
    aot.count = meta[2];
    for (meta += 3, i = 0; i < aot.count; i++) {
        const struct aot_span* p = (const struct aot_span*)(meta + 1);
        const uint32_t spans = *meta;

        aot.programs[i].spans = p;
        aot.programs[i].count = spans;
        if (spans == 0 || spans > RSP_AOT_SPANS) {
            aot.count = 0;
            return "one has no spans, or too many";
        }
        for (j = 0; j < spans; j++, p++)
            if (p->at > 0x1000 || p->size > 0x1000 - p->at || p->rom > rom_size || p->size > rom_size - p->rom) {
                aot.count = 0;
                return "one lies outside IMEM or the ROM";
            }
        meta = (const uint32_t*)p;
    }
    aot.run = (rsp_aot_run)run;
    aot.rom = rom;
#ifdef RT_TRACE
    check_begins();
#endif
    return NULL;
}

/* Tasks a compiled program ran in, and the instructions interpreted, in any task, since the image was opened */
void rsp_aot_counts(uint64_t out[2])
{
    out[0] = aot.tasks;
    out[1] = aot.interpreted;
}

static void aot_look(void)
{
    uint32_t i, j;

    for (i = 0; i < aot.count; i++) {
        const struct aot_span* p = aot.programs[i].spans;

        for (j = 0; j < aot.programs[i].count; j++)
            if (memcmp(IMEM + p[j].at, aot.rom + p[j].rom, p[j].size) != 0)
                break;
        aot.there[i] = j == aot.programs[i].count;
    }
    imem_written = aot.unchecked = 0;
}

/* Runs what programs can from pc on: where they stopped, with RSP_AOT_ENDED if the task did */
static u32 aot_enter(u32 pc)
{
    for (;;) {
        const u32 from = pc;
        uint32_t i;

        if (imem_written || aot.unchecked)
            aot_look();
        for (i = 0; i < aot.count && pc == from && !imem_written; i++)
            if (aot.there[i])
                pc = aot.run(&aot_host, i, pc);
        if (pc == from && !imem_written)
            return pc; /* no entry of any */
        aot.tasks += !aot.began;
        aot.began = 1;
        if (pc & RSP_AOT_ENDED)
            return pc;
    }
}
