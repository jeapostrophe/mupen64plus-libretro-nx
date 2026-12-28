/******************************************************************************\
* retro-trainer PLAN RT-150: what the core hands a program compiled ahead of   *
* time, and what such a program answers. Both sides include this, and an image *
* of another RSP_AOT_VERSION is refused. License: CC0, as the rest of CXD4.    *
\******************************************************************************/

#ifndef _HOST_H_
#define _HOST_H_

#include <stdint.h>

#define RSP_AOT_MAGIC   0x50535254u /* "TRSP" */
#define RSP_AOT_VERSION 2u
#define RSP_AOT_PROGRAMS 16 /* the most an image may hold, and the most spans of one */
#define RSP_AOT_SPANS   16

/* The interpreter's registers, read as a program starts and written back as it stops, and its own functions, which a
 * program calls so that it imports nothing. */
struct rsp_host {
    uint32_t* sr;
    int16_t (*vr)[16];
    int16_t (*acc)[8];
    int16_t *ne, *co, *clip, *comp, *vce;
    int32_t *div_in, *div_out;
    int* dph;
    unsigned char* dmem;
    uint32_t* const* cp0;                       /* CP0's registers. The interpreter stops at SP_STATUS's HALT after any move */
    short* reads;                               /* a register's reads of SP_STATUS in this task, and how many halt it */
    const int* most_reads;
    const int* imem_written;                    /* set by a DMA into IMEM: the program may no longer be there */
    void (*mfc0)(unsigned int rt, unsigned int rd);
    void (*const* mtc0)(unsigned int rt);       /* by CP0 register */
    void (*brk)(void);                          /* BREAK */
};

/*
 * An image has two symbols:
 * - rt_rsp_meta: RSP_AOT_MAGIC, RSP_AOT_VERSION, the number of programs, then for each: the number of its spans, and for
 *   each of those where in IMEM its words are, where in the ROM the same words are, and how many bytes. A program is one
 *   content of IMEM, its overlays in place, and runs only while IMEM holds the ROM's words in every span.
 * - rt_rsp_run(host, program, pc): runs it from pc, a byte address in IMEM, and answers where it stopped: the same
 *   form, with RSP_AOT_ENDED set where the task ended (BREAK or HALT). It answers pc itself, with nothing done, where
 *   pc is no entry of it.
 */
#define RSP_AOT_ENDED   0x80000000u
typedef uint32_t (*rsp_aot_run)(const struct rsp_host* host, uint32_t program, uint32_t pc);

#endif
