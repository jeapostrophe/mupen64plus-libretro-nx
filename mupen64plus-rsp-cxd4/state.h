/******************************************************************************\
* retro-trainer PLAN RT-150: where the interpreter's bodies keep the RSP's     *
* registers. License: CC0, as the rest of CXD4.                                *
\******************************************************************************/

#ifndef _STATE_H_
#define _STATE_H_

/*
 * The interpreter's are globals. A program compiled ahead of time (RSP_AOT: aot.h, which the emitter's
 * output includes) has the same bodies over a struct of its own, `cpu`, which every body it calls is inlined
 * into, so the compiler keeps the registers in the host's. SELF is the parameter that carries it, SELF_ the same
 * before others, and self, self_ the arguments: nothing at all in the interpreter.
 */
#ifndef RSP_AOT
#define SELF        void
#define SELF_
#define self
#define self_
#define RSP_EXTERN  extern
#define RSP_BODY
#else
struct rsp_state {
    ALIGNED i16 vr[32][16]; /* as VR: eight elements, then what an unaligned load writes past them */
    ALIGNED i16 acc[3][8];
    ALIGNED i16 ne[8], co[8], clip[8], comp[8], vce[8];
    u32 sr[32];
    s32 div_in, div_out;
    int dph;
    u32 inst, target;       /* the instruction being run, and where its jump goes */
    pu8 dmem;
};
#define SELF        struct rsp_state* const cpu
#define SELF_       SELF,
#define self        cpu
#define self_       cpu,
#define RSP_EXTERN  static INLINE
#define RSP_BODY    static INLINE

#define SR          (cpu->sr)
#define VR          (cpu->vr)
#define VACC        (cpu->acc)
#define cf_ne       (cpu->ne)
#define cf_co       (cpu->co)
#define cf_clip     (cpu->clip)
#define cf_comp     (cpu->comp)
#define cf_vce      (cpu->vce)
#define DivIn       (cpu->div_in)
#define DivOut      (cpu->div_out)
#define DPH         (cpu->dph)
#define inst_word   (cpu->inst)
#define DMEM        (cpu->dmem)

/* The interpreter only logs these */
#define message(body)   ((void)0)
#define res_S()         ((void)0)
#define res_lsw(...)    ((void)0)
#endif

#endif
