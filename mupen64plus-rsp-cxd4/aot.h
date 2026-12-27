/******************************************************************************\
* retro-trainer PLAN RT-150: what an RSP program compiled ahead of time is     *
* made of. The emitter's output (retro-trainer's cores/aot/mupen64plus_next/   *
* rsp.py) includes this and is one C function a program: each instruction is   *
* the interpreter's own body, with a constant instruction word, over a struct  *
* the compiler keeps in registers (state.h).                                   *
* License: CC0, as the rest of CXD4.                                           *
\******************************************************************************/

#define RSP_AOT
#include "sse2neon/SSE2NEON.h"
#define ARCH_MIN_SSE2
#include "vu/add.c"
#include "vu/divide.c"
#include "vu/logical.c"
#include "vu/multiply.c"
#include "vu/select.c"
#include "vu/vu.c"
#include "su.c"
#include "host.h"

/*
 * Loads and stores. The bodies move a vector register in pieces, by bytes where the address is odd, and one byte store
 * is enough to keep a register in memory for good. So the common shapes are written here over whole vectors, and the
 * rest go to the body, out of line, over a state of their own that holds the one register: <op>_any. test/vu_compare.sh
 * holds each to the interpreter's at every address and element.
 */
#define ANY_LOAD(op) \
    static NOINLINE v16 op##_any(pu8 dmem, v16 old, unsigned element, u32 addr) { \
        struct rsp_state s; \
        s.dmem = dmem; \
        s.sr[1] = addr; \
        *(v16 *)s.vr[0] = old; \
        op(&s, 0, element, 0, 1); \
        return *(v16 *)s.vr[0]; \
    }
#define ANY_STORE(op) \
    static NOINLINE void op##_any(pu8 dmem, v16 vt, unsigned element, u32 addr) { \
        struct rsp_state s; \
        s.dmem = dmem; \
        s.sr[1] = addr; \
        *(v16 *)s.vr[0] = vt; \
        op(&s, 0, element, 0, 1); \
    }
ANY_LOAD(LBV) ANY_LOAD(LLV) ANY_LOAD(LDV) ANY_LOAD(LQV) ANY_LOAD(LRV) ANY_LOAD(LPV) ANY_LOAD(LUV) ANY_LOAD(LHV)
ANY_STORE(SBV) ANY_STORE(SSV) ANY_STORE(SDV) ANY_STORE(SQV) ANY_STORE(SRV) ANY_STORE(SPV) ANY_STORE(SUV)
ANY_STORE(SHV) ANY_STORE(SFV)

/* DMEM is words in the host's order, and a vector register is halfwords in the RSP's: a pair of halfwords is swapped */
#define PAIRS_Q(x)  vrev32q_s16(x)
#define PAIRS_D(x)  vrev32_s16(x)
#define VT          (*(int16x8_t *)VR[vt])
#define ADDR(scale) const u32 addr = (SR[base] + (scale)*offset) & 0x00000FFF
#define AOT_LS(op)  static INLINE void AOT_##op(SELF_ unsigned vt, unsigned e, signed offset, unsigned base)
#define VIA_ANY_LOAD(op, scale)  AOT_LS(op) { ADDR(scale); *(v16 *)VR[vt] = op##_any(DMEM, *(v16 *)VR[vt], e, addr); }
#define VIA_ANY_STORE(op, scale) AOT_LS(op) { ADDR(scale); op##_any(DMEM, *(v16 *)VR[vt], e, addr); }
#define VIA_BODY(op) AOT_LS(op) { op(self_ vt, e, offset, base); }

AOT_LS(LDV)
{
    ADDR(8);

    if (e == 0 || e == 8) {
        /* eight bytes from any address, wrapping at DMEM's end, first byte highest */
        const u64 hi = *(const u64 *)(DMEM + (addr & 0xFF8)), lo = *(const u64 *)(DMEM + ((addr + 8) & 0xFF8));
        const u64 a = hi << 32 | hi >> 32, b = lo << 32 | lo >> 32;
        const unsigned sh = 8 * (addr & 7);
        const int16x4_t d = vrev64_s16(vcreate_s16(a << sh | (b >> 1) >> (63 - sh)));
        VT = e == 0 ? vcombine_s16(d, vget_high_s16(VT)) : vcombine_s16(vget_low_s16(VT), d);
    } else
        VT = (int16x8_t)LDV_any(DMEM, (v16)VT, e, addr);
}
AOT_LS(SDV)
{
    ADDR(8);

    if ((e == 0 || e == 8) && (addr & 7) == 0)
        vst1_s16((pi16)(DMEM + addr), PAIRS_D(e == 0 ? vget_low_s16(VT) : vget_high_s16(VT)));
    else
        SDV_any(DMEM, (v16)VT, e, addr);
}
/* The bytes of the aligned line at `line` from `by` on, moved down to the register's start (or up, where it is negative);
 * where they run out the register keeps its own */
static INLINE int16x8_t shifted(int16x8_t old, pu8 line, int by)
{
    static const u8 places[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15 };
    const int8x16_t bytes = vreinterpretq_s8_s16(PAIRS_Q(vld1q_s16((pi16)line)));

    return vreinterpretq_s16_s8(vqtbx1q_s8(vreinterpretq_s8_s16(old), bytes, vaddq_u8(vld1q_u8(places), vdupq_n_u8((u8)by))));
}
AOT_LS(LQV)
{
    ADDR(16);

    if (e == 0 && (addr & 1) == 0)
        VT = shifted(VT, DMEM + (addr & 0xFF0), addr & 15);
    else
        VT = (int16x8_t)LQV_any(DMEM, (v16)VT, e, addr);
}
AOT_LS(LRV)
{
    ADDR(16);

    if (e == 0 && (addr & 1) == 0)
        VT = shifted(VT, DMEM + (addr & 0xFF0), (int)(addr & 15) - 16);
    else
        VT = (int16x8_t)LRV_any(DMEM, (v16)VT, e, addr);
}
AOT_LS(SQV)
{
    ADDR(16);

    if (e == 0 && (addr & 15) == 0)
        vst1q_s16((pi16)(DMEM + addr), PAIRS_Q(VT));
    else
        SQV_any(DMEM, (v16)VT, e, addr);
}
AOT_LS(LLV)
{
    ADDR(4);

    if ((addr & 1) == 0)
        LLV(self_ vt, e, offset, base);
    else
        VT = (int16x8_t)LLV_any(DMEM, (v16)VT, e, addr);
}
AOT_LS(SSV)
{
    ADDR(2);

    if ((e & 1) == 0 && (addr & 1) == 0)
        *(pi16)(DMEM + HES(addr)) = VR[vt][e / 2];
    else
        SSV_any(DMEM, (v16)VT, e, addr);
}
VIA_ANY_LOAD(LBV, 1) VIA_ANY_LOAD(LPV, 8) VIA_ANY_LOAD(LUV, 8) VIA_ANY_LOAD(LHV, 16)
VIA_ANY_STORE(SBV, 1) VIA_ANY_STORE(SRV, 16) VIA_ANY_STORE(SPV, 8) VIA_ANY_STORE(SUV, 8) VIA_ANY_STORE(SHV, 16)
VIA_ANY_STORE(SFV, 16)
VIA_BODY(LSV) VIA_BODY(SLV) VIA_BODY(LTV) VIA_BODY(STV) VIA_BODY(LFV) VIA_BODY(SWV)

static NOINLINE u32 LW_any(pu8 dmem, u32 addr)
{
    struct rsp_state s;

    s.dmem = dmem;
    s.sr[1] = addr;
    LW(&s, 1 << 21 | 2 << 16);
    return s.sr[2];
}
static INLINE void AOT_LW(SELF_ u32 inst)
{
    const unsigned int rt = (inst >> 16) % (1 << 5);
    const u32 addr = SR[(inst >> 21) % (1 << 5)] + (s16)(inst & 0x0000FFFFul);

    SR[rt] = addr & 3 ? LW_any(DMEM, addr) : *(const u32 *)(DMEM + (addr & 0xFFC));
    SR[zero] = 0x00000000;
}
static INLINE void AOT_SW(SELF_ u32 inst)
{
    const u32 addr = SR[(inst >> 21) % (1 << 5)] + (s16)(inst & 0x0000FFFFul);

    if (addr & 3)
        SW(self_ inst);
    else
        *(u32 *)(DMEM + (addr & 0xFFC)) = SR[(inst >> 16) % (1 << 5)];
}

/* The moves between the units take a halfword at an even element, or two bytes that may be of two of them */
static NOINLINE u32 MFC2_any(v16 vs, unsigned int e)
{
    struct rsp_state s;

    *(v16 *)s.vr[0] = vs;
    MFC2(&s, 1, 0, e);
    return s.sr[1];
}
static NOINLINE v16 MTC2_any(v16 old, u32 word, unsigned int e)
{
    struct rsp_state s;

    s.sr[1] = word;
    *(v16 *)s.vr[0] = old;
    MTC2(&s, 1, 0, e);
    return *(v16 *)s.vr[0];
}
static INLINE void AOT_MFC2(SELF_ unsigned int rt, unsigned int vs, unsigned int e)
{
    SR[rt] = e & 1 ? MFC2_any(*(v16 *)VR[vs], e) : (u32)(s32)VR[vs][e / 2];
    SR[zero] = 0x00000000;
}
static INLINE void AOT_MTC2(SELF_ unsigned int rt, unsigned int vd, unsigned int e)
{
    if (e & 1)
        *(v16 *)VR[vd] = MTC2_any(*(v16 *)VR[vd], SR[rt], e);
    else
        VR[vd][e / 2] = (s16)SR[rt];
}

/* A vector operation, by its name: what COP2 does with its table */
#define VOP(op, word) do { \
        const unsigned op_ = ((word) >> 21) & 31, vt_ = ((word) >> 16) & 31, vs_ = ((word) >> 11) & 31, vd_ = ((word) >> 6) & 31; \
        inst_word = (word); \
        *(v16 *)VR[vd_] = op(self_ *(v16 *)VR[vs_], element(self_ op_, vt_)); \
    } while (0)

static INLINE void state_in(SELF_ const struct rsp_host* h)
{
    int i;

    for (i = 0; i < 32; i++) {
        SR[i] = h->sr[i];
        *(v16 *)VR[i] = *(v16 *)h->vr[i];
    }
    for (i = 0; i < 3; i++)
        *(v16 *)VACC[i] = *(v16 *)h->acc[i];
    *(v16 *)cf_ne = *(v16 *)h->ne;
    *(v16 *)cf_co = *(v16 *)h->co;
    *(v16 *)cf_clip = *(v16 *)h->clip;
    *(v16 *)cf_comp = *(v16 *)h->comp;
    *(v16 *)cf_vce = *(v16 *)h->vce;
    DivIn = *h->div_in;
    DivOut = *h->div_out;
    DPH = *h->dph;
    DMEM = h->dmem;
}
static INLINE void state_out(SELF_ const struct rsp_host* h)
{
    int i;

    for (i = 0; i < 32; i++) {
        h->sr[i] = SR[i];
        *(v16 *)h->vr[i] = *(v16 *)VR[i];
    }
    for (i = 0; i < 3; i++)
        *(v16 *)h->acc[i] = *(v16 *)VACC[i];
    *(v16 *)h->ne = *(v16 *)cf_ne;
    *(v16 *)h->co = *(v16 *)cf_co;
    *(v16 *)h->clip = *(v16 *)cf_clip;
    *(v16 *)h->comp = *(v16 *)cf_comp;
    *(v16 *)h->vce = *(v16 *)cf_vce;
    *h->div_in = DivIn;
    *h->div_out = DivOut;
    *h->dph = DPH;
}
