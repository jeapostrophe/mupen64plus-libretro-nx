/******************************************************************************\
* retro-trainer PLAN RT-150: what an RSP program compiled ahead of time is     *
* made of. The emitter's output (retro-trainer's cores/aot/mupen64plus_next/   *
* rsp.py) includes this and is one C function a program: each instruction is   *
* the interpreter's own body, with a constant instruction word, over a struct  *
* the compiler keeps in registers (state.h).                                   *
* License: CC0, as the rest of CXD4.                                           *
\******************************************************************************/

#define RSP_AOT
#include <arm_neon.h>
#include "my_types.h"
/* The interpreter's vector unit is left out, but for its divider and its loads and stores */
#define _VU_H_
#define _SELECT_H_
#define _DIVIDE_H_
#define N 8
typedef int16x8_t v16;
#include "su.c"
#include "vu/divide.c"
#include "aot_vu.h"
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
ANY_LOAD(LSV) ANY_LOAD(LLV) ANY_LOAD(LDV) ANY_LOAD(LQV) ANY_LOAD(LRV) ANY_LOAD(LPV) ANY_LOAD(LUV) ANY_LOAD(LHV)
ANY_STORE(SSV) ANY_STORE(SLV) ANY_STORE(SDV) ANY_STORE(SQV) ANY_STORE(SRV) ANY_STORE(SPV) ANY_STORE(SUV)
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

    if ((e & 3) == 0 && (addr & 3) == 0) {
        const u32 pair = *(pu32)(DMEM + addr);
        ((pi32)VR[vt])[e / 4] = (s32)(pair << 16 | pair >> 16);
    } else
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
/* A byte to each element, or from each: its high eight bits (P), or the eight under the highest (U) */
#define BYTES(op, shift) \
    AOT_LS(L##op) { \
        ADDR(8); \
        if (e == 0 && (addr & 7) == 0) \
            VT = vreinterpretq_s16_u16(vshll_n_u8(vrev32_u8(vld1_u8(DMEM + addr)), shift)); \
        else \
            VT = L##op##_any(DMEM, VT, e, addr); \
    } \
    AOT_LS(S##op) { \
        ADDR(8); \
        if (e == 0 && (addr & 7) == 0) \
            vst1_u8(DMEM + addr, vrev32_u8(vshrn_n_u16(vreinterpretq_u16_s16(VT), shift))); \
        else \
            S##op##_any(DMEM, VT, e, addr); \
    }
BYTES(PV, 8) BYTES(UV, 7)
/* Two bytes, or one, of an element */
AOT_LS(LBV)
{
    ADDR(1);
    const u16 old = (u16)VR[vt][e / 2], byte = DMEM[BES(addr)];

    VR[vt][e / 2] = (s16)(e & 1 ? (old & 0xFF00) | byte : (old & 0x00FF) | byte << 8);
}
AOT_LS(SBV)
{
    ADDR(1);

    DMEM[BES(addr)] = (u8)((u16)VR[vt][e / 2] >> (e & 1 ? 0 : 8));
}
AOT_LS(LSV)
{
    ADDR(2);

    if ((e & 1) == 0 && (addr & 1) == 0)
        VR[vt][e / 2] = *(pi16)(DMEM + HES(addr));
    else
        VT = LSV_any(DMEM, VT, e, addr);
}
AOT_LS(SLV)
{
    ADDR(4);

    if ((e & 3) == 0 && (addr & 3) == 0) {
        const u32 pair = (u32)((pi32)VR[vt])[e / 4];
        *(pu32)(DMEM + addr) = pair << 16 | pair >> 16;
    } else
        SLV_any(DMEM, VT, e, addr);
}
VIA_ANY_LOAD(LHV, 16)
VIA_ANY_STORE(SRV, 16) VIA_ANY_STORE(SHV, 16) VIA_ANY_STORE(SFV, 16)
VIA_BODY(LTV) VIA_BODY(STV) VIA_BODY(LFV) VIA_BODY(SWV)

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

/* A halfword, where its address is even */
#define HALF(op, type) \
    static NOINLINE u32 op##_any(pu8 dmem, u32 addr) { \
        struct rsp_state s; \
        s.dmem = dmem; \
        s.sr[1] = addr; \
        op(&s, 1 << 21 | 2 << 16); \
        return s.sr[2]; \
    } \
    static INLINE void AOT_##op(SELF_ u32 inst) { \
        const unsigned int rt = (inst >> 16) % (1 << 5); \
        const u32 addr = SR[(inst >> 21) % (1 << 5)] + (s16)(inst & 0x0000FFFFul); \
        SR[rt] = addr & 1 ? op##_any(DMEM, addr) : (u32)*(const type *)(DMEM + (HES(addr) & 0xFFE)); \
        SR[zero] = 0x00000000; \
    }
HALF(LH, s16) HALF(LHU, u16)
static INLINE void AOT_SH(SELF_ u32 inst)
{
    const u32 addr = SR[(inst >> 21) % (1 << 5)] + (s16)(inst & 0x0000FFFFul);

    if (addr & 1)
        SH(self_ inst);
    else
        *(u16 *)(DMEM + (HES(addr) & 0xFFE)) = (u16)SR[(inst >> 16) % (1 << 5)];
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

/* CP0: only a write, or a read that counts, can halt the task */
static INLINE void AOT_MFC0(SELF_ const struct rsp_host* h, unsigned rt, unsigned rd)
{
    if (rd == 7) {
        h->mfc0(rt, rd);
        SR[rt] = h->sr[rt];
        return;
    }
    SR[rt] = *h->cp0[rd];
    SR[zero] = 0;
    if (rd == 4 && ++h->reads[rt] >= *h->most_reads)
        *h->cp0[4] |= SP_STATUS_HALT;
}
static INLINE void AOT_MTC0(SELF_ const struct rsp_host* h, unsigned rt, unsigned rd)
{
    if (rd < 2)
        *h->cp0[rd] = SR[rt] & 0xFFFFFFF8;
    else {
        h->sr[rt] = SR[rt];
        h->mtc0[rd](rt);
    }
}

static INLINE void state_in(SELF_ const struct rsp_host* h)
{
    int i;

    for (i = 0; i < 32; i++) {
        SR[i] = h->sr[i];
        *(v16 *)VR[i] = *(v16 *)h->vr[i];
    }
    /* as the interpreter has them: the accumulator's bits 47..32, 31..16 and 15..0, and a flag is 1 */
    HM.val[0] = vreinterpretq_s32_s16(vzip1q_s16(vld1q_s16(h->acc[1]), vld1q_s16(h->acc[0])));
    HM.val[1] = vreinterpretq_s32_s16(vzip2q_s16(vld1q_s16(h->acc[1]), vld1q_s16(h->acc[0])));
    LO = vld1q_s16(h->acc[2]);
    cf_ne = vnegq_s16(vld1q_s16(h->ne));
    cf_co = vnegq_s16(vld1q_s16(h->co));
    cf_clip = vnegq_s16(vld1q_s16(h->clip));
    cf_comp = vnegq_s16(vld1q_s16(h->comp));
    cf_vce = vnegq_s16(vld1q_s16(h->vce));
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
    vst1q_s16(h->acc[0], HIGHS(HM));
    vst1q_s16(h->acc[1], LOWS(HM));
    vst1q_s16(h->acc[2], LO);
    vst1q_s16(h->ne, vnegq_s16(cf_ne));
    vst1q_s16(h->co, vnegq_s16(cf_co));
    vst1q_s16(h->clip, vnegq_s16(cf_clip));
    vst1q_s16(h->comp, vnegq_s16(cf_comp));
    vst1q_s16(h->vce, vnegq_s16(cf_vce));
    *h->div_in = DivIn;
    *h->div_out = DivOut;
    *h->dph = DPH;
}
