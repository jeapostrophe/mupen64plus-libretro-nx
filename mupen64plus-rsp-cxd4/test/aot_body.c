/* body.c for a program compiled ahead of time: the same step over aot.h's state and its own loads and stores */
#include <string.h>
#include "../aot.h"
#include "state.h"

#define OP(n, f) case n: VOP(f, inst); break;
#define LS(n, l, s) case n: \
        if (inst >> 26 == 062) AOT_##l(self_ vt, e, offset, base); else AOT_##s(self_ vt, e, offset, base); \
        break;
static void vop(SELF_ u32 inst)
{
    switch (inst & 63) {
    OP(0, VMULF) OP(1, VMULU) OP(4, VMUDL) OP(5, VMUDM) OP(6, VMUDN) OP(7, VMUDH) OP(8, VMACF) OP(9, VMACU)
    OP(12, VMADL) OP(13, VMADM) OP(14, VMADN) OP(15, VMADH) OP(16, VADD) OP(17, VSUB) OP(19, VABS) OP(20, VADDC)
    OP(21, VSUBC) OP(29, VSAW) OP(32, VLT) OP(33, VEQ) OP(34, VNE) OP(35, VGE) OP(36, VCL) OP(37, VCH) OP(38, VCR)
    OP(39, VMRG) OP(40, VAND) OP(41, VNAND) OP(42, VOR) OP(43, VNOR) OP(44, VXOR) OP(45, VNXOR) OP(48, VRCP)
    OP(49, VRCPL) OP(50, VRCPH) OP(51, VMOV) OP(52, VRSQ) OP(53, VRSQL) OP(54, VRSQH) OP(55, VNOP)
    }
}

__attribute__((visibility("default"))) void step(struct state* s, uint32_t inst)
{
    struct rsp_state cpu_;
    SELF = &cpu_;
    const unsigned vt = (inst >> 16) & 31, e = (inst >> 7) & 15, base = (inst >> 21) & 31, rd = (inst >> 11) & 31;
    const int offset = (int)(inst << 25) >> 25;
    int i;

    memset(cpu, 0xA5, sizeof(*cpu)); /* what lies past a vector register is nobody's to read */
    memcpy(SR, s->sr, sizeof(SR));
    for (i = 0; i < 32; i++)
        memcpy(VR[i], s->vr[i], 16);
    HM.val[0] = vreinterpretq_s32_s16(vzip1q_s16(vld1q_s16(s->acc[1]), vld1q_s16(s->acc[0])));
    HM.val[1] = vreinterpretq_s32_s16(vzip2q_s16(vld1q_s16(s->acc[1]), vld1q_s16(s->acc[0])));
    LO = vld1q_s16(s->acc[2]);
    cf_co = flags(s->vco); cf_ne = flags(s->vco >> 8); cf_comp = flags(s->vcc); cf_clip = flags(s->vcc >> 8); cf_vce = flags(s->vce);
    DivIn = s->div_in; DivOut = s->div_out; DPH = s->dph;
    DMEM = s->dmem;

    switch (inst >> 26) {
    case 022:
        if (inst >> 25 & 1) vop(self_ inst);
        else switch (inst >> 21 & 31) {
        case 0: AOT_MFC2(self_ vt, rd, e); break;
        case 2: AOT_CFC2(self_ vt, rd); break;
        case 4: AOT_MTC2(self_ vt, rd, e); break;
        case 6: AOT_CTC2(self_ vt, rd); break;
        }
        break;
    case 062:
    case 072:
        switch (rd) {
        LS(0, LBV, SBV) LS(1, LSV, SSV) LS(2, LLV, SLV) LS(3, LDV, SDV) LS(4, LQV, SQV) LS(5, LRV, SRV)
        LS(6, LPV, SPV) LS(7, LUV, SUV) LS(8, LHV, SHV) LS(9, LFV, SFV) LS(11, LTV, STV)
        }
        break;
    case 041: AOT_LH(self_ inst); break;
    case 045: AOT_LHU(self_ inst); break;
    case 051: AOT_SH(self_ inst); break;
    case 043: AOT_LW(self_ inst); break;
    case 053: AOT_SW(self_ inst); break;
    }

    memcpy(s->sr, SR, sizeof(SR));
    for (i = 0; i < 32; i++)
        memcpy(s->vr[i], VR[i], 16);
    vst1q_s16(s->acc[0], HIGHS(HM)); vst1q_s16(s->acc[1], LOWS(HM)); vst1q_s16(s->acc[2], LO);
    s->vco = bits(cf_ne) << 8 | bits(cf_co); s->vcc = bits(cf_clip) << 8 | bits(cf_comp); s->vce = bits(cf_vce);
    s->div_in = DivIn; s->div_out = DivOut; s->dph = DPH;
}
