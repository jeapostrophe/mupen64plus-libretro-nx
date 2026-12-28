/* CXD4 as one library that runs one instruction over a given state, for vu_compare.c: built once with the plain C
 * vector unit and once with the NEON one (retro-trainer PLAN RT-150) */
#include "../rsp.c"
#include "state.h"

pu8 DMEM, IMEM;
uint64_t rsp_dma_begins(void) { return 0; }
void rsp_dma_ends(uint64_t began) { (void)began; }
void DebugMessage(int level, const char* message, ...) { (void)level; (void)message; }

__attribute__((visibility("default"))) void step(struct state* s, uint32_t inst)
{
    int i;

    DMEM = s->dmem;
    memcpy(SR, s->sr, sizeof(SR));
    memset(VR, 0, sizeof(VR));
    for (i = 0; i < 32; i++)
        memcpy(VR[i], s->vr[i], 16);
    memcpy(VACC, s->acc, sizeof(VACC));
    set_VCO(s->vco);
    set_VCC(s->vcc);
    rwW_VCE(s->vce);
    DivIn = s->div_in; DivOut = s->div_out; DPH = s->dph;

    inst_word = inst;
    switch (inst >> 26) {
    case 022: COP2(inst); break;
    case 062: MWC2_load(inst); break;
    case 072: MWC2_store(inst); break;
    case 041: LH(inst); break;
    case 045: LHU(inst); break;
    case 051: SH(inst); break;
    case 043: LW(inst); break;
    case 053: SW(inst); break;
    }

    memcpy(s->sr, SR, sizeof(SR));
    for (i = 0; i < 32; i++)
        memcpy(s->vr[i], VR[i], 16);
    memcpy(s->acc, VACC, sizeof(VACC));
    s->vco = get_VCO(); s->vcc = get_VCC(); s->vce = get_VCE();
    s->div_in = DivIn; s->div_out = DivOut; s->dph = DPH;
}
