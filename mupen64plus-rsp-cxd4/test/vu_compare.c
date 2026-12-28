/* vu_compare A.dylib B.dylib [TRIALS]: every vector instruction, its moves, loads and stores, and LW and SW, TRIALS times over random
 * and edge values, and the vector loads and stores at every address and element, in two builds of body.c, compared in all they can write. Exit 1 where any differs. */
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "state.h"

typedef void (*step_fn)(struct state*, uint32_t);

static uint64_t seed = 88172645463325252ull;
static uint32_t rnd(void)
{
    seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17;
    return (uint32_t)(seed >> 16);
}
static int16_t lane(void)
{
    static const uint16_t edge[] = { 0, 1, 2, 0xffff, 0xfffe, 0x7fff, 0x7ffe, 0x8000, 0x8001, 0x4000, 0xc000, 0x00ff, 0xff00 };
    return (int16_t)(rnd() % 3 ? rnd() : edge[rnd() % (sizeof(edge) / sizeof(*edge))]);
}
static void fill(struct state* s)
{
    int i, j;
    for (i = 0; i < 32; i++) {
        s->sr[i] = i ? rnd() : 0;
        for (j = 0; j < 8; j++) s->vr[i][j] = lane();
    }
    for (i = 0; i < 3; i++) for (j = 0; j < 8; j++) s->acc[i][j] = lane();
    /* half the time the accumulator holds a sign-extended product, as programs leave it */
    if (rnd() % 2) for (j = 0; j < 8; j++) s->acc[0][j] = s->acc[1][j] >> 15;
    s->vco = rnd() & 0xffff; s->vcc = rnd() & 0xffff; s->vce = rnd() & 0xff;
    s->div_in = (int32_t)rnd(); s->div_out = (int32_t)rnd(); s->dph = -(int32_t)(rnd() & 1); /* SP_DIV_PRECISION_SINGLE or DOUBLE */
}
static step_fn load(const char* path)
{
    void* h = dlopen(path, RTLD_NOW | RTLD_LOCAL);
    step_fn f = h ? (step_fn)dlsym(h, "step") : NULL;
    if (!f) { fprintf(stderr, "%s\n", dlerror()); exit(2); }
    return f;
}

static const char* const names[64] = {
    "VMULF","VMULU","","","VMUDL","VMUDM","VMUDN","VMUDH","VMACF","VMACU","","","VMADL","VMADM","VMADN","VMADH",
    "VADD","VSUB","","VABS","VADDC","VSUBC","","","","","","","","VSAW","","",
    "VLT","VEQ","VNE","VGE","VCL","VCH","VCR","VMRG","VAND","VNAND","VOR","VNOR","VXOR","VNXOR","","",
    "VRCP","VRCPL","VRCPH","VMOV","VRSQ","VRSQL","VRSQH","VNOP" };

int main(int argc, char** argv)
{
    static struct state in, a, b;
    step_fn fa, fb;
    long trials, t, total = 0;
    int kind, bad = 0;

    if (argc < 3) return 2;
    fa = load(argv[1]); fb = load(argv[2]);
    trials = argc > 3 ? atol(argv[3]) : 1000000;
    for (t = 0; t < (long)sizeof(in.dmem); t++) in.dmem[t] = (uint8_t)rnd();
    /* 0 to 63 the vector operations, then the four moves, then twelve vector loads, twelve stores, and five of the scalar ones */
    for (kind = 0; kind < 64 + 4 + 24 + 5; kind++) {
        char name[16];
        long differ = 0;
        if (kind < 64) {
            if (!names[kind] || !*names[kind]) continue; /* reserved */
            snprintf(name, sizeof(name), "%s", names[kind]);
        } else if (kind < 68)
            snprintf(name, sizeof(name), "%s", (const char*[]){ "MFC2", "CFC2", "MTC2", "CTC2" }[kind - 64]);
        else if (kind >= 92)
            snprintf(name, sizeof(name), "%s", (const char*[]){ "LW", "SW", "LH", "LHU", "SH" }[kind - 92]);
        else
            snprintf(name, sizeof(name), "%cWC2 %d", kind < 80 ? 'L' : 'S', (kind - 68) % 12);
        for (t = 0; t < trials; t++) {
            uint32_t inst = rnd();
            if (kind < 64) inst = 022u << 26 | 1u << 25 | (inst & 0x01ffffc0) | kind;
            else if (kind < 68) inst = 022u << 26 | (kind - 64) * 2u << 21 | (inst & 0x001fffff);
            else if (kind >= 92) inst = (uint32_t)"\043\053\041\045\051"[kind - 92] << 26 | (inst & 0x03ffffff);
            else inst = (kind < 80 ? 062u : 072u) << 26 | (inst & 0x03ff07ff) | (kind - 68) % 12 << 11;
            fill(&in);
            if (kind >= 68 && kind < 92 && t < 0x10000) { /* first, every element at every address of DMEM */
                inst = (inst & ~0x03E007FFu) | 1u << 21 | (uint32_t)(t >> 12) << 7;
                in.sr[1] = (uint32_t)(t & 0xFFF);
            }
            a = in; b = in;
            fa(&a, inst); fb(&b, inst);
            if (memcmp(&a, &b, sizeof(a)) && !differ++) {
                size_t i = 0;
                while (((uint8_t*)&a)[i] == ((uint8_t*)&b)[i]) i++;
                printf("%s: %08x at trial %ld: byte %zu of the state (vr at %zu, acc at %zu, flags at %zu, dmem at %zu)\n", name,
                       inst, t, i, (size_t)((char*)a.vr - (char*)&a), (size_t)((char*)a.acc - (char*)&a),
                       (size_t)((char*)&a.vco - (char*)&a), (size_t)((char*)a.dmem - (char*)&a));
            }
        }
        total += trials;
        if (differ) { printf("RED %s: %ld of %ld differ\n", name, differ, trials); bad++; }
    }
    printf("%ld trials, %d instructions differ\n", total, bad);
    return bad != 0;
}
