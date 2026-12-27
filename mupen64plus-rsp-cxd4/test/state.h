#include <stdint.h>
/* What a vector instruction reads and writes. No padding: two states are compared by memcmp. */
struct state {
    uint32_t sr[32];
    int16_t vr[32][8], acc[3][8];
    uint32_t vco, vcc, vce;
    int32_t div_in, div_out, dph;
    uint8_t dmem[4096 + 16]; /* and what an unaligned access at its end reaches, which is IMEM in the core */
};
