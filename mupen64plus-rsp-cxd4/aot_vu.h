/******************************************************************************\
* retro-trainer PLAN RT-150: the vector unit of a program compiled ahead of    *
* time (aot.h), in NEON. test/vu_compare.sh holds every operation to the       *
* interpreter's (vu/).                                                         *
* License: CC0, as the rest of CXD4.                                           *
\******************************************************************************/

/*
 * It keeps two things in another form than the interpreter, so that they cost what NEON has an instruction for:
 * - the accumulator's bits 47..16 are 32-bit lanes (hm), to which a product is added whole; its bits 15..0 are lo;
 * - a flag is a mask, -1 where it is set.
 * Each operation is a function of the registers it names, vt already spread as its element says (spread), and of the
 * instruction word where that says more. What nothing reads of a result, the accumulator or the flags, the compiler drops.
 */
typedef int16x8_t vec;
#define U(x)        vreinterpretq_u16_s16(x)
#define S(x)        vreinterpretq_s16_u16(x)
#define HM          (cpu->hm)
#define LO          (cpu->lo)
#define VOPERATION(op) static INLINE vec V##op(SELF_ vec vs, vec vt, u32 word)
#define NOTHING     vdupq_n_s16(0)

/* vt as bits 24..21 of the instruction word spread it: whole, by twos, by fours, or one element */
static INLINE vec spread(vec v, unsigned e)
{
    if (e < 2)
        return v;
    if (e < 4)
        return e & 1 ? vtrn2q_s16(v, v) : vtrn1q_s16(v, v);
    if (e < 8) {
        const int32x4_t pairs = vreinterpretq_s32_s16(e & 1 ? vtrn2q_s16(v, v) : vtrn1q_s16(v, v));
        return vreinterpretq_s16_s32(e & 2 ? vtrn2q_s32(pairs, pairs) : vtrn1q_s32(pairs, pairs));
    }
    switch (e) {
    case 8:  return vdupq_laneq_s16(v, 0);
    case 9:  return vdupq_laneq_s16(v, 1);
    case 10: return vdupq_laneq_s16(v, 2);
    case 11: return vdupq_laneq_s16(v, 3);
    case 12: return vdupq_laneq_s16(v, 4);
    case 13: return vdupq_laneq_s16(v, 5);
    case 14: return vdupq_laneq_s16(v, 6);
    default: return vdupq_laneq_s16(v, 7);
    }
}

/*** the multiplies: a product is two halves of four 32-bit lanes ***/

#define LOWS(p)     vuzp1q_s16(vreinterpretq_s16_s32((p).val[0]), vreinterpretq_s16_s32((p).val[1]))
#define HIGHS(p)    vuzp2q_s16(vreinterpretq_s16_s32((p).val[0]), vreinterpretq_s16_s32((p).val[1]))

static INLINE int32x4x2_t signed_product(vec a, vec b)
{
    return (int32x4x2_t){ { vmull_s16(vget_low_s16(a), vget_low_s16(b)), vmull_high_s16(a, b) } };
}
/* a is signed and b is not */
static INLINE int32x4x2_t mixed_product(vec a, vec b)
{
    return (int32x4x2_t){ {
        vmulq_s32(vmovl_s16(vget_low_s16(a)), vreinterpretq_s32_u32(vmovl_u16(vget_low_u16(U(b))))),
        vmulq_s32(vmovl_high_s16(a), vreinterpretq_s32_u32(vmovl_high_u16(U(b)))) } };
}
/* the high halves of products of which neither is signed */
static INLINE vec unsigned_highs(vec a, vec b)
{
    return S(vuzp2q_u16(vreinterpretq_u16_u32(vmull_u16(vget_low_u16(U(a)), vget_low_u16(U(b)))),
                        vreinterpretq_u16_u32(vmull_high_u16(U(a), U(b)))));
}
/* lo += x, which is not signed; its carry goes on into hm */
static INLINE void add_low(SELF_ vec x)
{
    vec carry;

    LO = vaddq_s16(LO, x);
    carry = S(vcltq_u16(U(LO), U(x)));
    HM.val[0] = vsubw_s16(HM.val[0], vget_low_s16(carry));
    HM.val[1] = vsubw_high_s16(HM.val[1], carry);
}
/* bits 31..16, held to what 16 signed bits can say of bits 47..16 */
static INLINE vec clamp_middle(SELF)
{
    return vqmovn_high_s32(vqmovn_s32(HM.val[0]), HM.val[1]);
}
/* the same as an unsigned number: a negative one is 0, and one too large is 0xFFFF */
static INLINE vec clamp_unsigned(SELF)
{
    const vec c = clamp_middle(self);

    return vorrq_s16(vbicq_s16(c, vshrq_n_s16(c, 15)), S(vcgtq_s16(c, LOWS(HM))));
}
/* bits 15..0, or 0 or 0xFFFF where bits 47..16 are no 16-bit number */
static INLINE vec clamp_low(SELF)
{
    const vec c = clamp_middle(self);

    return vbslq_s16(vceqq_s16(c, LOWS(HM)), LO, vmvnq_s16(vshrq_n_s16(c, 15)));
}
/* The interpreter's accumulator: bits 47..32, 31..16 and 15..0 */
static INLINE void accumulator_in(SELF_ i16 (*acc)[8])
{
    const vec high = vld1q_s16(acc[0]), middle = vld1q_s16(acc[1]);

    HM.val[0] = vreinterpretq_s32_s16(vzip1q_s16(middle, high));
    HM.val[1] = vreinterpretq_s32_s16(vzip2q_s16(middle, high));
    LO = vld1q_s16(acc[2]);
}
static INLINE void accumulator_out(SELF_ i16 (*acc)[8])
{
    vst1q_s16(acc[0], HIGHS(HM));
    vst1q_s16(acc[1], LOWS(HM));
    vst1q_s16(acc[2], LO);
}
#define NO_HM       (int32x4x2_t){ { vdupq_n_s32(0), vdupq_n_s32(0) } }

/* the product twice, and a half of bit 16 */
static INLINE void set_fraction(SELF_ vec vs, vec vt)
{
    const int32x4x2_t p = signed_product(vs, vt);

    HM.val[0] = vrshrq_n_s32(p.val[0], 15);
    HM.val[1] = vrshrq_n_s32(p.val[1], 15);
    LO = veorq_s16(vshlq_n_s16(LOWS(p), 1), vdupq_n_s16(-0x8000));
}
VOPERATION(MULF) { set_fraction(self_ vs, vt); return clamp_middle(self); }
VOPERATION(MULU) { set_fraction(self_ vs, vt); return clamp_unsigned(self); }
VOPERATION(MUDL) { HM = NO_HM; return LO = unsigned_highs(vs, vt); }
VOPERATION(MUDM)
{
    const int32x4x2_t p = mixed_product(vs, vt);

    HM.val[0] = vshrq_n_s32(p.val[0], 16);
    HM.val[1] = vshrq_n_s32(p.val[1], 16);
    LO = LOWS(p);
    return HIGHS(p);
}
VOPERATION(MUDN)
{
    const int32x4x2_t p = mixed_product(vt, vs);

    HM.val[0] = vshrq_n_s32(p.val[0], 16);
    HM.val[1] = vshrq_n_s32(p.val[1], 16);
    return LO = LOWS(p);
}
VOPERATION(MUDH) { HM = signed_product(vs, vt); LO = NOTHING; return clamp_middle(self); }

static INLINE void add_fraction(SELF_ vec vs, vec vt)
{
    const int32x4x2_t p = signed_product(vs, vt);

    add_low(self_ vshlq_n_s16(LOWS(p), 1));
    HM.val[0] = vsraq_n_s32(HM.val[0], p.val[0], 15);
    HM.val[1] = vsraq_n_s32(HM.val[1], p.val[1], 15);
}
static INLINE void add_mixed(SELF_ int32x4x2_t p)
{
    add_low(self_ LOWS(p));
    HM.val[0] = vsraq_n_s32(HM.val[0], p.val[0], 16);
    HM.val[1] = vsraq_n_s32(HM.val[1], p.val[1], 16);
}
VOPERATION(MACF) { add_fraction(self_ vs, vt); return clamp_middle(self); }
VOPERATION(MACU) { add_fraction(self_ vs, vt); return clamp_unsigned(self); }
VOPERATION(MADL) { add_low(self_ unsigned_highs(vs, vt)); return clamp_low(self); }
VOPERATION(MADM) { add_mixed(self_ mixed_product(vs, vt)); return clamp_middle(self); }
VOPERATION(MADN) { add_mixed(self_ mixed_product(vt, vs)); return clamp_low(self); }
VOPERATION(MADH)
{
    HM.val[0] = vmlal_s16(HM.val[0], vget_low_s16(vs), vget_low_s16(vt));
    HM.val[1] = vmlal_high_s16(HM.val[1], vs, vt);
    return clamp_middle(self);
}

/*** sums, which take the carry in or set it ***/

#define NO_VCO()    (cf_ne = cf_co = NOTHING)
VOPERATION(ADD)
{
    /* the carry goes to the smaller first, so that no clamp on the way is one too soon */
    const vec sum = vqaddq_s16(vqsubq_s16(vminq_s16(vs, vt), cf_co), vmaxq_s16(vs, vt));

    LO = vsubq_s16(vaddq_s16(vs, vt), cf_co);
    NO_VCO();
    return sum;
}
VOPERATION(SUB)
{
    const vec wrapped = vsubq_s16(vs, vt), clamped = vqsubq_s16(vs, vt);
    /* what is clamped to 0x7FFF was more by one at least, so the borrow leaves it there */
    const uint16x8_t over = vandq_u16(vcltzq_s16(wrapped), vcgtzq_s16(clamped));
    const vec borrow = vbicq_s16(cf_co, S(over));

    LO = vaddq_s16(wrapped, cf_co);
    NO_VCO();
    return vqaddq_s16(clamped, borrow);
}
VOPERATION(ABS)
{
    const vec turned = vbslq_s16(vcltzq_s16(vs), vnegq_s16(vt), vt);

    /* -(-0x8000) is 0x7FFF, and the interpreter takes the one off +(-0x8000) and 0 times it too */
    return LO = vaddq_s16(vbicq_s16(turned, S(vceqzq_s16(vs))), S(vceqq_s16(vt, vdupq_n_s16(-0x8000))));
}
VOPERATION(ADDC)
{
    LO = vaddq_s16(vs, vt);
    cf_co = S(vcltq_u16(U(LO), U(vs)));
    cf_ne = NOTHING;
    return LO;
}
VOPERATION(SUBC)
{
    LO = vsubq_s16(vs, vt);
    cf_co = S(vcltq_u16(U(vs), U(vt)));
    cf_ne = vmvnq_s16(S(vceqq_s16(vs, vt)));
    return LO;
}
/* a third of the accumulator, by the element */
VOPERATION(SAW)
{
    switch (word >> 21 & 15) {
    case 8:  return HIGHS(HM);
    case 9:  return LOWS(HM);
    case 10: return LO;
    default: return NOTHING;
    }
}

/*** comparisons, which choose between vs and vt ***/

#define CHOOSE(mask, yes, no) vbslq_s16(U(mask), yes, no)
static INLINE vec compared(SELF_ vec test, vec vs, vec vt)
{
    cf_comp = test;
    cf_clip = NOTHING;
    NO_VCO();
    return LO = CHOOSE(test, vs, vt);
}
VOPERATION(LT)
{
    const vec even = vandq_s16(S(vceqq_s16(vs, vt)), vandq_s16(cf_ne, cf_co));

    return compared(self_ vorrq_s16(S(vcltq_s16(vs, vt)), even), vs, vt);
}
VOPERATION(GE)
{
    const vec even = vbicq_s16(S(vceqq_s16(vs, vt)), vandq_s16(cf_ne, cf_co));

    return compared(self_ vorrq_s16(S(vcgtq_s16(vs, vt)), even), vs, vt);
}
/* where these two choose vs it is vt, or the reverse */
VOPERATION(EQ) { compared(self_ vbicq_s16(S(vceqq_s16(vs, vt)), cf_ne), vs, vt); return LO = vt; }
VOPERATION(NE) { compared(self_ vornq_s16(cf_ne, S(vceqq_s16(vs, vt))), vs, vt); return LO = vs; }
VOPERATION(CL)
{
    const vec sn = cf_co, eq = vmvnq_s16(cf_ne);
    const vec vc = vsubq_s16(veorq_s16(vt, sn), sn); /* -vt where sn */
    const vec none = S(vceqq_s16(vs, vc)), no_carry = S(vcgeq_u16(vaddq_u16(U(vs), U(vt)), U(vs)));
    const vec len = CHOOSE(cf_vce, vorrq_s16(none, no_carry), vandq_s16(none, no_carry));
    const vec le = CHOOSE(vandq_s16(eq, sn), len, cf_comp);
    const vec ge = CHOOSE(vbicq_s16(eq, sn), S(vcgeq_u16(U(vs), U(vc))), cf_clip);

    cf_comp = le;
    cf_clip = ge;
    cf_vce = NOTHING;
    NO_VCO();
    return LO = CHOOSE(CHOOSE(sn, le, ge), vc, vs);
}
VOPERATION(CH)
{
    const vec least = S(vceqq_s16(vt, vdupq_n_s16(-0x8000))); /* which has no negative */
    const vec sn = vshrq_n_s16(veorq_s16(vs, vt), 15);
    const vec flipped = veorq_s16(vt, sn), vc = vsubq_s16(flipped, vbicq_s16(sn, least));
    const vec vce = vandq_s16(S(vceqq_s16(vs, flipped)), sn);
    const vec eq = vorrq_s16(vbicq_s16(S(vceqq_s16(vs, vc)), least), vce);
    const vec ge = S(vcgeq_s16(vorrq_s16(sn, vs), vt));
    const vec le = CHOOSE(sn, S(vcgezq_s16(vsubq_s16(vc, vs))), S(vcltzq_s16(vt)));

    cf_comp = le;
    cf_clip = ge;
    cf_vce = vce;
    cf_ne = vmvnq_s16(eq);
    cf_co = sn;
    return LO = CHOOSE(CHOOSE(sn, le, ge), vc, vs);
}
VOPERATION(CR)
{
    const vec sn = vshrq_n_s16(veorq_s16(vs, vt), 15);
    const vec le = S(vcleq_s16(vt, vmvnq_s16(vandq_s16(vs, sn)))), ge = S(vcgeq_s16(vorrq_s16(vs, sn), vt));
    /* The interpreter's do_cr gives merge() -1 for sn, where it takes 1, so where le and ge differ it does not choose le
     * but goes past ge. It is what recorded runs were played on, so it is kept. */
    const vec times = CHOOSE(sn, vsubq_s16(le, vaddq_s16(ge, ge)), vnegq_s16(ge));

    cf_comp = le;
    cf_clip = ge;
    cf_vce = NOTHING;
    NO_VCO();
    return LO = vmlaq_s16(vs, times, vsubq_s16(veorq_s16(vt, sn), vs));
}
VOPERATION(MRG) { return LO = CHOOSE(cf_comp, vs, vt); }

/*** the logical ones ***/

VOPERATION(AND)  { return LO = vandq_s16(vs, vt); }
VOPERATION(NAND) { return LO = vmvnq_s16(vandq_s16(vs, vt)); }
VOPERATION(OR)   { return LO = vorrq_s16(vs, vt); }
VOPERATION(NOR)  { return LO = vmvnq_s16(vorrq_s16(vs, vt)); }
VOPERATION(XOR)  { return LO = veorq_s16(vs, vt); }
VOPERATION(NXOR) { return LO = vmvnq_s16(veorq_s16(vs, vt)); }

/*** the divider, whose instructions name one element of vt and one of vd ***/

#define VD          (*(vec *)VR[word >> 6 & 31])
static INLINE s16 lane(vec v, unsigned i)
{
    switch (i & 7) {
    case 0:  return vgetq_lane_s16(v, 0);
    case 1:  return vgetq_lane_s16(v, 1);
    case 2:  return vgetq_lane_s16(v, 2);
    case 3:  return vgetq_lane_s16(v, 3);
    case 4:  return vgetq_lane_s16(v, 4);
    case 5:  return vgetq_lane_s16(v, 5);
    case 6:  return vgetq_lane_s16(v, 6);
    default: return vgetq_lane_s16(v, 7);
    }
}
static INLINE vec with_lane(vec v, unsigned i, s16 x)
{
    switch (i & 7) {
    case 0:  return vsetq_lane_s16(x, v, 0);
    case 1:  return vsetq_lane_s16(x, v, 1);
    case 2:  return vsetq_lane_s16(x, v, 2);
    case 3:  return vsetq_lane_s16(x, v, 3);
    case 4:  return vsetq_lane_s16(x, v, 4);
    case 5:  return vsetq_lane_s16(x, v, 5);
    case 6:  return vsetq_lane_s16(x, v, 6);
    default: return vsetq_lane_s16(x, v, 7);
    }
}
/* 1/in or 1/sqrt(in): what do_div leaves in DivOut */
static NOINLINE s32 divided(s32 in, int sqrt, int precision)
{
    struct rsp_state s;

    s.div_in = in;
    do_div(&s, in, sqrt, precision);
    return s.div_out;
}
static INLINE vec divide(SELF_ vec vt, u32 word, int sqrt, int low)
{
    const s16 x = lane(*(vec *)VR[word >> 16 & 31], word >> 21);

    LO = vt;
    DivIn = low && DPH != SP_DIV_PRECISION_SINGLE ? DivIn | (u16)x : x;
    DivOut = divided(DivIn, sqrt, low ? DPH : SP_DIV_PRECISION_SINGLE);
    DPH = SP_DIV_PRECISION_SINGLE;
    return with_lane(VD, word >> 11, (s16)DivOut);
}
static INLINE vec divide_high(SELF_ vec vt, u32 word)
{
    LO = vt;
    DivIn = (s32)((u32)lane(*(vec *)VR[word >> 16 & 31], word >> 21) << 16);
    DPH = SP_DIV_PRECISION_DOUBLE;
    return with_lane(VD, word >> 11, (s16)(DivOut >> 16));
}
VOPERATION(RCP)  { return divide(self_ vt, word, SP_DIV_SQRT_NO, 0); }
VOPERATION(RCPL) { return divide(self_ vt, word, SP_DIV_SQRT_NO, 1); }
VOPERATION(RCPH) { return divide_high(self_ vt, word); }
VOPERATION(RSQ)  { return divide(self_ vt, word, SP_DIV_SQRT_YES, 0); }
VOPERATION(RSQL) { return divide(self_ vt, word, SP_DIV_SQRT_YES, 1); }
VOPERATION(RSQH) { return divide_high(self_ vt, word); }
VOPERATION(MOV)  { LO = vt; return with_lane(VD, word >> 11, lane(vt, word >> 21)); }
VOPERATION(NOP)  { return VD; }

#define VOP(op, word) do { \
        const u32 word_ = (word); \
        vec* const v_ = (vec *)VR[word_ >> 6 & 31]; \
        *v_ = op(self_ *(vec *)VR[word_ >> 11 & 31], spread(*(vec *)VR[word_ >> 16 & 31], word_ >> 21 & 15), word_); \
    } while (0)

/*** the flags as a scalar register has them, a bit each ***/

static INLINE u32 bits(vec flags)
{
    static const u16 bit[8] = { 1, 2, 4, 8, 16, 32, 64, 128 };

    return vaddvq_u16(vandq_u16(U(flags), vld1q_u16(bit)));
}
static INLINE vec flags(u32 bits)
{
    static const u16 bit[8] = { 1, 2, 4, 8, 16, 32, 64, 128 };

    return S(vtstq_u16(vdupq_n_u16((u16)bits), vld1q_u16(bit)));
}
static INLINE void AOT_CFC2(SELF_ unsigned rt, unsigned rd)
{
    const u32 of = (rd & 3) == 0 ? bits(cf_ne) << 8 | bits(cf_co) : (rd & 3) == 1 ? bits(cf_clip) << 8 | bits(cf_comp) : bits(cf_vce);

    SR[rt] = (u32)(s32)(s16)of;
    SR[zero] = 0;
}
static INLINE void AOT_CTC2(SELF_ unsigned rt, unsigned rd)
{
    const u32 from = SR[rt];

    switch (rd & 3) {
    case 0:  cf_co = flags(from); cf_ne = flags(from >> 8); break;
    case 1:  cf_comp = flags(from); cf_clip = flags(from >> 8); break;
    default: cf_vce = flags(from); break;
    }
}
