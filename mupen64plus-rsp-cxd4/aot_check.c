/******************************************************************************\
* retro-trainer PLAN RT-150: M64P_RSP=check, in the RT_TRACE build alone. Each *
* audio task is run by the interpreter and then, from the same start, by the   *
* image's programs, and all either can leave is compared.                      *
* License: CC0, as the rest of CXD4.                                           *
\******************************************************************************/

/*
 * M64P_RSP_TRIALS=<n> runs each task n times more with words of its command list or of the program's data changed at
 * random, both ways again, to reach what no recorded play does; one the interpreter can't end within a budget is
 * dropped. RDRAM is copied whole, so nothing else may be writing it: run with M64P_RDP_SERIAL.
 */
enum { RAM = 0x800000, BUDGET = 4000000 };
struct snapshot {
    unsigned char sp[0x2000];
    u32 cr[16], mi, sr[32];
    i16 vr[32][8], acc[3][8], ne[8], co[8], clip[8], comp[8], vce[8];
    s32 div_in, div_out;
    int dph, timeout;
    short reads[32];
    unsigned char ram[RAM];
};
static struct {
    int on, trials;
    struct snapshot *start, *interpreted, *compiled;
    uint64_t seed, tasks, altered, dropped, differ;
    int budget;                 /* what counted runs have left */
    uint64_t ran[0x400];        /* by word of IMEM, while the first program is there */
} check;

static void take(struct snapshot* s)
{
    int i;

    memcpy(s->sp, DMEM, sizeof(s->sp));
    for (i = 0; i < 16; i++)
        s->cr[i] = *CR[i];
    s->mi = GET_RCP_REG(MI_INTR_REG);
    memcpy(s->sr, SR, sizeof(SR));
    for (i = 0; i < 32; i++)
        memcpy(s->vr[i], VR[i], sizeof(s->vr[i]));
    memcpy(s->acc, VACC, sizeof(VACC));
    memcpy(s->ne, cf_ne, 16); memcpy(s->co, cf_co, 16); memcpy(s->clip, cf_clip, 16);
    memcpy(s->comp, cf_comp, 16); memcpy(s->vce, cf_vce, 16);
    s->div_in = DivIn; s->div_out = DivOut; s->dph = DPH; s->timeout = MF_SP_STATUS_TIMEOUT;
    memcpy(s->reads, MFC0_count, sizeof(MFC0_count));
    memcpy(s->ram, DRAM, RAM);
}

static void put_back(const struct snapshot* s)
{
    int i;

    memcpy(DMEM, s->sp, sizeof(s->sp));
    for (i = 0; i < 16; i++)
        *CR[i] = s->cr[i];
    GET_RCP_REG(MI_INTR_REG) = s->mi;
    memcpy(SR, s->sr, sizeof(SR));
    for (i = 0; i < 32; i++)
        memcpy(VR[i], s->vr[i], sizeof(s->vr[i]));
    memcpy(VACC, s->acc, sizeof(VACC));
    memcpy(cf_ne, s->ne, 16); memcpy(cf_co, s->co, 16); memcpy(cf_clip, s->clip, 16);
    memcpy(cf_comp, s->comp, 16); memcpy(cf_vce, s->vce, 16);
    DivIn = s->div_in; DivOut = s->div_out; DPH = s->dph; MF_SP_STATUS_TIMEOUT = s->timeout;
    memcpy(MFC0_count, s->reads, sizeof(MFC0_count));
    memcpy(DRAM, s->ram, RAM);
}

static uint32_t check_random(void)
{
    check.seed ^= check.seed << 13; check.seed ^= check.seed >> 7; check.seed ^= check.seed << 17;
    return (uint32_t)(check.seed >> 16);
}

/* Changes a few words of the task DMEM's header names: of its command list, mostly, or of the program's data */
static void alter(void)
{
    const u32 list = *(pu32)(DMEM + 0xFF0) & 0x7FFFF8, words = *(pu32)(DMEM + 0xFF4) / 4;
    const u32 data = *(pu32)(DMEM + 0xFD8) & 0x7FFFF8;
    int n = 1 + check_random() % 4;

    while (n--) {
        const u32 how = check_random() % 8;
        pu32 word = (pu32)(DRAM + ((list + 4 * (words ? check_random() % words : 0)) & 0x7FFFFC));

        if (how == 0)
            word = (pu32)(DRAM + ((data + 4 * (check_random() % 0x200)) & 0x7FFFFC));
        if (how < 4)
            *word ^= 1u << (check_random() % 32);
        else if (how < 6)
            *word = check_random();
        else /* another command, its words as they are */
            *word = (*word & 0x00FFFFFF) | (check_random() % 16) << 24;
    }
}

/* Says where two ends of a task part: 1 if they do */
static int parts(const char* what)
{
    const struct snapshot *a = check.interpreted, *b = check.compiled;
    size_t i = 0;

    if (memcmp(a, b, sizeof(*a)) == 0)
        return 0;
    while (((const unsigned char*)a)[i] == ((const unsigned char*)b)[i])
        i++;
    if (check.differ++ < 20) {
#define IN(member) if (i >= offsetof(struct snapshot, member) && i < offsetof(struct snapshot, member) + sizeof(a->member)) \
        fprintf(stderr, "RSP check: %s after task %llu: they part first at " #member " + 0x%zx\n", what, (unsigned long long)check.tasks, i - offsetof(struct snapshot, member));
        IN(sp) IN(cr) IN(mi) IN(sr) IN(vr) IN(acc) IN(ne) IN(co) IN(clip) IN(comp) IN(vce) IN(div_in) IN(div_out) IN(dph)
        IN(timeout) IN(reads) IN(ram)
#undef IN
    }
    return 1;
}

static void run_counted(void);
static void run_compiled(void);

static void run_checked(void)
{
    struct snapshot* real = check.start + 1;
    int i;

    take(check.start);
    check.budget = BUDGET;
    run_counted();
    take(check.interpreted);
    put_back(check.start);
    run_compiled();
    take(check.compiled);
    check.tasks++;
    parts("a task");
    if (check.trials == 0)
        return;
    memcpy(real, check.interpreted, sizeof(*real));
    for (i = 0; i < check.trials; i++) {
        const uint64_t seed = check.seed;

        put_back(check.start);
        alter();
        check.budget = BUDGET;
        run_counted();
        if (check.budget <= 0) {
            check.dropped++;
            continue;
        }
        take(check.interpreted);
        put_back(check.start);
        check.seed = seed;
        alter();
        run_compiled();
        take(check.compiled);
        check.altered++;
        parts("an altered task");
    }
    put_back(real);
}

static void check_begins(void)
{
    const char* mode = getenv("M64P_RSP");
    const char* trials = getenv("M64P_RSP_TRIALS");

    memset(&check, 0, sizeof(check));
    check.on = mode && !strcmp(mode, "check");
    if (!check.on)
        return;
    check.trials = trials ? atoi(trials) : 0;
    check.seed = 88172645463325252ull;
    check.start = malloc(2 * sizeof(struct snapshot));
    check.interpreted = malloc(sizeof(struct snapshot));
    check.compiled = malloc(sizeof(struct snapshot));
    if (!check.start || !check.interpreted || !check.compiled)
        abort();
    /* the padding too is compared */
    memset(check.interpreted, 0, sizeof(struct snapshot));
    memset(check.compiled, 0, sizeof(struct snapshot));
}

/* The check's sums, and the words of the first program that nothing ran, as an image is let go */
static void check_ends(void)
{
    uint32_t i, never = 0;

    if (!check.on)
        return;
    fprintf(stderr, "RSP check: %llu tasks and %llu altered ones compared (%llu dropped), %llu differ\n", (unsigned long long)check.tasks,
            (unsigned long long)check.altered, (unsigned long long)check.dropped, (unsigned long long)check.differ);
    if (aot.count != 0) {
        const struct aot_program* p = &aot.programs[0];

        fprintf(stderr, "RSP check: words never run:");
        for (i = p->at / 4; i < (p->at + p->size) / 4; i++)
            if (check.ran[i] == 0) {
                never++;
                fprintf(stderr, " %03x", 4 * i);
            }
        fprintf(stderr, "; %u of %u\n", never, p->size / 4);
    }
    free(check.start); free(check.interpreted); free(check.compiled);
    memset(&check, 0, sizeof(check));
}
