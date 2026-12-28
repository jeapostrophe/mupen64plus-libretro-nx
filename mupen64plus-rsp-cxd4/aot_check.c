/******************************************************************************\
* retro-trainer PLAN RT-150: M64P_RSP=check, in the RT_TRACE build alone. Each *
* task is run by the interpreter and then, from the same start, by the image's *
* programs, and all either can leave is compared, with what each handed the    *
* RDP. Then it runs once more, for the game.                                   *
* License: CC0, as the rest of CXD4.                                           *
\******************************************************************************/

/*
 * M64P_RSP_TRIALS=<n> runs each task n times more, both ways again, with a few words changed at random of what it read
 * from RDRAM (its commands, its data, an overlay), or the CPU's asking it to yield, or its having yielded, to reach what
 * no recorded play does. One the interpreter can't end within a budget, or that runs into words with no meaning (su.c's
 * leftover), or hands over more than KEPT words, is dropped. RDRAM is copied whole, so nothing else may be writing it: run with M64P_RDP_SERIAL.
 */
enum { RAM = 0x800000, BUDGET = 4000000, READS = 4096, KEPT = 1 << 20 };
/* what a run handed the RDP: of each kick where it began, where it ended, and its words, of which the first KEPT are held
 * (a task of a game's hands over some 80,000; one kick of an altered task's may be all of RDRAM) */
struct kicked { u32* words; size_t count; };
struct snapshot {
    unsigned char sp[0x2000];
    u32 cr[16], mi, pc, sr[32];
    i16 vr[32][8], acc[3][8], ne[8], co[8], clip[8], comp[8], vce[8];
    s32 div_in, div_out;
    int dph, timeout;
    short reads[32];
    unsigned char ram[RAM];
};
static struct {
    int on, trials;
    struct snapshot *start, *interpreted, *compiled;
    struct kicked by_interpreted, by_compiled, *kicked;
    struct { u32 at, size; } reads[READS]; /* the last places in RDRAM the interpreter's run of the real task read */
    uint32_t read;
    int noting;
    uint64_t seed, graphics, audio, others, altered, dropped, differ, kicks;
    int budget;                 /* the instructions a run may still interpret */
} check;

static void take(struct snapshot* s)
{
    int i;

    memcpy(s->sp, DMEM, sizeof(s->sp));
    for (i = 0; i < 16; i++)
        s->cr[i] = *CR[i];
    s->mi = GET_RCP_REG(MI_INTR_REG);
    s->pc = GET_RCP_REG(SP_PC_REG);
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
    GET_RCP_REG(SP_PC_REG) = s->pc;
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

static void keep(const void* words, size_t count)
{
    struct kicked* k = check.kicked;

    if (k->count + count <= KEPT)
        memcpy(k->words + k->count, words, count * sizeof(*k->words));
    k->count += count;
}

/* A kick, for what paraLLEl's process_commands would do of it: it takes the words there are, from RDRAM or DMEM */
static void check_kick(void)
{
    const u32 ends[2] = { *CR[0xA] & 0x00FFFFF8, *CR[0x9] & 0x00FFFFF8 };
    u32 at;

    keep(ends, 2);
    check.kicks++;
    if (ends[1] <= ends[0])
        return;
    if (*CR[0xB] & 1)
        for (at = ends[0]; at < ends[1]; at += 8)
            keep(DMEM + (at & 0xFF8), 2);
    else if (ends[1] <= RAM)
        keep(DRAM + ends[0], (ends[1] - ends[0]) / 4);
    *CR[0x8] = *CR[0xA] = *CR[0x9];
}

static void check_reads(void)
{
    const u32 at = *CR[0x1] & 0x00FFFFF8, size = ((*CR[0x2] & 0xFFF) + 1 + (*CR[0x2] >> 20)) * (((*CR[0x2] >> 12) & 0xFF) + 1);

    if (!check.noting || at + size > RAM)
        return;
    check.reads[check.read % READS].at = at;
    check.reads[check.read++ % READS].size = size;
}

static uint32_t check_random(void)
{
    check.seed ^= check.seed << 13; check.seed ^= check.seed >> 7; check.seed ^= check.seed << 17;
    return (uint32_t)(check.seed >> 16);
}

/* Changes a few words of what the task read, and, one time in eight, whether it is asked to yield or has yielded */
static void alter(void)
{
    const uint32_t places = check.read < READS ? check.read : READS;
    int n = 1 + check_random() % 4;

    if (check_random() % 16 == 0)
        *CR[0x4] |= SP_STATUS_SIG0;
    if (check_random() % 16 == 0)
        *(pu32)(DMEM + 0xFC4) ^= 1; /* OS_TASK_YIELDED, of the task's header */
    while (places && n--) {
        const uint32_t place = check_random() % places, how = check_random() % 8;
        pu32 word = (pu32)(DRAM + check.reads[place].at + (check_random() % check.reads[place].size & ~3u));

        if (how < 4)
            *word ^= 1u << (check_random() % 32);
        else if (how < 6)
            *word = check_random();
        else { /* another command, its words as they are */
            word = (pu32)((uintptr_t)word & ~(uintptr_t)7);
            *word = (*word & 0x00FFFFFF) | check_random() << 24;
        }
    }
}

static unsigned long long tasks(void) { return check.graphics + check.audio + check.others; }

/* Says where two ends of a task part: 1 if they do */
static int parts(const char* what)
{
    const struct snapshot *a = check.interpreted, *b = check.compiled;
    const struct kicked *k = &check.by_interpreted, *l = &check.by_compiled;
    size_t i = 0;

    if (k->count != l->count || memcmp(k->words, l->words, k->count * sizeof(*k->words)) != 0) {
        while (i < k->count && i < l->count && k->words[i] == l->words[i])
            i++;
        if (check.differ++ < 20)
            fprintf(stderr, "RSP check: %s after task %llu: they part first at word %zu of %zu handed to the RDP\n", what, tasks(), i, k->count);
        return 1;
    }
    if (memcmp(a, b, sizeof(*a)) == 0)
        return 0;
    while (((const unsigned char*)a)[i] == ((const unsigned char*)b)[i])
        i++;
    if (check.differ++ < 20) {
#define IN(member) if (i >= offsetof(struct snapshot, member) && i < offsetof(struct snapshot, member) + sizeof(a->member)) \
        fprintf(stderr, "RSP check: %s after task %llu: they part first at " #member " + 0x%zx\n", what, tasks(), i - offsetof(struct snapshot, member));
        IN(sp) IN(cr) IN(mi) IN(pc) IN(sr) IN(vr) IN(acc) IN(ne) IN(co) IN(clip) IN(comp) IN(vce) IN(div_in) IN(div_out) IN(dph)
        IN(timeout) IN(reads) IN(ram)
#undef IN
    }
    return 1;
}

static void run_all(void);
static void run_counted(void);
static void run_compiled(void);

/* One of a task's two runs, to where it is compared */
static void interpreted(void)
{
    check.kicked = &check.by_interpreted;
    check.kicked->count = 0;
    check.budget = BUDGET;
    leftover = 0;
    run_counted();
}
static void compiled(void)
{
    check.kicked = &check.by_compiled;
    check.kicked->count = 0;
    run_compiled();
    take(check.compiled);
}

static void run_checked(void)
{
    const u32 type = *(pu32)(DMEM + 0xFC0);
    int i, ended;

    comparing = check.noting = 1;
    check.read = 0;
    take(check.start);
    interpreted();
    check.noting = 0;
    ended = check.budget > 0 && check.kicked->count <= KEPT;
    if (ended) {
        take(check.interpreted);
        put_back(check.start);
        compiled();
        *(type == M_GFXTASK ? &check.graphics : type == M_AUDTASK ? &check.audio : &check.others) += 1;
        parts("a task");
    } else if (check.differ++ < 20) /* the game's own always end */
        fprintf(stderr, "RSP check: a task after task %llu: the interpreter does not end it, or hands over too much\n", tasks());
    altering = 1;
    for (i = 0; ended && i < check.trials; i++) {
        const uint64_t seed = check.seed;

        put_back(check.start);
        alter();
        interpreted();
        if (check.budget <= 0 || leftover || check.kicked->count > KEPT) {
            check.dropped++;
            continue;
        }
        take(check.interpreted);
        put_back(check.start);
        check.seed = seed;
        alter();
        compiled();
        check.altered++;
        parts("an altered task");
    }
    altering = comparing = 0;
    put_back(check.start);
    run_all();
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
    check.start = malloc(sizeof(struct snapshot));
    check.interpreted = malloc(sizeof(struct snapshot));
    check.compiled = malloc(sizeof(struct snapshot));
    check.by_interpreted.words = malloc(KEPT * sizeof(u32));
    check.by_compiled.words = malloc(KEPT * sizeof(u32));
    if (!check.start || !check.interpreted || !check.compiled || !check.by_interpreted.words || !check.by_compiled.words)
        abort();
    /* the padding too is compared */
    memset(check.interpreted, 0, sizeof(struct snapshot));
    memset(check.compiled, 0, sizeof(struct snapshot));
}

/* The check's sums, as an image is let go */
static void check_ends(void)
{
    if (!check.on)
        return;
    fprintf(stderr, "RSP check: %llu graphics, %llu audio, %llu other tasks and %llu altered ones compared (%llu dropped), %llu kicks, %llu differ\n",
            (unsigned long long)check.graphics, (unsigned long long)check.audio, (unsigned long long)check.others, (unsigned long long)check.altered,
            (unsigned long long)check.dropped, (unsigned long long)check.kicks, (unsigned long long)check.differ);
    free(check.by_interpreted.words); free(check.by_compiled.words);
    free(check.start); free(check.interpreted); free(check.compiled);
    memset(&check, 0, sizeof(check));
}
