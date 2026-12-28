/* aot_run.c with a made-up program: when it is run, what is interpreted and counted, and which images are refused */
#include "../rsp.c"

pu8 DMEM, IMEM;
uint64_t rsp_dma_begins(void) { return 0; }
void rsp_dma_ends(uint64_t began) { (void)began; }
void DebugMessage(int level, const char* message, ...) { (void)level; (void)message; }

/* It loads eight bytes from RDRAM's start over its own first two words, and ends */
static const u32 code[8] = {
    0x24011000, /* 00: addiu r1, r0, 0x1000 */
    0x40810000, /* 04: mtc0 r1, SP_MEM_ADDR */
    0x40800800, /* 08: mtc0 r0, SP_DRAM_ADDR */
    0x24020007, /* 0c: addiu r2, r0, 7 */
    0x40821000, /* 10: mtc0 r2, SP_RD_LEN */
    0x24030005, /* 14: addiu r3, r0, 5 */
    0x0000000d, /* 18: break */
    0
};
static ALIGNED unsigned char spmem[0x2000], ram[0x1000];
static u32 regs[24], mi;
static int calls;
static void nothing(void) { }

static uint32_t compiled(const struct rsp_host* h, uint32_t program, uint32_t pc)
{
    calls++;
    if (program == 0 && pc == 0) {
        h->sr[1] = 0x1000;
        h->mtc0[0](1);
        h->mtc0[1](0);
        h->sr[2] = 7;
        h->mtc0[2](2);
        return 0x14;
    }
    if (program == 0 && pc == 0x14) {
        h->sr[3] = 5;
        h->brk();
        return RSP_AOT_ENDED | 0x1c;
    }
    return pc;
}

static int bad;
static void is(const char* what, long got, long owed)
{
    if (got != owed) {
        printf("RED %s: %ld, not %ld\n", what, got, owed);
        bad = 1;
    }
}

/* A task with IMEM's word `at` changed (none where it is 8), and what RDRAM holds: the program's first words, or not */
static void task(const char* what, int at, int same, int calls_owed, int interpreted_owed)
{
    static const uint32_t meta[] = { RSP_AOT_MAGIC, RSP_AOT_VERSION, 1, 2, 0x000, 0x000, 0x008, 0x008, 0x008, 0x014 };
    uint64_t counts[2];

    memset(regs, 0, sizeof(regs));
    memset(SR, 0, sizeof(SR));
    memcpy(IMEM, code, sizeof(code));
    if (at < 8)
        ((pu32)IMEM)[at] ^= 0x04000000; /* another register */
    memcpy(ram, code, 8);
    ((pu32)ram)[0] ^= !same;
    is(what, rsp_aot_image(meta, compiled, code, sizeof(code)) != NULL, 0);
    calls = 0;
    cxd4DoRspCycles(~0u);
    rsp_aot_counts(counts);
    printf("%s: %d calls, %d interpreted\n", what, calls, (int)counts[1]);
    is(what, SR[3], 5);
    is(what, calls, calls_owed);
    is(what, counts[0], calls_owed != 0);
    is(what, counts[1], interpreted_owed);
}

static void refused(const char* why, const uint32_t* meta)
{
    const char* said = rsp_aot_image(meta, compiled, code, sizeof(code));

    printf("%s: %s\n", why, said ? said : "taken");
    is(why, said != NULL && strstr(said, why) != NULL, 1);
    is(why, aot.count, 0);
}

int main(void)
{
    static const uint32_t old[] = { RSP_AOT_MAGIC, RSP_AOT_VERSION - 1, 0 }, many[] = { RSP_AOT_MAGIC, RSP_AOT_VERSION, RSP_AOT_PROGRAMS + 1 },
        none[] = { RSP_AOT_MAGIC, RSP_AOT_VERSION, 1, 0 }, spans[] = { RSP_AOT_MAGIC, RSP_AOT_VERSION, 1, RSP_AOT_SPANS + 1 },
        outside[] = { RSP_AOT_MAGIC, RSP_AOT_VERSION, 1, 1, 0xFFC, 0, 8 }, beyond[] = { RSP_AOT_MAGIC, RSP_AOT_VERSION, 1, 1, 0, 0x1C, 8 };
    RSP_INFO info = { 0 };

    info.RDRAM = ram; info.DMEM = spmem; info.IMEM = spmem + 0x1000; info.MI_INTR_REG = &mi; info.CheckInterrupts = nothing;
    info.SP_MEM_ADDR_REG = &regs[0]; info.SP_DRAM_ADDR_REG = &regs[1]; info.SP_RD_LEN_REG = &regs[2]; info.SP_WR_LEN_REG = &regs[3];
    info.SP_STATUS_REG = &regs[4]; info.SP_DMA_FULL_REG = &regs[5]; info.SP_DMA_BUSY_REG = &regs[6]; info.SP_PC_REG = &regs[7];
    info.SP_SEMAPHORE_REG = &regs[8]; info.DPC_START_REG = &regs[9]; info.DPC_END_REG = &regs[10]; info.DPC_CURRENT_REG = &regs[11];
    info.DPC_STATUS_REG = &regs[12]; info.DPC_CLOCK_REG = &regs[13]; info.DPC_BUFBUSY_REG = &regs[14]; info.DPC_PIPEBUSY_REG = &regs[15];
    info.DPC_TMEM_REG = &regs[16];
    cxd4InitiateRSP(info, NULL);

    task("the program is there", 8, 1, 2, 0);
    task("a DMA changes a word of it as it runs", 8, 0, 1, 2);
    task("the word after its end is another", 7, 1, 2, 0);
    task("another program is there", 3, 1, 0, 7);
    refused("another version", old);
    refused("too many", many);
    refused("no spans", none);
    refused("no spans, or too many", spans);
    refused("outside", outside);
    refused("outside", beyond);
    puts(bad ? "aot_run: RED" : "aot_run: green");
    return bad;
}
