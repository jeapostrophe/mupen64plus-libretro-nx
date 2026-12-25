/* retro-trainer PLAN RT-132: the block check (the mode "check"): every entry of an image run from
 * made-up state, and the interpreter from the same state to the same place, whoever has played it.
 * aot_arm64.c includes this file, in an RT_TRACE build only.
 *
 * A trial makes registers, FP registers and 8 MB of memory up. The interpreter (aot_interp_run) runs first and
 * says whether the block can be tried so: a trial that would touch COP0 or anything but plain RDRAM, trap, or store
 * into its own words is dropped, since no made-up state stands for those. Then the block's code runs until it
 * leaves (every way out of an image's block goes through get_addr_ht, dynamic_linker or
 * dynarec_gen_interrupt, which hand it to aot_check_left), and the interpreter runs again to the same address and cycle
 * count. The registers, HI and LO, the FP registers, FCR31 and every word stored must be equal; after an entry's
 * trials all of RDRAM is compared, for a store the interpreter did not make.
 *
 * Two things are taken for equal, each only where it is shown:
 * - A block whose time runs out as it jumps back inside itself leaves in memory only what the code there still needs. There, and
 *   nowhere else, a register is excused where the compiler's own liveness, at the instruction it stopped
 *   before, says it is dead (unneeded_reg), or its upper half where that alone is (unneeded_reg_upper).
 * - Four things the compiled code does otherwise than the interpreter, on inputs a game's code does not make
 *   (aot_check_class). Each is tested on the instruction's inputs. The interpreter then takes the compiler's result for
 *   that instruction (aot_check_as_compiled), and all the rest must still be equal: so a trial that met one is
 *   compared as strictly as any other. How often each made the interpreter alone differ is said by name.
 *   The last depends on the block: the compiler reads only the low word of HI or LO where every path it sees to there is
 *   from a 32-bit multiply or divide, so its result is taken only where the interpreter's own does not agree.
 *   A fifth, a float made an integer it does not fit, is counted and excused in nothing: the two sides agree on it.
 *
 * Both sides run with the host's FPCR making every NaN result the default one, so which NaN an operation on two makes is not compared.
 *
 * M64P_AOT_CHECK=<trials an entry>[:<part>/<parts>], parts counted from 0. Exits the process: 0, or 3 where a trial
 * differed. `log` names a file for the entries no trial ran, each with why. */
#include <setjmp.h>

void aot_check_enter(const void *entry); // linkage_arm64.S: into a block, as new_dyna_start enters the first
void aot_check_leave(void);              // and out of it, to aot_check_enter's caller

enum { AOT_DROP_COP0=1, AOT_DROP_PLACE, AOT_DROP_UNALIGNED, AOT_DROP_SELF, AOT_DROP_STORES=6, AOT_DROPS }; // 5 is AOT_DROP_TRAP
static const char *const aot_drop_name[AOT_DROPS]={"","COP0","an address outside RDRAM","an unaligned address",
  "a store into its own words","a trap, SYSCALL, ERET, LL or SC","too many stores"};

#define AOT_CLASSES 5
#define AOT_ALWAYS 13u // the classes the compiler always takes its own way, a bit each: not the float's
#define AOT_HILO 16u
static const char *const aot_class_name[AOT_CLASSES]={"a division by zero","a float made an integer it does not fit",
  "a compare with a NaN","an SRA of what is no sign-extended word","an MFHI or MFLO of what is no sign-extended word"};

#define AOT_CHECK_STORES 8192
#define AOT_RDRAM 0x800000u
struct aot_state { int64_t r[34]; cp1_reg f[32]; u_int fcr31, pc; int cc; }; // r: HI and LO after the 32
static struct {
  u_int from, to;               // the block's own words
  const struct aot_state *want; // where the interpreter is to stop, or NULL: where it leaves the block
  u_int as_compiled;            // the classes whose instructions run as compiled, a bit each
  int interrupted;
  u_int met;                    // the classes this run's instructions met, a bit each
  struct { u_int at; uint64_t old; } stored[AOT_CHECK_STORES];
  int stores;
  struct precomp_instr fake_pc;
  jmp_buf drop;
} aot_ck;

static uint64_t aot_random_state;
static uint64_t aot_random(void)
{
  aot_random_state^=aot_random_state<<13; aot_random_state^=aot_random_state>>7; aot_random_state^=aot_random_state<<17;
  return aot_random_state*0x2545F4914F6CDD1DULL;
}
static u_int aot_random_pointer(void) { return 0x80400000u+(u_int)(aot_random()%0x3f0000/8*8); }
static u_int aot_random_float(void)
{
  static const u_int odd[]={0,0x80000000,0x7f800000,0xff800000,0x7fbfffff,0x7fc00000,0x00000001,0x4f000000,0xcf000000,0x5f000000,0x3f000000,0xbf000000};
  u_int r=(u_int)(aot_random()>>32);
  if(r%16==0) return odd[(r>>8)%12];
  return (r&0x807fffff)|((127-20+(r>>8)%40)<<23);
}
static int64_t aot_random_register(void)
{
  u_int k=(u_int)(aot_random()>>40)%20;
  if(k<8) return (int32_t)aot_random_pointer();
  if(k<14) return (int32_t)((aot_random()>>40)%1100)-64;
  if(k<19) return (int32_t)(aot_random()>>32);
  return (int64_t)aot_random();
}
static u_int aot_random_word(void)
{
  u_int k=(u_int)(aot_random()>>40)%8;
  return k<4?aot_random_pointer():k<6?aot_random_float():(u_int)((aot_random()>>40)%256);
}

static void *aot_check_left(u_int vaddr)
{
  g_dev.r4300.new_dynarec_hot_state.pcaddr=(int)vaddr;
  return (void*)aot_check_leave;
}

static void aot_check_interrupt(void)
{
  aot_ck.interrupted=1;
  g_dev.r4300.new_dynarec_hot_state.stop=1; // cc_interrupt then leaves as the dynarec's stop does
}

static void aot_check_drop(int why)
{
  longjmp(aot_ck.drop,why);
}

/**** the classes ****/
// NaN and infinity by their bits: this file is built with -ffast-math, which assumes there are none
static int aot_nan32(u_int w) { return (w&0x7fffffff)>0x7f800000; }
static int aot_nan64(uint64_t w) { return (w&INT64_MAX)>0x7ff0000000000000ULL; }

static u_int aot_check_class(u_int iw)
{
  struct new_dynarec_hot_state *st=&g_dev.r4300.new_dynarec_hot_state;
  u_int op=iw>>26, f=iw&63, fmt=iw>>21&31, fs=iw>>11&31, ft=iw>>16&31;
  if(op==0) {
    int64_t rt=st->regs[ft];
    if(f==0x1a||f==0x1b) return (int32_t)rt==0?1:0;
    if(f==0x1e||f==0x1f) return rt==0?1:0;
    if(f==0x03||f==0x07) return rt!=(int32_t)rt?8:0;
    if(f==0x10) return st->hi!=(int32_t)st->hi?AOT_HILO:0;
    if(f==0x12) return st->lo!=(int32_t)st->lo?AOT_HILO:0;
    return 0;
  }
  if(op!=0x11||(fmt!=16&&fmt!=17)) return 0;
  if(f>=0x30) {
    uint64_t a=0, b=0;
    if(fmt==16) return aot_nan32(*(u_int*)st->cp1_regs_simple[fs])||aot_nan32(*(u_int*)st->cp1_regs_simple[ft])?4:0;
    memcpy(&a,st->cp1_regs_double[fs],8); memcpy(&b,st->cp1_regs_double[ft],8);
    return aot_nan64(a)||aot_nan64(b)?4:0;
  }
  if(f>=0x08&&f<=0x0f) {
    double d;
    if(fmt==16) {
      if((*(u_int*)st->cp1_regs_simple[fs]&0x7f800000)==0x7f800000) return 2;
      d=(double)*st->cp1_regs_simple[fs];
    } else {
      uint64_t a;
      memcpy(&a,st->cp1_regs_double[fs],8);
      if((a&0x7ff0000000000000ULL)==0x7ff0000000000000ULL) return 2;
      d=*st->cp1_regs_double[fs];
    }
    int fits=f>=0x0c?d>=-2147483648.0&&d<=2147483647.0:d>=-9223372036854775808.0&&d<9223372036854775808.0;
    return fits?0:2;
  }
  return 0;
}

/* Run iw, which met `class`, as the compiled code does (multdiv_assemble_arm64, fcomp_assemble,
 * shiftimm_assemble, shift_assemble_arm64) */
static void aot_check_as_compiled(u_int iw, u_int class)
{
  struct new_dynarec_hot_state *st=&g_dev.r4300.new_dynarec_hot_state;
  u_int f=iw&63, fmt=iw>>21&31, fs=iw>>11&31;
  if(class==1) {
    // it leaves HI and LO as the host registers it keeps them in happened to be: what the block ended with
    if(aot_ck.want) { st->hi=aot_ck.want->r[32]; st->lo=aot_ck.want->r[33]; }
  } else if(class==4) { // the compares named unordered are true, the rest false, and no exception is noted
    if(f>=0x31&&f<=0x37&&(f&1)) st->cp1_fcr31|=FCR31_CMP_BIT; else st->cp1_fcr31&=~FCR31_CMP_BIT;
  } else if(class==AOT_HILO) {
    if(fs) st->regs[fs]=(int32_t)(f==0x10?st->hi:st->lo);
  } else if(fs) { // SRA, SRAV: of the low word
    u_int by=f==0x03?iw>>6&31:(u_int)st->regs[fmt]&31;
    st->regs[fs]=(int32_t)st->regs[iw>>16&31]>>by;
  }
}

/* aot_interp_one's, before it runs iw: a trial that would leave plain RDRAM is dropped, and a store noted. Nonzero when
 * iw was run here, as compiled. */
static int aot_check_step(u_int iw)
{
  struct new_dynarec_hot_state *st=&g_dev.r4300.new_dynarec_hot_state;
  u_int op=iw>>26, f=iw&63, size=0, class;
  if(op==0x10) aot_check_drop(AOT_DROP_COP0);
  if(op==0&&(f==0x0c||f==0x0d||(f>=0x30&&f<=0x36))) aot_check_drop(AOT_DROP_TRAP);
  if(op==0x30||op==0x34||op==0x38||op==0x3c) aot_check_drop(AOT_DROP_TRAP);
  switch(op) {
  case 0x20: case 0x24: case 0x28: size=1; break;
  case 0x21: case 0x25: case 0x29: size=2; break;
  case 0x23: case 0x27: case 0x2b: case 0x31: case 0x39: size=4; break;
  case 0x37: case 0x3f: case 0x35: case 0x3d: size=8; break;
  case 0x22: case 0x26: case 0x2a: case 0x2e: case 0x1a: case 0x1b: case 0x2c: case 0x2d: size=1; break; // left, right: any
  default: break;
  }
  if(size) {
    u_int at=(u_int)st->regs[iw>>21&31]+(u_int)(int32_t)(int16_t)iw;
    if(at<0x80000000u||at>=0x80000000u+AOT_RDRAM-8) aot_check_drop(AOT_DROP_PLACE);
    if(at&(size-1)) aot_check_drop(AOT_DROP_UNALIGNED);
    if((op>=0x28&&op<=0x2e)||op==0x39||op==0x3d||op==0x3f) {
      at&=~7u;
      if(at+8>aot_ck.from&&at<aot_ck.to) aot_check_drop(AOT_DROP_SELF);
      if(aot_ck.stores==AOT_CHECK_STORES) aot_check_drop(AOT_DROP_STORES);
      aot_ck.stored[aot_ck.stores].at=at-0x80000000u;
      memcpy(&aot_ck.stored[aot_ck.stores++].old,(char*)g_dev.rdram.dram+(at-0x80000000u),8);
    }
    return 0;
  }
  class=aot_check_class(iw);
  aot_ck.met|=class;
  if(!(class&aot_ck.as_compiled)) return 0;
  aot_check_as_compiled(iw,class);
  return 1;
}

static void aot_check_undo(void)
{
  while(aot_ck.stores>0) {
    aot_ck.stores--;
    memcpy((char*)g_dev.rdram.dram+aot_ck.stored[aot_ck.stores].at,&aot_ck.stored[aot_ck.stores].old,8);
  }
}

static void aot_check_put(const struct aot_state *s)
{
  struct new_dynarec_hot_state *st=&g_dev.r4300.new_dynarec_hot_state;
  const uint64_t fpcr=1<<25; // default NaN, to the nearest
  __asm__ volatile("msr fpcr, %0"::"r"(fpcr));
  memcpy(st->regs,s->r,32*8); st->hi=s->r[32]; st->lo=s->r[33];
  memcpy(r4300_cp1_regs(&g_dev.r4300.cp1),s->f,sizeof s->f);
  st->cp1_fcr31=s->fcr31; st->cycle_count=s->cc; st->pcaddr=(int)s->pc;
  st->stop=0; st->pending_exception=0; st->fake_pc=aot_ck.fake_pc;
  g_dev.r4300.delay_slot=0; aot_ck.interrupted=0;
}

static void aot_check_get(struct aot_state *s)
{
  struct new_dynarec_hot_state *st=&g_dev.r4300.new_dynarec_hot_state;
  memcpy(s->r,st->regs,32*8); s->r[32]=st->hi; s->r[33]=st->lo;
  memcpy(s->f,r4300_cp1_regs(&g_dev.r4300.cp1),sizeof s->f);
  s->fcr31=st->cp1_fcr31; s->cc=st->cycle_count; s->pc=(u_int)st->pcaddr;
}

static int aot_check_inside(u_int pc)
{
  return pc>=aot_ck.from&&pc<aot_ck.to;
}

static int aot_check_at_end(u_int pc)
{
  return pc==aot_ck.to;
}

/* Interpret from s until it stands where `want` does, or with none until it leaves the block or its time is up.
 * 1 then, 0 when it never stood there, or minus the reason it was dropped for */
static int aot_check_interpret(const struct aot_state *s, const struct aot_state *want, u_int as_compiled, struct aot_state *end)
{
  int why;
  aot_check_put(s);
  aot_ck.want=want; aot_ck.as_compiled=as_compiled; aot_ck.stores=0; aot_ck.met=0;
  if((why=setjmp(aot_ck.drop))!=0) return -why;
  aot_interp_pc=s->pc;
  for(;;) {
    aot_interp_run();
    aot_check_get(end);
    int left=aot_ck.interrupted||!aot_check_inside(end->pc);
    if(want&&end->pc==want->pc&&end->cc==want->cc) return 1;
    if(left||(want&&end->cc>want->cc)) return !want;
    aot_interp_pc=end->pc;
  }
}

/* How the block's end `got` differs from the interpreter's `want`: 0, or 1 with the first few in `say`. dead: the registers it need not agree
 * on, and dead_upper those whose upper half; *stale is set when one was excused. */
static int aot_check_differs(const struct aot_state *want, const struct aot_state *got, uint64_t dead, uint64_t dead_upper, int *stale, char *say, size_t n)
{
  int j, bad=0;
  size_t at=0;
#define AOT_SAY(...) do { if(bad++<4) at+=(size_t)snprintf(say+at,n-at,__VA_ARGS__); } while(0)
  say[0]=0;
  for(j=1;j<34;j++) {
    if(want->r[j]==got->r[j]) continue;
    if(dead>>j&1||(dead_upper>>j&1&&(int32_t)want->r[j]==(int32_t)got->r[j])) { *stale=1; continue; }
    AOT_SAY(" r%d %llx, not %llx;",j,(unsigned long long)got->r[j],(unsigned long long)want->r[j]);
  }
  for(j=0;j<32;j++) if(memcmp(&want->f[j],&got->f[j],8)) {
    uint64_t a, b;
    memcpy(&a,&got->f[j],8); memcpy(&b,&want->f[j],8);
    AOT_SAY(" f%d %llx, not %llx;",j,(unsigned long long)a,(unsigned long long)b);
  }
  if(want->fcr31!=got->fcr31) {
    if(dead>>FSREG&1) *stale=1; else AOT_SAY(" fcr31 %x, not %x;",got->fcr31,want->fcr31);
  }
#undef AOT_SAY
  return bad!=0;
}

/* A write to any page of an installed block must drop it: for each block over more than one page, installed and
 * then each of its pages written to, whether an entry of it can still be jumped to unchecked */
static unsigned long aot_check_pages(void)
{
  static u_int saved[MAXBLOCK];
  unsigned long over=0, kept=0;
  u_int i, k, p, limit;
  for(i=0;i<aot_nblocks;i++) {
    const struct aot_block *b=&aot_blocks[i];
    u_int len=b->slen*4, first=b->addr>>12, last=(b->addr+len-1)>>12, *at=block_source((int)b->addr,&limit);
    if(first==last) continue;
    over++;
    memcpy(saved,at,len); memcpy(at,aot_rom()+b->rom/4,len);
    for(p=first;p<=last;p++) {
      int still=0;
      for(k=aot_index_from(b->addr);aot_index[k].block!=i;k++);
      AOT_CHECK(aot_install((int)aot_index[k].vaddr)==0,"%08x is not installed",aot_index[k].vaddr);
      invalidate_block(p);
      for(;k<aot_nentries&&aot_index[k].vaddr-b->addr<len;k++) if(aot_index[k].block==i&&get_clean(&g_dev.r4300,aot_index[k].vaddr,~0u)) still=1;
      if(still&&kept++<10) fprintf(stderr,"new_dynarec AOT check: %08x (ROM %x) still runs unchecked after a write to page %05x\n",b->addr,b->rom,p);
    }
    for(p=first;p<=last;p++) invalidate_block(p);
    memcpy(at,saved,len);
  }
  for(i=0;i<4096;i++) { ll_clear(jump_in+i); ll_clear(jump_dirty+i); }
  fprintf(stderr,"new_dynarec AOT check: %lu blocks lie over more than one page; %lu times one outlived a write to a page of its\n",over,kept);
  return kept;
}

static void aot_check_image(void)
{
  struct r4300_core *r4300=&g_dev.r4300;
  struct new_dynarec_hot_state *st=&r4300->new_dynarec_hot_state;
  static struct aot_state s0, left, there, other;
  static u_int saved[MAXBLOCK], touched[2*AOT_CHECK_STORES], stored[2*AOT_CHECK_STORES];
  const char *how=getenv("M64P_AOT_CHECK");
  int trials=12, part=0, parts=1, j;
  unsigned long blocks=0, entries=0, never=0, ran=0, looped=0, excused=0, differ=0, told=0, bad_entries=0, dropped[AOT_DROPS]={0}, met[AOT_CLASSES]={0}, apart[AOT_CLASSES]={0};
  u_int i, k, z, *ram=(u_int*)g_dev.rdram.dram, *pristine=(u_int*)malloc(2*AOT_RDRAM), *after=pristine+AOT_RDRAM/4;
  char say[400];
  FILE *list=aot_cfg.log?fopen(aot_cfg.log,"w"):NULL;
  AOT_CHECK(pristine&&(list||!aot_cfg.log),"no memory, or cannot write %s",aot_cfg.log);
  if(how&&*how) AOT_CHECK((sscanf(how,"%d:%d/%d",&trials,&part,&parts)==3||sscanf(how,"%d",&trials)==1)&&trials>0&&part>=0&&part<parts,"M64P_AOT_CHECK=%s is not trials[:part/parts]",how);
  unsigned long outlived=part==0?aot_check_pages():0;
  aot_checking=1;
  aot_ck.fake_pc=st->fake_pc;
  for(j=0;j<4;j++) st->rounding_modes[j]|=1<<25; // a CTC1 of the block's keeps the default NaN
  aot_random_state=88172645463325252ULL;
  for(z=0;z<AOT_RDRAM/4;z++) ram[z]=aot_random_word();
  memcpy(pristine,ram,AOT_RDRAM);
  st->cp0_regs[CP0_STATUS_REG]=CP0_STATUS_CU1|CP0_STATUS_FR; // as a thread of the game's has it
  set_fpr_pointers(&r4300->cp1,st->cp0_regs[CP0_STATUS_REG]);
  for(i=(u_int)part;i<aot_nblocks;i+=(u_int)parts) {
    const struct aot_block *b=&aot_blocks[i];
    const u_int *words=aot_rom()+b->rom/4;
    u_int limit, len=b->slen*4, *at=block_source((int)b->addr,&limit), off=(u_int)(at-ram);
    int in_ram=off<AOT_RDRAM/4;
    blocks++;
    memcpy(saved,at,len); memcpy(at,words,len);
    if(in_ram) memcpy(pristine+off,words,len);
    aot_ck.from=b->addr; aot_ck.to=b->addr+len;
    aot_decode(b->addr,words); // its liveness
    for(k=aot_index_from(b->addr);k<aot_nentries&&aot_index[k].vaddr-b->addr<len;k++) {
      const struct aot_entry *e=&aot_index[k];
      unsigned long why[AOT_DROPS]={0};
      int got=0, bad=0, t, c;
      if(e->block!=i) continue;
      entries++;
      aot_random_state=((uint64_t)e->vaddr<<32|aot_entry_rom(b,e->vaddr))*0x9E3779B97F4A7C15ULL|1;
      for(t=0;t<trials*8&&got<trials;t++) {
        s0.r[0]=0;
        for(j=1;j<34;j++) s0.r[j]=aot_random_register();
        s0.r[29]=(int32_t)aot_random_pointer(); s0.r[31]=(int32_t)aot_random_pointer();
        for(j=0;j<32;j++) {
          u_int w[2]={aot_random_float(),aot_random_float()};
          if(aot_random()>>63) { double d=(double)(int32_t)aot_random()/65536.0; memcpy(w,&d,8); }
          memcpy(&s0.f[j],w,8);
        }
        s0.fcr31=(aot_random()>>63)?0x01000800:0x01800800;
        s0.cc=-(int)CLOCK_DIVIDER*600; s0.pc=e->vaddr;
        int r=aot_check_interpret(&s0,NULL,AOT_ALWAYS,&there), n=0, stale=0;
        // what a division by zero leaves is the block's to say, and it may make an address of it: then all of RDRAM is compared
        int whole=aot_ck.met&1;
        for(j=0;j<aot_ck.stores;j++) { touched[n++]=aot_ck.stored[j].at/4; touched[n++]=aot_ck.stored[j].at/4+1; }
        aot_check_undo();
        if(r<0) { why[-r]++; dropped[-r]++; continue; }
        aot_check_put(&s0);
        aot_check_enter(aot_code+b->code_off+e->clean_off);
        aot_check_get(&left);
        int inside=aot_ck.interrupted&&aot_check_inside(left.pc);
        for(j=0;j<n;j++) stored[j]=ram[touched[j]];
        for(j=0;j<n;j++) ram[touched[j]]=pristine[touched[j]];
        if(whole) {
          memcpy(after,ram,AOT_RDRAM);
          for(j=0;j<n;j++) after[touched[j]]=stored[j];
          memcpy(ram,pristine,AOT_RDRAM);
        }
        got++; ran++; looped+=inside!=0;
        uint64_t dead=inside?unneeded_reg[(left.pc-b->addr)/4]:0, dead_upper=inside?unneeded_reg_upper[(left.pc-b->addr)/4]:0;
        u_int ways=AOT_ALWAYS, classes;
        int off_way, d;
        for(;;) {
          r=aot_check_interpret(&s0,&left,ways,&there);
          classes=aot_ck.met;
          off_way=r!=1; d=!off_way&&aot_check_differs(&there,&left,dead,dead_upper,&stale,say,sizeof say);
          if(off_way) snprintf(say,sizeof say," it left for %08x at %d, where the interpreter never stood (%08x at %d);",left.pc,left.cc,there.pc,there.cc);
          for(j=0;j<n&&!off_way;j++) if(ram[touched[j]]!=stored[j]) {
            size_t used=strlen(say);
            if(used<sizeof say-60) snprintf(say+used,sizeof say-used," [%08x] %x, not %x;",0x80000000+touched[j]*4,stored[j],ram[touched[j]]);
            d=1;
          }
          if(whole&&!off_way&&memcmp(after,ram,AOT_RDRAM)) {
            for(z=0;after[z]==ram[z];z++);
            if(!d) snprintf(say,sizeof say," [%08x] %x, not %x;",0x80000000+z*4,after[z],ram[z]);
            d=1;
          }
          aot_check_undo();
          if((off_way||d)&&(classes&AOT_HILO)&&ways==AOT_ALWAYS) { ways|=AOT_HILO; continue; }
          break;
        }
        excused+=stale!=0;
        if(off_way||d) {
          differ++;
          if(!bad&&told++<100) fprintf(stderr,"new_dynarec AOT check: %08x (ROM %x) entered at %08x, left for %08x:%s\n",b->addr,b->rom,e->vaddr,left.pc,say);
          bad=1;
        } else for(c=0;c<AOT_CLASSES;c++) { // equal with the compiler's results for them: does it take each?
          int no=0;
          if(!(classes>>c&1)) continue;
          met[c]++;
          if(!(ways>>c&1)) continue; // equal with the interpreter's own
          r=aot_check_interpret(&s0,&left,ways&~(1u<<c),&other);
          d=r!=1||aot_check_differs(&other,&left,dead,dead_upper,&no,say,sizeof say);
          for(j=0;j<n&&!d;j++) if(ram[touched[j]]!=stored[j]) { snprintf(say,sizeof say," memory;"); d=1; }
          aot_check_undo();
          if(d&&apart[c]++<3) fprintf(stderr,"new_dynarec AOT check: %08x entered at %08x met %s, and with the interpreter's own result for it differs:%s\n",
            b->addr,e->vaddr,aot_class_name[c],r!=1?" it goes another way;":say);
        }
      }
      if(memcmp(ram,pristine,AOT_RDRAM)) {
        for(z=0;ram[z]==pristine[z];z++);
        bad=1; differ++;
        if(told++<100) fprintf(stderr,"new_dynarec AOT check: %08x (ROM %x) entered at %08x: a store the interpreter did not make: [%08x] %x\n",b->addr,b->rom,e->vaddr,0x80000000+z*4,ram[z]);
        memcpy(ram,pristine,AOT_RDRAM);
      }
      bad_entries+=bad!=0;
      if(!got) {
        never++;
        if(list) {
          fprintf(list,"%08x %x",e->vaddr,aot_entry_rom(b,e->vaddr));
          for(j=1;j<AOT_DROPS;j++) if(why[j]) fprintf(list,", %lu %s",why[j],aot_drop_name[j]);
          fputc('\n',list);
        }
      }
    }
    if(in_ram) memcpy(pristine+off,saved,len);
    memcpy(at,saved,len);
  }
  if(list) fclose(list);
  fprintf(stderr,"new_dynarec AOT check: part %d of %d: %lu blocks, %lu entries, %lu of them never run; %lu trials ran, %lu of them out of time inside the block, where %lu left a dead register stale\n",
    part,parts,blocks,entries,never,ran,looped,excused);
  for(j=1;j<AOT_DROPS;j++) fprintf(stderr,"new_dynarec AOT check: %lu trials dropped for %s\n",dropped[j],aot_drop_name[j]);
  for(j=0;j<AOT_CLASSES;j++) fprintf(stderr,"new_dynarec AOT check: %lu trials met %s; in %lu of them the interpreter's own result for it differs\n",met[j],aot_class_name[j],apart[j]);
  fprintf(stderr,"new_dynarec AOT check: %lu entries differ, in %lu trials\n",bad_entries,differ);
  fflush(stderr);
  _exit(bad_entries||outlived?3:0);
}
