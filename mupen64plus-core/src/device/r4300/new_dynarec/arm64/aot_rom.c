/* retro-trainer PLAN RT-132: a game's AOT image made from its ROM alone, with no run of the game
 * behind it: so far the finder. aot_arm64.c includes this file, in an RT_TRACE build only. The "find" mode lists
 * every *entry* (an address in a block that code outside it may jump to) and exits the process.
 *
 * Where the code is. The ROM header names where the main program is loaded and starts. A game that
 * loads more code as it runs has a table of what it loads: rows of five words (its place in the ROM, its
 * address, the ends of its code, its data and its bss). M64P_AOT_TABLE is that table's place in the ROM, all
 * that is told of a game; without it the main program is all there is. Each row and the main program is a
 * *segment*. No row says where the main program's code ends: that is taken to be the last unconditional jump, with
 * its delay slot, before its first word that is no instruction. (What follows can be the RSP's microcode, whose
 * first words are.) Three pieces run nowhere near their neighbours and are searched alone: the boot code, the part
 * of itself it copies to 0x80000000, and the exception vectors.
 *
 * What is found (aot_find), closed until nothing is new. Each entry is decoded by the compiler's own
 * pass 1 (aot_decode), so there is no second copy of what an instruction is or where a branch goes:
 * - flow: a segment's start, a branch's target, the word after a branch's delay slot where the branch
 *   may fall through or return there, the word after a SYSCALL;
 * - built: an address that code makes with LUI and ADDIU or ORI; data: one that lies in a segment's
 *   data; gap: the first word of each stretch of code that nothing yet found runs over;
 * - float: the first COP1 instruction after an entry (or the branch whose delay slot it is), where the
 *   exception of a thread's first use of the FPU returns; status: the word after a write to Status or
 *   Count, where an interrupt it let in returns.
 * An address found in one segment may lead into any other that can be in memory with it, which is any
 * loaded at another address.
 */

enum { AOT_FLOW=1, AOT_BUILT, AOT_DATA, AOT_GAP, AOT_FLOAT, AOT_STATUS, AOT_WHYS };
static const char *const aot_why_name[AOT_WHYS]={"","flow","built","data","gap","float","status"};

#define AOT_SEGS 256
static struct aot_seg {
  char name[12];
  u_int rom, v, text, end; // its place in the ROM; its address, the end of its code and of its data
  int alone;
  const u_int *words;      // at v
  u_char *why, *run;       // by word of its code: how it was found an entry; found code runs over it
} aot_segs[AOT_SEGS];
static int aot_nsegs;

/* The compiler's passes 1 and 2 on the block at addr, whose words are `words`: slen, itype, source, ba, rt1, bt and
 * unneeded_reg are then that block's */
static void aot_decode(u_int addr, const u_int *words)
{
  aot_emit_source=(u_int*)words;
  aot_decode_only=1;
  AOT_CHECK(new_recompile_block_impl((int)addr)==0,"%08x does not decode",addr);
  aot_decode_only=0;
}

static int aot_jumps(int i)
{
  return itype[i]==UJUMP||itype[i]==RJUMP||itype[i]==CJUMP||itype[i]==SJUMP||itype[i]==FJUMP;
}

static struct aot_seg *aot_add_seg(const char *name, u_int rom, u_int v, u_int text, u_int end, int alone)
{
  AOT_CHECK(aot_nsegs<AOT_SEGS,"more than %d segments",AOT_SEGS);
  AOT_CHECK(!((rom|v|text)&3)&&text>v&&end>=text&&rom+(end-v)<=(u_int)g_rom_size,
    "segment %s is no part of the ROM: %x at %08x to %08x, %08x",name,rom,v,text,end);
  struct aot_seg *s=&aot_segs[aot_nsegs++];
  u_int n=(text-v)/4;
  snprintf(s->name,sizeof s->name,"%s",name);
  s->rom=rom; s->v=v; s->text=text; s->end=end; s->alone=alone; s->words=aot_rom()+rom/4;
  s->why=(u_char*)calloc(n,2);
  AOT_CHECK(s->why,"out of memory");
  s->run=s->why+n;
  return s;
}

static int aot_is_instruction(u_int w)
{
  return r4300_get_idec(w)->opcode!=R4300_OP_RESERVED;
}

// a jump that is always taken: J, JAL, JR, JALR, and BEQ of r0 with itself
static int aot_always(u_int w)
{
  return w>>27==1||(w>>26==0&&((w&63)==8||(w&63)==9))||w>>16==0x1000;
}

static void aot_add_segs(void)
{
  const u_int *rom=aot_rom();
  const char *at=getenv("M64P_AOT_TABLE");
  u_int size=(u_int)g_rom_size, v=rom[2], end=v+0x100000, k, row;
  char name[12];
  AOT_CHECK(size>0x1000&&v>>28==8,"the ROM's header starts the game at %08x",v);
  if(end-v>size-0x1000) end=v+size-0x1000; // the boot code loads 1 MB, or the rest of the ROM
  if(at&&*at) {
    u_int table=(u_int)strtoul(at,NULL,0), first=~0u;
    AOT_CHECK(table&&!(table&3),"M64P_AOT_TABLE=%s is no place in the ROM",at);
    for(row=0;table+20*(row+1)<=size;row++) {
      const u_int *r=rom+table/4+5*row;
      if(r[0]<0x1000||r[0]>=size||r[1]>>24!=0x80) break;
      if(r[0]<first) first=r[0];
      if(r[2]<=r[1]) continue; // no code
      snprintf(name,sizeof name,"%06x",r[0]);
      aot_add_seg(name,r[0],r[1],r[2],r[3],0);
    }
    AOT_CHECK(row,"no table at %#x in the ROM",table);
    if(first-0x1000<end-v) end=v+first-0x1000; // what the table loads follows the main program
  }
  for(k=0;v+4*k<end&&aot_is_instruction(rom[0x1000/4+k]);k++);
  while(k>=2&&!aot_always(rom[0x1000/4+k-2])) k--;
  AOT_CHECK(k>=2,"the main program holds no code");
  struct aot_seg *main_seg=aot_add_seg("main",0x1000,v,v+4*k,end,0);
  /* The boot code (IPL3) runs from the RSP's memory and copies the rest of itself, from ROM 0x4c0 on, to
     0x80000000: measured of the boot code Sin & Punishment has, one many games share */
  aot_add_seg("boot",0x40,0xa4000040,0xa4001000,0xa4001000,1);
  aot_add_seg("boot2",0x4c0,0x80000000,0x80000000+0x1000-0x4c0,0x80000000+0x1000-0x4c0,1);
  /* The exception vectors: libultra copies its preamble (LUI k0, ADDIU k0,k0, JR k0, NOP) to each */
  for(k=0;k+4<=(main_seg->text-main_seg->v)/4;k++) {
    const u_int *w=main_seg->words+k;
    if(w[0]>>16!=0x3c1a||w[1]>>16!=0x275a||w[2]!=0x03400008||w[3]) continue;
    for(row=0;row<4;row++) {
      static const u_int to[4]={0x80000000,0x80000080,0x80000100,0x80000180};
      snprintf(name,sizeof name,"vector%x",to[row]&0xfff);
      aot_add_seg(name,0x1000+4*k,to[row],to[row]+16,to[row]+16,1);
    }
  }
}

/**** the finder ****/
static struct aot_found { int seg; u_int k; } *aot_todo;
static size_t aot_todo_n, aot_todo_cap;

static int aot_beside(int i, int j)
{
  if(i==j) return 1;
  return !aot_segs[i].alone&&!aot_segs[j].alone&&aot_segs[i].v!=aot_segs[j].v;
}

static void aot_lead(int from, u_int x, int why)
{
  int j;
  if(x&3) return;
  for(j=0;j<aot_nsegs;j++) {
    struct aot_seg *s=&aot_segs[j];
    if(x<s->v||x>=s->text||!aot_beside(from,j)) continue;
    u_int k=(x-s->v)/4;
    if(s->why[k]) continue;
    s->why[k]=(u_char)why;
    if(aot_todo_n==aot_todo_cap) {
      aot_todo_cap=aot_todo_cap?aot_todo_cap*2:4096;
      aot_todo=(struct aot_found*)realloc(aot_todo,aot_todo_cap*sizeof *aot_todo);
      AOT_CHECK(aot_todo,"out of memory");
    }
    aot_todo[aot_todo_n].seg=j; aot_todo[aot_todo_n++].k=k;
  }
}

/* The straight run of code from an entry to its first unconditional jump: what it leads to, and what it runs over */
static void aot_walk(int seg, u_int k)
{
  struct aot_seg *s=&aot_segs[seg];
  u_int x=s->v+4*k, n=(s->text-s->v)/4, ran;
  int i=0, first_float=1, go_on=1;
  aot_decode(x,s->words+k);
  while(i<slen&&k+(u_int)i<n) {
    u_int pc=x+4*(u_int)i, w=source[i];
    int jump=aot_jumps(i);
    if(first_float&&(aot_is_cop1(w)||(jump&&aot_is_cop1(source[i+1])))) { aot_lead(seg,pc,AOT_FLOAT); first_float=0; }
    if(w>>21==0x204&&((w>>11&31)==CP0_COUNT_REG||(w>>11&31)==CP0_STATUS_REG)) { aot_lead(seg,pc+4,AOT_STATUS); first_float=1; }
    if(jump) {
      int always=itype[i]==UJUMP||itype[i]==RJUMP||w>>16==0x1000;
      if(itype[i]!=RJUMP) aot_lead(seg,(u_int)ba[i],AOT_FLOW);
      if(!always||rt1[i]) aot_lead(seg,pc+8,AOT_FLOW);
      i+=2;
      if(always) { go_on=0; break; }
      continue;
    }
    i++;
    if(w==0x42000018) { go_on=0; break; } // ERET
    if(itype[i-1]==SYSCALL) aot_lead(seg,pc+4,AOT_FLOW);
  }
  if(go_on) aot_lead(seg,x+4*(u_int)i,AOT_FLOW); // the compiler ends the block here
  for(ran=k;ran<n&&ran<k+(u_int)i;ran++) s->run[ran]=1;
}

static void aot_close(void)
{
  while(aot_todo_n) { struct aot_found f=aot_todo[--aot_todo_n]; aot_walk(f.seg,f.k); }
}

static void aot_find(void)
{
  int j, more;
  u_int k;
  for(j=0;j<aot_nsegs;j++) if(aot_segs[j].alone||!strcmp(aot_segs[j].name,"main")) aot_lead(j,aot_segs[j].v,AOT_FLOW);
  aot_close();
  for(j=0;j<aot_nsegs;j++) {
    struct aot_seg *s=&aot_segs[j];
    u_int hi[32], have=0;
    if(s->alone) continue;
    for(k=0;k<(s->text-s->v)/4;k++) { // a register keeps its LUI until its next: more than runs, never less
      u_int w=s->words[k], op=w>>26, rs=w>>21&31, rt=w>>16&31;
      if(op==0x0f) { hi[rt]=w<<16; have|=1u<<rt; }
      else if((op==0x09||op==0x0d)&&(have>>rs&1)) aot_lead(j,hi[rs]+(op==0x09?(u_int)(int)(short)w:(w&0xffff)),AOT_BUILT);
    }
  }
  aot_close();
  for(j=0;j<aot_nsegs;j++) {
    struct aot_seg *s=&aot_segs[j];
    if(!s->alone) for(k=(s->text-s->v)/4;k<(s->end-s->v)/4;k++) aot_lead(j,s->words[k],AOT_DATA);
  }
  aot_close();
  do {
    more=0;
    for(j=0;j<aot_nsegs;j++) {
      struct aot_seg *s=&aot_segs[j];
      u_int n=(s->text-s->v)/4;
      if(s->alone) continue;
      for(k=0;k<n;k++) {
        if(s->run[k]||!s->words[k]) continue;
        if(!s->why[k]) { aot_lead(j,s->v+4*k,AOT_GAP); more=1; }
        while(k<n&&!s->run[k]) k++;
      }
    }
    aot_close();
  } while(more);
}

/* The list of what was found: a line an entry (its segment, address, place in the ROM and class), then `#`
 * lines that count */
static void aot_write_found(const char *path)
{
  FILE *f=fopen(path,"w");
  unsigned long all[AOT_WHYS]={0}, words=0;
  int j, y;
  u_int k;
  AOT_CHECK(f,"cannot write %s",path);
  for(j=0;j<aot_nsegs;j++) {
    struct aot_seg *s=&aot_segs[j];
    unsigned long n=0;
    for(k=0;k<(s->text-s->v)/4;k++) if(s->why[k]) {
      fprintf(f,"%s %08x %x %s\n",s->name,s->v+4*k,s->rom+4*k,aot_why_name[s->why[k]]);
      all[s->why[k]]++; n++;
    }
    fprintf(f,"# %s: ROM %x, code %08x to %08x, data to %08x, %lu entries\n",s->name,s->rom,s->v,s->text,s->end,n);
    if(!s->alone) words+=(s->text-s->v)/4;
  }
  fprintf(f,"# %d segments, %lu words of code;",aot_nsegs,words);
  for(y=1;y<AOT_WHYS;y++) fprintf(f," %s %lu",aot_why_name[y],all[y]);
  fputc('\n',f);
  fclose(f);
}

static void aot_find_all(void)
{
  AOT_CHECK(aot_cfg.log,"find needs a file to write its list to");
  using_tlb=0; stop_after_jal=1; // as an image's blocks are compiled
  aot_add_segs();
  aot_find();
  aot_write_found(aot_cfg.log);
  fflush(stderr);
  _exit(0);
}
