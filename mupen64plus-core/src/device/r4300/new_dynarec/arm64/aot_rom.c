/* retro-trainer PLAN RT-132: a game's AOT image made from its ROM alone, with no run of the game
 * behind it. aot_arm64.c includes this file, in an RT_TRACE build only. The "emit" mode finds every
 * *entry* (an address in a block that code outside it may jump to), compiles blocks until each has one,
 * checks what it made and writes it.
 *
 * Where the code is. The ROM header names where the main program is loaded and starts. A game that
 * loads more code as it runs has a table of what it loads: rows of five words (its place in the ROM, its
 * address, the ends of its code, its data and its bss). M64P_AOT_TABLE is that table's place in the ROM, all
 * that is told of a game; without it the main program is all there is. Each row and the main program is a
 * *segment*. No row says where the main program's code ends: that is taken to be the last unconditional jump, with
 * its delay slot, before its first word that is no instruction. (The RSP's microcode can follow
 * it, and begins with words that are instructions here too: that much of it is taken for code, which costs space alone.) Three pieces run nowhere near their neighbours and are searched alone: the boot code, the part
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
 *
 * Homes. In each segment the entries are taken in address order, and one that no block compiled so far
 * can be entered at starts a block. An entry's home is the first block that can be entered at it, so it is
 * a function of the ROM alone and there is one. (The compiler *restricts* some entries: they expect a
 * register to hold a 32-bit value, which an ordinary jump can't promise. Such an address starts a block of
 * its own.) */

enum { AOT_FLOW=1, AOT_BUILT, AOT_DATA, AOT_GAP, AOT_FLOAT, AOT_STATUS, AOT_WHYS };
static const char *const aot_why_name[AOT_WHYS]={"","flow","built","data","gap","float","status"};

#define AOT_SEGS 256
static struct aot_seg {
  char name[12];
  u_int rom, v, text, end; // its place in the ROM; its address, the end of its code and of its data
  int alone;
  const u_int *words;      // at v
  u_char *why, *run, *held;// by word of its code: how it was found an entry; found code runs over it; a block holds it
  u_int *home;             // the number of its home block + 1
} aot_segs[AOT_SEGS];
static int aot_nsegs;

/* M64P_AOT_RED=<name>: a fault made on purpose, which the checks must name */
static int aot_red(const char *name)
{
  const char *red=getenv("M64P_AOT_RED");
  return red&&!strcmp(red,name);
}

static u_int aot_emit_buffer[MAXBLOCK+64];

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
  s->why=(u_char*)calloc(n,3); s->home=(u_int*)calloc(n,4);
  AOT_CHECK(s->why&&s->home,"out of memory");
  s->run=s->why+n; s->held=s->run+n;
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

/* M64P_AOT_DIVISIONS, for the block check: a segment no game has, a block for each multiply and divide with each way
 * it can have r0 or a constant 0 for an operand (few games hold any of those), its words put over the
 * end of the ROM in memory. The image made with it is for the check alone, whose process puts them there too. */
#define AOT_DIVISION_WORDS 6
#define AOT_DIVISIONS 48
static u_int aot_divisions_rom(void)
{
  return ((u_int)g_rom_size&~0xfffu)-0x1000;
}

static int aot_write_divisions(void)
{
  static const u_int operands[6]={4<<21|5<<16,4<<21,5<<16,0,4<<21|4<<16,4<<21|5<<16}; // a0 and a1, r0 for one or both, a0 twice
  const char *on=getenv("M64P_AOT_DIVISIONS");
  u_int *to=(u_int*)aot_rom()+aot_divisions_rom()/4, k;
  if(!on||!*on) return 0;
  for(k=0;k<AOT_DIVISIONS;k++,to+=AOT_DIVISION_WORDS) {
    to[0]=k/8==5?0x24050000:0;     // ADDIU a1,r0,0: a divisor the compiler knows
    to[1]=operands[k/8]|(0x18+k%8);
    to[2]=0x1012; to[3]=0x1810;    // MFLO v0; MFHI v1
    to[4]=0x03e00008; to[5]=0;     // JR ra
  }
  return 1;
}

static void aot_add_segs(void)
{
  const u_int *rom=aot_rom();
  const char *at=getenv("M64P_AOT_TABLE");
  u_int size=(u_int)g_rom_size, v=rom[2], end=v+0x100000, k, row;
  char name[12];
  if(aot_write_divisions()) aot_add_seg("divide",aot_divisions_rom(),0x807f0000,0x807f0000+4*AOT_DIVISIONS*AOT_DIVISION_WORDS,0x807f0000+4*AOT_DIVISIONS*AOT_DIVISION_WORDS,1);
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
  return !aot_segs[i].alone&&!aot_segs[j].alone&&aot_segs[i].v!=aot_segs[j].v&&!aot_red("one-segment");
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
  for(j=0;j<aot_nsegs;j++) if(!strcmp(aot_segs[j].name,"divide")) for(k=0;k<AOT_DIVISIONS;k++) aot_lead(j,aot_segs[j].v+4*AOT_DIVISION_WORDS*k,AOT_FLOW);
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
  if(aot_red("no-gaps")) return;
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

/**** the image being written ****/
static struct aot_out { char *p; size_t n, cap; } aot_out_code, aot_out_blocks, aot_out_index, aot_out_exits;
struct aot_exit { int seg; u_int from, to; }; // a place a block may leave for

static void aot_append(struct aot_out *o, const void *p, size_t n)
{
  if(o->n+n>o->cap) {
    o->cap=(o->n+n)*2;
    o->p=(char*)realloc(o->p,o->cap);
    AOT_CHECK(o->p,"out of memory");
  }
  memcpy(o->p+o->n,p,n);
  o->n+=n;
}

static void aot_emit_exit(int seg, u_int to)
{
  struct aot_exit e={seg,start,to};
  aot_append(&aot_out_exits,&e,sizeof e);
}

/* Compile the block at word k of the segment, add it to the image and make it the home of each entry of its that has none */
static void aot_emit_block(int seg, u_int k)
{
  struct aot_seg *s=&aot_segs[seg];
  u_int x=s->v+4*k, number=(u_int)(aot_out_blocks.n/sizeof(struct aot_block));
  int i, n;
  // the compiler sees the block's own words, the one after them, and zeros: no code depends on what follows
  aot_decode(x,s->words+k);
  n=slen;
  memset(aot_emit_buffer,0,sizeof aot_emit_buffer);
  memcpy(aot_emit_buffer,s->words+k,(size_t)(n+1)*4);
  if(aot_cfg.corrupt==x) { // a red receipt for the comparisons: the block's first ADDIU that writes a register adds one more
    for(i=0;i<n&&!(aot_emit_buffer[i]>>26==0x09&&(aot_emit_buffer[i]>>16&0x1f));i++);
    AOT_CHECK(i<n,"the block at %08x holds no ADDIU to corrupt",x);
    aot_emit_buffer[i]=(aot_emit_buffer[i]&0xffff0000)|((aot_emit_buffer[i]+1)&0xffff);
    fprintf(stderr,"new_dynarec AOT emit: corrupting %08x: word %d %08x -> %08x, on purpose\n",x,i,s->words[k+(u_int)i],aot_emit_buffer[i]);
  }
  aot_emit_source=aot_emit_buffer;
  aot_entry_count=0;
  AOT_CHECK(new_recompile_block_impl((int)x)==0&&slen==n,"%08x compiles as %d words, and decodes as %d",x,slen,n);
  struct aot_block b={x,s->rom+4*k,(u_int)n,(u_int)aot_out_code.n,(u_int)(aot_block_end-aot_block_begin)};
  aot_append(&aot_out_code,aot_block_begin,b.code_len);
  if(aot_red("host-address")) *(u_int*)(aot_out_code.p+b.code_off)^=(u_int)((uintptr_t)aot_block_begin>>14);
  aot_append(&aot_out_blocks,&b,sizeof b);
  for(i=0;i<aot_entry_count;i++) {
    const struct aot_entry_point *e=&aot_entries[i];
    u_int at=(e->vaddr-s->v)/4;
    AOT_CHECK(!(e->vaddr==x&&e->reg32),"the block at %08x can't be entered at its own start",x);
    if(e->reg32||e->vaddr>=s->text||!s->why[at]) continue;
    if(s->home[at]&&!(e->vaddr==x&&aot_red("two-homes"))) continue;
    s->home[at]=number+1;
    struct aot_entry out={e->vaddr,number,(u_int)(e->dirty-aot_block_begin),(u_int)(e->clean-aot_block_begin)};
    aot_append(&aot_out_index,&out,sizeof out);
  }
  for(i=0;i<n&&k+(u_int)i<(s->text-s->v)/4;i++) s->held[k+(u_int)i]=1;
  for(i=0;i<linkcount;i++) if(!link_addr[i][2]) aot_emit_exit(seg,(u_int)link_addr[i][1]);
  for(i=0;i<n;i++) if(aot_jumps(i)&&rt1[i]) aot_emit_exit(seg,x+4*(u_int)i+8); // where the call returns
}

static int aot_index_cmp(const void *a, const void *b)
{
  const struct aot_entry *x=(const struct aot_entry *)a, *y=(const struct aot_entry *)b;
  const struct aot_block *blocks=(const struct aot_block*)aot_out_blocks.p;
  if(x->vaddr!=y->vaddr) return x->vaddr<y->vaddr?-1:1;
  u_int p=aot_entry_rom(&blocks[x->block],x->vaddr), q=aot_entry_rom(&blocks[y->block],y->vaddr);
  return p!=q?(p<q?-1:1):x->block<y->block?-1:x->block>y->block;
}

/* What an image made from the ROM owes: each place a block may leave for that is code has a home in every
 * segment that may be there, and is not the code only of segments that can't be; and each word of code but
 * zeros is in a block. The number that are not. */
static unsigned long aot_check_whole(void)
{
  const struct aot_exit *e=(const struct aot_exit*)aot_out_exits.p, *end=e+aot_out_exits.n/sizeof *e;
  unsigned long homeless=0, astray=0, bare=0, nowhere=0;
  int j;
  u_int k;
  for(;e<end;e++) {
    int code=0, elsewhere=0;
    for(j=0;j<aot_nsegs;j++) {
      struct aot_seg *s=&aot_segs[j];
      if(e->to<s->v||e->to>=s->text) continue;
      if(!aot_beside(e->seg,j)) { elsewhere=1; continue; }
      code=1;
      if(!s->home[(e->to-s->v)/4]&&homeless++<10)
        fprintf(stderr,"new_dynarec AOT emit: the block at %08x of %s leads to %08x of %s, which has no home\n",e->from,aot_segs[e->seg].name,e->to,s->name);
    }
    if(!code&&elsewhere&&astray++<10) fprintf(stderr,"new_dynarec AOT emit: the block at %08x of %s leads to %08x, which is code only of what cannot be there with it\n",e->from,aot_segs[e->seg].name,e->to);
    if(!code&&!elsewhere&&nowhere++<10) fprintf(stderr,"new_dynarec AOT emit: the block at %08x of %s leads to %08x, where no code is known\n",e->from,aot_segs[e->seg].name,e->to);
  }
  for(j=0;j<aot_nsegs;j++) {
    struct aot_seg *s=&aot_segs[j];
    if(s->alone) continue;
    for(k=0;k<(s->text-s->v)/4;k++) if(!s->held[k]&&s->words[k]&&bare++<10)
      fprintf(stderr,"new_dynarec AOT emit: %08x of %s (%08x) is in no block\n",s->v+4*k,s->name,s->words[k]);
  }
  fprintf(stderr,"new_dynarec AOT emit: of %lu places blocks leave for, %lu have no home, %lu are code only of what cannot be there and %lu are no known code; %lu words of code are in no block\n",
    (unsigned long)(aot_out_exits.n/sizeof *e),homeless,astray,nowhere,bare);
  return homeless+astray+bare;
}

static void aot_write(const char *path, const char *what, const void *const *parts, const size_t *sizes, int n)
{
  char name[4096];
  int i;
  snprintf(name,sizeof name,"%s.%s",path,what);
  FILE *f=fopen(name,"wb");
  AOT_CHECK(f,"cannot write %s",name);
  for(i=0;i<n;i++) AOT_CHECK(fwrite(parts[i],1,sizes[i],f)==sizes[i],"short write %s",name);
  AOT_CHECK(fclose(f)==0,"short write %s",name);
}

/* Make the image aot_cfg.image (.code and .meta) from the ROM, and the list of what was found where aot_cfg.log
 * names one, then exit the process: 0 when the image was written, 3 when it failed a check, with no image left behind. */
static void aot_emit_all(void)
{
  const char *outp=aot_cfg.image, *gap;
  char path[4096], why[512], cu[37], eu[37], rm[37];
  struct aot_image_header h;
  u_int k, starts=0;
  int j;
  AOT_CHECK(outp,"emit needs an image to write");
  snprintf(path,sizeof path,"%s.code",outp); unlink(path);
  snprintf(path,sizeof path,"%s.meta",outp); unlink(path);
  using_tlb=0; stop_after_jal=1; // what every block of an image is compiled for
  aot_add_segs();
  aot_find();
  if(aot_cfg.log) aot_write_found(aot_cfg.log);
  for(j=0;j<aot_nsegs;j++) {
    struct aot_seg *s=&aot_segs[j];
    for(k=0;k<(s->text-s->v)/4;k++) {
      if(!s->why[k]||(s->home[k]&&!(aot_red("two-homes")&&++starts==1000))) continue;
      if(aot_red("lost-entry")&&++starts==1000) continue;
      aot_emit_block(j,k);
    }
  }
  qsort(aot_out_index.p,aot_out_index.n/sizeof(struct aot_entry),sizeof(struct aot_entry),aot_index_cmp);
  AOT_CHECK(!aot_header(&h,(u_int)(aot_out_blocks.n/sizeof(struct aot_block)),(u_int)aot_out_code.n,aot_cfg.has_core_uuid?aot_cfg.core_uuid:NULL),
    "this core has no LC_UUID or the ROM no MD5, so the image could name neither");
  aot_layout_hash(&gap);
  AOT_CHECK(!gap,"AOT_HOT_STATE lists no member before %s, which new_dynarec_hot_state has: add it",gap);
  fprintf(stderr,"new_dynarec AOT emit: %d segments; %lu blocks, %lu entries, %lu bytes of code, %lu of records; compiled at %p\n",aot_nsegs,
    (unsigned long)h.nblocks,(unsigned long)(aot_out_index.n/sizeof(struct aot_entry)),(unsigned long)aot_out_code.n,
    (unsigned long)(sizeof h+aot_out_blocks.n+aot_out_index.n),(void*)base_addr);
  int bad=aot_check_whole()!=0;
  // the reader's own checks, on the bytes it will read
  struct aot_out meta={0};
  aot_append(&meta,&h,sizeof h); aot_append(&meta,aot_out_blocks.p,aot_out_blocks.n); aot_append(&meta,aot_out_index.p,aot_out_index.n);
  if(aot_read_meta((const u_int*)meta.p,meta.n/4,&h,why,sizeof why)) { fprintf(stderr,"new_dynarec AOT emit: %s\n",why); bad=1; }
  if(bad) { fprintf(stderr,"new_dynarec AOT emit: no image written\n"); fflush(stderr); _exit(3); }
  aot_format_uuid(h.core_uuid,cu); aot_format_uuid(h.emit_uuid,eu); aot_format_uuid(h.rom_md5,rm);
  const void *code[1]={aot_out_code.p}, *records[1]={meta.p};
  aot_write(outp,"code",code,&aot_out_code.n,1);
  aot_write(outp,"meta",records,&meta.n,1);
  fprintf(stderr,"new_dynarec AOT emit: an image for core %s and the ROM %s, emitted by core %s\n",cu,rm,eu);
  fflush(stderr);
  _exit(0);
}
