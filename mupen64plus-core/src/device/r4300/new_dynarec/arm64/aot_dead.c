/* retro-trainer PLAN RT-132: two runs of one game compared by their RAM, in an RT_TRACE build only (aot_arm64.c includes
 * this file). An interrupt taken as a block jumps inside itself finds in memory only the registers the code there still
 * needs (do_ccstub, wb_needed_dirtys); the game's handler saves all of them in the thread's record, those that
 * hold an older value too. Which are old depends on where blocks are cut, so the JIT's RAM and an image's part there,
 * on words nothing reads. With M64P_DEAD_REGISTERS=clear each interrupt first clears every register that the
 * guest's own code, from where it was interrupted, writes before it reads, whatever way it goes (aot_dead). Then RAM is
 * equal on every frame, or the two runs differ in something that is read. Where no handler was entered the block goes
 * on from its own middle and may test its branch only then (do_ccstub), so the registers get their values back. */

/* What instruction w reads and writes, a bit a register, HI 32 and LO 33; its kind of jump: 0 none, 1 a branch, 2 a likely
 * one, 3 always taken; or -1 for a call, a return, a trap and whatever else is not followed: that reads all */
static int aot_reads_writes(u_int w, uint64_t *reads, uint64_t *writes)
{
  const uint64_t one=1, hi=one<<HIREG, lo=one<<LOREG;
  u_int op=w>>26, f=w&63, rs=w>>21&31, rt=w>>16&31;
  uint64_t s=one<<rs, t=one<<rt, d=one<<(w>>11&31);
  int jump=0;
  *reads=*writes=0;
  switch(op) {
  case 0x00:
    if(f==0x00||f==0x02||f==0x03||f==0x38||f==0x3a||f==0x3b||f==0x3c||f==0x3e||f==0x3f) { *reads=t; *writes=d; }
    else if(f==0x04||f==0x06||f==0x07||f==0x14||f==0x16||f==0x17||(f>=0x20&&f<=0x2f)) { *reads=s|t; *writes=d; }
    else if(f==0x10) { *reads=hi; *writes=d; }
    else if(f==0x12) { *reads=lo; *writes=d; }
    else if(f==0x11) { *reads=s; *writes=hi; }
    else if(f==0x13) { *reads=s; *writes=lo; }
    else if(f>=0x18&&f<=0x1f) { *reads=s|t; *writes=hi|lo; }
    else return -1;
    break;
  case 0x01:
    if(rt>3) return -1;
    *reads=s; jump=rt&2?2:1;
    break;
  case 0x02: jump=3; break;
  case 0x04: case 0x05: case 0x06: case 0x07: *reads=s|t; jump=w>>16==0x1000?3:1; break;
  case 0x14: case 0x15: case 0x16: case 0x17: *reads=s|t; jump=2; break;
  case 0x08: case 0x09: case 0x0a: case 0x0b: case 0x0c: case 0x0d: case 0x0e: case 0x18: case 0x19: *reads=s; *writes=t; break;
  case 0x0f: *writes=t; break;
  case 0x11: // moves to and from the FPU; the rest touch no such register
    if(rs<=2) *writes=t; else if(rs<=6) *reads=t; else if(rs==8) jump=w>>17&1?2:1;
    break;
  case 0x1a: case 0x1b: case 0x22: case 0x26: *reads=s|t; *writes=t; break; // the unaligned loads keep part of rt
  case 0x20: case 0x21: case 0x23: case 0x24: case 0x25: case 0x27: case 0x37: *reads=s; *writes=t; break;
  case 0x28: case 0x29: case 0x2a: case 0x2b: case 0x2c: case 0x2d: case 0x2e: case 0x3f: *reads=s|t; break;
  case 0x31: case 0x35: case 0x39: case 0x3d: *reads=s; break;
  default: return -1;
  }
  *reads&=~one; *writes&=~one; // r0
  return jump;
}

#define AOT_PLACES 1024 // more than any way to a call or a return passes: past it nothing is called dead
static uint64_t aot_dead(u_int from)
{
  static struct { u_int pc; uint64_t open; } seen[AOT_PLACES], todo[AOT_PLACES]; // open: neither read nor written yet on this way
  const uint64_t all=((uint64_t)1<<(LOREG+1))-2;
  uint64_t live=0;
  int places=0, n=1;
  todo[0].pc=from; todo[0].open=all;
  while(n) {
    u_int pc=todo[--n].pc, limit;
    uint64_t open=todo[n].open, reads, writes, slot_reads, slot_writes;
    while((open&=~live)!=0) {
      int k, jump;
      for(k=0;k<places&&seen[k].pc!=pc;k++);
      if(k<places&&!(open&~seen[k].open)) break; // been here, with these
      if(k==AOT_PLACES) return 0;
      if(k==places) { seen[k].pc=pc; seen[k].open=0; places++; }
      seen[k].open|=open;
      if(pc<0x80000000||pc>=0x80800000-8) { live|=open; break; }
      const u_int *w=block_source((int)pc,&limit);
      jump=aot_reads_writes(w[0],&reads,&writes);
      if(jump<0) { live|=open; break; }
      live|=open&reads; open&=~(reads|writes);
      if(!jump) { pc+=4; continue; }
      if(aot_reads_writes(w[1],&slot_reads,&slot_writes)!=0) { live|=open; break; } // a jump in a delay slot
      live|=open&slot_reads;
      if(jump!=3) {
        if(n==AOT_PLACES) return 0;
        todo[n].pc=pc+8; todo[n++].open=jump==2?open:open&~(slot_reads|slot_writes); // a likely branch not taken skips its slot
      }
      open&=~(slot_reads|slot_writes);
      pc=w[0]>>26==2?((pc+4)&0xf0000000)|(w[0]&0x3ffffff)<<2:pc+4+((u_int)(int)(short)w[0]<<2);
    }
  }
  return all&~live;
}

static int64_t *aot_dead_reg(struct new_dynarec_hot_state *st, int r) { return r==HIREG?&st->hi:r==LOREG?&st->lo:&st->regs[r]; }
static int64_t aot_dead_was[LOREG+1];
static uint64_t aot_dead_cleared;
static void aot_clear_dead(void)
{
  static int on=-1;
  struct new_dynarec_hot_state *st=&g_dev.r4300.new_dynarec_hot_state;
  if(on<0) { const char *how=getenv("M64P_DEAD_REGISTERS"); on=how&&!strcmp(how,"clear"); }
  if(!on) return;
  uint64_t dead=aot_dead((u_int)st->pcaddr);
  int r;
  for(r=1;r<=LOREG;r++) if(dead>>r&1) { int64_t *reg=aot_dead_reg(st,r); aot_dead_was[r]=*reg; *reg=0; }
  aot_dead_cleared=dead;
}

static void aot_dead_back(void)
{
  struct new_dynarec_hot_state *st=&g_dev.r4300.new_dynarec_hot_state;
  int r;
  if(!st->pending_exception) for(r=1;r<=LOREG;r++) if(aot_dead_cleared>>r&1) *aot_dead_reg(st,r)=aot_dead_was[r];
  aot_dead_cleared=0;
}
