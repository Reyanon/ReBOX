/*
  ReST-V: fast memory helpers for the devmiyax ARM dynarec. This file is part of ReBOX. GPL-2.0-or-later.
  The block templates call the getmem and setmem pointers through function pointers (r0 = address, r1 = value).
  These handle the high work RAM region 0x06000000-0x060FFFFF (and its cache-through mirror 0x26000000) directly, send on-chip module
  addresses (0xFFFFFE00-) straight to Onchip* (as MappedMemory* does), handle purge-region
  accesses without memory effects, and tail-call the original C functions (memGetX and memSetX
  in DynarecSh2CInterface.cpp) for the remaining regions.
  Stores also go to the C function when the 32-byte chunk holds compiled code (rstv_code_chunk),
  so self-modifying code is still caught by setDirty exactly as before.
  HighWram layout is T2 (16-bit native words): long = word-swapped, byte = address ^ 1.
  Only r0-r3 and r12 are used (caller-saved), like the C functions.
*/
.syntax unified
.arm
.text
.align 4

/* not high work RAM: on-chip modules (0xFFFFFE00-0xFFFFFFFF) go straight to Onchip*, the rest to the C function.
   The cache-through mirror 0x26000000 is high work RAM too (fhboxers' sound driver reads its tables there) */
.macro HIGH_CHECK slow onchip alt=none low=0 bios=0 v1=0
  lsr r12, r0, #20
  bic r12, r12, #0x200
  cmp r12, #0x060
  beq 1f
.if \v1                        @ ReBOX: VDP1 RAM (0x05C00000-0x05C7FFFF and the 0x25C00000 mirror; checked at 8)
  cmp r12, #0x05C
  beq 8f
.endif
.if \low                       @ ReBOX: low work RAM (0x00200000-0x002FFFFF and the 0x20200000 mirror)
  cmp r12, #0x002
  beq 6f
.endif
.if \bios                      @ ReBOX: the BIOS ROM (0x00000000-0x000FFFFF and the 0x20000000 mirror)
  cmp r12, #0
  beq 7f
.endif
.ifc \alt,cart                  @ ReBOX: the cartridge ROM (0x02000000-0x03FFFFFF and the 0x22000000 mirror)
  lsr r3, r12, #5
  cmp r3, #1
  beq 5f
.endif
.ifc \alt,vdp2                  @ ReBOX: VDP2 VRAM (0x05E00000-0x05EFFFFF and the 0x25E00000 mirror)
  cmp r12, #0x05E
  beq 5f
.endif
  @ Purge regions (address >> 29 == 2 or 5): all-ones reads, discarded stores,
  @ no wait cycles, as MappedMemory*. DIE HARD clears these before DMA uploads.
  lsr r3, r0, #29
  cmp r3, #2
  cmpne r3, #5
.ifc \slow,memGetByte
  moveq r0, #0xFF
.endif
.ifc \slow,memGetWord
  movweq r0, #0xFFFF
.endif
.ifc \slow,memGetLong
  mvneq r0, #0
.endif
  bxeq lr
  cmn r0, #0x200
  bcc \slow
  bfc r0, #9, #23
  b \onchip
1:
  tst r0, #0x20000000         @ cache-through: 2 wait cycles, as memGet*/memSet* add them
  beq 2f
  ldr r12, [r7, #136]
  ldr r3, [r12]
  add r3, r3, #2
  str r3, [r12]
2:
.endm

/* ReBOX: cartridge ROM reads as ROMSTVCs0Read* does them (rom[addr & 0x1FFFFFF], big-endian), only while
   rstv_mf.cart is set (the plain ST-V ROM board, no 315-5838 ports: rstv_mf_setup in DynarecSh2CInterface.cpp) and the
   access is aligned; the wait cycles as GET_MEM_CYCLE_R adds them (24 for 0x020xxxxx, else 0). Else the C function. */
.macro CART_READ slow amask
5:
  ldr r12, =rstv_mf
  ldr r12, [r12]
  cmp r12, #0
  beq \slow
.if \amask
  tst r0, #\amask
  bne \slow
.endif
  lsr r3, r0, #20
  bic r3, r3, #0x200
  cmp r3, #0x020
  bne 4f
  ldr r2, [r7, #136]
  ldr r3, [r2]
  add r3, r3, #24
  str r3, [r2]
4:
  bfc r0, #25, #7
.endm

/* ReBOX: VDP2 VRAM stores as Vdp2RamWrite* does them (the bank's updated flag, the 4 KB page's stamp, the T1
   store at addr & 0x7FFFF) with GET_MEM_CYCLE_W's wait cycles (getVramCycle), while rstv_mf.vram is set, the access is
   aligned and the slave SH-2 is not on its own thread (the C path takes the I/O lock then). Leaves r12 = VRAM, r0 = offset */
.macro VDP2_WRITE slow amask
5:
  ldr r12, =rstv_mf
  ldr r3, [r12, #4]
  cmp r3, #0
  beq \slow
.if \amask
  tst r0, #\amask
  bne \slow
.endif
  ldr r3, =rstv_slave_on
  ldr r3, [r3]
  cmp r3, #0
  bne \slow
  ldr r2, [r12, #8]
  ldr r2, [r2]                @ yabsys.LineCount
  ldr r3, [r12, #12]
  ldr r3, [r3]                @ yabsys.VBlankLineCount
  cmp r2, r3
  movge r2, #2
  bge 4f
  tst r0, #0xC0000            @ (addr & 0xF0000) < 0x40000: cpu_cycle_a, else cpu_cycle_b
  ldreq r2, [r12, #16]
  ldrne r2, [r12, #20]
  ldr r2, [r2]
4:
  ldr r3, [r7, #136]
  ldr r12, [r3]
  add r12, r12, r2
  str r12, [r3]
  ldr r12, =rstv_mf
  bfc r0, #19, #13            @ addr & 0x7FFFF
  lsr r2, r0, #17
  add r2, r12, r2, lsl #2
  ldr r2, [r2, #32]           @ A0/A1/B0/B1_Updated
  mov r3, #1
  strb r3, [r2]
  ldr r2, [r12, #24]
  ldr r2, [r2]                @ rstv_vdp2_serial
  ldr r3, [r12, #28]          @ rstv_vdp2_page_stamp
  ldr r12, [r12, #4]          @ Vdp2Ram
  push {r1}
  lsr r1, r0, #12
  str r2, [r3, r1, lsl #2]
  pop {r1}
.endm

/* ReBOX: VDP1 RAM loads as Vdp1RamRead* do them (T1 layout, big-endian, addr & 0x7FFFF) with GET_MEM_CYCLE_R's
   50 wait cycles, while rstv_mf.vdp1 is set and the access is aligned (the frame buffer at 0x05C80000 goes to the C
   function). Leaves r12 = Vdp1Ram, r0 = offset */
.macro VDP1_READ slow amask
8:
  ldr r12, =rstv_mf
  ldr r12, [r12, #48]
  cmp r12, #0
  beq \slow
  tst r0, #0x80000
  bne \slow
.if \amask
  tst r0, #\amask
  bne \slow
.endif
  ldr r3, [r7, #136]
  ldr r2, [r3]
  add r2, r2, #50
  str r2, [r3]
  bfc r0, #19, #13
.endm

/* ReBOX: VDP1 RAM stores as Vdp1RamWrite* do them (the 4 KB page's stamp, the T1 store at addr & 0x7FFFF,
   vdp1_clock = 0) with GET_MEM_CYCLE_W's 2 wait cycles, while rstv_mf.vdp1 is set, the access is aligned, the slave
   SH-2 is not on its own thread and the harness' VDP1 store log (rstv_v1ramw_hi) is off. Leaves r12 = Vdp1Ram, r0 = offset */
.macro VDP1_WRITE slow amask
8:
  ldr r12, =rstv_mf
  ldr r3, [r12, #48]
  cmp r3, #0
  beq \slow
  tst r0, #0x80000
  bne \slow
.if \amask
  tst r0, #\amask
  bne \slow
.endif
  ldr r3, =rstv_slave_on
  ldr r3, [r3]
  ldr r2, =rstv_v1ramw_hi
  ldr r2, [r2]
  orrs r3, r3, r2
  bne \slow
  ldr r3, [r7, #136]
  ldr r2, [r3]
  add r2, r2, #2
  str r2, [r3]
  bfc r0, #19, #13
  ldr r2, [r12, #52]
  ldr r2, [r2]                @ rstv_vdp1_serial
  ldr r3, [r12, #56]          @ rstv_vdp1_page_stamp
  lsr r12, r0, #12
  str r2, [r3, r12, lsl #2]
  ldr r12, =rstv_mf
  ldr r3, [r12, #60]
  mov r2, #0
  str r2, [r3]                @ vdp1_clock
  ldr r12, [r12, #48]         @ Vdp1Ram
.endm

/* ReBOX: low work RAM loads as memGet* does them (T2 layout as high work RAM, 4 wait cycles through the
   cache-through mirror). Leaves r12 = LowWram, r0 = offset */
.macro LOW_READ
6:
  tst r0, #0x20000000
  beq 3f
  ldr r12, [r7, #136]
  ldr r3, [r12]
  add r3, r3, #4
  str r3, [r12]
3:
  ldr r12, =LowWram
  ldr r12, [r12]
  bfc r0, #20, #12
.endm

/* ReBOX: low work RAM stores as memSet* does them (7 wait cycles through the cache-through mirror) while no
   code was ever compiled there (rstv_low_code: memSet* would drop it from LookupTableLow) and the slave SH-2 is not on
   its own thread (memSet* takes the I/O lock then). Leaves r12 = LowWram, r0 = offset */
.macro LOW_WRITE slow
6:
  ldr r12, =rstv_low_code
  ldr r12, [r12]
  ldr r3, =rstv_slave_on
  ldr r3, [r3]
  orrs r12, r12, r3
  bne \slow
  tst r0, #0x20000000
  beq 3f
  ldr r12, [r7, #136]
  ldr r3, [r12]
  add r3, r3, #7
  str r3, [r12]
3:
  ldr r12, =LowWram
  ldr r12, [r12]
  bfc r0, #20, #12
.endm

/* ReBOX: BIOS ROM loads as MappedMemoryRead* does them (BiosRom[addr & 0x7FFFF], T2 layout) with
   GET_MEM_CYCLE_R's 16 wait cycles. Leaves r12 = BiosRom, r0 = offset */
.macro BIOS_READ
7:
  ldr r12, [r7, #136]
  ldr r3, [r12]
  add r3, r3, #16
  str r3, [r12]
  ldr r12, =BiosRom
  ldr r12, [r12]
  bfc r0, #19, #13
.endm

.global rstv_memGetLong
.type rstv_memGetLong, %function
rstv_memGetLong:
  HIGH_CHECK memGetLong, OnchipReadLong, cart, 1, 1, 1
  ldr r12, =HighWram
  ldr r12, [r12]
  bfc r0, #20, #12
  ldr r0, [r12, r0]
  ror r0, r0, #16
  bx lr
  CART_READ memGetLong, 3
  ldr r0, [r12, r0]
  rev r0, r0
  bx lr
  LOW_READ
  ldr r0, [r12, r0]
  ror r0, r0, #16
  bx lr
  BIOS_READ
  ldr r0, [r12, r0]
  ror r0, r0, #16
  bx lr
  VDP1_READ memGetLong, 3
  ldr r0, [r12, r0]
  rev r0, r0
  bx lr

.global rstv_memGetWord
.type rstv_memGetWord, %function
rstv_memGetWord:
  HIGH_CHECK memGetWord, OnchipReadWord, cart, 1, 1, 1
  ldr r12, =HighWram
  ldr r12, [r12]
  bfc r0, #20, #12
  ldrh r0, [r12, r0]
  bx lr
  CART_READ memGetWord, 1
  ldrh r0, [r12, r0]
  rev16 r0, r0
  bx lr
  LOW_READ
  ldrh r0, [r12, r0]
  bx lr
  BIOS_READ
  ldrh r0, [r12, r0]
  bx lr
  VDP1_READ memGetWord, 1
  ldrh r0, [r12, r0]
  rev16 r0, r0
  bx lr

.global rstv_memGetByte
.type rstv_memGetByte, %function
rstv_memGetByte:
  HIGH_CHECK memGetByte, OnchipReadByte, cart, 1, 1, 1
  ldr r12, =HighWram
  ldr r12, [r12]
  bfc r0, #20, #12
  eor r0, r0, #1
  ldrb r0, [r12, r0]
  bx lr
  CART_READ memGetByte, 0
  ldrb r0, [r12, r0]
  bx lr
  LOW_READ
  eor r0, r0, #1
  ldrb r0, [r12, r0]
  bx lr
  BIOS_READ
  eor r0, r0, #1
  ldrb r0, [r12, r0]
  bx lr
  VDP1_READ memGetByte, 0
  ldrb r0, [r12, r0]
  bx lr

.macro CODE_CHECK slow
  ldr r12, =rstv_code_chunk
  ubfx r2, r0, #5, #15
  ldrb r2, [r12, r2]
  cmp r2, #0
  bne \slow
.endm

.global rstv_memSetLong
.type rstv_memSetLong, %function
rstv_memSetLong:
  HIGH_CHECK memSetLong, OnchipWriteLong, vdp2, 1, 0, 1
  CODE_CHECK memSetLong
  ldr r12, =HighWram
  ldr r12, [r12]
  bfc r0, #20, #12
  ror r1, r1, #16
  str r1, [r12, r0]
  bx lr
  VDP2_WRITE memSetLong, 3
  rev r1, r1
  str r1, [r12, r0]
  bx lr
  LOW_WRITE memSetLong
  ror r1, r1, #16
  str r1, [r12, r0]
  bx lr
  VDP1_WRITE memSetLong, 3
  rev r1, r1
  str r1, [r12, r0]
  bx lr

.global rstv_memSetWord
.type rstv_memSetWord, %function
rstv_memSetWord:
  HIGH_CHECK memSetWord, OnchipWriteWord, vdp2, 1, 0, 1
  CODE_CHECK memSetWord
  ldr r12, =HighWram
  ldr r12, [r12]
  bfc r0, #20, #12
  strh r1, [r12, r0]
  bx lr
  VDP2_WRITE memSetWord, 1
  rev16 r1, r1
  strh r1, [r12, r0]
  bx lr
  LOW_WRITE memSetWord
  strh r1, [r12, r0]
  bx lr
  VDP1_WRITE memSetWord, 1
  rev16 r1, r1
  strh r1, [r12, r0]
  bx lr

.global rstv_memSetByte
.type rstv_memSetByte, %function
rstv_memSetByte:
  HIGH_CHECK memSetByte, OnchipWriteByte, vdp2, 1, 0, 1
  CODE_CHECK memSetByte
  ldr r12, =HighWram
  ldr r12, [r12]
  bfc r0, #20, #12
  eor r0, r0, #1
  strb r1, [r12, r0]
  bx lr
  VDP2_WRITE memSetByte, 0
  strb r1, [r12, r0]
  bx lr
  LOW_WRITE memSetByte
  eor r0, r0, #1
  strb r1, [r12, r0]
  bx lr
  VDP1_WRITE memSetByte, 0
  strb r1, [r12, r0]
  bx lr

.ltorg

/*
  ReST-V block chaining. Block exits (epilogue, PageFlip, delay-slot exits) jump here through
  tagSH2.chain with PC and COUNT already stored, r7 = state, r9 = count, the prologue's frame on the stack.
  If the next block can run right away (cycles left, no pending interrupt, last block not a loop block,
  next PC in high work RAM, compiled, not an idle-loop head) jump past its prologue; else return to Execute.
*/
.global rstv_chain
.type rstv_chain, %function
rstv_chain:
  ldr r0, [r7, #136]          @ memory wait cycles of the C memory functions
  ldr r1, [r0]
  cmp r1, #0
  beq 1f
  add r9, r9, r1
  mov r1, #0
  str r1, [r0]
  str r9, [r7, #((16+3+4)*4)]
1:
  ldr r2, [r7, #128]          @ exitcount
  cmp r9, r2
  bhs 9f
  ldr r0, [r7, #(16*4)]       @ SR
  and r0, r0, #0xF0
  ldr r1, [r7, #((16+3+5)*4)] @ ICOUNT
  cmp r0, r1
  blo 9f                      @ interrupt pending
  ldr r0, [r7, #160]          @ the last block is a BLOCK_LOOP one: Execute checks for an infinite loop
  cmp r0, #0
  bne 9f
  ldr r8, [r7, #((16+3+3)*4)] @ PC
  lsr r0, r8, #20
  cmp r0, #0x060
  bne 5f
  ubfx r0, r8, #1, #19
  ldr r1, [r7, #140]
6:
  ldr r2, [r1, r0, lsl #2]
  cmp r2, #0
  beq 9f
  ldr r3, [r7, #144]          @ (kept for rstv_chain_nc)
  str r2, [r7, #144]
  ldr r0, =rstv_act_pc
  str r8, [r0]
  ldr r0, =rstv_chain_trace_on  @ diag: first-seen chained PCs (rstv_chain_trace in DynarecSh2.cpp)
  ldr r0, [r0]
  cmp r0, #0
  beq 8f
  push {r0-r5, r12, lr}
  mov r0, r8
  mov r1, r7
  bl rstv_chain_trace
  pop {r0-r5, r12, lr}
8:
  ldr r0, =rstv_dyn_chain
  ldr r1, [r0]
  add r1, r1, #1
  str r1, [r0]
  cmp r2, #0                  @ carry set: a chained entry
  add r0, r2, #12             @ the last word of the prologue: the block's flags
  bx r0
9:
  pop {r3-r11, pc}
5:                            @ ReBOX: BIOS ROM blocks (0x000xxxxx, the 0x200xxxxx mirror; LookupTableRom)
  bic r0, r0, #0x200
  cmp r0, #0
  bne 9b
  tst r8, #0x80000            @ (the table's 512 KB)
  bne 9b
  ldr r0, =rstv_chain_rom     @ (0: off, or the table not where it is expected)
  ldr r0, [r0]
  cmp r0, #0
  beq 9b
  ubfx r0, r8, #1, #18
  ldr r1, [r7, #140]
  add r1, r1, #0x200000       @ LookupTableRom = LookupTable + 0x80000 entries + LookupParentTable
  add r1, r1, #4
  b 6b

@ rstv_chain without the sampler's block PC and the chain count (used unless the sampler or proffine is on)
.global rstv_chain_fast
.type rstv_chain_fast, %function
rstv_chain_fast:
  ldr r0, [r7, #136]
  ldr r1, [r0]
  cmp r1, #0
  beq 1f
  add r9, r9, r1
  mov r1, #0
  str r1, [r0]
  str r9, [r7, #((16+3+4)*4)]
1:
  ldr r2, [r7, #128]
  cmp r9, r2
  bhs 9f
  ldr r0, [r7, #(16*4)]
  and r0, r0, #0xF0
  ldr r1, [r7, #((16+3+5)*4)]
  cmp r0, r1
  blo 9f
  ldr r0, [r7, #160]          @ loopmark
  cmp r0, #0
  bne 9f
  ldr r8, [r7, #((16+3+3)*4)]
  lsr r0, r8, #20
  cmp r0, #0x060
  bne 5f
  ubfx r0, r8, #1, #19
  ldr r1, [r7, #140]
6:
  ldr r2, [r1, r0, lsl #2]
  cmp r2, #0                  @ (leaves the carry set: a chained entry)
  beq 9f
  ldr r3, [r7, #144]          @ (kept for rstv_chain_nc)
  str r2, [r7, #144]
  add r0, r2, #12
  bx r0
9:
  pop {r3-r11, pc}
5:                            @ ReBOX: BIOS ROM blocks (0x000xxxxx, the 0x200xxxxx mirror; LookupTableRom)
  bic r0, r0, #0x200
  cmp r0, #0
  bne 9b
  tst r8, #0x80000            @ (the table's 512 KB)
  bne 9b
  ldr r0, =rstv_chain_rom     @ (0: off, or the table not where it is expected)
  ldr r0, [r0]
  cmp r0, #0
  beq 9b
  ubfx r0, r8, #1, #18
  ldr r1, [r7, #140]
  add r1, r1, #0x200000       @ LookupTableRom = LookupTable + 0x80000 entries + LookupParentTable
  add r1, r1, #4
  b 6b

@ ReBOX: the chain read the flags in the headers of the last and the next block, a data cache line of their own
@ for every block (about 1300 blocks a frame in rsgun, 25000 entries). Now the last word of the prologue stands for them:
@ nothing, `str r7, [r7, #160]` in a BLOCK_LOOP block, `ldrcs pc, [r7, #164]` in a BLOCK_NOCHAIN one. The carry is set on a
@ chained entry and clear on one from Execute. Here: the block did not run, the last one is still the one before it.
@ (rstv_chain_ic below, off, still reads the headers and does not set loopmark.)
.global rstv_chain_nc
.type rstv_chain_nc, %function
rstv_chain_nc:
  str r3, [r7, #144]
  pop {r3-r11, pc}

@ slow path of a linked exit stub (r3 = the stub data: &rstv_link_gen, generation, PC, target block).
@ Same as rstv_chain; when it goes on to the next block it also fills the stub so the next exit jumps directly.
.global rstv_chain_ic
.type rstv_chain_ic, %function
rstv_chain_ic:
  mov ip, r3
  ldr r0, [r7, #136]
  ldr r1, [r0]
  cmp r1, #0
  beq 1f
  add r9, r9, r1
  mov r1, #0
  str r1, [r0]
  str r9, [r7, #((16+3+4)*4)]
1:
  ldr r2, [r7, #128]
  cmp r9, r2
  bhs 9f
  ldr r0, [r7, #(16*4)]
  and r0, r0, #0xF0
  ldr r1, [r7, #((16+3+5)*4)]
  cmp r0, r1
  blo 9f
  ldr r3, [r7, #144]
  add r3, r3, #1024 @ MAXBLOCKSIZE
  ldr r0, [r3, #12]
  tst r0, #1                  @ the block that ran is BLOCK_LOOP: back to Execute
  bne 9f
  ldr r8, [r7, #((16+3+3)*4)]
  lsr r0, r8, #20
  cmp r0, #0x060
  bne 9f
  ubfx r0, r8, #1, #19
  ldr r1, [r7, #140]
  ldr r2, [r1, r0, lsl #2]
  cmp r2, #0
  beq 9f
  add r3, r2, #1024 @ MAXBLOCKSIZE
  ldr r0, [r3, #12]
  tst r0, #4                  @ BLOCK_NOCHAIN
  bne 9f
  tst r0, #1                  @ BLOCK_LOOP target: not cached (Execute must see it)
  bne 2f
  ldr r1, [ip]
  ldr r1, [r1]
  str r1, [ip, #4]
  str r8, [ip, #8]
  str r2, [ip, #12]
2:
  str r2, [r7, #144]
  ldr r0, =rstv_act_pc
  str r8, [r0]
  add r0, r2, #16
  bx r0
9:
  pop {r3-r11, pc}

.global rstv_chain_off
.type rstv_chain_off, %function
rstv_chain_off:
  pop {r3-r11, pc}

.ltorg
