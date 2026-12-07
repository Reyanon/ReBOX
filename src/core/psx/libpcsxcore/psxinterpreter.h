/* ReBOX: from pcsx_rearmed c8816799 as changed by ReSys12 (src/psx/libpcsxcore/psxinterpreter.h); the notice below is the original's. This file is part of ReBOX. GPL-2.0-or-later. */
#ifndef __PSXINTERPRETER_H__
#define __PSXINTERPRETER_H__

struct psxRegisters;
struct psxCP2Regs;

// get an opcode without triggering exceptions or affecting cache
u32 intFakeFetch(u32 pc);

// called by "new_dynarec"
void execI(struct psxRegisters *regs);
void intApplyConfig();
void MTC0(struct psxRegisters *regs, int reg, u32 val);

#endif // __PSXINTERPRETER_H__
