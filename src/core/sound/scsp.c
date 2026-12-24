/*  Yamaha YMF292-F SCSP. Ported from MAME src/devices/sound/scsp.cpp and scspdsp.cpp (BSD-3-Clause, copyright-holders:
    ElSemi, R. Belmont). See scsp.h.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "scsp.h"
#include "../rbx.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define SHIFT 12
#define LFO_SHIFT 8
#define FIX(v) ((uint32_t)((float)(1 << SHIFT) * (v)))
#define EG_SHIFT 16

//SLOT PARAMETERS
#define KEYONEX(slot)   ((slot->udata.data[0x0] >> 0x0) & 0x1000)
#define KEYONB(slot)    ((slot->udata.data[0x0] >> 0x0) & 0x0800)
#define SBCTL(slot)     ((slot->udata.data[0x0] >> 0x9) & 0x0003)
#define SSCTL(slot)     ((slot->udata.data[0x0] >> 0x7) & 0x0003)
#define LPCTL(slot)     ((slot->udata.data[0x0] >> 0x5) & 0x0003)
#define PCM8B(slot)     ((slot->udata.data[0x0] >> 0x0) & 0x0010)

#define SA(slot)        (((slot->udata.data[0x0] & 0xF) << 16) | (slot->udata.data[0x1]))

#define LSA(slot)       (slot->udata.data[0x2])

#define LEA(slot)       (slot->udata.data[0x3])

#define D2R(slot)       ((slot->udata.data[0x4] >> 0xB) & 0x001F)
#define D1R(slot)       ((slot->udata.data[0x4] >> 0x6) & 0x001F)
#define EGHOLD(slot)    ((slot->udata.data[0x4] >> 0x0) & 0x0020)
#define AR(slot)        ((slot->udata.data[0x4] >> 0x0) & 0x001F)

#define LPSLNK(slot)    ((slot->udata.data[0x5] >> 0x0) & 0x4000)
#define KRS(slot)       ((slot->udata.data[0x5] >> 0xA) & 0x000F)
#define DL(slot)        ((slot->udata.data[0x5] >> 0x5) & 0x001F)
#define RR(slot)        ((slot->udata.data[0x5] >> 0x0) & 0x001F)

#define STWINH(slot)    ((slot->udata.data[0x6] >> 0x0) & 0x0200)
#define SDIR(slot)      ((slot->udata.data[0x6] >> 0x0) & 0x0100)
#define TL(slot)        ((slot->udata.data[0x6] >> 0x0) & 0x00FF)

#define MDL(slot)       ((slot->udata.data[0x7] >> 0xC) & 0x000F)
#define MDXSL(slot)     ((slot->udata.data[0x7] >> 0x6) & 0x003F)
#define MDYSL(slot)     ((slot->udata.data[0x7] >> 0x0) & 0x003F)

#define OCT(slot)       ((slot->udata.data[0x8] >> 0xB) & 0x000F)
#define FNS(slot)       ((slot->udata.data[0x8] >> 0x0) & 0x03FF)

#define LFORE(slot)     ((slot->udata.data[0x9] >> 0x0) & 0x8000)
#define LFOF(slot)      ((slot->udata.data[0x9] >> 0xA) & 0x001F)
#define PLFOWS(slot)    ((slot->udata.data[0x9] >> 0x8) & 0x0003)
#define PLFOS(slot)     ((slot->udata.data[0x9] >> 0x5) & 0x0007)
#define ALFOWS(slot)    ((slot->udata.data[0x9] >> 0x3) & 0x0003)
#define ALFOS(slot)     ((slot->udata.data[0x9] >> 0x0) & 0x0007)

#define ISEL(slot)      ((slot->udata.data[0xA] >> 0x3) & 0x000F)
#define IMXL(slot)      ((slot->udata.data[0xA] >> 0x0) & 0x0007)

#define DISDL(slot)     ((slot->udata.data[0xB] >> 0xD) & 0x0007)
#define DIPAN(slot)     ((slot->udata.data[0xB] >> 0x8) & 0x001F)
#define EFSDL(slot)     ((slot->udata.data[0xB] >> 0x5) & 0x0007)
#define EFPAN(slot)     ((slot->udata.data[0xB] >> 0x0) & 0x001F)

//Envelope times in ms
static const double ARTimes[64] = {100000/*infinity*/,100000/*infinity*/,8100.0,6900.0,6000.0,4800.0,4000.0,3400.0,3000.0,2400.0,2000.0,1700.0,1500.0,
					1200.0,1000.0,860.0,760.0,600.0,500.0,430.0,380.0,300.0,250.0,220.0,190.0,150.0,130.0,110.0,95.0,
					76.0,63.0,55.0,47.0,38.0,31.0,27.0,24.0,19.0,15.0,13.0,12.0,9.4,7.9,6.8,6.0,4.7,3.8,3.4,3.0,2.4,
					2.0,1.8,1.6,1.3,1.1,0.93,0.85,0.65,0.53,0.44,0.40,0.35,0.0,0.0};
static const double DRTimes[64] = {100000/*infinity*/,100000/*infinity*/,118200.0,101300.0,88600.0,70900.0,59100.0,50700.0,44300.0,35500.0,29600.0,25300.0,22200.0,17700.0,
					14800.0,12700.0,11100.0,8900.0,7400.0,6300.0,5500.0,4400.0,3700.0,3200.0,2800.0,2200.0,1800.0,1600.0,1400.0,1100.0,
					920.0,790.0,690.0,550.0,460.0,390.0,340.0,270.0,230.0,200.0,170.0,140.0,110.0,98.0,85.0,68.0,57.0,49.0,43.0,34.0,
					28.0,25.0,22.0,18.0,14.0,12.0,11.0,8.5,7.1,6.1,5.4,4.3,3.6,3.1};

#define MEM4B()     ((S->udata.data[0] >> 0x0) & 0x0200)
#define DAC18B()    ((S->udata.data[0] >> 0x0) & 0x0100)
#define MVOL()      ((S->udata.data[0] >> 0x0) & 0x000F)
#define RBL()       ((S->udata.data[1] >> 0x7) & 0x0003)
#define RBP()       ((S->udata.data[1] >> 0x0) & 0x003F)
#define MOFULL()    ((S->udata.data[2] >> 0x0) & 0x1000)
#define MOEMPTY()   ((S->udata.data[2] >> 0x0) & 0x0800)
#define MIOVF()     ((S->udata.data[2] >> 0x0) & 0x0400)
#define MIFULL()    ((S->udata.data[2] >> 0x0) & 0x0200)
#define MIEMPTY()   ((S->udata.data[2] >> 0x0) & 0x0100)

#define SCILV0()    ((S->udata.data[0x24/2] >> 0x0) & 0xff)
#define SCILV1()    ((S->udata.data[0x26/2] >> 0x0) & 0xff)
#define SCILV2()    ((S->udata.data[0x28/2] >> 0x0) & 0xff)

#define SCIEX0  0
#define SCIEX1  1
#define SCIEX2  2
#define SCIMID  3
#define SCIDMA  4
#define SCIIRQ  5
#define SCITMA  6
#define SCITMB  7


static const float SDLT[8] = {-1000000.0f,-36.0f,-30.0f,-24.0f,-18.0f,-12.0f,-6.0f,0.0f};


enum { SCSP_ATTACK, SCSP_DECAY1, SCSP_DECAY2, SCSP_RELEASE };

typedef struct {
	int volume, state, step;
	int AR, D1R, D2R, RR;   // attack, decay 1, decay 2, release
	int DL;                 // decay level
	uint8_t EGHOLD, LPLINK;
} SCSP_EG_t;

typedef struct {
	uint16_t phase;
	uint32_t phase_step;
	const int *table, *scale;   // (set again after a state load)
} SCSP_LFO_t;

typedef struct {
	union { uint16_t data[0x10]; uint8_t datab[0x20]; } udata;
	uint8_t Backwards, active;
	uint32_t cur_addr, nxt_addr, step;   // play addresses and the pitch step
	SCSP_EG_t EG;
	SCSP_LFO_t PLFO, ALFO;
	int slot;
	int16_t Prev;
} SCSP_SLOT;

static struct state_t {
	union { uint16_t data[0x30 / 2]; uint8_t datab[0x30]; } udata;
	SCSP_SLOT Slots[32];
	int16_t RINGBUF[128];
	uint8_t BUFPTR, latched_MSLC;
	uint16_t latched_MSLC_data;
	uint32_t IrqTimA, IrqTimBC, IrqMidi;
	uint8_t MidiOutStack[32], MidiOutW, MidiOutR, MidiStack[32], MidiW, MidiR;
	int TimPris[3], TimCnt[3];
	int64_t due[3], tx_due;      // the timers and the byte in transmission, in 68000 cycles (INT64_MAX: none)
	struct { uint32_t dmea; uint16_t drga, dtlg; uint8_t dgate, ddir; } dma;
	uint16_t mcieb, mcipd;
	uint32_t rng;
	struct {
		uint32_t RBP, RBL;       // ring buffer pointer and size (words)
		int16_t COEF[64];
		uint16_t MADRS[32], MPRO[128 * 4];
		int32_t TEMP[128], MEMS[32];
		uint32_t DEC;
		int32_t MIXS[16];
		int16_t EXTS[2], EFREG[16];
		int32_t Stopped, LastStep;
	} DSP;
} *S;

static struct tables_t {
	int32_t EG_TABLE[0x400];
	int LPANTABLE[0x10000], RPANTABLE[0x10000];
	int ARTABLE[64], DRTABLE[64];
	int PLFO_TRI[256], PLFO_SQR[256], PLFO_SAW[256], PLFO_NOI[256];
	int ALFO_TRI[256], ALFO_SQR[256], ALFO_SAW[256], ALFO_NOI[256];
	int PSCALES[8][256], ASCALES[8][256];
} *T;

static scsp_config CFG;
static int16_t *s_rbufdst;

static inline int8_t rd8(uint32_t a) { return (int8_t)((const uint8_t *)CFG.ram)[(a & 0x7ffff) ^ 1]; }
static inline uint16_t rd16(uint32_t a) { return CFG.ram[(a & 0x7ffff) >> 1]; }
static inline void wr16(uint32_t a, uint16_t v) { CFG.ram[(a & 0x7ffff) >> 1] = v; }
static inline uint32_t noise(void)
{
	S->rng = S->rng * 1664525u + 1013904223u;
	return S->rng >> 16;
}
static inline int32_t sext(int32_t v, int bits) { return (int32_t)((uint32_t)v << (32 - bits)) >> (32 - bits); }
static inline int32_t clamp24(int32_t v) { return v < -0x00800000 ? -0x00800000 : v > 0x007fffff ? 0x007fffff : v; }

// a timer runs out after (255 - count) << prescale samples
static void timer_set(int n)
{
	S->due[n] = CFG.now() + (int64_t)S->TimPris[n] * (255 - (S->TimCnt[n] >> 8)) * SCSP_SAMPLE_CYCLES;
	CFG.timer_changed();
}
// a byte at 31250 baud, 10 bits
#define MIDI_BYTE_CYCLES 3613
static void midi_tx(uint8_t data)
{
	S->tx_due = CFG.now() + MIDI_BYTE_CYCLES;
	CFG.midi_out(data);
	CFG.timer_changed();
}

static void exec_dma(void);
static void LFO_Init(void);
static int32_t PLFO_Step(SCSP_LFO_t *LFO);
static int32_t ALFO_Step(SCSP_LFO_t *LFO);
static void LFO_ComputeStep(SCSP_LFO_t *LFO, uint32_t LFOF, uint32_t LFOWS, uint32_t LFOS, int ALFO);
static void StopSlot(SCSP_SLOT *slot, int keyoff);

#undef SHIFT   // (the DSP has a field of that name)
static uint16_t PACK(int32_t val)
{
	int const sign = (val >> 23) & 1;
	uint32_t temp = (val ^ (val << 1)) & 0xFFFFFF;
	int exponent = 0;
	for (int k = 0; k < 12; k++)
	{
		if (temp & 0x800000)
			break;
		temp <<= 1;
		exponent += 1;
	}
	if (exponent < 12)
		val = (val << exponent) & 0x3FFFFF;
	else
		val <<= 11;
	val >>= 11;
	val &= 0x7FF;
	val |= sign << 15;
	val |= exponent << 11;

	return (uint16_t)val;
}

static int32_t UNPACK(uint16_t val)
{
	int const sign = (val >> 15) & 1;
	int exponent = (val >> 11) & 0xF;
	int const mantissa = val & 0x7FF;
	int32_t uval = mantissa << 11;
	if (exponent > 11)
	{
		exponent = 11;
		uval |= sign << 22;
	}
	else
	{
		uval |= (sign ^ 1) << 22;
	}
	uval |= sign << 23;
	uval <<= 8;
	uval >>= 8;
	uval >>= exponent;

	return uval;
}

// the program decoded (ReBOX's: again when it was written), with what each step has to work out: the product only when
// the next step reads the accumulator, the shifter only when something takes it
enum {
	D_INPUTS = 1, D_IWT = 2, D_ACC = 4, D_ZERO = 8, D_BSEL = 0x10, D_NEGB = 0x20, D_XSEL = 0x40, D_YRL = 0x80, D_SHIFTED = 0x100,
	D_TWT = 0x200, D_FRCL = 0x400, D_MEM = 0x800, D_MRD = 0x1000, D_MWT = 0x2000, D_TABLE = 0x4000, D_ADREB = 0x8000,
	D_NXADR = 0x10000, D_NOFL = 0x20000, D_ADRL = 0x40000, D_EWT = 0x80000, D_END = 0x100000, D_SAME = 0x200000
};
typedef struct {
	uint32_t f;
	uint8_t tra, twa, ira, iwa, ysel, coef, shift, masa, ewa;
} dsp_op;
static dsp_op s_dsp[128];
static int s_dsp_dirty = 1;

static void dsp_decode(void)
{
	int acc = 0;   // the step after reads ACC
	s_dsp_dirty = 0;
	for (int i = S->DSP.LastStep - 1; i >= 0; i--) {
		const uint16_t *p = S->DSP.MPRO + i * 4;
		dsp_op *o = &s_dsp[i];
		uint32_t f = 0;
		o->tra = (p[0] >> 8) & 0x7f;
		o->twa = p[0] & 0x7f;
		o->ira = (p[1] >> 6) & 0x3f;
		o->iwa = p[1] & 0x1f;
		o->ysel = (p[1] >> 13) & 3;
		o->coef = (p[3] >> 9) & 0x3f;
		o->shift = (p[2] >> 4) & 3;
		o->masa = (p[3] >> 2) & 0x1f;
		o->ewa = (p[2] >> 8) & 0xf;
		if (o->ira > 0x31) {   // (the sample's program ends here)
			o->f = D_END;
			acc = 0;
			continue;
		}
		if (p[0] & 0x80) f |= D_TWT;
		if (p[1] & 0x8000) f |= D_XSEL;
		if (p[1] & 0x20) f |= D_IWT;
		if (p[2] & 0x8000) f |= D_TABLE;
		if (p[2] & 0x4000) f |= D_MWT;
		if (p[2] & 0x2000) f |= D_MRD;
		if (p[2] & 0x1000) f |= D_EWT;
		if (p[2] & 0x80) f |= D_ADRL;
		if (p[2] & 0x40) f |= D_FRCL;
		if (p[2] & 8) f |= D_YRL;
		if (p[2] & 4) f |= D_NEGB;
		if (p[2] & 2) f |= D_ZERO;
		if (p[2] & 1) f |= D_BSEL;
		if (p[3] & 0x8000) f |= D_NOFL;
		if (p[3] & 2) f |= D_ADREB;
		if (p[3] & 1) f |= D_NXADR;
		if (!(i & 1))   // (memory on odd steps only)
			f &= ~(uint32_t)(D_MRD | D_MWT);
		if (f & (D_MRD | D_MWT)) f |= D_MEM;
		if (acc) f |= D_ACC;
		if ((f & (D_TWT | D_FRCL | D_MWT | D_EWT)) || ((f & D_ADRL) && o->shift == 3)) f |= D_SHIFTED;
		if (((f & D_ACC) && (f & D_XSEL)) || (f & D_YRL) || ((f & D_ADRL) && o->shift != 3)) f |= D_INPUTS;
		if ((f & D_IWT) && o->ira == o->iwa) f |= D_SAME;
		o->f = f;
		acc = (f & D_SHIFTED) || ((f & D_ACC) && !(f & D_ZERO) && (f & D_BSEL));
	}
}

#include "scsp_dspjit.h"

static void dsp_step(void)
{
	if (S->DSP.Stopped)
		return;
	if (s_dsp_dirty) {
		dsp_decode();
		dsp_jit_build();
	}
	if (dsp_jit_step())
		return;
	dsp_temp_out();

	memset(S->DSP.EFREG, 0, sizeof(S->DSP.EFREG));

	int32_t ACC = 0;        // 26 bits
	int32_t MEMVAL = 0;
	int32_t FRC_REG = 0;    // 13 bits
	int32_t Y_REG = 0;      // 24 bits
	uint32_t ADRS_REG = 0;  // 13 bits
	const uint32_t dec = S->DSP.DEC;
	const dsp_op *o = s_dsp, *const end = s_dsp + S->DSP.LastStep;

	for (; o < end; o++) {
		const uint32_t f = o->f;
		if (f & D_END)
			return;
		int32_t INPUTS = 0;
		if (f & D_INPUTS) {
			if (f & D_SAME)
				INPUTS = MEMVAL;   // (as MAME: not cut to 24 bits)
			else if (o->ira <= 0x1f)
				INPUTS = sext(S->DSP.MEMS[o->ira], 24);
			else if (o->ira <= 0x2f)
				INPUTS = sext(S->DSP.MIXS[o->ira - 0x20] << 4, 24);   // (20 bits)
			else
				INPUTS = sext(S->DSP.EXTS[o->ira - 0x30] << 8, 24);   // (16 bits)
		}
		if (f & D_IWT)
			S->DSP.MEMS[o->iwa] = MEMVAL;   // (of the last memory read)

		int32_t SHIFTED = 0;    // 24 bits
		if (f & D_SHIFTED) {
			if (o->shift == 0)
				SHIFTED = clamp24(ACC);
			else if (o->shift == 1)
				SHIFTED = clamp24(ACC * 2);
			else if (o->shift == 2)
				SHIFTED = sext(ACC * 2, 24);
			else
				SHIFTED = sext(ACC, 24);
		}

		if (f & D_ACC) {
			int32_t B = 0, X, Y;
			if (!(f & D_ZERO)) {
				B = f & D_BSEL ? ACC : sext(S->DSP.TEMP[(o->tra + dec) & 0x7f], 24);
				if (f & D_NEGB)
					B = 0 - B;
			}
			X = f & D_XSEL ? INPUTS : sext(S->DSP.TEMP[(o->tra + dec) & 0x7f], 24);
			if (o->ysel == 0)
				Y = FRC_REG;
			else if (o->ysel == 1)
				Y = S->DSP.COEF[o->coef] >> 3;   // (16 bits)
			else if (o->ysel == 2)
				Y = (Y_REG >> 11) & 0x1fff;
			else
				Y = (Y_REG >> 4) & 0x0fff;
			ACC = (int)((((int64_t)X * sext(Y, 13)) >> 12) + B);
		}
		if (f & D_YRL)
			Y_REG = INPUTS;

		if (f & D_TWT)
			S->DSP.TEMP[(o->twa + dec) & 0x7f] = SHIFTED;

		if (f & D_FRCL)
			FRC_REG = o->shift == 3 ? SHIFTED & 0x0fff : (SHIFTED >> 11) & 0x1fff;

		if (f & D_MEM) {
			uint32_t ADDR = S->DSP.MADRS[o->masa];
			if (!(f & D_TABLE))
				ADDR += dec;
			if (f & D_ADREB)
				ADDR += ADRS_REG & 0x0fff;
			if (f & D_NXADR)
				ADDR++;
			ADDR &= f & D_TABLE ? 0xffff : S->DSP.RBL - 1;
			ADDR += S->DSP.RBP << 12;
			ADDR <<= 1;
			if (f & D_MRD)
				MEMVAL = f & D_NOFL ? rd16(ADDR) << 8 : UNPACK(rd16(ADDR));
			if (f & D_MWT)
				wr16(ADDR, f & D_NOFL ? SHIFTED >> 8 : PACK(SHIFTED));
		}

		if (f & D_ADRL)
			ADRS_REG = o->shift == 3 ? (SHIFTED >> 12) & 0xfff : INPUTS >> 16;

		if (f & D_EWT)
			S->DSP.EFREG[o->ewa] += SHIFTED >> 8;
	}
	--S->DSP.DEC;
	memset(S->DSP.MIXS, 0, sizeof(S->DSP.MIXS));
}

static void dsp_start(void)
{
	S->DSP.Stopped = 0;
	int i;
	for (i = 127; i >= 0; --i)
	{
		uint16_t const *const IPtr = S->DSP.MPRO + (i * 4);
		if (IPtr[0] || IPtr[1] || IPtr[2] || IPtr[3])
			break;
	}
	S->DSP.LastStep = i + 1;
	s_dsp_dirty = 1;
}

#define SHIFT 12
static uint8_t DecodeSCI(uint8_t irq)
{
	uint8_t SCI = 0;
	uint8_t v;
	v = (SCILV0() & (1 << irq)) ? 1 : 0;
	SCI |= v;
	v = (SCILV1() & (1 << irq)) ? 1 : 0;
	SCI |= v << 1;
	v = (SCILV2() & (1 << irq)) ? 1 : 0;
	SCI |= v << 2;
	return SCI;
}

static void CheckPendingIRQ(void)
{
	uint32_t pend = S->udata.data[0x20/2];
	uint32_t en = S->udata.data[0x1e/2];
	if (S->MidiW != S->MidiR)
	{
		S->udata.data[0x20/2] |= 8;
		pend |= 8;
	}
	if (!pend)
		return;
	if (pend & 0x40)
		if (en & 0x40)
		{
			CFG.irq(S->IrqTimA, 1);
			return;
		}
	if (pend & 0x80)
		if (en & 0x80)
		{
			CFG.irq(S->IrqTimBC, 1);
			return;
		}
	if (pend & 0x100)
		if (en & 0x100)
		{
			CFG.irq(S->IrqTimBC, 1);
			return;
		}
	if (pend & 8)
		if (en & 8)
		{
			CFG.irq(S->IrqMidi, 1);
			return;
		}

	CFG.irq(0, 0);
}

static void MainCheckPendingIRQ(uint16_t irq_type)
{
	S->mcipd |= irq_type;

	//machine().scheduler().synchronize(); // force resync

	if (S->mcipd & S->mcieb)
		(void)0;
	else
		(void)0;
}

static void ResetInterrupts(void)
{
	uint32_t reset = S->udata.data[0x22/2];

	if (reset & 0x40)
	{
		CFG.irq(S->IrqTimA, 0);
	}
	if (reset & 0x180)
	{
		CFG.irq(S->IrqTimBC, 0);
	}
	if (reset & 0x8)
	{
		CFG.irq(S->IrqMidi, 0);
	}

	CheckPendingIRQ();
}

static void timerA_cb(void)
{
	S->TimCnt[0] = 0xFFFF;
	S->udata.data[0x20/2] |= 0x40;
	S->udata.data[0x18/2] &= 0xff00;
	S->udata.data[0x18/2] |= S->TimCnt[0] >> 8;

	CheckPendingIRQ();
	MainCheckPendingIRQ(0x40);
}

static void timerB_cb(void)
{
	S->TimCnt[1] = 0xFFFF;
	S->udata.data[0x20/2] |= 0x80;
	S->udata.data[0x1a/2] &= 0xff00;
	S->udata.data[0x1a/2] |= S->TimCnt[1] >> 8;

	CheckPendingIRQ();
}

static void timerC_cb(void)
{
	S->TimCnt[2] = 0xFFFF;
	S->udata.data[0x20/2] |= 0x100;
	S->udata.data[0x1c/2] &= 0xff00;
	S->udata.data[0x1c/2] |= S->TimCnt[2] >> 8;

	CheckPendingIRQ();
}

static int Get_AR(int base, int R)
{
	int Rate = base + (R << 1);
	return T->ARTABLE[Rate < 0 ? 0 : Rate > 63 ? 63 : Rate];
}

static int Get_DR(int base, int R)
{
	int Rate = base + (R << 1);
	return T->DRTABLE[Rate < 0 ? 0 : Rate > 63 ? 63 : Rate];
}

static void Compute_EG(SCSP_SLOT *slot)
{
	int octave = (OCT(slot) ^ 8) - 8;
	int rate;
	if (KRS(slot) != 0xf)
		rate = octave + 2 * KRS(slot) + ((FNS(slot) >> 9) & 1);
	else
		rate = 0; //rate = ((FNS(slot) >> 9) & 1);

	slot->EG.volume = 0x17F<<EG_SHIFT;
	slot->EG.AR = Get_AR(rate,AR(slot));
	slot->EG.D1R = Get_DR(rate,D1R(slot));
	slot->EG.D2R = Get_DR(rate,D2R(slot));
	slot->EG.RR = Get_DR(rate,RR(slot));
	slot->EG.DL = 0x1f - DL(slot);
	slot->EG.EGHOLD = EGHOLD(slot);
}

static int EG_Update(SCSP_SLOT *slot)
{
	switch (slot->EG.state)
	{
		case SCSP_ATTACK:
			slot->EG.volume += slot->EG.AR;
			if (slot->EG.volume >= (0x3ff<<EG_SHIFT))
			{
				if (!LPSLNK(slot))
				{
					slot->EG.state = SCSP_DECAY1;
					if (slot->EG.D1R >= (1024 << EG_SHIFT)) //Skip SCSP_DECAY1, go directly to SCSP_DECAY2
						slot->EG.state = SCSP_DECAY2;
				}
				slot->EG.volume=0x3ff << EG_SHIFT;
			}
			if (slot->EG.EGHOLD)
				return 0x3ff << (SHIFT - 10);
			break;
		case SCSP_DECAY1:
			slot->EG.volume -= slot->EG.D1R;
			if (slot->EG.volume <= 0)
				slot->EG.volume = 0;
			if (slot->EG.volume >> (EG_SHIFT + 5) <= slot->EG.DL)
				slot->EG.state = SCSP_DECAY2;
			break;
		case SCSP_DECAY2:
			if (D2R(slot) == 0)
				return (slot->EG.volume >> EG_SHIFT) << (SHIFT - 10);
			slot->EG.volume -= slot->EG.D2R;
			if (slot->EG.volume <= 0)
				slot->EG.volume = 0;

			break;
		case SCSP_RELEASE:
			slot->EG.volume -= slot->EG.RR;
			if (slot->EG.volume <= 0)
			{
				slot->EG.volume = 0;
				StopSlot(slot, 0);
				//slot->EG.volume = 0x17F << EG_SHIFT;
				//slot->EG.state = SCSP_ATTACK;
			}
			break;
		default:
			return 1 << SHIFT;
	}
	return (slot->EG.volume >> EG_SHIFT) << (SHIFT - 10);
}

static uint32_t Step(SCSP_SLOT *slot)
{
	int octave = (OCT(slot) ^ 8) - 8 + SHIFT - 10;
	uint32_t Fn = FNS(slot) + (1 << 10);
	if (octave >= 0)
	{
		Fn <<= octave;
	}
	else
	{
		Fn >>= -octave;
	}

	return Fn;
}


static void Compute_LFO(SCSP_SLOT *slot)
{
	if (PLFOS(slot) != 0)
		LFO_ComputeStep(&(slot->PLFO), LFOF(slot), PLFOWS(slot), PLFOS(slot), 0);
	if (ALFOS(slot) != 0)
		LFO_ComputeStep(&(slot->ALFO), LFOF(slot), ALFOWS(slot), ALFOS(slot), 1);
}

static void StartSlot(SCSP_SLOT *slot)
{
	slot->active = 1;
	slot->cur_addr = 0;
	slot->nxt_addr = 1 << SHIFT;
	slot->step = Step(slot);
	Compute_EG(slot);
	slot->EG.state = SCSP_ATTACK;
	slot->EG.volume = 0x17F << EG_SHIFT;
	slot->Prev = 0;
	slot->Backwards = 0;

	Compute_LFO(slot);

//  printf("StartSlot[%p]: SA %x PCM8B %x LPCTL %x ALFOS %x STWINH %x TL %x EFSDL %x\n", slot, SA(slot), PCM8B(slot), LPCTL(slot), ALFOS(slot), STWINH(slot), TL(slot), EFSDL(slot));
}

static void StopSlot(SCSP_SLOT *slot,int keyoff)
{
	if (keyoff /*&& slot->EG.state!=SCSP_RELEASE*/)
	{
		slot->EG.state = SCSP_RELEASE;
	}
	else
	{
		slot->active = 0;
	}
	slot->udata.data[0] &= ~0x800;
}

static void init(void)
{
	int i;

	

	S->IrqTimA = S->IrqTimBC = S->IrqMidi = 0;
	S->MidiR=S->MidiW = 0;
	S->MidiOutR = S->MidiOutW = 0;

	

	for (i = 0; i < 0x400; ++i)
	{
		float envDB = ((float)(3 * (i - 0x3ff))) / 32.0f;
		float scale = (float)(1 << SHIFT);
		T->EG_TABLE[i] = (int32_t)(powf(10.0f, envDB / 20.0f) * scale);
	}

	for (i = 0; i < 0x10000; ++i)
	{
		int iTL  = (i >> 0x0) & 0xff;
		int iPAN = (i >> 0x8) & 0x1f;
		int iSDL = (i >> 0xD) & 0x07;
		float TL;
		float SegaDB = 0.0f;
		float fSDL;
		float PAN;
		float LPAN,RPAN;

		if (iTL & 0x01) SegaDB -= 0.4f;
		if (iTL & 0x02) SegaDB -= 0.8f;
		if (iTL & 0x04) SegaDB -= 1.5f;
		if (iTL & 0x08) SegaDB -= 3.0f;
		if (iTL & 0x10) SegaDB -= 6.0f;
		if (iTL & 0x20) SegaDB -= 12.0f;
		if (iTL & 0x40) SegaDB -= 24.0f;
		if (iTL & 0x80) SegaDB -= 48.0f;

		TL=powf(10.0f, SegaDB / 20.0f);

		SegaDB=0;
		if (iPAN & 0x1) SegaDB -= 3.0f;
		if (iPAN & 0x2) SegaDB -= 6.0f;
		if (iPAN & 0x4) SegaDB -= 12.0f;
		if (iPAN & 0x8) SegaDB -= 24.0f;

		if ((iPAN & 0xf) == 0xf) PAN = 0.0;
		else PAN=powf(10.0f, SegaDB / 20.0f);

		if (iPAN < 0x10)
		{
			LPAN = PAN;
			RPAN = 1.0;
		}
		else
		{
			RPAN = PAN;
			LPAN = 1.0;
		}

		if (iSDL)
			fSDL = powf(10.0f, (SDLT[iSDL]) / 20.0f);
		else
			fSDL = 0.0;

		T->LPANTABLE[i] = FIX((4.0f * LPAN * TL * fSDL));
		T->RPANTABLE[i] = FIX((4.0f * RPAN * TL * fSDL));
	}

	T->ARTABLE[0] = T->DRTABLE[0] = 0;    //Infinite time
	T->ARTABLE[1] = T->DRTABLE[1] = 0;    //Infinite time
	for (i = 2; i < 64; ++i)
	{
		double step, scale;
		double t = ARTimes[i];   //In ms
		if (t != 0.0)
		{
			step = (1023 * 1000.0) / (44100.0 * t);
			scale = (double) (1 << EG_SHIFT);
			T->ARTABLE[i] = (int) (step * scale);
		}
		else
			T->ARTABLE[i] = 1024 << EG_SHIFT;

		t = DRTimes[i];   //In ms
		step = (1023 * 1000.0) / (44100.0 * t);
		scale = (double) (1 << EG_SHIFT);
		T->DRTABLE[i] = (int) (step * scale);
	}

	// make sure all the slots are off
	for (i = 0; i < 32; ++i)
	{
		S->Slots[i].slot = i;
		S->Slots[i].active = 0;
		S->Slots[i].EG.state = SCSP_RELEASE;
	}

	LFO_Init();
	// no "pend"
	S->udata.data[0x20/2] = 0;
	S->TimCnt[0] = 0xffff;
	S->TimCnt[1] = 0xffff;
	S->TimCnt[2] = 0xffff;
}

static void UpdateSlotReg(int s,int r)
{
	SCSP_SLOT *slot = S->Slots + s;
	switch (r & 0x3f)
	{
		case 0:
		case 1:
			if (KEYONEX(slot))
			{
				for (int sl=0; sl < 32; ++sl)
				{
					SCSP_SLOT *s2 = S->Slots + sl;
					{
						if (KEYONB(s2) && s2->EG.state == SCSP_RELEASE/*&& !s2->active*/)
						{
							StartSlot(s2);
						}
						if (!KEYONB(s2) /*&& s2->active*/)
						{
							StopSlot(s2, 1);
						}
					}
				}
				slot->udata.data[0] &= ~0x1000;
			}
			break;
		case 0x10:
		case 0x11:
			slot->step = Step(slot);
			break;
		case 0xA:
		case 0xB:
			slot->EG.RR = Get_DR(0, RR(slot));
			slot->EG.DL = 0x1f - DL(slot);
			break;
		case 0x12:
		case 0x13:
			Compute_LFO(slot);
			break;
	}
}

static void UpdateReg(int reg)
{
	switch (reg & 0x3f)
	{
		case 0x0:
			break;
		case 0x2:
		case 0x3:
			{
				S->DSP.RBL = (8 * 1024) << RBL(); // 8 / 16 / 32 / 64 kwords
				S->DSP.RBP = RBP();
				s_dsp_dirty = 1;   // (in the translated program)
			}
			break;
		case 0x6:
		case 0x7:
			{
				uint8_t data = S->udata.data[0x6 / 2] & 0xff;
				if (S->MidiOutR == S->MidiOutW)
				{
					// not busy, so start transmission
					midi_tx(data);
				}
				S->MidiOutStack[S->MidiOutW++] = data;
				S->MidiOutW &= 31;
			}
			break;
		case 8:
		case 9:
			/* Only MSLC could be written.  */
			// docs claims MSLC to be 0x7800 but saturn:jikkparo doesn't agree,
			// assume doc mistake out of being 0~31 slots
			S->latched_MSLC = (S->udata.data[0x8/2] & 0xf800) >> 11;
			break;
		case 0x12:
		case 0x13:
			S->dma.dmea = (S->udata.data[0x12/2] & 0xfffe) | (S->dma.dmea & 0xf0000);
			break;
		case 0x14:
		case 0x15:
			S->dma.dmea = ((S->udata.data[0x14/2] & 0xf000) << 4) | (S->dma.dmea & 0xfffe);
			S->dma.drga = (S->udata.data[0x14/2] & 0x0ffe);
			break;
		case 0x16:
		case 0x17:
			S->dma.dtlg = (S->udata.data[0x16/2] & 0x0ffe);
			S->dma.ddir = (S->udata.data[0x16/2] & 0x2000) >> 13;
			S->dma.dgate = (S->udata.data[0x16/2] & 0x4000) >> 14;
			if (S->udata.data[0x16/2] & 0x1000) // dexe
				exec_dma();
			break;
		case 0x18:
		case 0x19:
			{
				S->TimPris[0] = 1 << ((S->udata.data[0x18/2] >> 8) & 0x7);
				S->TimCnt[0] = (S->udata.data[0x18/2] & 0xff) << 8;

				if ((S->udata.data[0x18/2] & 0xff) != 255)
				{
					timer_set(0);
				}
			}
			break;
		case 0x1a:
		case 0x1b:
			{
				S->TimPris[1] = 1 << ((S->udata.data[0x1A/2] >> 8) & 0x7);
				S->TimCnt[1] = (S->udata.data[0x1A/2] & 0xff) << 8;

				if ((S->udata.data[0x1A/2] & 0xff) != 255)
				{
					timer_set(1);
				}
			}
			break;
		case 0x1c:
		case 0x1d:
			{
				S->TimPris[2] = 1 << ((S->udata.data[0x1C/2] >> 8) & 0x7);
				S->TimCnt[2] = (S->udata.data[0x1C/2] & 0xff) << 8;

				if ((S->udata.data[0x1C/2] & 0xff) != 255)
				{
					timer_set(2);
				}
			}
			break;
		case 0x1e: // SCIEB
		case 0x1f:
			{
				CheckPendingIRQ();

			}
			break;
		case 0x20: // SCIPD
		case 0x21:
			{
			}
			break;
		case 0x22:  //SCIRE
		case 0x23:
			{
				S->udata.data[0x20/2] &= ~S->udata.data[0x22/2];
				ResetInterrupts();

				// behavior from real hardware: if you SCIRE a timer that's expired,
				// it'll immediately pop up again in SCIPD.  cfr. saturn:sakurat
				if (S->TimCnt[0] == 0xffff)
				{
					S->udata.data[0x20/2] |= 0x40;
				}
				if (S->TimCnt[1] == 0xffff)
				{
					S->udata.data[0x20/2] |= 0x80;
				}
				if (S->TimCnt[2] == 0xffff)
				{
					S->udata.data[0x20/2] |= 0x100;
				}
			}
			break;
		case 0x24:
		case 0x25:
		case 0x26:
		case 0x27:
		case 0x28:
		case 0x29:
			{
				S->IrqTimA = DecodeSCI(SCITMA);
				S->IrqTimBC = DecodeSCI(SCITMB);
				S->IrqMidi = DecodeSCI(SCIMID);
			}
			break;
		case 0x2a:
		case 0x2b:
			S->mcieb = S->udata.data[0x2a/2];

			MainCheckPendingIRQ(0);
			break;
		case 0x2c:
		case 0x2d:
			if (S->udata.data[0x2c/2] & 0x20)
				MainCheckPendingIRQ(0x20);
			break;
		case 0x2e:
		case 0x2f:
			S->mcipd &= ~S->udata.data[0x2e/2];
			MainCheckPendingIRQ(0);
			break;

	}
}

static void UpdateRegR(int reg)
{
	switch (reg & 0x3f)
	{
		case 4:
		case 5:
			{
				uint16_t v = S->udata.data[0x4/2];
				v &= 0xff00;
				v |= S->MidiStack[S->MidiR];
				if (S->MidiR != S->MidiW)
				{
					++S->MidiR;
					S->MidiR &= 31;
				}
				if (S->MidiR == S->MidiW)     // if the input FIFO is empty, clear the IRQ
				{
					CFG.irq(S->IrqMidi, 0);
					S->udata.data[0x20 / 2] &= ~8;
				}
				S->udata.data[0x4/2] = v;
			}
			break;
		case 8:
		case 9:
			{
				S->udata.data[0x8/2] = S->latched_MSLC_data;
			}
			break;

		case 0x18:
		case 0x19:
			break;

		case 0x1a:
		case 0x1b:
			break;

		case 0x1c:
		case 0x1d:
			break;

		//case 0x20:
		//  S->udata.data[0x20/2] ^= 0x400;
		//  break;

		case 0x2a:
		case 0x2b:
			S->udata.data[0x2a/2] = S->mcieb;
			break;

		case 0x2c:
		case 0x2d:
			S->udata.data[0x2c/2] = S->mcipd;
			break;
	}
}

static void w16(uint32_t addr, uint16_t val)
{
	addr &= 0xffff;
	if (addr < 0x400)
	{
		int slot = addr / 0x20;
		addr &= 0x1f;
		*((uint16_t *) (S->Slots[slot].udata.datab + (addr))) = val;
		UpdateSlotReg(slot, addr & 0x1f);
	}
	else if (addr < 0x600)
	{
		if (addr < 0x430)
		{
			*((uint16_t *) (S->udata.datab + ((addr & 0x3f)))) = val;
			UpdateReg(addr & 0x3f);
		}
	}
	else if (addr < 0x700)
		S->RINGBUF[(addr - 0x600)/2] = val;
	else
	{
		//DSP
		if (addr < 0x780)  //COEF
			*((uint16_t *) (S->DSP.COEF + (addr - 0x700) / 2)) = val, s_tables_dirty = 1;
		else if (addr < 0x7c0)
			*((uint16_t *) (S->DSP.MADRS + (addr - 0x780) / 2)) = val, s_tables_dirty = 1;
		else if (addr < 0x800) // MADRS is mirrored twice
			*((uint16_t *) (S->DSP.MADRS + (addr - 0x7c0) / 2)) = val, s_tables_dirty = 1;
		else if (addr < 0xC00)
		{
			*((uint16_t *) (S->DSP.MPRO + (addr - 0x800) / 2)) = val;
			s_dsp_dirty = 1;

			if (addr == 0xBF0)
			{
				dsp_start();
			}
		}
	}
}

static uint16_t r16(uint32_t addr)
{
	uint16_t v = 0;
	addr &= 0xffff;
	if (addr < 0x400)
	{
		int slot = addr / 0x20;
		addr &= 0x1f;
		v = *((uint16_t *) (S->Slots[slot].udata.datab + (addr)));
	}
	else if (addr < 0x600)
	{
		if (addr < 0x430)
		{
			UpdateRegR(addr & 0x3f);
			v = *((uint16_t *) (S->udata.datab + ((addr & 0x3f))));
		}
	}
	else if (addr < 0x700)
		v = S->RINGBUF[(addr-0x600)/2];
	else
	{
		//DSP
		if (addr < 0x780)  //COEF
			v= *((uint16_t *) (S->DSP.COEF + (addr - 0x700) / 2));
		else if (addr < 0x7c0)
			v= *((uint16_t *) (S->DSP.MADRS + (addr - 0x780) / 2));
		else if (addr < 0x800)
			v= *((uint16_t *) (S->DSP.MADRS + (addr - 0x7c0) / 2));
		else if (addr < 0xC00)
			v= *((uint16_t *) (S->DSP.MPRO + (addr - 0x800) / 2));
		else if (addr < 0xE00)
		{
			dsp_temp_out();
			if (addr & 2)
				v = S->DSP.TEMP[(addr >> 2) & 0x7f] & 0xffff;
			else
				v = S->DSP.TEMP[(addr >> 2) & 0x7f] >> 16;
		}
		else if (addr < 0xE80)
		{
			if (addr & 2)
				v = S->DSP.MEMS[(addr >> 2) & 0x1f] & 0xffff;
			else
				v = S->DSP.MEMS[(addr >> 2) & 0x1f] >> 16;
		}
		else if (addr < 0xEC0)
		{
			if (addr & 2)
				v = S->DSP.MIXS[(addr >> 2) & 0xf] & 0xffff;
			else
				v = S->DSP.MIXS[(addr >> 2) & 0xf] >> 16;
		}
		else if (addr < 0xEE0)
			v = *((uint16_t *) (S->DSP.EFREG + (addr - 0xec0) / 2));
		else
		{
			// TODO: kyutnkai reads from 0xee0/0xee2
			// it's tied with EXTS register(s) also used for CD-Rom Player equalizer.
			if (addr < 0xEE4)
				v = *((uint16_t *) (S->DSP.EXTS + (addr - 0xee0) / 2));
		}
	}
	return v;
}


static inline int32_t UpdateSlot(SCSP_SLOT *slot)
{
	if (SSCTL(slot) == 3) // manual says cannot be used
	{
		return 0;
	}

	int32_t sample = 0; // NB: Shouldn't be necessary, but GCC 8.2.1 claims otherwise.
	int step = slot->step;
	uint32_t addr1, addr2, addr_select;                                   // current and next sample addresses
	uint32_t *addr[2]      = {&addr1, &addr2};                          // used for linear interpolation
	uint32_t *slot_addr[2] = {&(slot->cur_addr), &(slot->nxt_addr)};    //

	if (PLFOS(slot) != 0)
	{
		step = step * PLFO_Step(&(slot->PLFO));
		step >>= SHIFT;
	}

	if (PCM8B(slot))
	{
		addr1 = slot->cur_addr >> SHIFT;
		addr2 = slot->nxt_addr >> SHIFT;
	}
	else
	{
		addr1 = (slot->cur_addr >> (SHIFT - 1)) & ~1;
		addr2 = (slot->nxt_addr >> (SHIFT - 1)) & ~1;
	}

	if (MDL(slot) != 0 || MDXSL(slot) != 0 || MDYSL(slot) != 0)
	{
		int32_t smp = (S->RINGBUF[(S->BUFPTR + MDXSL(slot)) & 63] + S->RINGBUF[(S->BUFPTR + MDYSL(slot)) & 63]) / 2;

		smp <<= 0xA; // associate cycle with 1024
		smp >>= 0x1A - MDL(slot); // ex. for MDL=0xF, sample range corresponds to +/- 64 pi (32=2^5 cycles) so shift by 11 (16-5 == 0x1A-0xF)
		if (!PCM8B(slot)) smp <<= 1;

		addr1 += smp; addr2 += smp;
	}

	if (SSCTL(slot) == 0) // External DRAM data
	{
		if (PCM8B(slot)) //8 bit signed
		{
			int8_t p1 = rd8(SA(slot) + addr1);
			int8_t p2 = rd8(SA(slot) + addr2);
			int32_t s;
			int32_t fpart=slot->cur_addr & ((1 << SHIFT) - 1);
			s = (int) (p1 << 8) * ((1 << SHIFT) - fpart) + (int) (p2 << 8) * fpart;
			sample = (s >> SHIFT);
		}
		else    //16 bit signed (endianness?)
		{
			int16_t p1 = rd16(SA(slot) + addr1);
			int16_t p2 = rd16(SA(slot) + addr2);
			int32_t s;
			int32_t fpart = slot->cur_addr & ((1 << SHIFT) - 1);
			s = (int)(p1) * ((1 << SHIFT) - fpart) + (int)(p2) * fpart;
			sample = (s >> SHIFT);
		}
	}
	else if (SSCTL(slot) == 1)  // Internally generated data (Noise)
		sample = (int16_t)(noise() & 0xffff); // Unknown algorithm
	else if (SSCTL(slot) >= 2)  // Internally generated data (All 0)
		sample = 0;

	if (SBCTL(slot) & 0x1)
		sample ^= 0x7FFF;
	if (SBCTL(slot) & 0x2)
		sample = (int16_t)(sample ^ 0x8000);

	if (slot->Backwards)
		slot->cur_addr -= step;
	else
		slot->cur_addr += step;
	slot->nxt_addr = slot->cur_addr + (1 << SHIFT);

	addr1 = slot->cur_addr >> SHIFT;
	addr2 = slot->nxt_addr >> SHIFT;

	if (addr1 >= LSA(slot) && !(slot->Backwards))
	{
		if (LPSLNK(slot) && slot->EG.state == SCSP_ATTACK)
			slot->EG.state = SCSP_DECAY1;
	}

	for (addr_select = 0; addr_select < 2; addr_select++)
	{
		int32_t rem_addr;
		switch (LPCTL(slot))
		{
		case 0: //no loop
			if (*addr[addr_select] >= LSA(slot) && *addr[addr_select] >= LEA(slot))
			{
				//slot->active=0;
				StopSlot(slot, 0);
			}
			break;
		case 1: //normal loop
			if (*addr[addr_select] >= LEA(slot))
			{
				rem_addr = *slot_addr[addr_select] - (LEA(slot) << SHIFT);
				*slot_addr[addr_select] = (LSA(slot) << SHIFT) + rem_addr;
			}
			break;
		case 2: //reverse loop
			if ((*addr[addr_select] >= LSA(slot)) && !(slot->Backwards))
			{
				rem_addr = *slot_addr[addr_select] - (LSA(slot) << SHIFT);
				*slot_addr[addr_select] = (LEA(slot) << SHIFT) - rem_addr;
				slot->Backwards = 1;
			}
			else if ((*addr[addr_select] < LSA(slot) || (*slot_addr[addr_select] & 0x80000000)) && slot->Backwards)
			{
				rem_addr = (LSA(slot) << SHIFT) - *slot_addr[addr_select];
				*slot_addr[addr_select] = (LEA(slot) << SHIFT) - rem_addr;
			}
			break;
		case 3: //ping-pong
			if (*addr[addr_select] >= LEA(slot)) //reached end, reverse till start
			{
				rem_addr = *slot_addr[addr_select] - (LEA(slot) << SHIFT);
				*slot_addr[addr_select] = (LEA(slot) << SHIFT) - rem_addr;
				slot->Backwards = 1;
			}
			else if ((*addr[addr_select] < LSA(slot) || (*slot_addr[addr_select] & 0x80000000)) && slot->Backwards)//reached start or negative
			{
				rem_addr = (LSA(slot) << SHIFT) - *slot_addr[addr_select];
				*slot_addr[addr_select] = (LSA(slot) << SHIFT) + rem_addr;
				slot->Backwards = 0;
			}
			break;
		}
	}

	if (!SDIR(slot))
	{
		if (ALFOS(slot) != 0)
		{
			sample = sample * ALFO_Step(&(slot->ALFO));
			sample >>= SHIFT;
		}

		if (slot->EG.state == SCSP_ATTACK)
			sample = (sample * EG_Update(slot)) >> SHIFT;
		else
			sample = (sample * T->EG_TABLE[EG_Update(slot) >> (SHIFT - 10)]) >> SHIFT;
	}

	if (!STWINH(slot))
	{
		if (!SDIR(slot))
		{
			uint16_t Enc = ((TL(slot)) << 0x0) | (0x7 << 0xd);
			*s_rbufdst = (sample * T->LPANTABLE[Enc]) >> (SHIFT + 1);
		}
		else
		{
			uint16_t Enc = (0 << 0x0) | (0x7 << 0xd);
			*s_rbufdst = (sample * T->LPANTABLE[Enc]) >> (SHIFT + 1);
		}
	}

	return sample;
}

//LFO handling

#define LFIX(v) ((uint32_t) ((float) (1 << LFO_SHIFT) * (v)))

//Convert DB to multiply amplitude
#define DB(v)   LFIX(powf(10.0f, v / 20.0f))

//Convert cents to step increment
#define CENTS(v) LFIX(powf(2.0f, v / 1200.0f))


static const float LFOFreq[32] =
{
	0.17f,0.19f,0.23f,0.27f,0.34f,0.39f,0.45f,0.55f,0.68f,0.78f,0.92f,1.10f,1.39f,1.60f,1.87f,2.27f,
	2.87f,3.31f,3.92f,4.79f,6.15f,7.18f,8.60f,10.8f,14.4f,17.2f,21.5f,28.7f,43.1f,57.4f,86.1f,172.3f
};
static const float ASCALE[8] = {0.0f,0.4f,0.8f,1.5f,3.0f,6.0f,12.0f,24.0f};
static const float PSCALE[8] = {0.0f,7.0f,13.5f,27.0f,55.0f,112.0f,230.0f,494.0f};


static void LFO_Init(void)
{
	for (int i = 0; i < 256; ++i)
	{
		int a,p;
//      float TL;
		//Saw
		a = 255-i;
		if (i < 128)
			p = i;
		else
			p = i - 256;
		T->ALFO_SAW[i] = a;
		T->PLFO_SAW[i] = p;

		//Square
		if (i < 128)
		{
			a = 255;
			p = 127;
		}
		else
		{
			a = 0;
			p = -128;
		}
		T->ALFO_SQR[i] = a;
		T->PLFO_SQR[i] = p;

		//Tri
		if (i < 128)
			a = 255 - (i * 2);
		else
			a = (i * 2) - 256;
		if (i < 64)
			p = i * 2;
		else if (i < 128)
			p = 255 - i * 2;
		else if (i < 192)
			p = 256 - i * 2;
		else
			p = i * 2 - 511;
		T->ALFO_TRI[i] = a;
		T->PLFO_TRI[i] = p;

		//noise
		//a=lfo_noise[i];
		a = noise() & 0xff;
		p = 128 - a;
		T->ALFO_NOI[i] = a;
		T->PLFO_NOI[i] = p;
	}

	for (int s = 0; s < 8; ++s)
	{
		float limit = PSCALE[s];
		for (int i = -128; i < 128; ++i)
		{
			T->PSCALES[s][i+128] = CENTS(((limit * (float) i) / 128.0f));
		}
		limit = -ASCALE[s];
		for (int i = 0; i < 256; ++i)
		{
			T->ASCALES[s][i] = DB(((limit * (float) i) / 256.0f));
		}
	}
}

static int32_t PLFO_Step(SCSP_LFO_t *LFO)
{
	int p;
	LFO->phase += LFO->phase_step;
#if LFO_SHIFT!=8
	LFO->phase &= (1 << (LFO_SHIFT + 8)) - 1;
#endif
	p=LFO->table[LFO->phase >> LFO_SHIFT];
	p=LFO->scale[p+128];
	return p << (SHIFT - LFO_SHIFT);
}

static int32_t ALFO_Step(SCSP_LFO_t *LFO)
{
	int p;
	LFO->phase += LFO->phase_step;
#if LFO_SHIFT!=8
	LFO->phase &= (1 << (LFO_SHIFT + 8)) - 1;
#endif
	p=LFO->table[LFO->phase >> LFO_SHIFT];
	p=LFO->scale[p];
	return p << (SHIFT - LFO_SHIFT);
}

static void LFO_ComputeStep(SCSP_LFO_t *LFO,uint32_t LFOF,uint32_t LFOWS,uint32_t LFOS,int ALFO)
{
	float step = (float) LFOFreq[LFOF] * 256.0f / 44100.0f;
	LFO->phase_step = (uint32_t) ((float) (1 << LFO_SHIFT) * step);
	if (ALFO)
	{
		switch (LFOWS)
		{
			case 0: LFO->table = T->ALFO_SAW; break;
			case 1: LFO->table = T->ALFO_SQR; break;
			case 2: LFO->table = T->ALFO_TRI; break;
			case 3: LFO->table = T->ALFO_NOI; break;
		}
		LFO->scale = T->ASCALES[LFOS];
	}
	else
	{
		switch (LFOWS)
		{
			case 0: LFO->table = T->PLFO_SAW; break;
			case 1: LFO->table = T->PLFO_SQR; break;
			case 2: LFO->table = T->PLFO_TRI; break;
			case 3: LFO->table = T->PLFO_NOI; break;
		}
		LFO->scale = T->PSCALES[LFOS];
	}
}

// (at once, as in MAME)
static void exec_dma(void)
{
	uint16_t saved[3] = { 0 };
	if (!S->dma.ddir)   // (the DMA cannot overwrite its own parameters)
		for (int i = 0; i < 3; i++)
			saved[i] = S->udata.data[(0x12 + i * 2) / 2];
	for (int i = 0; i < S->dma.dtlg; i += 2) {
		if (S->dma.ddir)
			wr16(S->dma.dmea, S->dma.dgate ? 0 : r16(S->dma.drga));
		else
			w16(S->dma.drga, S->dma.dgate ? 0 : rd16(S->dma.dmea));
		if (S->dma.ddir || !S->dma.dgate)
			S->dma.dmea += 2;
		if (!S->dma.ddir || !S->dma.dgate)
			S->dma.drga += 2;
	}
	if (!S->dma.ddir)
		for (int i = 0; i < 3; i++)
			S->udata.data[(0x12 + i * 2) / 2] = saved[i];
	S->udata.data[0x16 / 2] &= ~0x1000;
	if (S->udata.data[0x1e / 2] & 0x10)
		CFG.irq(DecodeSCI(SCIDMA), 1);
}

uint16_t ymf292_read(uint32_t offset) { return r16(offset); }

void ymf292_write(uint32_t offset, uint16_t data, uint16_t mask)
{
	if (mask != 0xffff)   // (MAME reads the register first on every write; the read's side effects are the MIDI port's)
		data = (uint16_t)((r16(offset) & ~mask) | (data & mask));
	w16(offset, data);
}

void ymf292_midi_in(uint8_t data)
{
	S->MidiStack[S->MidiW++] = data;
	S->MidiW &= 31;
	CheckPendingIRQ();
}

int64_t ymf292_next_timer(void)
{
	int64_t t = S->tx_due;
	for (int i = 0; i < 3; i++)
		if (S->due[i] < t)
			t = S->due[i];
	return t;
}

void ymf292_run_timers(int64_t now)
{
	static void (*const cb[3])(void) = { timerA_cb, timerB_cb, timerC_cb };
	for (int i = 0; i < 3; i++)
		if (S->due[i] <= now) {
			S->due[i] = INT64_MAX;
			cb[i]();
		}
	if (S->tx_due <= now) {
		S->tx_due = INT64_MAX;
		S->MidiOutR = (S->MidiOutR + 1) & 31;
		if (S->MidiOutR != S->MidiOutW)
			midi_tx(S->MidiOutStack[S->MidiOutR]);
	}
}

// a slot's n samples, added to each sample's DSP inputs and output (no slot modulates another: the order between the
// slots does not matter); the ring buffer keeps the last two samples of each, as writing every one leaves it
#define BLOCK 64
static int32_t s_mixs[BLOCK][16], s_out[BLOCK][2];
// The sound programs look at one slot after the other through the monitor, hundreds of times a frame: only that slot goes
// on to the time of the look, the others and the DSP follow in one go at the next render. Of the samples not rendered yet:
#define MON_MAX 16                // no further: the programs write new samples over those of slots that end
static uint8_t s_ahead[32];       // how many a slot has done
static int s_mon, s_clear;        // up to where the monitor has looked; how many are cleared in s_mixs and s_out
static void mix_clear(int n)
{
	if (n <= s_clear)
		return;
	memset(s_mixs[s_clear], 0, sizeof(s_mixs[0]) * (size_t)(n - s_clear));
	memset(s_out[s_clear], 0, sizeof(s_out[0]) * (size_t)(n - s_clear));
	s_clear = n;
}
static void ahead_reset(void)
{
	memset(s_ahead, 0, sizeof(s_ahead));
	s_mon = s_clear = 0;
}
static void slot_block(int sl, int s, int n)   // its samples s to n - 1
{
	SCSP_SLOT *slot = &S->Slots[sl];
	const uint32_t tl = SDIR(slot) ? 0 : TL(slot);   // (SDIR: neither the envelope nor the level)
	const int mix = T->LPANTABLE[tl | (uint32_t)IMXL(slot) << 13], isel = ISEL(slot);
	const uint32_t enc = tl | (uint32_t)DIPAN(slot) << 8 | (uint32_t)DISDL(slot) << 13;
	const int left = T->LPANTABLE[enc], right = T->RPANTABLE[enc];
	if (!SSCTL(slot) && LPCTL(slot) <= 1 && !PLFOS(slot) && !ALFOS(slot) && !slot->Backwards) {   // (UpdateSlot's steps)
		const uint32_t sa = SA(slot), lsa = LSA(slot), lea = LEA(slot), step = slot->step;
		const int pcm8 = PCM8B(slot) != 0, loop = LPCTL(slot), link = LPSLNK(slot) != 0, sdir = SDIR(slot) != 0;
		const int inv = (SBCTL(slot) & 1 ? 0x7fff : 0) ^ (SBCTL(slot) & 2 ? 0x8000 : 0), ring = !STWINH(slot);
		const int rl = T->LPANTABLE[tl | 7u << 13];
		uint32_t cur = slot->cur_addr, nxt = slot->nxt_addr;
		for (; s < n && slot->active; s++) {
			const int f = cur & ((1 << SHIFT) - 1);
			int32_t p1, p2;
			if (pcm8) {
				p1 = rd8(sa + (cur >> SHIFT)) * 256;
				p2 = rd8(sa + (nxt >> SHIFT)) * 256;
			} else {
				p1 = (int16_t)rd16(sa + ((cur >> (SHIFT - 1)) & ~1u));
				p2 = (int16_t)rd16(sa + ((nxt >> (SHIFT - 1)) & ~1u));
			}
			int32_t sample = (p1 * ((1 << SHIFT) - f) + p2 * f) >> SHIFT;
			if (inv)
				sample = (int16_t)(sample ^ inv);
			cur += step;
			nxt = cur + (1 << SHIFT);
			const uint32_t a1 = cur >> SHIFT, a2 = nxt >> SHIFT;
			if (link && a1 >= lsa && slot->EG.state == SCSP_ATTACK)
				slot->EG.state = SCSP_DECAY1;
			if (a2 >= lea || a1 >= lea) {
				if (loop) {
					if (a1 >= lea)
						cur = (lsa << SHIFT) + (cur - (lea << SHIFT));
					if (a2 >= lea)
						nxt = (lsa << SHIFT) + (nxt - (lea << SHIFT));
				} else if ((a1 >= lea && a1 >= lsa) || (a2 >= lea && a2 >= lsa))
					StopSlot(slot, 0);
			}
			if (!sdir) {
				if (slot->EG.state == SCSP_ATTACK)
					sample = (sample * EG_Update(slot)) >> SHIFT;
				else
					sample = (sample * T->EG_TABLE[EG_Update(slot) >> (SHIFT - 10)]) >> SHIFT;
			}
			if (ring && s >= n - 2)
				S->RINGBUF[(S->BUFPTR + s * 32 + sl) & 63] = (int16_t)((sample * rl) >> (SHIFT + 1));
			s_mixs[s][isel] += (sample * mix) >> (SHIFT - 2);
			s_out[s][0] += (sample * left) >> SHIFT;
			s_out[s][1] += (sample * right) >> SHIFT;
		}
		slot->cur_addr = cur;
		slot->nxt_addr = nxt;
		return;
	}
	for (; s < n && slot->active; s++) {
		s_rbufdst = S->RINGBUF + ((S->BUFPTR + s * 32 + sl) & 63);
		const int32_t sample = UpdateSlot(slot);
		s_mixs[s][isel] += (sample * mix) >> (SHIFT - 2);
		s_out[s][0] += (sample * left) >> SHIFT;
		s_out[s][1] += (sample * right) >> SHIFT;
	}
}

// the slots one sample at a time, in their order: one takes its neighbours' output (or the noise's next value)
static void slots_step(int32_t *mixs, int32_t *out)
{
	for (int sl = 0; sl < 32; sl++) {
		SCSP_SLOT *slot = &S->Slots[sl];
		s_rbufdst = S->RINGBUF + S->BUFPTR;
		if (slot->active) {
			const int32_t sample = UpdateSlot(slot);
			const uint32_t tl = SDIR(slot) ? 0 : TL(slot);
			uint32_t enc = tl | (uint32_t)IMXL(slot) << 13;
			mixs[ISEL(slot)] += (sample * T->LPANTABLE[enc]) >> (SHIFT - 2);
			enc = tl | (uint32_t)DIPAN(slot) << 8 | (uint32_t)DISDL(slot) << 13;
			out[0] += (sample * T->LPANTABLE[enc]) >> SHIFT;
			out[1] += (sample * T->RPANTABLE[enc]) >> SHIFT;
		}
		S->BUFPTR = (S->BUFPTR + 1) & 63;
	}
}

static int slots_in_order(void)
{
	for (int sl = 0; sl < 32; sl++) {
		const SCSP_SLOT *slot = &S->Slots[sl];
		if (slot->active && (SSCTL(slot) || MDL(slot) || MDXSL(slot) || MDYSL(slot)))
			return 1;
	}
	return 0;
}

static void render_block(int16_t *lr, int n)
{
	mix_clear(n);
	if (slots_in_order())   // (then no slot is ahead)
		for (int s = 0; s < n; s++)
			slots_step(s_mixs[s], s_out[s]);
	else {
		for (int sl = 0; sl < 32; sl++)
			if (S->Slots[sl].active)
				slot_block(sl, s_ahead[sl], n);
		S->BUFPTR = (S->BUFPTR + n * 32) & 63;
	}
	int ef[16], el[16], er[16], nef = 0;
	for (int i = 0; i < 16; i++) {
		const SCSP_SLOT *slot = &S->Slots[i];
		if (EFSDL(slot)) {
			const uint32_t enc = (uint32_t)EFPAN(slot) << 8 | (uint32_t)EFSDL(slot) << 13;
			ef[nef] = i;
			el[nef] = T->LPANTABLE[enc];
			er[nef++] = T->RPANTABLE[enc];
		}
	}
	const int vol = MVOL();
	for (int s = 0; s < n; s++) {
		for (int i = 0; i < 16; i++)
			S->DSP.MIXS[i] += s_mixs[s][i];
		dsp_step();
		int32_t smpl = s_out[s][0], smpr = s_out[s][1];
		for (int i = 0; i < nef; i++) {
			smpl += (S->DSP.EFREG[ef[i]] * el[i]) >> SHIFT;
			smpr += (S->DSP.EFREG[ef[i]] * er[i]) >> SHIFT;
		}
		smpl >>= 2;   // (18-bit output or not: the same)
		smpr >>= 2;
		smpl = smpl < -32768 ? -32768 : smpl > 32767 ? 32767 : smpl;
		smpr = smpr < -32768 ? -32768 : smpr > 32767 ? 32767 : smpr;
		*lr++ = (int16_t)(smpl * vol / 15);
		*lr++ = (int16_t)(smpr * vol / 15);
	}
}

// whether a register shows (write 0) or changes (write 1) what a render before it would have done: else the caller may
// leave the samples for later
int ymf292_needs_render(uint32_t offset, int write)
{
	offset &= 0xffe;
	if (offset >= 0x418 && offset < 0x430)   // (the timers' and the interrupts')
		return 0;
	if (write)
		return 1;
	if (offset < 0x400)
		return !(offset & 0x1e);   // (a slot's key bit, off when it ends)
	if (offset < 0x600)
		return offset == 0x408;    // (the monitored slot)
	return offset < 0x700 || offset >= 0xc00;
}

// the monitored slot's position and envelope, latched as in MAME at the end of an update
static void monitor_latch(void)
{
	const SCSP_SLOT *slot = &S->Slots[S->latched_MSLC];
	const uint32_t sgc = (uint32_t)slot->EG.state & 3, ca = (slot->cur_addr >> (SHIFT + 12)) & 0xf;
	const uint32_t eg = (0x1f - (slot->EG.volume >> (EG_SHIFT + 5))) & 0x1f;
	S->latched_MSLC_data = (uint16_t)(ca << 7 | sgc << 5 | eg);
}

// what a render of n samples would show in the monitor, without it (they stay to be rendered); 0: it takes the render
int ymf292_monitor(int n)
{
	if (n <= s_mon)
		return 1;
	if (n > MON_MAX || (!s_mon && slots_in_order()))   // (no register changes before the next render)
		return 0;
	const int sl = S->latched_MSLC;
	if (S->Slots[sl].active) {
		mix_clear(n);
		slot_block(sl, s_ahead[sl], n);
		s_ahead[sl] = (uint8_t)n;
	}
	s_mon = n;
	monitor_latch();
	return 1;
}

void ymf292_render(int16_t *lr, int n)
{
	const int latch = n > s_mon;
	while (n > 0) {
		const int k = n < BLOCK ? n : BLOCK;
		render_block(lr, k);
		ahead_reset();
		lr += k * 2;
		n -= k;
	}
	if (latch)
		monitor_latch();
}

int ymf292_init(const scsp_config *cfg)
{
	CFG = *cfg;
	ymf292_exit();
	S = (struct state_t *)calloc(1, sizeof(*S));
	T = (struct tables_t *)calloc(1, sizeof(*T));
	if (!S || !T) {
		ymf292_exit();
		return -1;
	}
	ahead_reset();
	S->rng = 0x9d14abd7;
	S->DSP.RBL = 8 * 1024;
	S->DSP.Stopped = 1;
	s_dsp_dirty = 1;
	for (int i = 0; i < 3; i++)
		S->due[i] = INT64_MAX;
	S->tx_due = INT64_MAX;
	init();
	dsp_jit_init();
	return 0;
}

void ymf292_exit(void)
{
	dsp_jit_exit();
	free(S);
	free(T);
	S = NULL;
	T = NULL;
}

int ymf292_state(void *ctx, int load)
{
	struct state_t *b = (struct state_t *)malloc(sizeof(*b));
	if (!b)
		return -1;
	dsp_temp_out();
	*b = *S;
	for (int i = 0; i < 32; i++)   // (no host pointers in the file)
		b->Slots[i].PLFO.table = b->Slots[i].PLFO.scale = b->Slots[i].ALFO.table = b->Slots[i].ALFO.scale = NULL;
	const int rc = rbx_state_io(ctx, "scsp", b, sizeof(*b));
	if (!rc && load) {
		*S = *b;
		ahead_reset();
		s_dsp_dirty = s_tables_dirty = 1;
		for (int i = 0; i < 32; i++)
			Compute_LFO(&S->Slots[i]);
	}
	free(b);
	return rc;
}
