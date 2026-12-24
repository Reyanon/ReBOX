/*  The SCSP effect program as ARM code (scsp.c's; a part of it, not a header of its own). Written for ReBOX.
    One call per sample, the results of dsp_step's (the interpreter took most of a Vita core for a program of 112 steps).
    - each step only gets what its decoded flags (dsp_decode) ask for
    - 24-bit values are kept shifted left by 8 and the 13-bit factors by 12: the product >> 12 is the high word of a
      32 x 32 multiply, the accumulator's sum the same instruction (smmla)
    - TEMP, a ring turned by DEC, is a window sliding down a longer buffer (s_tl): an access is one load; it goes back to
      the state's TEMP when something else looks (dsp_temp_out)
    - COEF and MADRS are read from copies in the code's form (dsp_jt), made again after a write
    The program is translated where the sound runs, and put in the code region by the emulation thread between two
    frames (ymf292_jit_install: only that thread may write there on the Vita); the interpreter runs until then.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
static int s_tl_live;             // the TEMP in use is s_tl's
static int s_tables_dirty = 1;    // COEF or MADRS written
#if defined(__arm__)
#include "../cpu/armjit.h"

#define TL_SLIDE 512
static int32_t s_tl[TL_SLIDE + 129];
static int s_tl_at;
static struct {
	int32_t y12[64];
	uint32_t madrs[32], dec, adrs;
} s_jt;
#define DJ_WORDS 8192
static uint32_t *s_stage;
static unsigned s_stage_n;        // staged, to be installed
static void *s_jcode;
static int s_jlive;               // s_jcode is the program's
typedef void (*dsp_fn)(int32_t *mixs, void *jt, uint16_t *ram, int32_t *temp);

enum { J_MIXS = 4, J_JT, J_RAM, J_TEMP, J_I8, J_Y8, J_FRC, J_MEM, J_S8 = 3, J_ACC = 14 };
#define DJ_OFF(f) ((int)offsetof(struct state_t, DSP.f) - (int)offsetof(struct state_t, DSP.MIXS))
#define JT_OFF(f) ((int)((uintptr_t)&s_jt.f - (uintptr_t)&s_jt))
static void dj_shift(aj_buf *b, int rd, int rm, int type, int n) { aj_dpr(b, AJ_AL, AJ_MOV, 0, rd, 0, rm, type, n); }

// 0: a program for the interpreter
static int dsp_translate(aj_buf *b)
{
	int bits = 0, nofl = 0;
	uint32_t ew = 0;
	while ((1u << bits) < S->DSP.RBL)
		bits++;
	aj_push_r4_r11_lr(b);
	for (int i = 0; i < 4; i++)
		dj_shift(b, J_MIXS + i, i, 0, 0);
	aj_mov32(b, 0, 0);
	for (int i = 0; i < 16; i += 2)
		aj_str(b, 0, J_MIXS, DJ_OFF(EFREG) + i * 2);
	aj_str(b, 0, J_JT, JT_OFF(adrs));
	for (int r = J_I8; r <= J_MEM; r++)
		aj_mov32(b, r, 0);
	aj_mov32(b, J_ACC, 0);
	for (int i = 0; i < S->DSP.LastStep; i++) {
		const dsp_op *o = &s_dsp[i];
		const uint32_t f = o->f;
		if (f & D_END)
			return 0;
		if (f & D_INPUTS) {
			if (f & D_SAME) {
				if (nofl)   // (a value of more than 24 bits)
					return 0;
				dj_shift(b, J_I8, J_MEM, 0, 8);
			} else if (o->ira <= 0x1f) {
				aj_ldr(b, J_I8, J_MIXS, DJ_OFF(MEMS) + o->ira * 4);
				dj_shift(b, J_I8, J_I8, 0, 8);
			} else if (o->ira <= 0x2f) {
				aj_ldr(b, J_I8, J_MIXS, (o->ira - 0x20) * 4);
				dj_shift(b, J_I8, J_I8, 0, 12);
			} else {
				aj_ldrsh(b, J_I8, J_MIXS, DJ_OFF(EXTS) + (o->ira - 0x30) * 2);
				dj_shift(b, J_I8, J_I8, 0, 16);
			}
		}
		if (f & D_IWT)
			aj_str(b, J_MEM, J_MIXS, DJ_OFF(MEMS) + o->iwa * 4);
		if (f & D_SHIFTED) {
			if (o->shift < 2) {   // ssat r3, #24, acc, lsl #shift
				aj_put(b, 0xe6a00010u | 23u << 16 | (uint32_t)J_S8 << 12 | (uint32_t)o->shift << 7 | (uint32_t)J_ACC);
				dj_shift(b, J_S8, J_S8, 0, 8);
			} else
				dj_shift(b, J_S8, J_ACC, 0, o->shift == 2 ? 9 : 8);
		}
		if (f & D_ACC) {
			const int tb = !(f & D_ZERO) && !(f & D_BSEL);
			int x = J_I8, y = 1;
			if (tb || !(f & D_XSEL))
				aj_ldr(b, 0, J_TEMP, o->tra * 4);
			if (!(f & D_XSEL))
				x = 0;
			if (o->ysel == 0)
				y = J_FRC;
			else if (o->ysel == 1)
				aj_ldr(b, 1, J_JT, JT_OFF(y12) + o->coef * 4);
			else {
				if (o->ysel == 2)
					dj_shift(b, 1, J_Y8, 2, 19);
				else
					aj_ubfx(b, 1, J_Y8, 12, 12);
				dj_shift(b, 1, 1, 0, 12);
			}
			const uint32_t mul = 0xe7500010u | (uint32_t)y << 8 | (uint32_t)x;
			if (f & D_ZERO)
				aj_put(b, mul | (uint32_t)J_ACC << 16 | 15u << 12);   // smmul
			else if (!tb && !(f & D_NEGB))
				aj_put(b, mul | (uint32_t)J_ACC << 16 | (uint32_t)J_ACC << 12);   // smmla
			else {
				aj_put(b, mul | 2u << 16 | 15u << 12);
				aj_dpr(b, AJ_AL, f & D_NEGB ? AJ_SUB : AJ_ADD, 0, J_ACC, 2, tb ? 0 : J_ACC, tb ? 2 : 0, tb ? 8 : 0);
			}
		}
		if (f & D_YRL)
			dj_shift(b, J_Y8, J_I8, 0, 0);
		if (f & D_TWT)
			aj_str(b, J_S8, J_TEMP, o->twa * 4);
		if (f & D_FRCL) {
			if (o->shift == 3)
				aj_ubfx(b, J_FRC, J_S8, 8, 12);
			else
				dj_shift(b, J_FRC, J_S8, 2, 19);
			dj_shift(b, J_FRC, J_FRC, 0, 12);
		}
		if (f & D_MEM) {
			aj_ldr(b, 0, J_JT, JT_OFF(madrs) + o->masa * 4);
			if (!(f & D_TABLE)) {
				aj_ldr(b, 1, J_JT, JT_OFF(dec));
				aj_dpr(b, AJ_AL, AJ_ADD, 0, 0, 0, 1, 0, 0);
			}
			if (f & D_ADREB) {
				aj_ldr(b, 1, J_JT, JT_OFF(adrs));
				aj_dpr(b, AJ_AL, AJ_ADD, 0, 0, 0, 1, 0, 0);
			}
			if (f & D_NXADR)
				aj_add_imm8(b, 0, 0, 1);
			aj_ubfx(b, 0, 0, 0, f & D_TABLE ? 16 : bits);
			if (S->DSP.RBP) {
				aj_dpi(b, AJ_AL, AJ_ADD, 0, 0, 0, S->DSP.RBP << 12);
				aj_ubfx(b, 0, 0, 0, 18);
			}
			aj_dpr(b, AJ_AL, AJ_ADD, 0, 0, J_RAM, 0, 0, 1);
			if (f & D_MRD) {
				nofl = (f & D_NOFL) != 0;
				aj_ldrh(b, 1, 0, 0);
				if (nofl)
					dj_shift(b, J_MEM, 1, 0, 8);
				else {   // UNPACK
					aj_ubfx(b, 2, 1, 11, 4);
					dj_shift(b, 12, 1, 1, 15);
					dj_shift(b, J_MEM, 12, 0, 31);
					aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, 2, 11);
					aj_dpi(b, 8, AJ_MOV, 0, 2, 0, 11);    // hi
					aj_dpi(b, 9, AJ_EOR, 0, 12, 12, 1);   // ls
					aj_dpr(b, AJ_AL, AJ_ORR, 0, J_MEM, J_MEM, 12, 0, 30);
					aj_ubfx(b, 1, 1, 0, 11);
					aj_dpr(b, AJ_AL, AJ_ORR, 0, J_MEM, J_MEM, 1, 0, 19);
					aj_add_imm8(b, 2, 2, 8);
					aj_put(b, 0xe1a00050u | (uint32_t)J_MEM << 12 | 2u << 8 | (uint32_t)J_MEM);   // asr by r2
				}
			}
			if (f & D_MWT) {
				if (f & D_NOFL)
					dj_shift(b, 1, J_S8, 1, 16);
				else {   // PACK
					aj_dpr(b, AJ_AL, AJ_EOR, 0, 1, J_S8, J_S8, 0, 1);
					aj_put(b, 0xe16f0f10u | 1u << 12 | 1u);   // clz r1, r1
					aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, 1, 12);
					aj_dpi(b, 8, AJ_MOV, 0, 1, 0, 12);
					dj_shift(b, 2, 1, 0, 0);
					aj_dpi(b, AJ_AL, AJ_CMP, 1, 0, 2, 11);
					aj_dpi(b, 8, AJ_MOV, 0, 2, 0, 11);
					aj_put(b, 0xe1a00010u | 2u << 12 | 2u << 8 | (uint32_t)J_S8);   // lsl r2, s8, r2
					aj_ubfx(b, 2, 2, 19, 11);
					aj_dpr(b, AJ_AL, AJ_ORR, 0, 1, 2, 1, 0, 11);
					dj_shift(b, 2, J_S8, 1, 31);
					aj_dpr(b, AJ_AL, AJ_ORR, 0, 1, 1, 2, 0, 15);
				}
				aj_strh(b, 1, 0, 0);
			}
		}
		if (f & D_ADRL) {
			if (o->shift == 3)
				aj_ubfx(b, 1, J_S8, 20, 12);
			else {
				dj_shift(b, 1, J_I8, 2, 24);
				aj_ubfx(b, 1, 1, 0, 12);
			}
			aj_str(b, 1, J_JT, JT_OFF(adrs));
		}
		if (f & D_EWT) {
			const int off = DJ_OFF(EFREG) + o->ewa * 2;
			dj_shift(b, 1, J_S8, 1, 16);
			if (ew >> o->ewa & 1) {
				aj_ldrh(b, 2, J_MIXS, off);
				aj_dpr(b, AJ_AL, AJ_ADD, 0, 1, 1, 2, 0, 0);
			}
			aj_strh(b, 1, J_MIXS, off);
			ew |= 1u << o->ewa;
		}
	}
	aj_pop_r4_r11_pc(b);
	return !b->fail;
}

static void dsp_jit_init(void)
{
	s_jlive = 0;
	s_stage_n = 0;
	s_tl_live = 0;
	s_tables_dirty = 1;
	s_jcode = getenv("RBX_NODSPJIT") ? NULL : rbx_jit_alloc(DJ_WORDS * 4);
	s_stage = s_jcode ? (uint32_t *)malloc(DJ_WORDS * 4) : NULL;
}
static void dsp_jit_exit(void)
{
	free(s_stage);
	s_stage = NULL;
	s_jlive = 0;
	s_tl_live = 0;
}
static void dsp_jit_build(void)   // (after dsp_decode)
{
	s_jlive = 0;
	s_stage_n = 0;
	if (!s_stage || S->DSP.LastStep <= 0)
		return;
	aj_buf b = { s_stage, 0, DJ_WORDS, 0, 0 };
	if (dsp_translate(&b))
		s_stage_n = b.n;
	else
		rbx_log("scsp: an effect program for the interpreter (%d steps)", (int)S->DSP.LastStep);
}
int ymf292_jit_pending(void) { return __atomic_load_n(&s_stage_n, __ATOMIC_ACQUIRE) != 0; }
void ymf292_jit_install(void)
{
	if (!s_stage_n || !s_stage)
		return;
	rbx_jit_write_begin();
	memcpy(s_jcode, s_stage, s_stage_n * 4);
	rbx_jit_write_end(s_jcode, s_stage_n * 4);
	s_stage_n = 0;
	s_jlive = 1;
}
static void dsp_temp_out(void)
{
	if (!s_tl_live)
		return;
	for (unsigned t = 0; t < 128; t++)
		S->DSP.TEMP[(t + S->DSP.DEC) & 0x7f] = s_tl[s_tl_at + (int)t] >> 8;
	s_tl_live = 0;
}
static int dsp_jit_step(void)
{
	if (!s_jlive)
		return 0;
	if (!s_tl_live) {
		for (unsigned t = 0; t < 128; t++) {
			const int32_t v = S->DSP.TEMP[(t + S->DSP.DEC) & 0x7f];
			if (v != sext(v, 24))
				return 0;
			s_tl[TL_SLIDE + t] = (int32_t)((uint32_t)v << 8);
		}
		s_tl_at = TL_SLIDE;
		s_tl_live = 1;
	}
	if (s_tables_dirty) {
		s_tables_dirty = 0;
		for (int i = 0; i < 64; i++)
			s_jt.y12[i] = (S->DSP.COEF[i] >> 3) * 4096;
		for (int i = 0; i < 32; i++)
			s_jt.madrs[i] = S->DSP.MADRS[i];
	}
	s_jt.dec = S->DSP.DEC;
	((dsp_fn)s_jcode)(S->DSP.MIXS, &s_jt, CFG.ram, s_tl + s_tl_at);
	--S->DSP.DEC;
	if (!s_tl_at) {
		memmove(s_tl + TL_SLIDE, s_tl, 128 * 4);
		s_tl_at = TL_SLIDE;
	}
	s_tl_at--;
	s_tl[s_tl_at] = s_tl[s_tl_at + 128];
	memset(S->DSP.MIXS, 0, sizeof(S->DSP.MIXS));
	return 1;
}
#else
static void dsp_jit_init(void) {}
static void dsp_jit_exit(void) {}
static void dsp_jit_build(void) {}
int ymf292_jit_pending(void) { return 0; }
void ymf292_jit_install(void) {}
static void dsp_temp_out(void) {}
static int dsp_jit_step(void) { return 0; }
#endif
