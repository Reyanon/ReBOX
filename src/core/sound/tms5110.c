/*  TI TMS5110A speech synthesizer and the tmsprom VSM interface, ported to C from MAME 0.289
    src/devices/sound/tms5110.cpp (BSD-3-Clause, copyright-holders: Frank Palazzolo, Jarek Burczynski, Aaron Giles,
    Jonathan Gevaryahu, Couriersud); the table from tms5110r.hxx (BSD-3-Clause, copyright-holders: Frank Palazzolo,
    Couriersud, Jonathan Gevaryahu).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "tms5110.h"

#include <string.h>

#define MAX_K 10
#define MAX_SCALE 64
#define MAX_CHIRP_SIZE 52

typedef struct {
	int num_k, energy_bits, pitch_bits;
	int kbits[MAX_K];
	unsigned short energytable[MAX_SCALE];
	unsigned short pitchtable[MAX_SCALE];
	int ktable[MAX_K][MAX_SCALE];
	int16_t chirptable[MAX_CHIRP_SIZE];
	int8_t interp_coeff[8];
} tms5100_coeffs;

#define TI_028X_LATER_ENERGY \
		/* E  */\
		{   0,  1,  2,  3,  4,  6,  8, 11, \
			16, 23, 33, 47, 63, 85,114, 0 },
#define TI_5110_PITCH \
	/* P */\
	{   0,  15,  16,  17,  19,  21,  22,  25,  \
		26,  29,  32,  36,  40,  42,  46,  50,  \
		55,  60,  64,  68,  72,  76,  80,  84,  \
		86,  93, 101, 110, 120, 132, 144, 159},
#define TI_5110_5220_LPC \
		/* K1  */\
		{ -501, -498, -497, -495, -493, -491, -488, -482,\
			-478, -474, -469, -464, -459, -452, -445, -437,\
			-412, -380, -339, -288, -227, -158,  -81,   -1,\
			80,  157,  226,  287,  337,  379,  411,  436 },\
		/* K2  */\
		{ -328, -303, -274, -244, -211, -175, -138,  -99,\
			-59,  -18,   24,   64,  105,  143,  180,  215,\
			248,  278,  306,  331,  354,  374,  392,  408,\
			422,  435,  445,  455,  463,  470,  476,  506 },\
		/* K3  */\
		{ -441, -387, -333, -279, -225, -171, -117,  -63,\
			-9,   45,   98,  152,  206,  260,  314,  368  },\
		/* K4  */\
		{ -328, -273, -217, -161, -106,  -50,    5,   61,\
			116,  172,  228,  283,  339,  394,  450,  506  },\
		/* K5  */\
		{ -328, -282, -235, -189, -142,  -96,  -50,   -3,\
			43,   90,  136,  182,  229,  275,  322,  368  },\
		/* K6  */\
		{ -256, -212, -168, -123,  -79,  -35,   10,   54,\
			98,  143,  187,  232,  276,  320,  365,  409  },\
		/* K7  */\
		{ -308, -260, -212, -164, -117,  -69,  -21,   27,\
			75,  122,  170,  218,  266,  314,  361,  409  },\
		/* K8  */\
		{ -256, -161,  -66,   29,  124,  219,  314,  409  },\
		/* K9  */\
		{ -256, -176,  -96,  -15,   65,  146,  226,  307  },\
		/* K10 */\
		{ -205, -132,  -59,   14,   87,  160,  234,  307  },
#define TI_LATER_CHIRP \
	/* Chirp table */\
	{   0x00, 0x03, 0x0f, 0x28, 0x4c, 0x6c, 0x71, 0x50,\
		0x25, 0x26, 0x4c, 0x44, 0x1a, 0x32, 0x3b, 0x13,\
		0x37, 0x1a, 0x25, 0x1f, 0x1d, 0x00, 0x00, 0x00,\
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,\
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,\
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,\
		0x00, 0x00, 0x00, 0x00 },
#define TI_INTERP \
	/* interpolation shift coefficients */\
	{ 0, 3, 3, 3, 2, 2, 1, 1 }

static const tms5100_coeffs tms5110a_coeff = {
	10, 4, 5,
	{ 5, 5, 4, 4, 4, 4, 4, 3, 3, 3 },
	TI_028X_LATER_ENERGY
	TI_5110_PITCH
	{
	TI_5110_5220_LPC
	},
	TI_LATER_CHIRP
	TI_INTERP
};
// TMS5100 / TMC0281 (tms5110r.hxx T0280B_0281A_coeff: the patent energy, pitch, LPC and chirp tables)
static const tms5100_coeffs t0280b_0281a_coeff = {
	10, 4, 5,
	{ 5, 5, 4, 4, 4, 4, 4, 3, 3, 3 },
	/* E */
	{ 0, 0, 1, 1, 2, 3, 5, 7, 10, 15, 21, 30, 43, 61, 86, 0 },
	/* P */
	{ 0, 41, 43, 45, 47, 49, 51, 53, 55, 58, 60, 63, 66, 70, 73, 76,
	  79, 83, 87, 90, 94, 99, 103, 107, 112, 118, 123, 129, 134, 140, 147, 153 },
	{
		/* K1 */
		{ -501, -497, -493, -488, -480, -471, -460, -446, -427, -405, -378, -344, -305, -259, -206, -148,
		  -86, -21, 45, 110, 171, 227, 277, 320, 357, 388, 413, 434, 451, 464, 474, 498 },
		/* K2 */
		{ -349, -328, -305, -280, -252, -223, -192, -158, -124, -88, -51, -14, 23, 60, 97, 133,
		  167, 199, 230, 259, 286, 310, 333, 354, 372, 389, 404, 417, 429, 439, 449, 506 },
		/* K3 */
		{ -397, -365, -327, -282, -229, -170, -104, -36, 35, 104, 169, 228, 281, 326, 364, 396 },
		/* K4 */
		{ -369, -334, -293, -245, -191, -131, -67, -1, 64, 128, 188, 243, 291, 332, 367, 397 },
		/* K5 */
		{ -319, -286, -250, -211, -168, -122, -74, -25, 24, 73, 121, 167, 210, 249, 285, 318 },
		/* K6 */
		{ -290, -252, -209, -163, -114, -62, -9, 44, 97, 147, 194, 238, 278, 313, 344, 371 },
		/* K7 */
		{ -291, -256, -216, -174, -128, -80, -31, 19, 69, 117, 163, 206, 246, 283, 316, 345 },
		/* K8 */
		{ -218, -133, -38, 59, 152, 235, 305, 361 },
		/* K9 */
		{ -226, -157, -82, -3, 76, 151, 220, 280 },
		/* K10 */
		{ -179, -122, -61, 1, 62, 123, 179, 231 },
	},
	/* chirp */
	{ 0x00, 0x2a, 0xd4, 0x32, 0xb2, 0x12, 0x25, 0x14, 0x02, 0xe1, 0xc5, 0x02, 0x5f, 0x5a, 0x05, 0x0f,
	  0x26, 0xfc, 0xa5, 0xa5, 0xd6, 0xdd, 0xdc, 0xfc, 0x25, 0x2b, 0x22, 0x21, 0x0f, 0xff, 0xf8, 0xee,
	  0xed, 0xef, 0xf7, 0xf6, 0xfa, 0x00, 0x03, 0x02, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	  0x00, 0x00, 0x00, 0x00 },
	TI_INTERP
};
#define C ((const tms5100_coeffs *)t->coeff)

// CTL bus states
#define CTL_STATE_INPUT 0
#define CTL_STATE_TTALK_OUTPUT 1
#define CTL_STATE_NEXT_TTALK_OUTPUT 2
#define CTL_STATE_OUTPUT 3
#define CTL_STATE_NEXT_OUTPUT 4

#define CMD_RESET 0
#define CMD_LOAD_ADDRESS 2
#define CMD_OUTPUT 4
#define CMD_SPKSLOW 6
#define CMD_READ_BIT 8
#define CMD_SPEAK 10
#define CMD_READ_BRANCH 12
#define CMD_TEST_TALK 14

#define NEW_FRAME_STOP_FLAG(t) ((t)->new_frame_energy_idx == 0x0f)
#define NEW_FRAME_SILENCE_FLAG(t) ((t)->new_frame_energy_idx == 0)
#define NEW_FRAME_UNVOICED_FLAG(t) ((t)->new_frame_pitch_idx == 0)

// the VSM side: only M0 and the data line are connected (M1, ADD1-8, ROMCLK are not)
static void new_int_write(tms5110_t *t, int rc, int m0, int m1, int addr)
{
	(void)rc; (void)m1; (void)addr;
	if (t->m0)
		t->m0(t->user, m0);
}
static void new_int_write_addr(tms5110_t *t, int addr)
{
	new_int_write(t, 1, 0, 1, addr);
	new_int_write(t, 0, 0, 1, addr);
	new_int_write(t, 1, 0, 0, addr);
	new_int_write(t, 0, 0, 0, addr);
}
static int new_int_read(tms5110_t *t)
{
	new_int_write(t, 1, 1, 0, 0);
	new_int_write(t, 0, 1, 0, 0);
	new_int_write(t, 1, 0, 0, 0);
	new_int_write(t, 0, 0, 0, 0);
	return t->data ? t->data(t->user) : 0;
}

static int read_bits(tms5110_t *t, int count)
{
	int val = 0;
	for (int i = 0; i < count; i++)
		val = (val << 1) | new_int_read(t);
	return val;
}

static void perform_dummy_read(tms5110_t *t)
{
	if (t->schedule_dummy_read) {
		new_int_read(t);
		t->schedule_dummy_read = 0;
	}
}

static void parse_frame(tms5110_t *t)
{
	t->uv_zpar = t->zpar = 0;
	t->new_frame_energy_idx = (uint8_t)read_bits(t, C->energy_bits);
	if (t->new_frame_energy_idx == 0 || t->new_frame_energy_idx == 15)
		return;
	const int rep_flag = read_bits(t, 1);
	t->new_frame_pitch_idx = (uint8_t)read_bits(t, C->pitch_bits);
	t->uv_zpar = NEW_FRAME_UNVOICED_FLAG(t) ? 1 : 0;
	if (rep_flag)
		return;
	for (int i = 0; i < 4; i++)
		t->new_frame_k_idx[i] = (uint8_t)read_bits(t, C->kbits[i]);
	if (t->new_frame_pitch_idx == 0)
		return;
	for (int i = 4; i < C->num_k; i++)
		t->new_frame_k_idx[i] = (uint8_t)read_bits(t, C->kbits[i]);
}

static int16_t clip_analog(int16_t cliptemp)
{
	if (cliptemp > 2047) cliptemp = 2047;
	else if (cliptemp < -2048) cliptemp = -2048;
	cliptemp = (int16_t)(cliptemp & ~0xf);
	return (int16_t)((cliptemp << 4) | ((cliptemp & 0x7f0) >> 3) | ((cliptemp & 0x400) >> 10));
}

static int32_t matrix_multiply(int32_t a, int32_t b)
{
	while (a > 511) a -= 1024;
	while (a < -512) a += 1024;
	while (b > 16383) b -= 32768;
	while (b < -16384) b += 32768;
	return (a * b) >> 9;
}

static int32_t lattice_filter(tms5110_t *t)
{
	int32_t *u = t->u, *x = t->x;
	const int16_t *k = t->current_k;
	u[10] = matrix_multiply(t->previous_energy, t->excitation_data * 64);
	for (int i = 9; i >= 0; i--)
		u[i] = u[i + 1] - matrix_multiply(k[i], x[i]);
	for (int i = 9; i >= 1; i--)
		x[i] = x[i - 1] + matrix_multiply(k[i - 1], u[i - 1]);
	x[0] = u[0];
	t->previous_energy = (uint16_t)t->current_energy;
	return u[0];
}

#define INTERP_SHIFT >> C->interp_coeff[t->IP]

void tms5110_process(tms5110_t *t, int16_t *buffer, int size)
{
	int buf_count = 0;
	while (size > 0) {
		if (t->TALKD) {
			if (t->IP == 0 && t->PC == 12 && t->subcycle == 1) {
				parse_frame(t);
				if (NEW_FRAME_STOP_FLAG(t))
					t->TALK = t->SPEN = 0;
				if ((t->OLDP == 0 && NEW_FRAME_UNVOICED_FLAG(t)) || (t->OLDP == 1 && !NEW_FRAME_UNVOICED_FLAG(t)) ||
				    (t->OLDE == 1 && !NEW_FRAME_SILENCE_FLAG(t)))
					t->inhibit = 1;
				else
					t->inhibit = 0;
			} else if (t->subcycle == 2) {   // (parameter updates on the B cycle of each PC)
				const int inhibit_state = (t->inhibit == 1) && (t->IP != 0);
				switch (t->PC) {
				case 0:
					if (t->IP == 0) t->pitch_zero = 0;
					t->current_energy = (int16_t)((t->current_energy + (((C->energytable[t->new_frame_energy_idx] - t->current_energy) * (1 - inhibit_state)) INTERP_SHIFT)) * (1 - t->zpar));
					break;
				case 1:
					t->current_pitch = (int16_t)((t->current_pitch + (((C->pitchtable[t->new_frame_pitch_idx] - t->current_pitch) * (1 - inhibit_state)) INTERP_SHIFT)) * (1 - t->zpar));
					break;
				case 2: case 3: case 4: case 5: case 6: case 7: case 8: case 9: case 10: case 11: {
					const int i = t->PC - 2;
					t->current_k[i] = (int16_t)((t->current_k[i] + (((C->ktable[i][t->new_frame_k_idx[i]] - t->current_k[i]) * (1 - inhibit_state)) INTERP_SHIFT)) * (1 - ((i < 4) ? t->zpar : t->uv_zpar)));
					break;
				}
				default:
					break;
				}
			}
			if (t->OLDP == 1)   // (unvoiced)
				t->excitation_data = (t->RNG & 1) ? (int16_t)~0x3f : 0x40;
			else   // (voiced: the chirp, held at its last entry past 51)
				t->excitation_data = (int8_t)C->chirptable[t->pitch_count >= 51 ? 51 : t->pitch_count];
			for (int i = 0; i < 20; i++) {   // (the LFSR, once per T cycle)
				const int bitout = ((t->RNG >> 12) & 1) ^ ((t->RNG >> 3) & 1) ^ ((t->RNG >> 2) & 1) ^ (t->RNG & 1);
				t->RNG = (uint16_t)((t->RNG << 1) | bitout);
			}
			int32_t this_sample = lattice_filter(t);
			while (this_sample > 16383) this_sample -= 32768;
			while (this_sample < -16384) this_sample += 32768;
			if (t->digital_select == 0)
				buffer[buf_count] = clip_analog((int16_t)this_sample);
			else {
				this_sample &= ~0xf;
				buffer[buf_count] = (int16_t)((this_sample * 2) | ((this_sample & 0x3e00) >> 9));
			}
			t->subcycle++;
			if (t->subcycle == 2 && t->PC == 12) {   // (RESETF3)
				if (t->IP == 7 && t->inhibit == 1) t->pitch_zero = 1;
				if (t->IP == 7) {   // (RESETL4: latch OLDE and OLDP)
					t->OLDE = NEW_FRAME_SILENCE_FLAG(t) ? 1 : 0;
					t->OLDP = NEW_FRAME_UNVOICED_FLAG(t) ? 1 : 0;
					t->TALKD = t->TALK;
					if (!t->TALK && t->SPEN) t->TALK = 1;
				}
				t->subcycle = t->subc_reload;
				t->PC = 0;
				t->IP = (uint8_t)((t->IP + 1) & 7);
			} else if (t->subcycle == 3) {
				t->subcycle = t->subc_reload;
				t->PC++;
			}
			t->pitch_count++;
			if (t->pitch_count >= t->current_pitch || t->pitch_zero == 1) t->pitch_count = 0;
			t->pitch_count &= 0x1ff;
		} else {
			t->subcycle++;
			if (t->subcycle == 2 && t->PC == 12) {
				if (t->IP == 7) {
					t->TALKD = t->TALK;
					if (!t->TALK && t->SPEN) t->TALK = 1;
				}
				t->subcycle = t->subc_reload;
				t->PC = 0;
				t->IP = (uint8_t)((t->IP + 1) & 7);
			} else if (t->subcycle == 3) {
				t->subcycle = t->subc_reload;
				t->PC++;
			}
			buffer[buf_count] = -1;   // (the chip outputs -1 every idle sample)
		}
		buf_count++;
		size--;
	}
}

static void start_speech(tms5110_t *t, int reload)
{
	perform_dummy_read(t);
	t->SPEN = 1;
	t->TALK = 1;   // (FAST_START_HACK)
	t->zpar = 1;
	t->uv_zpar = 1;
	t->OLDE = 1;
	t->OLDP = 1;
	t->subc_reload = (uint8_t)reload;
}

static void PDC_set(tms5110_t *t, int data)
{
	if (t->PDC == (data & 1))
		return;
	t->PDC = (uint8_t)(data & 1);
	if (t->PDC != 0)   // (a 1 -> 0 toggle processes the command on the CTL pins)
		return;
	switch (t->state) {   // (the first PDC toggles output, the next input)
	case CTL_STATE_INPUT: break;
	case CTL_STATE_NEXT_TTALK_OUTPUT: t->state = CTL_STATE_TTALK_OUTPUT; return;
	case CTL_STATE_TTALK_OUTPUT: t->state = CTL_STATE_INPUT; return;
	case CTL_STATE_NEXT_OUTPUT: t->state = CTL_STATE_OUTPUT; return;
	case CTL_STATE_OUTPUT: t->state = CTL_STATE_INPUT; return;
	}
	if (t->next_is_address) {
		t->next_is_address = 0;
		t->address = t->address | ((uint32_t)(t->CTL_pins & 0x0f) << t->addr_bit);
		t->addr_bit = (uint8_t)((t->addr_bit + 4) % 12);
		t->schedule_dummy_read = 1;
		new_int_write_addr(t, t->CTL_pins & 0x0f);
		return;
	}
	switch (t->CTL_pins & 0xe) {
	case CMD_RESET:
		perform_dummy_read(t);
		tms5110_reset(t);
		break;
	case CMD_LOAD_ADDRESS: t->next_is_address = 1; break;
	case CMD_OUTPUT: t->state = CTL_STATE_NEXT_OUTPUT; break;
	case CMD_SPKSLOW: start_speech(t, 0); break;
	case CMD_READ_BIT:
		if (t->schedule_dummy_read)
			perform_dummy_read(t);
		else {
			t->CTL_buffer >>= 1;
			t->CTL_buffer |= (uint8_t)(read_bits(t, 1) << 3);
			t->CTL_buffer &= 0xf;
		}
		break;
	case CMD_SPEAK: start_speech(t, 1); break;
	case CMD_READ_BRANCH:
		new_int_write(t, 0, 1, 1, 0);
		new_int_write(t, 1, 1, 1, 0);
		new_int_write(t, 0, 1, 1, 0);
		new_int_write(t, 0, 0, 0, 0);
		new_int_write(t, 1, 0, 0, 0);
		new_int_write(t, 0, 0, 0, 0);
		t->schedule_dummy_read = 0;
		break;
	case CMD_TEST_TALK: t->state = CTL_STATE_NEXT_TTALK_OUTPUT; break;
	default: break;
	}
}

void tms5110_reset(tms5110_t *t)
{
	t->digital_select = 0;   // (FORCE_DIGITAL 0: the analog output)
	t->SPEN = t->TALK = t->TALKD = 0;
	t->CTL_pins = 0;
	t->RNG = 0x1fff;
	t->CTL_buffer = 0;
	t->PDC = 0;
	t->new_frame_energy_idx = 0;
	t->current_energy = 0;
	t->previous_energy = 0;
	t->new_frame_pitch_idx = 0;
	t->current_pitch = 0;
	t->zpar = t->uv_zpar = 0;
	memset(t->new_frame_k_idx, 0, sizeof(t->new_frame_k_idx));
	memset(t->current_k, 0, sizeof(t->current_k));
	t->inhibit = 1;
	t->subcycle = 0;
	t->pitch_count = 0;
	t->pitch_zero = 0;
	t->PC = 0;
	t->subc_reload = 1;
	t->OLDE = t->OLDP = 1;
	t->IP = 0;
	memset(t->u, 0, sizeof(t->u));
	memset(t->x, 0, sizeof(t->x));
	t->schedule_dummy_read = 0;   // (no speech table: the PROM interface)
	t->next_is_address = 0;
	t->address = 0;
	t->addr_bit = 0;
}

void tms5110_init(tms5110_t *t)
{
	memset(t, 0, sizeof(*t));
	t->coeff = &tms5110a_coeff;
	t->state = CTL_STATE_INPUT;
	tms5110_reset(t);
}

void tms5110_set_tms5100(tms5110_t *t) { t->coeff = &t0280b_0281a_coeff; }

uint8_t tms5110_ctl_r(const tms5110_t *t)
{
	if (t->state == CTL_STATE_TTALK_OUTPUT)
		return (uint8_t)(t->SPEN | t->TALKD);   // (CTL1: still talking)
	if (t->state == CTL_STATE_OUTPUT)
		return t->CTL_buffer;
	return t->CTL_pins;   // (the bus in input mode: the last thing written)
}

void tms5110_ctl_w(tms5110_t *t, uint8_t data) { t->CTL_pins = data & 0xf; }
void tms5110_pdc_w(tms5110_t *t, int state) { PDC_set(t, state); }

// ---- tmsprom ----
static void tms_m0(void *user, int state) { tmsprom_m0_w((tmsprom_t *)user, state); }
static int tms_data(void *user) { return tmsprom_data_r((tmsprom_t *)user); }

void tmsprom_init(tmsprom_t *p, tms5110_t *tms, const uint8_t *prom, const uint8_t *rom, uint32_t rom_size)
{
	memset(p, 0, sizeof(*p));
	p->tms = tms;
	p->prom = prom;
	p->rom = rom;
	p->rom_size = rom_size;
	tms->user = p;
	tms->m0 = tms_m0;
	tms->data = tms_data;
}

static void update_prom_cnt(tmsprom_t *p)
{
	const uint16_t prev_val = (uint16_t)(p->prom[p->prom_cnt] | 0x0200);
	if (p->enable && (prev_val & (1 << p->stop_bit)))
		p->prom_cnt |= 0x10;
	else
		p->prom_cnt &= 0x0f;
}

void tmsprom_romclk(tmsprom_t *p)
{
	update_prom_cnt(p);
	const uint16_t ctrl = (uint16_t)(p->prom[p->prom_cnt] | 0x200);
	p->prom_cnt = ((p->prom_cnt + 1) & 0x0f) | (p->prom_cnt & 0x10);
	if (ctrl & (1 << p->reset_bit))
		p->address = 0;
	const uint8_t ctl = (uint8_t)(((ctrl >> p->ctl8_bit) & 1) << 3 | ((ctrl >> p->ctl4_bit) & 1) << 2 |
	                              ((ctrl >> p->ctl2_bit) & 1) << 1 | ((ctrl >> p->ctl1_bit) & 1));
	tms5110_ctl_w(p->tms, ctl);
	tms5110_pdc_w(p->tms, (ctrl >> p->pdc_bit) & 1);
}

void tmsprom_m0_w(tmsprom_t *p, int state)
{
	if (p->m0 && !state) {   // (falling edges count)
		p->address += 1;
		p->address &= p->rom_size - 1;
	}
	p->m0 = (uint8_t)state;
}

int tmsprom_data_r(tmsprom_t *p) { return (p->rom[p->base_address + p->address] >> p->bit) & 1; }

void tmsprom_rom_csq_w(tmsprom_t *p, int offset, int data)
{
	if (!data)
		p->base_address = (uint32_t)offset * p->rom_size;
}

void tmsprom_bit_w(tmsprom_t *p, uint8_t data) { p->bit = data; }

void tmsprom_enable_w(tmsprom_t *p, int state)
{
	if (state != p->enable) {
		p->enable = (uint8_t)state;
		update_prom_cnt(p);
		if (state)
			p->prom_cnt &= 0x10;
	}
}
