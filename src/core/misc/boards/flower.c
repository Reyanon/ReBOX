/*  Clarue Flower (Komax / Sega - Alpha licences).
    Ported from MAME 0.289 src/mame/misc/flower.cpp and flower_a.cpp (BSD-3-Clause, copyright-holders: Angelo Salese).
    Three Z80 at 4.608 MHz: the master and the slave share one map (their own ROM, the work RAM and the video RAM),
    the vblank asserts both IRQ 0 until a LS259 bit acks it; the coin is the master's NMI. The audio CPU: IRQ at
    90 Hz (HOLD), an NMI on each sound command when enabled, and the Flower custom sound chip (8 voices of 8-bit or
    4-bit samples through a volume ROM, 48 kHz). MAME's quantum: 4 CPU cycles. Screen: 288 x 224 of 384 x 264 at
    6.144 MHz (60.6 Hz): two 16 x 16 tilemaps of 16 x 16 tiles (fg pen 15 transparent), 63 zoomed sprites of up to
    2 x 2 tiles, a 36 x 28 text layer (pen 3 transparent), the whole picture mirrored when the screen is flipped.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 4608000
#define LINES 264
#define LINE_CYC 288             // (384 pixels at 6.144 MHz)
#define FRAME_CYC (LINES * LINE_CYC)
#define VBSTART 240
#define VIS_Y0 16
#define VIS_W 288
#define VIS_H 224
#define SLICE 4                  // (MAME set_maximum_quantum: clock / 4)
#define SND_DIV 96               // (the sound stream at 96 kHz / 2 = 48 kHz: 96 CPU cycles a sample)
#define AUDIO_IRQ_CYC (CPU_HZ / 90)

static uint8_t *s_rom[3], *s_samples, *s_vol, *s_proms;
static uint32_t s_rom_size[3], s_samples_size, s_vol_size;
static rbx_gfx s_text, s_tiles, s_sprites;
static uint16_t *s_temp;         // the picture before the flip (VIS_W x VIS_H, calloc)
static int s_port[4];
static z80 s_cpu[3];
static const uint8_t *s_map[3][256];

typedef struct {
	uint8_t start_nibbles[6], raw_frequency[4];
	uint32_t start_address, position;
	uint16_t frequency;
	uint8_t volume, volume_bank, enable, repeat;
} fl_voice;

static struct flower_state {
	uint8_t workram[0x2000], txvram[0x1000], fgvram[0x200], bgvram[0x200], aram[0x800];
	uint8_t fgscroll, bgscroll;
	uint8_t latch;               // LS259 outputs (1 flip, 2 master IRQ ack, 3 slave IRQ ack, 4 coin counter)
	uint8_t soundlatch, audio_nmi_enable, coin_prev;
	int irq[3];
	fl_voice voice[8];
	uint32_t snd_pos;            // samples made this frame
	uint64_t now;                // the master / slave / audio cycle grid (rebased each frame)
	uint64_t audio_irq_next;
	int sl;
	uint8_t state_end;
} *t;   // (calloc: ADR-040)

static struct {
	uint8_t spr[0x1f8], txvram[0x800], fgvram[0x200], bgvram[0x200];
	uint8_t fgscroll, bgscroll, flip;
} *s_snap;

static int16_t s_mix_table[256 * 8];   // make_mixer_table(8, 48), centred
static int16_t *s_mix_lookup;

static uint8_t port(int i) { return s_port[i] >= 0 ? (uint8_t)rbx_port_read(s_port[i]) : 0xff; }

// ---- the Flower custom sound chip (flower_sound_device) ----
static void snd_update(uint32_t upto)
{
	if (upto > FRAME_CYC / SND_DIV)
		upto = FRAME_CYC / SND_DIV;
	while (t->snd_pos < upto) {
		int mix = 0;
		for (int v = 0; v < 8; v++) {
			fl_voice *vo = &t->voice[v];
			if (!vo->enable)
				continue;
			const uint16_t vi = (uint16_t)(((((vo->volume | vo->volume_bank) & 0x2f) << 8)) | (((vo->position >> 6) & 1) << 12));
			uint8_t raw;
			if (vo->repeat) {
				raw = s_samples[(((vo->start_address >> 7) & 0x7e00) | ((vo->position >> 7) & 0x1ff)) & (s_samples_size - 1)];
				if ((vo->volume_bank & 0x10) != 0x10) {
					vo->enable = 0;
					continue;
				}
			} else {
				raw = s_samples[((vo->start_address + vo->position) >> 7) & 0x7fff & (s_samples_size - 1)];
				if (raw == 0xff) {
					vo->enable = 0;
					continue;
				}
			}
			mix += s_vol[(vi | raw) & 0x3fff & (s_vol_size - 1)] - 0x80;
			vo->position += vo->frequency;
		}
		if (mix < -128 * 8)
			mix = -128 * 8;
		if (mix > 128 * 8 - 1)
			mix = 128 * 8 - 1;
		rbx_audio_put(s_mix_lookup[mix]);
		t->snd_pos++;
	}
}

static void snd_write(uint8_t off, uint8_t v)   // the chip's io space (7 address bits)
{
	snd_update((uint32_t)((s_cpu[2].cyc - 0) / SND_DIV));
	fl_voice *vo = &t->voice[(off >> 3) & 7];
	switch (off & 0x47) {
	case 0x00: case 0x01: case 0x02: case 0x03:
		vo->raw_frequency[off & 3] = v;
		vo->frequency = (uint16_t)(((vo->raw_frequency[2] & 0xf) << 12) | ((vo->raw_frequency[3] & 0xf) << 8) |
		                           ((vo->raw_frequency[0] & 0xf) << 4) | (vo->raw_frequency[1] & 0xf));
		break;
	case 0x04: vo->repeat = (v >> 4) & 1; break;
	case 0x07: vo->volume = v >> 4; break;
	case 0x40: case 0x41: case 0x42: case 0x43: case 0x44: case 0x45:
		vo->start_nibbles[off & 7] = v;
		break;
	case 0x47:
		vo->enable = 1;
		vo->volume_bank = (uint8_t)((v & 3) << 4);
		vo->start_address = 0;
		vo->position = 0;
		for (int i = 5; i >= 0; i--)
			vo->start_address = (vo->start_address << 4) | (vo->start_nibbles[i] & 0xf);
		break;
	default: break;
	}
}

// ---- the master / slave map ----
static uint8_t shared_read(int cpu, uint16_t a)
{
	if (a < 0x8000) return a < s_rom_size[cpu] ? s_rom[cpu][a] : 0;
	if (a >= 0xc000 && a < 0xe000) return t->workram[a & 0x1fff];
	if (a >= 0xe000 && a < 0xf000) return t->txvram[a & 0xfff];
	if (a >= 0xf000 && a < 0xf200) return t->fgvram[a & 0x1ff];
	if (a >= 0xf800 && a < 0xfa00) return t->bgvram[a & 0x1ff];
	switch (a) {
	case 0xa100: return port(0);
	case 0xa101: return port(1);
	case 0xa102: return port(2);
	case 0xa103: return port(3);
	case 0xf200: return t->fgscroll;
	case 0xfa00: return t->bgscroll;
	default: return 0;
	}
}

static void shared_write(uint16_t a, uint8_t v)
{
	if (a >= 0xc000 && a < 0xe000) t->workram[a & 0x1fff] = v;
	else if (a >= 0xe000 && a < 0xf000) t->txvram[a & 0xfff] = v;
	else if (a >= 0xf000 && a < 0xf200) t->fgvram[a & 0x1ff] = v;
	else if (a >= 0xf800 && a < 0xfa00) t->bgvram[a & 0x1ff] = v;
	else if (a == 0xf200) t->fgscroll = v;
	else if (a == 0xfa00) t->bgscroll = v;
	else if (a >= 0xa000 && a <= 0xa007) {   // LS259: a callback only when the bit changes
		const int bit = a & 7, d = v & 1;
		if (((t->latch >> bit) & 1) == d)
			return;
		t->latch = (uint8_t)((t->latch & ~(1 << bit)) | (d << bit));
		if (!d && bit == 2) t->irq[0] = 0;
		if (!d && bit == 3) t->irq[1] = 0;
	} else if (a == 0xa400) {   // sound_command_w
		t->soundlatch = v;
		if (t->audio_nmi_enable)
			z80_gen_nmi(&s_cpu[2]);
	}
}

static uint8_t master_read(void *u, uint16_t a) { (void)u; return shared_read(0, a); }
static uint8_t slave_read(void *u, uint16_t a) { (void)u; return shared_read(1, a); }
static void any_write(void *u, uint16_t a, uint8_t v) { (void)u; shared_write(a, v); }

// ---- the audio CPU ----
static uint8_t audio_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x4000) return a < s_rom_size[2] ? s_rom[2][a] : 0;
	if (a == 0x6000) return t->soundlatch;
	if (a >= 0xc000 && a < 0xc800) return t->aram[a & 0x7ff];
	return 0;
}

static void audio_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xc000 && a < 0xc800) t->aram[a & 0x7ff] = v;
	else if (a == 0x4001) t->audio_nmi_enable = v & 1;
	else if (a >= 0x8000 && a < 0x8040) snd_write((uint8_t)(a & 0x3f), v);
	else if (a >= 0xa000 && a < 0xa040) snd_write((uint8_t)((a & 0x3f) | 0x40), v);
}

static uint8_t z_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void z_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

static void cpu_hooks(int i)
{
	z80 *z = &s_cpu[i];
	z->read_byte = i == 0 ? master_read : i == 1 ? slave_read : audio_read;
	z->write_byte = i == 2 ? audio_write : any_write;
	z->port_in = z_in;
	z->port_out = z_out;
	z->userdata = NULL;
	z->read_map = s_map[i];
	z->op_rom = NULL;
}

// ---- video ----
static inline void put8(uint16_t *d, const uint8_t *r, uint16_t pen, int x0, int trans)
{
	for (int x = 0; x < 8; x++) {
		const int dx = x0 + x;
		if ((unsigned)dx >= VIS_W)
			continue;
		const uint8_t p = r[x];
		if (p != trans)
			d[dx] = (uint16_t)(pen + p);
	}
}

// a 16 x 16 tilemap of 16 x 16 tiles: screen (x, y) shows map ((x - 16) & 255, (y + scroll) & 255)
static void draw_bg(const uint8_t *vram, uint8_t scroll, int trans)
{
	for (int y = 0; y < VIS_H; y++) {
		const int my = (y + VIS_Y0 + scroll) & 255;
		uint16_t *d = s_temp + y * VIS_W;
		for (int x = 0; x < VIS_W; x++) {
			const int mx = (x - 16) & 255;
			const int idx = (my >> 4) * 16 + (mx >> 4);
			const uint8_t p = s_tiles.pix[vram[idx] * 256 + (my & 15) * 16 + (mx & 15)];
			if (p != trans)
				d[x] = (uint16_t)((vram[idx + 0x100] >> 4) * 16 + p);
		}
	}
}

// gfx_element::zoom_transpen (transparent pen 15)
static void zoom_transpen(uint32_t code, int color, int flipx, int flipy, int sx, int sy, uint32_t scalex, uint32_t scaley)
{
	const int dw = (int)((scalex * 16 + 0x8000) >> 16), dh = (int)((scaley * 16 + 0x8000) >> 16);
	if (dw < 1 || dh < 1)
		return;
	int dx = (16 << 16) / dw, dy = (16 << 16) / dh;
	int xb = 0, yb = 0;
	if (flipx) {
		xb = (dw - 1) * dx;
		dx = -dx;
	}
	if (flipy) {
		yb = (dh - 1) * dy;
		dy = -dy;
	}
	int ex = sx + dw, ey = sy + dh;
	const int y0 = VIS_Y0, y1 = VIS_Y0 + VIS_H;
	if (sx < 0) {
		xb += -sx * dx;
		sx = 0;
	}
	if (sy < y0) {
		yb += (y0 - sy) * dy;
		sy = y0;
	}
	if (ex > VIS_W)
		ex = VIS_W;
	if (ey > y1)
		ey = y1;
	if (sx >= ex || sy >= ey)
		return;
	const uint8_t *g = s_sprites.pix + (code % s_sprites.count) * 256;
	const uint16_t pen = (uint16_t)(color * 16);
	int yi = yb;
	for (int y = sy; y < ey; y++, yi += dy) {
		const uint8_t *r = g + (yi >> 16) * 16;
		uint16_t *d = s_temp + (y - VIS_Y0) * VIS_W;
		int xi = xb;
		for (int x = sx; x < ex; x++, xi += dx) {
			const uint8_t p = r[xi >> 16];
			if (p != 15)
				d[x] = (uint16_t)(pen + p);
		}
	}
}

static void draw_sprites(void)
{
	const uint8_t *sp = s_snap->spr;   // (workram 0x1e08)
	const int flip = s_snap->flip;
	for (int i = 0x1f0; i >= 0; i -= 8) {
		uint32_t tile = sp[i + 1] & 0x3f;
		const int color = sp[i + 6] >> 4;
		int x = (sp[i + 4] | (sp[i + 5] << 8)) - 39;
		int y = 241 - sp[i + 0];
		const uint8_t attr = sp[i + 2];
		const int fy = (sp[i + 1] >> 7) & 1, fx = (sp[i + 1] >> 6) & 1;
		const int ysize = ((sp[i + 3] & 0x80) >> 7) + 1, xsize = ((sp[i + 3] & 0x08) >> 3) + 1;
		const int ydiv = ysize == 2 ? 1 : 2, xdiv = xsize == 2 ? 1 : 2;
		const uint32_t yz = (uint32_t)(((sp[i + 3] & 0x70) >> 4) + 1) << 13, xz = (uint32_t)((sp[i + 3] & 0x07) + 1) << 13;
		const int ypixels = (int)((yz * 16) >> 16), xpixels = (int)((xz * 16) >> 16);
		tile |= (uint32_t)(attr & 1) << 6;
		tile |= (uint32_t)(attr & 8) << 4;
		if (flip) {
			x += xsize * 16;
			x = 288 - x;
			y -= 2;
		}
		if (ysize == 2)
			y -= 16;
		for (int yi = 0; yi < ysize; yi++) {
			const int yoffs = (16 - ypixels) / ydiv;
			for (int xi = 0; xi < xsize; xi++) {
				const int xoffs = (16 - xpixels) / xdiv;
				int to = fx ? (xsize - xi - 1) * 8 : xi * 8;
				to += fy ? (ysize - yi - 1) : yi;
				zoom_transpen(tile + (uint32_t)to, color, fx, fy, x + xi * xpixels + xoffs, y + yi * ypixels + yoffs, xz, yz);
			}
		}
	}
}

static void draw_text(void)
{
	// the 36 x 28 layer (tilemap_scan), scrolled 16 lines up: screen line y shows row (y - 16) / 8
	for (int row = 0; row < 28; row++)
		for (int col = 0; col < 36; col++) {
			const uint32_t r = (uint32_t)row + 2, c = (uint32_t)col - 2;
			const uint32_t idx = (c & 0x20) ? ((c & 0x1f) << 5) + r : (r << 5) + c;
			const uint8_t code = s_snap->txvram[idx & 0x3ff];
			const uint16_t pen = (uint16_t)(((s_snap->txvram[(idx & 0x3ff) + 0x400] & 0xfc) >> 2) * 4);
			const uint8_t *g = s_text.pix + (code % s_text.count) * 64;
			for (int y = 0; y < 8; y++)
				put8(s_temp + (row * 8 + y) * VIS_W, g + y * 8, pen, col * 8, 3);
		}
}

static void fl_render(void)
{
	for (int i = 0; i < 256; i++) {
		int c[3];
		for (int k = 0; k < 3; k++) {
			const uint8_t v = s_proms[i + k * 256];
			c[k] = 0x0e * (v & 1) + 0x1f * ((v >> 1) & 1) + 0x43 * ((v >> 2) & 1) + 0x8f * ((v >> 3) & 1);
		}
		rbx_video.palette[i] = (uint32_t)(c[0] << 16 | c[1] << 8 | c[2]);
	}
	draw_bg(s_snap->bgvram, s_snap->bgscroll, -1);
	draw_bg(s_snap->fgvram, s_snap->fgscroll, 15);
	draw_sprites();
	draw_text();
	// copybitmap, flipped about the visible area when the screen is (dest = 287 - x, 255 - y)
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		if (!s_snap->flip)
			memcpy(d, s_temp + y * VIS_W, VIS_W * sizeof(uint16_t));
		else {
			const uint16_t *s = s_temp + (VIS_H - 1 - y) * VIS_W;
			for (int x = 0; x < VIS_W; x++)
				d[x] = s[VIS_W - 1 - x];
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->spr, t->workram + 0x1e08, sizeof(s_snap->spr));
	memcpy(s_snap->txvram, t->txvram, sizeof(s_snap->txvram));
	memcpy(s_snap->fgvram, t->fgvram, sizeof(s_snap->fgvram));
	memcpy(s_snap->bgvram, t->bgvram, sizeof(s_snap->bgvram));
	s_snap->fgscroll = t->fgscroll;
	s_snap->bgscroll = t->bgscroll;
	s_snap->flip = (t->latch >> 1) & 1;
	rbx_video_frame_done();
}

// ---- frame ----
static void run_to(uint64_t end)
{
	for (int i = 0; i < 2; i++)
		if (s_cpu[i].cyc < end)
			z80_run(&s_cpu[i], (unsigned long)end, &t->irq[i], 0);
	if (s_cpu[2].cyc < end)
		z80_run(&s_cpu[2], (unsigned long)end, &t->irq[2], 1);
}

static void fl_frame(void)
{
	rbx_audio.frame_mhz = 60606;
	// the coin: the master's NMI on its press (PORT_CHANGED_MEMBER coin_inserted)
	const uint8_t coin = port(2) & 1;
	if (t->coin_prev && !coin)
		z80_gen_nmi(&s_cpu[0]);
	t->coin_prev = coin;
	for (int l = 0; l < LINES; l++) {
		if (t->sl == VBSTART) {
			vblank_capture();
			t->irq[0] = t->irq[1] = 1;
		}
		for (int c = 0; c < LINE_CYC; c += SLICE) {
			const uint64_t end = t->now + SLICE;
			if (t->audio_irq_next < end) {
				run_to(t->audio_irq_next);
				t->irq[2] = 1;
				t->audio_irq_next += AUDIO_IRQ_CYC;
			}
			run_to(end);
			t->now = end;
		}
		t->sl = t->sl + 1 == LINES ? 0 : t->sl + 1;
	}
	snd_update(FRAME_CYC / SND_DIV);
	for (int i = 0; i < 3; i++)
		s_cpu[i].cyc -= (unsigned long)t->now;
	t->audio_irq_next -= t->now;
	t->now = 0;
	t->snd_pos = 0;
}

// ---- init ----
static void fl_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(struct flower_state, state_end));
	for (int i = 0; i < 3; i++) {
		z80_init(&s_cpu[i]);
		cpu_hooks(i);
		s_cpu[i].int_data = 0xff;
	}
	t->coin_prev = 1;
	t->audio_irq_next = AUDIO_IRQ_CYC;
}

static int fl_supported(const char *machine) { return !strcmp(machine, "flower"); }

static void fl_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_text);
	rbx_gfx_free(&s_tiles);
	rbx_gfx_free(&s_sprites);
	free(s_temp);
	free(s_snap);
	free(t);
	s_temp = NULL;
	s_snap = NULL;
	t = NULL;
}

static int fl_init(const rbx_game *g)
{
	static const char *const cpus[3] = { "mastercpu", "slavecpu", "audiocpu" };
	for (int i = 0; i < 3; i++)
		s_rom[i] = rbx_region(cpus[i], &s_rom_size[i]);
	uint32_t ntx = 0, nti = 0, nsp = 0, np = 0;
	const uint8_t *tx = rbx_region("text", &ntx), *ti = rbx_region("tiles", &nti), *sp = rbx_region("sprites", &nsp);
	s_samples = rbx_region("flower:samples", &s_samples_size);
	s_vol = rbx_region("flower:soundvol", &s_vol_size);
	s_proms = rbx_region("proms", &np);
	if (!s_rom[0] || !s_rom[1] || !s_rom[2] || !tx || ntx < 0x2000 || !ti || nti < 0x8000 || !sp || nsp < 0x8000 ||
	    !s_samples || s_samples_size != 0x8000 || !s_vol || s_vol_size != 0x4000 || !s_proms || np < 0x300) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	static const uint32_t cpl[2] = { 0, 4 }, cx[8] = { 0, 1, 2, 3, 8, 9, 10, 11 },
	                      cy[8] = { 0, 16, 32, 48, 64, 80, 96, 112 };
	static const rbx_gfx_layout charlayout = { 8, 8, 2, cpl, cx, cy, 128 };
	static const uint32_t tpl[4] = { 0, 4, 0x4000 * 8, 0x4000 * 8 + 4 },
	                      tx_[16] = { 0, 1, 2, 3, 8, 9, 10, 11, 128, 129, 130, 131, 136, 137, 138, 139 },
	                      ty[16] = { 0, 16, 32, 48, 64, 80, 96, 112, 256, 272, 288, 304, 320, 336, 352, 368 };
	static const rbx_gfx_layout tilelayout = { 16, 16, 4, tpl, tx_, ty, 512 };
	t = calloc(1, sizeof(*t));
	s_snap = calloc(1, sizeof(*s_snap));
	s_temp = calloc(VIS_W * VIS_H, sizeof(uint16_t));
	if (!t || !s_snap || !s_temp || rbx_gfx_decode(&s_text, &charlayout, tx, 0x2000) ||
	    rbx_gfx_decode(&s_tiles, &tilelayout, ti, 0x4000) || rbx_gfx_decode(&s_sprites, &tilelayout, sp, 0x4000) ||
	    rbx_audio_setup(CPU_HZ / SND_DIV) || rbx_video_setup(VIS_W, VIS_H, 256)) {
		rbx_fail("%s: out of memory", g->set);
		fl_exit();
		return -1;
	}
	// make_mixer_table(8 voices, gain 48)
	s_mix_lookup = s_mix_table + 128 * 8;
	for (int i = 0; i < 8 * 128; i++) {
		int v = i * 48 * 16 / 8;
		if (v > 32767)
			v = 32767;
		s_mix_lookup[i] = (int16_t)v;
		s_mix_lookup[-i] = (int16_t)-v;
	}
	memset(s_map, 0, sizeof(s_map));
	for (int i = 0; i < 3; i++) {
		const uint32_t end = i == 2 ? 0x40 : 0x80;
		for (uint32_t p = 0; p < end; p++)
			if (p * 256 + 256 <= s_rom_size[i])
				s_map[i][p] = s_rom[i] + p * 256;
	}
	static const char *const names[4] = { "P1", "P2", "DSW1", "DSW2" };
	for (int i = 0; i < 4; i++)
		s_port[i] = rbx_port_find(names[i]);
	fl_reset();
	return 0;
}

// ---- save state ----
static int fl_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "flower", t, (uint32_t)offsetof(struct flower_state, state_end));
	static const char *const tags[3] = { "fl_master", "fl_slave", "fl_audio" };
	for (int i = 0; i < 3; i++) {
		z80 c = s_cpu[i];
		rc |= rbx_state_io(ctx, tags[i], &c, sizeof(c));
		if (!rc && load) {
			s_cpu[i] = c;
			cpu_hooks(i);
		}
	}
	return rc ? -1 : 0;
}

static int fl_save(void *ctx) { return fl_state(ctx, 0); }
static int fl_load(void *ctx) { return fl_state(ctx, 1); }

const rbx_driver rbx_drv_flower = { "Clarue Flower", fl_init, fl_exit, fl_reset, fl_frame, fl_save, fl_load,
                                    fl_supported, fl_render, NULL };
