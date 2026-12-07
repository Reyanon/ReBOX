/*  Jaleco Naughty Boy hardware: Naughty Boy, Pop Flamer, Trivia Master. Ported from MAME 0.289
    src/mame/phoenix/naughtyb.cpp, naughtyb_v.cpp, naughtyb.h (BSD-3-Clause, copyright-holders: Brad Oliver, Sal and
    John Bugliarisi, Paul Priest) and MAME's compute_resistor_weights / combine_weights (src/lib/util/resnet.cpp,
    BSD-3-Clause, copyright-holders: Couriersud).
    A Z80 at 3 MHz, NMI from the coin; two 2bpp 8x8 tile layers drawn into a 68 x 28 virtual screen (the fixed columns
    left and right, the scrolled 32 columns between), 2 x 256 x 4 colour PROMs through 270 / 130 ohm networks. Sound:
    the Pleiads-type custom board with Naughty Boy's / Pop Flamer's values and the TMS3615 (phoenix_a.c). Pop Flamer's
    protection reads as MAME's kludge; Trivia Master's question ROM window.
    288 x 224 of 384 x 256 at 6 MHz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "phoenix_a.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 3000000
#define LINES 256
#define LINE_RATE 15625        // 6 MHz / 384
#define VBSTART 224
#define VIS_W 288
#define VIS_H 224
#define TMP_W (68 * 8)

typedef struct {
	uint8_t ram[0x4000];
	uint8_t vram[0x800], vram2[0x800], scroll[0x800];
	uint8_t cocktail, palreg, bankreg, coin;
	uint8_t prot_seed, prot_count, r_index, pad;
	uint32_t question;
	uint64_t lines, samples;
} nb_state;

static nb_state *S;
static z80 s_z80;
static const uint8_t *s_rom, *s_user1;
static uint32_t s_user1_size;
static uint8_t *s_tiles[2];       // 512 tiles of 8 x 8, one byte per pixel
static uint8_t *s_tmp;            // the 68 x 28 virtual screen (pens)
static const uint8_t *s_map[256];
static uint32_t s_pal[256];
static int s_popflame_map, s_popflame_prot, s_trvmstr;
static int s_port_in0, s_port_in0c, s_port_dsw, s_port_fake;
static int32_t s_snd[1024];

// ---- I/O ----
static uint8_t in0_r(void)
{
	uint8_t in0 = s_port_in0 >= 0 ? (uint8_t)rbx_port_read(s_port_in0) : 0xff;
	if (S->cocktail && s_port_in0c >= 0)   // cabinet == cocktail and handling player 2
		in0 = (uint8_t)((in0 & 0x03) | (rbx_port_read(s_port_in0c) & 0xfc));
	return in0;
}

static uint8_t dsw0_r(int line)
{
	uint8_t d = s_port_dsw >= 0 ? (uint8_t)rbx_port_read(s_port_dsw) : 0;
	return (uint8_t)((d & 0x7f) | (line >= VBSTART ? 0 : 0x80));   // vblank (active low) replaces the cabinet DIP
}

static int s_line;

static uint8_t prot_r(void)   // popflame_protection_r
{
	static const uint8_t seed00[4] = { 0x78, 0x68, 0x48, 0x38 | 0x80 };
	static const uint8_t seed10[4] = { 0x68, 0x60, 0x68, 0x60 | 0x80 };
	uint8_t seedxx = S->r_index < 0x89 ? 1 : 0;
	S->prot_count = (uint8_t)((S->prot_count + 1) % 4);
	return (uint8_t)((S->prot_seed == 0x10 ? seed10 : seed00)[S->prot_count] | seedxx);
}

static uint8_t mem_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x4000)
		return s_rom[a];
	if (a < 0x8000)
		return S->ram[a - 0x4000];
	if (a < 0x8800)
		return S->vram[a - 0x8000];
	if (a < 0x9000)
		return S->vram2[a - 0x8800];
	if (a < 0x9800)
		return (s_popflame_prot && (a == 0x9000 || a == 0x9090)) ? prot_r() : 0;
	if (a < 0xa000)
		return S->scroll[a - 0x9800];
	if (a >= 0xb000 && a < 0xb800)
		return in0_r();
	if (a >= 0xb800 && a < 0xc000)
		return dsw0_r(s_line);
	if (s_trvmstr && a >= 0xc000 && a <= 0xc002)
		return s_user1 && S->question < s_user1_size ? s_user1[S->question] : 0;
	return 0;
}

static void videoreg_w(uint8_t d)
{
	phx_snd_control_c_w(d);
	S->cocktail = (uint8_t)((s_port_dsw >= 0 && (rbx_port_read(s_port_dsw) & 0x80)) && (d & 1));
	S->palreg = (d >> 1) & 3;   // palette select: bits 1 and 2
	S->bankreg = s_popflame_map ? (d >> 3) & 1 : (d >> 2) & 1;
}

static void mem_w(void *u, uint16_t a, uint8_t d)
{
	(void)u;
	if (a < 0x4000)
		return;
	if (a < 0x8000)
		S->ram[a - 0x4000] = d;
	else if (a < 0x8800)
		S->vram[a - 0x8000] = d;
	else if (a < 0x9000)
		S->vram2[a - 0x8800] = d;
	else if (a < 0x9800)
		videoreg_w(d);
	else if (a < 0xa000)
		S->scroll[a - 0x9800] = d;
	else if (a < 0xa800)
		phx_snd_control_a_w(d);
	else if (a < 0xb000)
		phx_snd_control_b_w(d);
	else if (s_popflame_prot && a >= 0xb000 && a < 0xb100) {   // popflame_protection_w
		if ((d & 1) && !(S->prot_seed & 1))
			S->r_index = 0;
		if ((d & 8) && !(S->prot_seed & 8))
			S->r_index++;
		S->prot_seed = d & 0x10;
	} else if (s_trvmstr && a >= 0xc000 && a <= 0xc002) {   // trvmstr_questions_w
		int sh = (a - 0xc000) * 8;
		S->question = (S->question & ~(0xffu << sh)) | ((uint32_t)d << sh);
	}
}

static uint8_t port_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void port_out(z80 *z, uint8_t p, uint8_t d) { (void)z; (void)p; (void)d; }

static void build_map(void)
{
	for (int p = 0; p < 256; p++)
		s_map[p] = p < 0x40 ? s_rom + p * 0x100 : p < 0x80 ? S->ram + (p - 0x40) * 0x100 :
		           p < 0x88 ? S->vram + (p - 0x80) * 0x100 : p < 0x90 ? S->vram2 + (p - 0x88) * 0x100 :
		           (p >= 0x98 && p < 0xa0) ? S->scroll + (p - 0x98) * 0x100 : NULL;
	s_z80.read_map = s_map;
}

// ---- video ----
static void decode(int i, const uint8_t *g)
{
	// charlayout: 512 chars, planes { 512*8*8, 0 }, x offsets 7..0 (pixel x = bit x)
	for (int t = 0; t < 512; t++)
		for (int y = 0; y < 8; y++) {
			uint8_t hi = g[0x1000 + t * 8 + y], lo = g[t * 8 + y];
			for (int x = 0; x < 8; x++)
				s_tiles[i][t * 64 + y * 8 + x] = (uint8_t)(((hi >> x) & 1) << 1 | ((lo >> x) & 1));
		}
}

static void draw_tile(int layer, int code, int color, int flip, int sx, int sy)
{
	const uint8_t *t = s_tiles[layer] + (code & 511) * 64;
	const int base = (layer ? 128 : 0) + color * 4;
	for (int y = 0; y < 8; y++) {
		uint8_t *d = s_tmp + (sy + y) * TMP_W + sx;
		const uint8_t *s = t + (flip ? 7 - y : y) * 8;
		for (int x = 0; x < 8; x++) {
			int v = s[flip ? 7 - x : x];
			if (layer == 0 || v)
				d[x] = (uint8_t)(base + v);
		}
	}
}

static void render(void)
{
	const int c = S->cocktail;
	for (int offs = 0x800 - 1; offs >= 0; offs--) {
		int sx, sy;
		if (offs < 0x700) {
			sx = c ? 63 - offs % 64 : offs % 64;
			sy = c ? 27 - offs / 64 : offs / 64;
		} else {
			sx = 64 + (c ? 3 - (offs - 0x700) % 4 : (offs - 0x700) % 4);
			sy = c ? 27 - (offs - 0x700) / 4 : (offs - 0x700) / 4;
		}
		if (sy < 0 || sy >= 28)   // (outside the 68 x 28 bitmap: clipped)
			continue;
		draw_tile(0, S->vram2[offs] + 256 * S->bankreg, (S->vram2[offs] >> 5) + 8 * S->palreg, c, 8 * sx, 8 * sy);
		draw_tile(1, S->vram[offs] + 256 * S->bankreg, (S->vram[offs] >> 5) + 8 * S->palreg, c, 8 * sx, 8 * sy);
	}
	rbx_video_wait_idle();
	const int scrollx = c ? S->scroll[0] - 239 : -S->scroll[0] + 16;
	for (int y = 0; y < VIS_H; y++) {
		const uint8_t *src = s_tmp + y * TMP_W;
		uint16_t *d = rbx_video.bitmap + (size_t)y * rbx_video.pitch;
		for (int x = 0; x < 16; x++)     // copybitmap(..., -66*8, ..., leftvisiblearea)
			d[x] = src[x + 66 * 8];
		for (int x = 272; x < 288; x++)  // copybitmap(..., -30*8, ..., rightvisiblearea)
			d[x] = src[x + 30 * 8];
		for (int x = 16; x < 272; x++) {  // copyscrollbitmap: wraps at the source width
			int sxx = (x - scrollx) % TMP_W;
			if (sxx < 0)
				sxx += TMP_W;
			d[x] = src[sxx];
		}
	}
	for (int i = 0; i < 256; i++)
		rbx_video.palette[i] = s_pal[i];
	rbx_video_frame_done();
}

static void build_palette(const uint8_t *prom)
{
	// compute_resistor_weights(0, 255, -1.0, 2, { 270, 130 }, ...): no pull resistors
	static const int res[2] = { 270, 130 };
	double w[2];
	for (int n = 0; n < 2; n++) {
		double R0 = 1.0 / 1e12 + 1.0 / res[1 - n], R1 = 1.0 / 1e12 + 1.0 / res[n];
		R0 = 1.0 / R0;
		R1 = 1.0 / R1;
		w[n] = 255.0 * R0 / (R1 + R0);
	}
	const double scale = 255.0 / (w[0] + w[1]);
	w[0] *= scale;
	w[1] *= scale;
	for (int i = 0; i < 256; i++) {
		const uint8_t lo = prom[i], hi = prom[i + 0x100];
		int r = (int)(w[0] * (lo & 1) + w[1] * (hi & 1) + 0.5);
		int g = (int)(w[0] * ((lo >> 2) & 1) + w[1] * ((hi >> 2) & 1) + 0.5);
		int b = (int)(w[0] * ((lo >> 1) & 1) + w[1] * ((hi >> 1) & 1) + 0.5);
		// set_pen_color(bitswap<8>(i, 5, 7, 6, 2, 1, 0, 4, 3), ...)
		int pen = ((i >> 5) & 1) << 7 | ((i >> 7) & 1) << 6 | ((i >> 6) & 1) << 5 | ((i >> 2) & 1) << 4 |
		          ((i >> 1) & 1) << 3 | (i & 1) << 2 | ((i >> 4) & 1) << 1 | ((i >> 3) & 1);
		s_pal[pen] = (uint32_t)(r << 16 | g << 8 | b);
	}
}

// ---- machine ----
static void nb_exit(void);
static void nb_reset(void);

static int nb_init(const rbx_game *g)
{
	uint32_t rs, ps, g1, g2;
	s_popflame_map = !strncmp(g->machine, "popflame", 8);
	s_popflame_prot = !strcmp(g->machine, "popflame:popflame");
	s_trvmstr = strstr(g->machine, ":trvmstr") != NULL;
	s_rom = rbx_region("maincpu", &rs);
	const uint8_t *prom = rbx_region("proms", &ps);
	const uint8_t *gfx1 = rbx_region("gfx1", &g1), *gfx2 = rbx_region("gfx2", &g2);
	s_user1 = rbx_region("user1", &s_user1_size);
	if (!s_rom || rs < 0x4000 || !prom || ps < 0x200 || !gfx1 || g1 < 0x2000 || !gfx2 || g2 < 0x2000 ||
		(s_trvmstr && !s_user1)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	S = (nb_state *)calloc(1, sizeof(nb_state));
	s_tiles[0] = (uint8_t *)malloc(512 * 64);
	s_tiles[1] = (uint8_t *)malloc(512 * 64);
	s_tmp = (uint8_t *)calloc(TMP_W * 224, 1);
	if (!S || !s_tiles[0] || !s_tiles[1] || !s_tmp) {
		rbx_fail("%s: out of memory", g->set);
		nb_exit();
		return -1;
	}
	decode(0, gfx1);
	decode(1, gfx2);
	build_palette(prom);
	s_port_in0 = rbx_port_find("IN0");
	s_port_in0c = rbx_port_find("IN0_COCKTAIL");
	s_port_dsw = rbx_port_find("DSW0");
	s_port_fake = rbx_port_find("FAKE");
	if (rbx_audio_setup(PHX_SND_RATE) || rbx_video_setup(VIS_W, VIS_H, 256)) {
		nb_exit();
		return -1;
	}
	rbx_audio.frame_mhz = (uint32_t)((uint64_t)LINE_RATE * 1000u / LINES);
	phx_snd_init(s_popflame_map ? PHX_SND_POPFLAME : PHX_SND_NAUGHTYB);
	memset(&s_z80, 0, sizeof(s_z80));
	nb_reset();
	return 0;
}

static void nb_exit(void)
{
	free(S);
	S = NULL;
	for (int i = 0; i < 2; i++) {
		free(s_tiles[i]);
		s_tiles[i] = NULL;
	}
	free(s_tmp);
	s_tmp = NULL;
}

static void nb_reset(void)
{
	memset(S, 0, sizeof(*S));
	memset(s_tmp, 0, TMP_W * 224);
	z80_init(&s_z80);
	s_z80.read_byte = mem_r;
	s_z80.write_byte = mem_w;
	s_z80.port_in = port_in;
	s_z80.port_out = port_out;
	build_map();
	phx_snd_reset();
}

static void nb_frame(void)
{
	// coin_inserted: NMI asserted while the coin is in (an edge on the Z80)
	const uint8_t coin = s_port_fake >= 0 ? (uint8_t)(rbx_port_read(s_port_fake) & 1) : 0;
	if (coin && !S->coin)
		z80_gen_nmi(&s_z80);
	S->coin = coin;
	int line_int = 0;
	for (int line = 0; line < LINES; line++) {
		s_line = line;
		if (line == VBSTART)
			render();
		S->lines++;
		const unsigned long end = (unsigned long)(S->lines * CPU_CLOCK / LINE_RATE);
		z80_run(&s_z80, end, &line_int, 0);
		const uint64_t target = S->lines * PHX_SND_RATE / LINE_RATE;
		int n = (int)(target - S->samples);
		S->samples = target;
		if (n > (int)(sizeof(s_snd) / sizeof(s_snd[0])))
			n = (int)(sizeof(s_snd) / sizeof(s_snd[0]));
		phx_snd_render(s_snd, n);
		for (int i = 0; i < n; i++) {
			rbx_audio_put(s_snd[i]);
		}
	}
}

static int nb_state_io(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	z80 z = s_z80;
	if (rbx_state_io(ctx, "nbS", S, sizeof(*S)) || rbx_state_io(ctx, "nbz80", &z, sizeof(z)) || phx_snd_state(ctx, load))
		return -1;
	if (load) {   // (the callbacks and the read map stay this run's)
		const z80 keep = s_z80;
		z.read_byte = keep.read_byte; z.write_byte = keep.write_byte; z.port_in = keep.port_in;
		z.port_out = keep.port_out; z.userdata = NULL; z.read_map = NULL; z.op_rom = NULL;
		s_z80 = z;
		build_map();
	}
	return 0;
}
static int nb_save(void *ctx) { return nb_state_io(ctx, 0); }
static int nb_load(void *ctx) { return nb_state_io(ctx, 1); }
static int nb_supported(const char *machine)
{
	return !strcmp(machine, "naughtyb") || !strcmp(machine, "popflame") || !strcmp(machine, "popflame:popflame") ||
	       !strcmp(machine, "naughtyb:trvmstr");
}

const rbx_driver rbx_drv_naughtyb = { "Jaleco Naughty Boy", nb_init, nb_exit, nb_reset, nb_frame, nb_save, nb_load,
                                      nb_supported, NULL, NULL };
