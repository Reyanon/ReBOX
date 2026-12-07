/*  Pacific Novelty Shark Attack / Thief / NATO Defense hardware, ported from MAME src/mame/pacific/thief.cpp
    (license BSD-3-Clause, copyright-holders: Victor Trucco, Mike Balfour, Phil Stroffolino).
    A Z80 at 4 MHz, two pages of a 256 x 256 x 4-plane bitmap with plane write / read masks, a 16-pen palette (2 bits a
    gun), an 8255 (input row select, the input read, the tape control), two AY-3-8910s and a looping two-track tape (MAME
    samples talk / crash: played when samples/<set>.zip is there, else silent). Thief / NATO Defense add the blitter
    coprocessor of MAME's driver (the XLAT / BARL ports, the image RAM and ROMs, the context RAM banks).
    The TMS9927 CRTC: its MAME source is not in this tree, so its timing comes from MAME runs (out/w/tms.lua: the I/O
    writes and the RST 38h fetch times, ADR-490): the frame is R4 * 2 + 256 lines of 320 pixels at 5 MHz (thief /
    natodef 272, sharkatt 268; MAME's frames have that length from power-on), the VSYN interrupt (one a frame, cleared
    by the acknowledge) at hpos 256 of line 0 (thief, natodef) / 3 (sharkatt); the screen is black between the reset
    (offset 0xa) and start (0xe) commands.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../machine/i8255.h"
#include "../../sound/ay8910.h"
#include "../../sound/samples.h"

#include <stdlib.h>
#include <string.h>

#define HTOTAL 320
#define VIS 256
#define IRQ_HPOS 256
#define MIX_CAP 2048

typedef struct {
	uint8_t ram[0x1000];
	uint8_t context_ram[0x400];
	uint8_t image_ram[0x2000];
	uint8_t tms[8];
	uint8_t pal[16];
	uint8_t param[9];
	uint8_t bank, input_select, read_mask, write_mask, video_control, tms_reset, tilt, tape_ctrl;
	uint32_t vtotal, vtotal_next;
	uint64_t cycles;   // CPU clocks at the start of this frame
	uint32_t tape_pos[2];
	uint8_t tape_vol[2], tape_run;
} th_state;

static th_state *S;
static uint8_t *s_vram;   // 2 pages x 4 planes x 0x2000
static z80 s_z80;
static i8255_t s_ppi;
static ay8910_t s_ay[2];
static uint8_t *s_rom, *s_copro, *s_blit;
static const uint8_t *s_map[256];
static int s_thief;
static uint32_t s_irq_line, s_vtotal0;   // (the VSYN line, the frame before the TMS9927 is programmed: measured)
static int s_port[4];
static int16_t *s_tape[2];
static uint32_t s_tape_len[2];
static int32_t s_mix[2][MIX_CAP];

static uint8_t portv(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0xff; }

// ---- video RAM ----
static uint8_t videoram_r(uint16_t offset)
{
	const uint8_t *src = s_vram + offset;
	if (S->video_control & 0x02)
		src += 0x2000 * 4;   // (foreground / background)
	return src[S->read_mask * 0x2000];
}

static void videoram_w(uint16_t offset, uint8_t data)
{
	uint8_t *dst = s_vram + offset;
	if (S->video_control & 0x02)
		dst += 0x2000 * 4;
	for (int i = 0; i < 4; i++)
		if ((S->write_mask >> i) & 1)
			dst[0x2000 * i] = data;
}

// ---- coprocessor ----
enum { IMAGE_ADDR_LO, IMAGE_ADDR_HI, SCREEN_XPOS, SCREEN_YPOS, BLIT_WIDTH, BLIT_HEIGHT, GFX_PORT, BARL_PORT, BLIT_ATTRIBUTES };

static uint16_t fetch_image_addr(void)
{
	const int addr = S->param[IMAGE_ADDR_LO] + 256 * S->param[IMAGE_ADDR_HI];
	if (++S->param[IMAGE_ADDR_LO] == 0x00)   // (auto-increment)
		S->param[IMAGE_ADDR_HI]++;
	return (uint16_t)addr;
}

static void blit_w(uint8_t data)
{
	uint8_t x = S->param[SCREEN_XPOS];
	uint8_t y = S->param[SCREEN_YPOS];
	const uint8_t width = S->param[BLIT_WIDTH];
	uint8_t height = S->param[BLIT_HEIGHT];
	const uint8_t attributes = S->param[BLIT_ATTRIBUTES];
	const int xor_blit = data;
	x = (uint8_t)(x - width * 8);
	const int xoffset = x & 7;
	int dy;
	if (attributes & 0x10) {
		y = (uint8_t)(y + 7 - height);
		dy = 1;
	} else
		dy = -1;
	height++;
	while (height--) {
		for (int i = 0; i <= width; i++) {
			int addr = fetch_image_addr();
			if (addr < 0x2000)
				data = S->image_ram[addr];
			else {
				addr -= 0x2000;
				if (addr < 0x2000 * 3)
					data = s_blit[addr];
			}
			int offs = (y * 32 + x / 8 + i) & 0x1fff;
			uint8_t old = videoram_r((uint16_t)offs);
			if (xor_blit)
				videoram_w((uint16_t)offs, (uint8_t)(old ^ (data >> xoffset)));
			else
				videoram_w((uint16_t)offs, (uint8_t)((old & (0xff00 >> xoffset)) | (data >> xoffset)));
			offs = (offs + 1) & 0x1fff;
			old = videoram_r((uint16_t)offs);
			if (xor_blit)
				videoram_w((uint16_t)offs, (uint8_t)(old ^ ((data << (8 - xoffset)) & 0xff)));
			else
				videoram_w((uint16_t)offs, (uint8_t)((old & (0xff >> xoffset)) | ((data << (8 - xoffset)) & 0xff)));
		}
		y = (uint8_t)(y + dy);
	}
}

static uint8_t coprocessor_r(int offset)
{
	switch (offset) {
	case SCREEN_XPOS:
	case SCREEN_YPOS: {   // XLAT: the (x, y) pixel's byte address in video RAM
		const int addr = S->param[SCREEN_XPOS] + 256 * S->param[SCREEN_YPOS];
		const int result = 0xc000 | (addr >> 3);
		return (uint8_t)(offset == 0x03 ? result >> 8 : result & 0xff);
	}
	case GFX_PORT: {
		int addr = fetch_image_addr();
		if (addr < 0x2000)
			return S->image_ram[addr];
		addr -= 0x2000;
		if (addr < 0x6000)
			return s_blit[addr];
		break;
	}
	case BARL_PORT: {   // the addressed pixel's bit mask
		const int dx = S->param[SCREEN_XPOS] & 0x7;
		return (uint8_t)(S->param[BLIT_ATTRIBUTES] & 0x01 ? 0x01 << dx : 0x80 >> dx);
	}
	}
	return S->param[offset];
}

static void coprocessor_w(int offset, uint8_t data)
{
	if (offset == GFX_PORT) {
		const int addr = fetch_image_addr();
		if (addr < 0x2000)
			S->image_ram[addr] = data;
	} else
		S->param[offset] = data;
}

// ---- memory ----
static uint8_t mem_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return s_rom[a];
	if (a < 0x9000)
		return S->ram[a & 0xfff];
	if (a >= 0xc000 && a < 0xe000)
		return videoram_r(a & 0x1fff);
	if (s_thief) {
		if (a >= 0xa000 && a < 0xb000)
			return s_rom[a];
		if (a >= 0xe000 && a <= 0xe008)
			return coprocessor_r(a - 0xe000);
		if (a >= 0xe010 && a <= 0xe02f)
			return s_copro[0x290 + a - 0xe010];
		if (a >= 0xe080 && a <= 0xe0bf)
			return S->context_ram[0x40 * S->bank + (a - 0xe080)];
	}
	return 0;   // (unmapped)
}

static void mem_w(void *u, uint16_t a, uint8_t d)
{
	(void)u;
	if (a >= 0x8000 && a < 0x9000)
		S->ram[a & 0xfff] = d;
	else if (a >= 0xc000 && a < 0xe000)
		videoram_w(a & 0x1fff, d);
	else if (s_thief) {
		if (a == 0x0000)
			blit_w(d);
		else if (a >= 0xe000 && a <= 0xe008)
			coprocessor_w(a - 0xe000, d);
		else if (a >= 0xe080 && a <= 0xe0bf)
			S->context_ram[0x40 * S->bank + (a - 0xe080)] = d;
		else if (a == 0xe0c0)
			S->bank = d & 0xf;
	}
}

// ---- I/O ----
static void tms_w(int offset, uint8_t data)
{
	if (offset < 7) {
		S->tms[offset] = data;
		if (offset == 4)   // (scan lines a frame: from the next frame)
			S->vtotal_next = data * 2u + 256;
	} else if (offset == 0xa)
		S->tms_reset = 1;
	else if (offset == 0xe)
		S->tms_reset = 0;
}

static uint8_t port_in(z80 *z, uint8_t p)
{
	(void)z;
	switch (p & 0xf0) {
	case 0x30: return i8255_read(&s_ppi, p & 3);
	case 0x40:
		if (p == 0x41)
			return ay8910_data_r(&s_ay[0]);
		if (p == 0x43)
			return ay8910_data_r(&s_ay[1]);
		break;
	}
	return 0xff;
}

static void port_out(z80 *z, uint8_t p, uint8_t d)
{
	(void)z;
	switch (p & 0xf0) {
	case 0x10:
		if (p == 0x10)
			S->video_control = d;
		break;
	case 0x30: i8255_write(&s_ppi, p & 3, d); break;
	case 0x40:
		if (p < 0x44)
			ay8910_write(&s_ay[(p >> 1) & 1], p & 1, d);
		break;
	case 0x50:
		if (p == 0x50) {
			S->write_mask = d & 0xf;
			S->read_mask = (d >> 4) & 3;
		}
		break;
	case 0x60: tms_w(p & 0xf, d); break;
	case 0x70: S->pal[p & 0xf] = d; break;
	}
}

static void ppi_pa_w(void *u, uint8_t d) { (void)u; S->input_select = d; }
static uint8_t ppi_pb_r(void *u)
{
	(void)u;
	uint8_t d = 0xff;
	for (int i = 0; i < 4; i++)
		if ((S->input_select >> i) & 1)
			d &= portv(s_port[i]);
	return d;
}
static void ppi_pc_w(void *u, uint8_t d)   // (tape_control_w)
{
	(void)u;
	if (d == 0x00)   // (no bogus coin counts after reset)
		return;
	S->tape_ctrl = d;
	S->tape_vol[0] = !((d >> 4) & 1);   // talk track
	S->tape_vol[1] = !((d >> 6) & 1);   // crash track
	S->tape_run = !((d >> 5) & 1);      // motor
}

// ---- screen ----
static void render(void)
{
	rbx_video_wait_idle();
	static const uint8_t intensity[4] = { 0x00, 0x55, 0xaa, 0xff };
	for (int i = 0; i < 16; i++) {
		const uint8_t c = S->pal[i];
		rbx_video.palette[i] = ((uint32_t)intensity[c & 3] << 16) | ((uint32_t)intensity[(c >> 2) & 3] << 8) |
		                       intensity[(c >> 4) & 3];
	}
	rbx_video.palette[16] = 0;   // (TMS9927 in reset: black)
	const int flip = S->video_control & 1;
	const uint8_t *src = s_vram + (S->video_control & 4 ? 0x2000 * 4 : 0);
	for (int y = 0; y < VIS; y++) {
		uint16_t *d = rbx_video.bitmap + (size_t)(flip ? 0xff - y : y) * rbx_video.pitch;
		if (S->tms_reset) {
			for (int x = 0; x < VIS; x++)
				d[x] = 16;
			continue;
		}
		const uint8_t *p = src + y * 32;
		for (int cx = 0; cx < 32; cx++) {
			const int p0 = p[cx], p1 = p[cx + 0x2000], p2 = p[cx + 0x4000], p3 = p[cx + 0x6000];
			for (int bit = 0; bit < 8; bit++) {
				const int s = 7 - bit;
				const uint16_t v = (uint16_t)(((p0 >> s) & 1) | (((p1 >> s) & 1) << 1) | (((p2 >> s) & 1) << 2) |
				                              (((p3 >> s) & 1) << 3));
				const int x = cx * 8 + bit;
				d[flip ? 0xff - x : x] = v;
			}
		}
	}
	rbx_video_frame_done();
}

// ---- sound ----
static void sound_run(uint32_t cpu_clocks)   // (both AYs at CPU / 4, the tape mixed in at the AY output rate)
{
	const int n0 = ay8910_render(&s_ay[0], cpu_clocks / 4, s_mix[0], MIX_CAP);
	ay8910_render(&s_ay[1], cpu_clocks / 4, s_mix[1], MIX_CAP);
	for (int i = 0; i < n0; i++) {
		int32_t v = s_mix[0][i] + s_mix[1][i];
		if (S->tape_run)
			for (int t = 0; t < 2; t++)
				if (s_tape[t] && s_tape_len[t]) {
					if (S->tape_vol[t])
						v += s_tape[t][S->tape_pos[t]] / 2;
					if (++S->tape_pos[t] >= s_tape_len[t])
						S->tape_pos[t] = 0;
				}
		rbx_audio_put(v);
		s_mix[0][i] = s_mix[1][i] = 0;   // (ay8910_render adds to the buffer)
	}
}

static void th_frame(void)
{
	const uint8_t tilt = (uint8_t)(!(portv(s_port[3]) & 0x10));   // (SLAM: an NMI while pressed)
	if (tilt && !S->tilt)
		z80_gen_nmi(&s_z80);
	S->tilt = tilt;
	S->vtotal = S->vtotal_next;
	int line_int = 0;
	const uint64_t base = S->cycles;
	const uint32_t irq_at = IRQ_HPOS * 4 / 5;
	uint64_t done = base;
	for (uint32_t y = 0; y < S->vtotal; y++) {
		const uint64_t start = base + (uint64_t)y * HTOTAL * 4 / 5;   // (256 CPU clocks a line)
		if (y == s_irq_line) {
			z80_run(&s_z80, (unsigned long)(start + irq_at), &line_int, 1);
			line_int = 1;   // (VSYN: held until the acknowledge)
		}
		if (y == VIS)
			render();
		const uint64_t end = start + HTOTAL * 4 / 5;
		z80_run(&s_z80, (unsigned long)end, &line_int, 1);
		sound_run((uint32_t)(end - done));
		done = end;
	}
	S->cycles = done;
}

// ---- machine ----
static void th_exit(void)
{
	rbx_video_wait_idle();
	free(S);
	S = NULL;
	free(s_vram);
	s_vram = NULL;
	for (int t = 0; t < 2; t++) {
		free(s_tape[t]);
		s_tape[t] = NULL;
		s_tape_len[t] = 0;
	}
}

static void build_map(void)
{
	for (int p = 0; p < 256; p++)
		s_map[p] = p < 0x80 ? s_rom + (p << 8) : p >= 0x80 && p < 0x90 ? S->ram + ((p - 0x80) << 8) : NULL;
	if (s_thief)
		s_map[0x00] = s_rom;   // (reads only: the blitter trigger at 0000 is a write)
	s_z80.read_map = s_map;
}

static void th_reset(void)
{
	rbx_video_wait_idle();
	memset(S, 0, sizeof(*S));
	memset(s_vram, 0, 0x2000 * 4 * 2);
	S->vtotal = S->vtotal_next = s_vtotal0;   // (MAME's frames run at the programmed length from power-on)
	z80_init(&s_z80);
	s_z80.read_byte = mem_r;
	s_z80.write_byte = mem_w;
	s_z80.port_in = port_in;
	s_z80.port_out = port_out;
	s_z80.int_data = 0xff;   // (iack: RST 38h)
	build_map();
	i8255_reset(&s_ppi);
	ay8910_reset(&s_ay[0]);
	ay8910_reset(&s_ay[1]);
	memset(s_mix, 0, sizeof(s_mix));
}

static int th_init(const rbx_game *g)
{
	uint32_t rs, cs = 0, bs = 0;
	s_thief = strcmp(g->machine, "sharkatt") != 0;
	s_irq_line = s_thief ? 0 : 3;
	s_vtotal0 = s_thief ? 272 : 268;
	s_rom = rbx_region("maincpu", &rs);
	s_copro = rbx_region("copro", &cs);
	s_blit = rbx_region("blitter", &bs);
	if (!s_rom || rs < 0x10000 || (s_thief && (!s_copro || cs < 0x400 || !s_blit || bs < 0x6000))) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	S = (th_state *)calloc(1, sizeof(th_state));
	s_vram = (uint8_t *)calloc(1, 0x2000 * 4 * 2);
	if (!S || !s_vram) {
		th_exit();
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	static const char *const names[4] = { "DSW1", "DSW2", "P1", "P2" };
	for (int i = 0; i < 4; i++)
		s_port[i] = rbx_port_find(names[i]);
	memset(&s_ppi, 0, sizeof(s_ppi));
	s_ppi.out_pa = ppi_pa_w;
	s_ppi.in_pb = ppi_pb_r;
	s_ppi.out_pc = ppi_pc_w;
	s_ppi.tri_pa = s_ppi.tri_pb = s_ppi.tri_pc = 0xff;
	for (int i = 0; i < 2; i++)   // 8 MHz / 2 / 4, 0.5 each; 4 native samples an output sample
		ay8910_init(&s_ay[i], AY8910_TYPE_AY8910, 1000000, AY8910_LEGACY_OUTPUT, 128, 4, 0);
	if (rbx_audio_setup(ay8910_rate(&s_ay[0])) || rbx_video_setup(VIS, VIS, 32)) {
		th_exit();
		return -1;
	}
	rbx_zip *z = rbx_samples_open(g->parent ? g->parent : g->set);   // (the tape: talk, crash)
	if (z) {
		static const char *const tracks[2] = { "talk", "crash" };
		for (int t = 0; t < 2; t++)
			s_tape[t] = rbx_sample_load(z, tracks[t], ay8910_rate(&s_ay[0]), &s_tape_len[t]);
		rbx_zip_close(z);
	}
	memset(&s_z80, 0, sizeof(s_z80));
	th_reset();
	return 0;
}

static int th_state_io(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	z80 z = s_z80;
	if (rbx_state_io(ctx, "thS", S, sizeof(*S)) || rbx_state_io(ctx, "thvram", s_vram, 0x2000 * 4 * 2) ||
		rbx_state_io(ctx, "thz80", &z, sizeof(z)) ||
		rbx_state_io(ctx, "thppi", (uint8_t *)&s_ppi + I8255_STATE_OFFSET, I8255_STATE_SIZE) ||
		rbx_state_io(ctx, "thay0", &s_ay[0], ay8910_state_size()) || rbx_state_io(ctx, "thay1", &s_ay[1], ay8910_state_size()))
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
static int th_save(void *ctx) { return th_state_io(ctx, 0); }
static int th_load(void *ctx) { return th_state_io(ctx, 1); }
static int th_supported(const char *machine)
{
	return !strcmp(machine, "sharkatt") || !strcmp(machine, "thief") || !strcmp(machine, "natodef");
}

const rbx_driver rbx_drv_thief = { "Pacific Novelty Thief", th_init, th_exit, th_reset, th_frame, th_save, th_load,
                                   th_supported, NULL, NULL };
