/*  Sega ST-V (Titan). The board is emulated by the ReST-V core (src/core/sega/stv: Yabause / YabaSanshiro and
    Kronos based, GPL-2.0-or-later): two SH-2 at 28.6 MHz with the SCU, VDP1 / VDP2, the 68000 and SCSP, the
    SMPC, the I/O chip, the 93C46 EEPROM and the cartridge protections (315-5881, 315-5838, sanjeon's decryption,
    batmanfr's sound board). The ROMs come from MAME's stv.cpp layout (gen/stv.inc) through the ReBOX loader.
    Video: the core's software VDP1 / VDP2 renderer gives a 24-bit picture each frame (or an external renderer, see
    stv/stv_rbx.h); it goes to the frontend's frame as it is, or as 15-bit colours into the bitmap.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../rbx_core.h"
#include "../../cheat_cpu.h"
#include "../stv/stv_rbx.h"
#include "../stv/stv_gpu.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FRAME_MHZ 59826          // MAME: 7.15909 MHz / (455 x 263)
#define PIC_W 704
#define PIC_H 512
#define AUDIO_RATE 44100

static int s_port_sys = -1;
static char s_nv_path[512];
static uint8_t s_nv_last[128];
static int s_has_nv;
static uint64_t s_post_k, s_render_k;   // (render sequences without the render thread)
static int s_last_gpu;   // (the last frame posted is a GPU picture: its render reads nothing the core rewrites)
// the core's state is its own format, made whole in memory: one block. Made once per save (the sizing pass's copy is
// written by the writing pass; a streamed save has no buffer for rbx_state_var), as cv1k
static void *s_sv;
static size_t s_sv_n;
static int64_t s_sv_frame = -1;
static int64_t s_frame;

static void sv_drop(void)
{
	free(s_sv);
	s_sv = NULL;
	s_sv_n = 0;
	s_sv_frame = -1;
}


static void audio_put(const int32_t *l, const int32_t *r, unsigned n)
{
	for (unsigned i = 0; i < n; i++)
		rbx_audio_put_stereo(l[i], r[i]);
}

static uint8_t cheat_rd(void *ctx, uint32_t a) { (void)ctx; return stvc_read8(a); }
static void cheat_wr(void *ctx, uint32_t a, uint8_t v) { (void)ctx; stvc_write8(a, v); }

static void stv_exit(void);

static int stv_init(const rbx_game *g)
{
	uint32_t bios_size = 0, cart_size = 0, nv_size = 0, rax_size = 0;
	stvc_roms roms;
	memset(&roms, 0, sizeof(roms));
	roms.set = g->set;
	roms.bios = rbx_region("bios", &bios_size);
	roms.bios_size = bios_size;
	roms.cart = rbx_region("cart", &cart_size);
	roms.cart_size = cart_size;
	roms.nv = rbx_region_opt("eeprom", &nv_size);
	roms.nv_size = nv_size;
	roms.rax = rbx_region_opt("rax", &rax_size);
	roms.rax_size = rax_size;
	if (!roms.bios || !roms.cart) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	if (rbx_video_setup(PIC_W, PIC_H, 32768) || rbx_audio_setup_stereo(AUDIO_RATE)) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	for (int i = 0; i < 32768; i++)   // (the bitmap's 15-bit colours: B << 10 | G << 5 | R)
		rbx_video.palette[i] = (uint32_t)((i & 31) << 3) << 16 | (uint32_t)(((i >> 5) & 31) << 3) << 8 |
		                       (uint32_t)(((i >> 10) & 31) << 3);
	// (the frontend's frame is made for the size at init: the largest the VDP2 gives, 704 x 512; each frame then
	// sets its own size, 320 x 224 ... 704 x 480)
	rbx_video.width = PIC_W;
	rbx_video.height = PIC_H;
	rbx_audio.frame_mhz = FRAME_MHZ;
	char err[256];
	if (stvc_init(&roms, audio_put, getenv("RBX_NOJIT") == NULL, err, sizeof(err)) != 0) {
		rbx_fail("%s", err);
		stvc_exit();
		return -1;
	}
	s_port_sys = rbx_port_find("PORTC");
	s_post_k = s_render_k = 0;
	s_last_gpu = 0;
	// the emulation may run the next frame while the render thread takes a GPU frame (its picture is one of the
	// renderer's output textures, not the core's buffer): the vblank no longer waits for the render thread to get CPU2
	// from the renderer's layer worker there (1-2.5 ms a frame of "wait" on the Vita). A CPU picture still waits for its
	// render (stv_frame)
	rbx_video_set_depth(2);
	// the EEPROM (game settings, high scores) in the NVRAM folder
	s_nv_path[0] = 0;
	s_has_nv = 0;
	{
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			FILE *f = fopen(s_nv_path, "rb");
			uint8_t nv[128];
			if (f) {
				if (fread(nv, 1, sizeof(nv), f) == sizeof(nv))
					stvc_eeprom_set(nv);
				fclose(f);
			}
		}
	}
	s_has_nv = stvc_eeprom(s_nv_last) == 0;
	rbx_cheat_offer("sh2", cheat_rd, cheat_wr, NULL, 1, 1);
	rbx_cheat_alias("slave", NULL);   // (both SH-2s on one bus: batmanfr's cheats name the slave)
	return 0;
}

static void nv_flush(int now)
{
	uint8_t nv[128];
	if (!s_nv_path[0] || stvc_eeprom(nv) != 0 || (s_has_nv && !memcmp(nv, s_nv_last, sizeof(nv))))
		return;
	memcpy(s_nv_last, nv, sizeof(nv));
	s_has_nv = 1;
	if (now)
		rbx_file_put_now(s_nv_path, nv, sizeof(nv));
	else
		rbx_file_put(s_nv_path, nv, sizeof(nv));
}

static void stv_exit(void)
{
	rbx_video_wait_idle();
	nv_flush(1);
	sv_drop();
	stvc_exit();
	s_nv_path[0] = 0;
}

static void stv_reset(void)
{
	rbx_video_wait_idle();
	stvc_reset();
}

static uint16_t player_bits(int p)
{
	const uint32_t in = rbx_stick_input(p);
	uint16_t v = 0;
	if (in & RBX_IN_UP) v |= 0x20;
	if (in & RBX_IN_DOWN) v |= 0x10;
	if (in & RBX_IN_LEFT) v |= 0x80;
	if (in & RBX_IN_RIGHT) v |= 0x40;
	if (in & RBX_IN_B1) v |= 0x01;
	if (in & RBX_IN_B2) v |= 0x02;
	if (in & RBX_IN_B3) v |= 0x04;
	if (in & RBX_IN_B4) v |= 0x08;
	if (in & RBX_IN_B5) v |= 0x100;
	if (in & RBX_IN_B6) v |= 0x200;
	return v;
}

static void stv_frame(void)
{
	// the system port (MAME PORTC, active low: coins, test, service, starts) as pressed bits
	const uint8_t sys = s_port_sys >= 0 ? (uint8_t)~rbx_port_read(s_port_sys) : 0;
	// (the render of the last frame reads the picture the core rewrites now; a GPU frame's does not: then only the
	// frame before it must be done)
	if (stvc_yss_due()) {   // (a ReST-V state for measuring, between frames with the render idle)
		rbx_video_wait_idle();
		stvc_yss_load();
	}
	const int ahead = s_last_gpu && stvc_ahead_on();
	if (stvc_prof_on()) {   // (the performance line: this wait too)
		const uint64_t t0 = rbx_clock_us();
		if (ahead)
			rbx_video_wait_slot();
		else
			rbx_video_wait_idle();
		stvc_prof_wait((unsigned)(rbx_clock_us() - t0));
	} else if (ahead)
		rbx_video_wait_slot();
	else
		rbx_video_wait_idle();
	stvc_run_frame(player_bits(1), player_bits(2), sys);
	s_frame++;
	if (!rbx_video_skipping()) {   // (the frame's picture, soft or the GPU renderer's, by the render sequence it gets)
		const uint64_t k = rbx_video_threaded() ? rbx_video_post_seq() : s_post_k;
		stvc_frame_posted(k);
		s_last_gpu = stvc_frame_gpu(k);
		s_render_k = k;
		s_post_k++;
	}
	rbx_video_frame_done();
	static unsigned s_nv_tick;
	if (++s_nv_tick >= 300) {   // (the EEPROM to its file when it changed, every 5 s)
		s_nv_tick = 0;
		nv_flush(0);
	}
}

static void stv_render(void)
{
	// a GPU picture (the Vita renderer, stv_gpu.h): the frontend shows its texture, the frame buffer is left alone.
	// Its size is the screen's size now: the frontend draws the part rbx_core_screen gives (s_vw x s_vh), and
	// without this it stayed at the last soft frame's (320 across before a 352-wide game: its right 32 columns cut)
	int gw, gh;
	if (rbx_stv_frame_slot(rbx_video_threaded() ? rbx_video_render_seq() : s_render_k, &gw, &gh) >= 0) {
		if (gw > 0 && gw <= PIC_W && gh > 0 && gh <= PIC_H) {
			rbx_video.width = gw;
			rbx_video.height = gh;
		}
		rbx_video.out_done = 1;
		return;
	}
	int w, h;
	const uint32_t *pic = stvc_picture(&w, &h);
	if (!pic) {
		rbx_video.blank = 1;
		return;
	}
	rbx_video.blank = 0;
	rbx_video.width = w;
	rbx_video.height = h;
	if (rbx_video.out && rbx_video.out_color) {
		for (int j = 0; j < h; j++) {
			const uint32_t *p = pic + (size_t)j * w;
			uint8_t *d = (uint8_t *)rbx_video.out + (size_t)j * rbx_video.out_pitch;
			if (rbx_video.out_bpp == 2)
				for (int i = 0; i < w; i++)
					((uint16_t *)d)[i] = (uint16_t)rbx_video.out_color(p[i] & 0xff, (p[i] >> 8) & 0xff, (p[i] >> 16) & 0xff);
			else
				for (int i = 0; i < w; i++)
					((uint32_t *)d)[i] = rbx_video.out_color(p[i] & 0xff, (p[i] >> 8) & 0xff, (p[i] >> 16) & 0xff);
		}
		rbx_video.out_done = 1;
		return;
	}
	for (int j = 0; j < h; j++) {
		const uint32_t *p = pic + (size_t)j * w;
		uint16_t *d = rbx_video.bitmap + (size_t)j * rbx_video.pitch;
		for (int i = 0; i < w; i++)
			d[i] = (uint16_t)((p[i] >> 3 & 0x1f) | (p[i] >> 11 & 0x1f) << 5 | (p[i] >> 19 & 0x1f) << 10);
	}
}

static int stv_state(void *ctx, int load)
{
	rbx_video_wait_idle();
	uint32_t size = 0;
	if (load) {
		const void *p = rbx_state_var(ctx, "stv_core", &size, 1);
		if (!p)
			return -1;
		sv_drop();
		return stvc_state_load(p, size);
	}
	if (rbx_state_checking(ctx)) {   // (the load's check walk: the size is the file's)
		rbx_state_var(ctx, "stv_core", &size, 0);
		return 0;
	}
	if (s_sv_frame != s_frame || !s_sv) {
		sv_drop();
		if (stvc_state_save(&s_sv, &s_sv_n) != 0)
			return -1;
		s_sv_frame = s_frame;
	}
	const int rc = rbx_state_io(ctx, "stv_core", s_sv, (uint32_t)s_sv_n);
	if (!rbx_state_sizing(ctx))   // (the writing pass: the copy no longer needed)
		sv_drop();
	return rc ? -1 : 0;
}
static int stv_save(void *ctx) { return stv_state(ctx, 0); }
static int stv_load(void *ctx) { return stv_state(ctx, 1); }

// the machine field is MAME's (stv, stv_5881, stv_5838, batmanfr, hopper, stvmp ...): the core knows its sets by name
static int stv_supported(const char *machine)
{
	// (critcrsh: the hammer panel; stvcd: the CD drive (sfish2j, a CHD), neither in the core)
	return strcmp(machine, "critcrsh") != 0 && strcmp(machine, "stvcd") != 0;
}

const rbx_driver rbx_drv_stv = { "Sega ST-V", stv_init, stv_exit, stv_reset, stv_frame, stv_save, stv_load,
                                 stv_supported, stv_render, NULL };
