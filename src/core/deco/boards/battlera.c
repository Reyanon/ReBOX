/*  Data East Battle Rangers / Bloody Wolf. Ported from MAME src/mame/dataeast/battlera.cpp (BSD-3-Clause,
    copyright-holders: Bryan McPhail) with the PC Engine video chips it uses: src/devices/video/huc6260.cpp (VCE)
    and huc6270.cpp (VDC) (BSD-3-Clause, copyright-holders: Wilbert Pol), now in the shared video/huc6270.c.
    Two HuC6280 at 7.16 MHz. The main one drives a HuC6270 (64K words of VRAM: one background map of 8x8 tiles,
    64 sprites of 16x16 to 32x64 read into a line buffer, raster / vblank / DMA IRQs) whose pixel stream the VCE
    (the battlera variant: its 512 colours also mapped at 1E1000) turns into colours, master clock by master clock as
    MAME's update_events (pixels made when the CPUs reach the hsync / vsync points and three more points of a line).
    The sound one plays its internal PSG (music, both sides to mono), a YM2203 and an MSM5205 (its VCK on IRQ2).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/h6280/h6280.h"
#include "../../sound/c6280.h"
#include "../../sound/msm5205u.h"
#include "../../sound/rbx_ym.h"
#include "../../video/huc6270.h"

#include <stdlib.h>
#include <string.h>

#define MASTER PCE_MASTER
#define WPF PCE_WPF
#define LPF PCE_LPF
#define FRAME_MHZ PCE_FRAME_MHZ
#define VIS_W PCE_VIS_W
#define VIS_H PCE_VIS_H
#define HSYNC_START PCE_HSYNC_START

static h6280_t s_cpu, s_snd;

static void vdc_irq(int state) { h6280_set_irq(&s_cpu, H6280_IRQ1, state); }

// ---------------------------------------------------------------- machine
static uint8_t *s_rom, *s_srom;
static uint32_t s_rom_size, s_srom_size;
static uint8_t s_ram[0x2000], s_sram[0x2000];
static uint8_t s_control_port_select, s_msm5205next, s_toggle, s_latch, s_latch_pending;
static int s_port[5];
static uint32_t s_frame;
static uint64_t s_mclk;
static uint64_t s_ym_frac;
static c6280_t s_psg;
static msm5205u_t s_msm;
static int s_mix_cap;
static uint16_t (*s_snap)[VIS_W];
// The sound board only hears the main CPU's latch, so it runs a frame behind on a worker (rbx_aux): the frame's latch
// writes queued with their line and segment, the job runs the sound CPU through that frame applying them before the
// segment they were written in (as when it ran after the main CPU's segment), its samples go out with the next frame
// (the same samples with or without the worker thread)
#define EV_MAX 2048
typedef struct { uint16_t line; uint8_t seg, val; } br_ev_t;
static br_ev_t (*s_ev_hp)[2][EV_MAX];
#define s_ev (*s_ev_hp)
static int s_ev_n[2], s_ev_cur, s_line, s_seg;
static int32_t *s_out;
static int s_out_n;
static uint64_t s_smclk;   // (the sound side's master clock)
static volatile int s_job_frame;   // a frame queued (the job does the work queued: a sync runs it again)

static uint8_t main_r(void *ctx, uint32_t pa)
{
	(void)ctx;
	if (pa >= 0x1e1000 && pa < 0x1e1400) {   // the VCE's palette, direct
		const uint32_t o = pa - 0x1e1000;
		return (uint8_t)(pce_vce_palette()[o >> 1] >> ((o & 1) << 3));
	}
	if (pa >= 0x1fe000 && pa < 0x1fe400) return pce_vdc_read((int)(pa & 3));
	if (pa >= 0x1fe400 && pa < 0x1fe800) return pce_vce_read((int)(pa & 7));
	return 0xff;
}
static void main_w(void *ctx, uint32_t pa, uint8_t v)
{
	(void)ctx;
	if (pa == 0x1e0800) {   // the sound latch (its pending data: the sound IRQ1): to the sound job
		const int c = s_ev_cur;
		if (s_ev_n[c] < EV_MAX) {
			br_ev_t *e = &s_ev[c][s_ev_n[c]++];
			e->line = (uint16_t)s_line;
			e->seg = (uint8_t)s_seg;
			e->val = v;
		}
	} else if (pa >= 0x1e1000 && pa < 0x1e1400) {
		const uint32_t o = pa - 0x1e1000;
		const int shift = (int)(o & 1) << 3;
		const uint16_t *pal = pce_vce_palette();
		pce_vce_palette_w((int)(o >> 1), (uint16_t)((pal[o >> 1] & ~(0xff << shift)) | (v << shift)));
	} else if (pa >= 0x1fe000 && pa < 0x1fe400)
		pce_vdc_write((int)(pa & 3), v);
	else if (pa >= 0x1fe400 && pa < 0x1fe800)
		pce_vce_write((int)(pa & 7), v);
}
static void main_st(void *ctx, int port, uint8_t v) { (void)ctx; pce_vdc_write(port, v); }
static uint8_t main_port_in(void *ctx)
{
	(void)ctx;
	uint8_t d = 0xff;
	for (int i = 0; i < 5; i++)
		if (!((s_control_port_select >> i) & 1))
			d &= (uint8_t)rbx_port_read(s_port[i]);
	return d;
}
static void main_port_out(void *ctx, uint8_t v) { (void)ctx; s_control_port_select = v; }

static void snd_w(void *ctx, uint32_t pa, uint8_t v)
{
	(void)ctx;
	if (pa == 0x040000 || pa == 0x040001) rbx_ym_write(0, pa & 1, v);
	else if (pa == 0x080000 || pa == 0x080001) s_msm5205next = v;
}
static uint8_t snd_port_in(void *ctx)
{
	(void)ctx;
	s_latch_pending = 0;   // (the generic latch's read: its pending data cleared)
	h6280_set_irq(&s_snd, H6280_IRQ1, 0);
	return s_latch;
}
static void snd_port_out(void *ctx, uint8_t v) { (void)ctx; (void)v; msm5205u_reset_w(&s_msm, 0); }
static void snd_psg(void *ctx, int offset, uint8_t v) { (void)ctx; c6280_w(&s_psg, offset, v); }
static void snd_irq_ack(void *ctx, int line)
{
	(void)ctx;
	if (line == H6280_IRQ2)   // (adpcm_int's HOLD_LINE)
		h6280_set_irq(&s_snd, H6280_IRQ2, 0);
}
static void adpcm_int(msm5205u_t *m, void *user)
{
	(void)user;
	msm5205u_data_w(m, s_msm5205next >> 4);
	s_msm5205next = (uint8_t)(s_msm5205next << 4);
	s_toggle ^= 1;
	if (s_toggle)
		h6280_set_irq(&s_snd, H6280_IRQ2, 1);
}

static void br_render(void)
{
	pce_video_palette(rbx_video.palette);
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < VIS_H; y++)
		memcpy(bm + y * pitch, s_snap[y], VIS_W * 2);
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	pce_video_copy(s_snap);
	rbx_video_frame_done();
}

static void br_reset(void)
{
	memset(s_ram, 0, sizeof(s_ram));
	memset(s_sram, 0, sizeof(s_sram));
	pce_video_reset();
	s_control_port_select = 0xff;
	rbx_aux_sync();
	s_ev_n[0] = s_ev_n[1] = 0;
	s_ev_cur = 0;
	s_out_n = 0;
	s_smclk = 0;
	s_job_frame = 0;
	s_msm5205next = s_toggle = 0;
	s_latch = s_latch_pending = 0;
	h6280_set_irq(&s_cpu, H6280_IRQ1, 0);
	h6280_reset(&s_cpu);
	h6280_set_irq(&s_snd, H6280_IRQ1, 0);
	h6280_set_irq(&s_snd, H6280_IRQ2, 0);
	h6280_reset(&s_snd);
	c6280_reset(&s_psg);
	rbx_ym_reset(0);
	msm5205u_reset(&s_msm);
	s_frame = 0;
	s_mclk = 0;
	s_ym_frac = 0;
}

static const int s_segs[6] = { 341, 682, 1023, HSYNC_START, HSYNC_START + 30, WPF };

static void snd_job(void)   // (the frame queued last: the other buffer than the current one)
{
	if (!__atomic_load_n(&s_job_frame, __ATOMIC_ACQUIRE))
		return;
	const int b = s_ev_cur ^ 1;
	const br_ev_t *e = s_ev[b];
	int k = 0, n = 0;
	memset(s_out, 0, sizeof(int32_t) * (size_t)s_mix_cap);   // (the renders add)
	for (int line = 0; line < LPF; line++) {
		const uint64_t base = s_smclk;
		const int64_t q = (int64_t)(base / 3);
		const int r = (int)(base - (uint64_t)q * 3);
		for (int sg = 0; sg < 6; sg++) {
			for (; k < s_ev_n[b] && e[k].line == line && e[k].seg == sg; k++) {
				s_latch = e[k].val;
				s_latch_pending = 1;
				h6280_set_irq(&s_snd, H6280_IRQ1, 1);
			}
			h6280_run_until(&s_snd, q + (r + s_segs[sg]) / 3);
		}
		s_smclk = base + WPF;
		const int m = rbx_ym_advance(0, (uint32_t)rbx_line_cycles(&s_ym_frac, 12000000 / 8, FRAME_MHZ, LPF), s_out + n,
		                             s_mix_cap - n);
		c6280_render(&s_psg, s_out + n, m, rbx_ym_rate(0), 154);   // 0.60
		msm5205u_render(&s_msm, s_out + n, m, rbx_ym_rate(0), 218);   // 0.85
		n += m;
	}
	s_ev_n[b] = 0;
	s_out_n = n;
	__atomic_store_n(&s_job_frame, 0, __ATOMIC_RELEASE);
}

static void br_exit(void);

static int br_init(const rbx_game *g)
{
	if (pce_video_init(0x10000, vdc_irq)) {   // (set_vram_size(0x20000): 64K words)
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	if (!s_ev_hp && !(s_ev_hp = calloc(1, sizeof(*s_ev_hp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("audiocpu", &s_srom_size);
	if (!s_rom || s_rom_size < 0x100000 || !s_srom || s_srom_size < 0x10000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	h6280_init(&s_cpu);
	s_cpu.read = main_r;
	s_cpu.write = main_w;
	s_cpu.st_write = main_st;
	s_cpu.port_in = main_port_in;
	s_cpu.port_out = main_port_out;
	for (int p = 0; p < 0x80; p++)
		s_cpu.rpage[p] = s_rom + p * 0x2000;
	s_cpu.rpage[0xf8] = s_cpu.wpage[0xf8] = s_ram;
	h6280_init(&s_snd);
	s_snd.write = snd_w;
	s_snd.port_in = snd_port_in;
	s_snd.port_out = snd_port_out;
	s_snd.psg_write = snd_psg;
	s_snd.irq_ack = snd_irq_ack;
	for (int p = 0; p < 8; p++)
		s_snd.rpage[p] = s_srom + p * 0x2000;
	s_snd.rpage[0xf8] = s_snd.wpage[0xf8] = s_sram;
	c6280_init(&s_psg, MASTER / 3);
	msm5205u_init(&s_msm, 384000, MSM5205_S48_4B, adpcm_int, NULL);
	// YM2203 1.5 MHz 0.40, the PSG 0.60 (both sides), the MSM5205 0.85
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2203;
	yc.clock = 12000000 / 8;
	yc.gain[0] = yc.gain[1] = yc.gain[2] = yc.gain[3] = 102;
	s_snap = (uint16_t(*)[VIS_W])calloc(VIS_H, sizeof(*s_snap));
	int rc = !s_snap || rbx_ym_init(0, &yc);
	if (!rc) {
		s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
		s_out = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
		rc = !s_out || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, 1024);
	}
	if (rc) {
		rbx_fail("%s: out of memory", g->set);
		br_exit();
		return -1;
	}
	static const char *const tags[5] = { "IN0", "IN1", "IN2", "DSW2", "DSW1" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(tags[i]);
	rbx_aux_set_job(snd_job);
	br_reset();
	return 0;
}

static void br_exit(void)
{
	rbx_aux_set_job(NULL);
	rbx_ym_exit(0);
	free(s_out);
	s_out = NULL;
	free(s_snap);
	s_snap = NULL;
	free(s_ev_hp);
	s_ev_hp = NULL;
	pce_video_exit();
}

// the main CPU to its clock c, then the VCE to h_end of the line
static void run_to(int64_t c, int h_end)
{
	h6280_run_until(&s_cpu, c);
	pce_vce_run(h_end);
}

static void br_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LPF; line++) {   // (from the VCE's line 260)
		const uint64_t base = s_mclk;
		const int64_t q = (int64_t)(base / 3);   // (the CPU clock: the master clock / 3)
		const int r = (int)(base - (uint64_t)q * 3);
		s_line = line;
		for (int k = 0; k < 6; k++) {
			s_seg = k;
			run_to(q + (r + s_segs[k]) / 3, s_segs[k]);
		}
		s_mclk = base + WPF;
	}
	rbx_aux_sync();   // the previous frame's samples out, this frame's latch writes to the sound job
	for (int i = 0; i < s_out_n; i++)
		rbx_audio_put(s_out[i]);
	s_out_n = 0;
	s_ev_cur ^= 1;
	__atomic_store_n(&s_job_frame, 1, __ATOMIC_RELEASE);
	rbx_aux_kick();
	vblank_capture();
	s_frame++;
}

static int br_state(void *ctx, int load)
{
	uint8_t cpu[H6280_STATE_SIZE], snd[H6280_STATE_SIZE], psg[C6280_STATE_SIZE], msm[MSM5205_STATE_SIZE];
	rbx_aux_sync();   // (the sound job done: the sound board at the frame's end, its samples waiting)
	if (!load) {
		memcpy(cpu, &s_cpu, H6280_STATE_SIZE);
		memcpy(snd, &s_snd, H6280_STATE_SIZE);
		memcpy(psg, &s_psg, C6280_STATE_SIZE);
		memcpy(msm, &s_msm, MSM5205_STATE_SIZE);
	}
	uint64_t t[3] = { s_mclk, s_ym_frac, s_frame };
	uint8_t m[8] = { s_control_port_select, s_msm5205next, s_toggle, s_latch, s_latch_pending };
	int rc = 0;
	rc |= rbx_state_io(ctx, "cpu", cpu, sizeof(cpu));
	rc |= rbx_state_io(ctx, "snd", snd, sizeof(snd));
	rc |= rbx_state_io(ctx, "psg", psg, sizeof(psg));
	rc |= rbx_state_io(ctx, "msm", msm, sizeof(msm));
	rc |= rbx_ym_state(0, ctx, load);
	rc |= rbx_state_io(ctx, "ram", s_ram, sizeof(s_ram));
	rc |= rbx_state_io(ctx, "sram", s_sram, sizeof(s_sram));
	rc |= pce_video_state(ctx);
	rc |= rbx_state_io(ctx, "t", t, sizeof(t));
	rc |= rbx_state_io(ctx, "m", m, sizeof(m));
	uint64_t sq[2] = { s_smclk, (uint64_t)s_out_n };
	rc |= rbx_state_io(ctx, "sndq", sq, sizeof(sq));
	rc |= rbx_state_io(ctx, "sndout", s_out, sizeof(int32_t) * (size_t)s_mix_cap);
	if (!rc && load) {
		memcpy(&s_cpu, cpu, H6280_STATE_SIZE);
		memcpy(&s_snd, snd, H6280_STATE_SIZE);
		memcpy(&s_psg, psg, C6280_STATE_SIZE);
		memcpy(&s_msm, msm, MSM5205_STATE_SIZE);
		s_mclk = t[0];
		s_ym_frac = t[1];
		s_frame = (uint32_t)t[2];
		s_control_port_select = m[0];
		s_msm5205next = m[1];
		s_toggle = m[2];
		s_latch = m[3];
		s_latch_pending = m[4];
		s_smclk = sq[0];
		s_out_n = sq[1] < (uint64_t)s_mix_cap ? (int)sq[1] : 0;
	}
	return rc ? -1 : 0;
}

static int br_save(void *ctx) { return br_state(ctx, 0); }
static int br_load(void *ctx) { return br_state(ctx, 1); }
static int br_supported(const char *machine) { return !strcmp(machine, "battlera"); }

const rbx_driver rbx_drv_battlera = { "DECO Battle Rangers", br_init, br_exit, br_reset, br_frame, br_save, br_load,
                                      br_supported, br_render, NULL };
