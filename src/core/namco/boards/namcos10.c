/*  Namco System 10 (Mr. Driller 2, Mr. Driller G, Gamshara, GekiToride-Jong Space, Kotoba no Puzzle Mojipittan,
    Uchuu Daisakusen: Chocovader Contactee, Panikuru Panekuru, Star Trigon, Kono e Tako ...) on the ReSys12 PS1 core
    (ADR-415). The board follows MAME src/mame/namco/namcos10.cpp (BSD-3-Clause, copyright-holders: smf, windyfairy):
    the PS1 CPU, GTE and GPU are System 12's core (src/core/psx: pcsx_rearmed c8816799 with the ReSys12 changes), the
    SPU is pcsx_rearmed's dfsound (psx/plugins/dfsound, psx/shim/rs12_spu.c), the board (the I/O, the MEM(M) flash and
    the MEM(N) NANDs, the decryption) is namco/machine/s10.c and ns10crypt.c, the picture, the save file and the states
    are the shared frame of the Namco PS1 boards (psx/drv/psxdrv.c).
    Emulated: the sets MAME runs without an I/O board (MEM(M), MEM(N)), Point Blank 3 / Gunbalina on the EXIO(G)
    (its CPLD: light guns, inputs; namcos10_exio.cpp), GAHAHA Ippatsudou 1 and 2 on the EXIO with its TMP95C061
    (cpu/tlcs900) and the MEM(P3) sets (Golgo 13: Juusei no Requiem, Nice Tsukkomi, Seishun-Quiz Colorful High School:
    its TMP95C061 and the LC82310 MP3 decoder, sound/lc82310.c, mixed with the SPU); not yet: the sets MAME marks not
    working (the medal games, Taiko no Tatsujin, Knock Down 2001 ...).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../rbx_core.h"
#include "../../rbx_prof.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "psxcommon.h"
#include "s10.h"
#include "psxdrv.h"
#include "psx_spu.h"
#include "../../cpu/tlcs900/tlcs900.h"
#ifndef DRC_DISABLE
#include "../../psx/libpcsxcore/new_dynarec/new_dynarec.h"
#endif

// the MAME machine configurations emulated (working in MAME; no I/O board, the EXIO(G): ptblank3, the EXIO with its
// TMP95C061: gahaha, gahaha2, MEM(P3): g13jnr, nicetsuk, squizchs)
static const char *const s_machines[] = {
	"ns10_mrdrilr2", "ns10_mrdrilrg", "ns10_gamshara", "ns10_gjspace", "ns10_knpuzzle", "ns10_chocovdr", "ns10_panikuru",
	"ns10_startrgn", "ns10_konotako", "ns10_ptblank3", "ns10_gahaha", "ns10_gahaha2",
	"ns10_g13jnr", "ns10_nicetsuk", "ns10_squizchs",
};

static int s10_supported(const char *machine)
{
	for (size_t i = 0; i < sizeof(s_machines) / sizeof(s_machines[0]); i++)
		if (!strcmp(s_machines[i], machine))
			return s10_machine(machine) != NULL;
	return 0;
}

static S10Config s_cfg;
static int s_gun_on;
static float s_gun[2][2];

// the EXIO's light guns (MAME EXIO_LIGHTGUN1..4: X 0..0x13f, Y 0..0xef across the screen)
static uint16_t lerp_u16(float f, int lo, int hi)
{
	if (f < 0.0f)
		f = 0.0f;
	if (f > 1.0f)
		f = 1.0f;
	return (uint16_t)(lo + (int)(f * (float)(hi - lo) + 0.5f));
}

static void set_guns(void)
{
	if (s_gun_on == 2) {   // (MEM(P3), Golgo 13: P3_ANALOG1 Y reversed, P3_ANALOG2 X, 0..0x3ff across the screen)
		s10_set_p3_analog(0, lerp_u16(1.0f - s_gun[0][1], 0, 0x3ff));
		s10_set_p3_analog(1, lerp_u16(s_gun[0][0], 0, 0x3ff));
		return;
	}
	for (int p = 0; p < 2; p++) {
		s10_set_gun(p * 2, lerp_u16(s_gun[p][0], 0, 0x13f));
		s10_set_gun(p * 2 + 1, lerp_u16(s_gun[p][1], 0, 0xef));
	}
}

static void read_inputs(void)
{
	// (the board reads the ports as the game does: rbx_port_read in s10.c)
	if (!s_gun_on)
		return;
	for (int p = 0; p < 2; p++)
		if (!psxdrv_gun(p + 1, &s_gun[p][0], &s_gun[p][1]))   // (else the frontend's aim: ADR-425)
			for (int a = 0; a < 2; a++) {
				const float v = s_gun[p][a] + rbx_analog(p + 1, a ? RBX_IPT_LIGHTGUN_Y : RBX_IPT_LIGHTGUN_X) / 512.0f;
				s_gun[p][a] = v < 0.0f ? 0.0f : v > 1.0f ? 1.0f : v;
			}
	set_guns();
	for (int p = 0; p < 2; p++) {
		rbx_gun_log("s10", p + 1, 0, lerp_u16(s_gun[p][0], 0, 0x13f));
		rbx_gun_log("s10", p + 1, 1, lerp_u16(s_gun[p][1], 0, 0xef));
	}
}

// the frame's sound: the SPU's (0.75, dfsound's volume) and on MEM(P3) the MP3 decoder's (1.0 and its gains, MAME's
// routes) over the same pairs
#define MIX_MAX 8192   // (rs12_spu.c's OUT_MAX)
static int32_t *s_mix;
static int16_t *s_mix_out;
static int sound_take(const int16_t **pcm)
{
	const unsigned pa = rbx_prof_enter(S10_PA_SPU);
	const int n = psx_spu_take(pcm);
	rbx_prof_leave(pa);
	if (!s_mix || n <= 0 || n > MIX_MAX)
		return n;
	for (int i = 0; i < n * 2; i++)
		s_mix[i] = (*pcm)[i];
	s10_mp3_render(s_mix, n, PSX_SPU_RATE);
	for (int i = 0; i < n * 2; i++)
		s_mix_out[i] = (int16_t)(s_mix[i] < -32768 ? -32768 : s_mix[i] > 32767 ? 32767 : s_mix[i]);
	*pcm = s_mix_out;
	return n;
}
static void core_down(void) { psx_spu_stop(); }

static void s10_exit(void);
static psxdrv_board s_board = { "namcos10", &s10_board, 200, 178, read_inputs, NULL, core_down, NULL, 0, NULL, NULL,
                                sound_take, PSX_SPU_RATE };

// RBX_S10_PROF=1 (harness): a line a frame on stderr, "s10p F: nand W (dma D in N, decrypted X, memm M) dma U us
// clear C us, spu S us xA, ndrc B blocks K us, inv I" (the board's reads, the recompiler's work, the SPU's time)
#ifndef DRC_DISABLE
extern int rbx_ndrc_prof;
extern uint64_t rbx_ndrc_prof_ns;
extern uint32_t rbx_ndrc_prof_blocks, rbx_ndrc_prof_inv;
#endif
static uint32_t s_prof_f;
static void s10_frame(void)
{
	const uint64_t f0 = s10_prof_on ? s10_prof_ns() : 0;
#ifndef DRC_DISABLE
	const struct rbx_ndrc_mon_t m0 = rbx_ndrc_mon;
#endif
	rbx_prof_set(S10_PA_PS1);
	psxdrv_frame();
	rbx_prof_set(RBX_PA_DRIVER);
	if (!s10_prof_on)
		return;
	s_prof_f++;
	s10_prof_t *p = &s10_prof;
	p->frame_ns = s10_prof_ns() - f0;
	uint32_t nb = 0, ni = 0;
	uint64_t nns = 0;
#ifndef DRC_DISABLE
	nb = rbx_ndrc_prof_blocks;
	ni = rbx_ndrc_prof_inv;
	nns = rbx_ndrc_prof_ns;
	rbx_ndrc_prof_blocks = rbx_ndrc_prof_inv = 0;
	rbx_ndrc_prof_ns = 0;
#endif
	const uint32_t ti = tlcs900_prof_inst, tid = tlcs900_prof_idle, th = tlcs900_prof_hle;
	const uint64_t tic = tlcs900_prof_idle_cl;
	tlcs900_prof_inst = tlcs900_prof_idle = tlcs900_prof_hle = 0;
	tlcs900_prof_idle_cl = 0;
#ifndef VITA
	fprintf(stderr, "s10p %u: nand %u nb %u (dma %u in %u, decrypted %u, memm %u) dma %llu us clear %llu us, spu %llu us x%u, "
	        "ndrc %u blocks %llu us, inv %u, mcu %u syncs %u runs %u cycles %llu us, mp3 %llu us, frame %llu us, "
	        "tlcs %u inst %u idle (%llu cl) %u hle (whole %u step %u) cb %u, nb ahead %u hit %u taken %u late %u "
	        "read %llu us wait %llu us, looked up cached %u ahead %u\n", s_prof_f,
	        p->nand_words, p->nb_reads, p->dma_words, p->dma_n, p->dec_words, p->memm_words, (unsigned long long)(p->dma_ns / 1000),
	        (unsigned long long)(p->clr_ns / 1000), (unsigned long long)(psx_spu_prof_ns / 1000), psx_spu_prof_n, nb,
	        (unsigned long long)(nns / 1000), ni, p->mcu_sync, p->mcu_exec, p->mcu_cyc,
	        (unsigned long long)(p->mcu_ns / 1000), (unsigned long long)(p->mp3_ns / 1000),
	        (unsigned long long)(p->frame_ns / 1000), ti, tid, (unsigned long long)tic, th, p->lc_whole, p->lc_step,
	        p->p3_cb, p->nb_ahead, p->nb_hit, p->nb_taken, p->nb_late, (unsigned long long)(p->nb_read_ns / 1000),
	        (unsigned long long)(p->nb_wait_ns / 1000), p->nb_look_hit, p->nb_look_ahead);
	fprintf(stderr, "s10p %u: feed %u runs %u bytes, p3 writes %u held %u\n", s_prof_f, p->fd_run, p->fd_byte, p->p3_w,
	        p->p3_held);
#else
	if (p->frame_ns > 20000000u) {   // (a slow frame: its parts)
		uint32_t blk = 0;
		uint64_t cns = 0;
#ifndef DRC_DISABLE
		blk = rbx_ndrc_mon.blocks - m0.blocks;
		cns = rbx_ndrc_mon.compile_ns - m0.compile_ns;
#endif
		const double rest = ((double)p->frame_ns - (double)p->mcu_ns - (double)p->mp3_ns - (double)psx_spu_prof_ns -
		                     (double)p->dma_ns - (double)p->clr_ns - (double)cns) / 1e6;
		rbx_log("s10 slow f%u: %.2f ms = mcu %.2f (%u runs) + nand dma %.2f (%u words) + clear %.2f + mp3 %.2f + spu %.2f + "
		        "ndrc %.2f (%u blocks) + rest (PS1, GPU) %.2f; p3 writes %u held %u, card read %.2f wait %.2f; nand run %u; "
		        "mcu interpreted %u, idle passes %u, lc whole %u step %u, feed runs %u", s_prof_f,
		        p->frame_ns / 1e6, p->mcu_ns / 1e6, p->mcu_exec, p->dma_ns / 1e6, p->dma_words, p->clr_ns / 1e6,
		        p->mp3_ns / 1e6, psx_spu_prof_ns / 1e6, cns / 1e6, blk, rest, p->p3_w, p->p3_held, p->nb_read_ns / 1e6,
		        p->nb_wait_ns / 1e6, p->nand_run, ti, tid, p->lc_whole, p->lc_step, p->fd_run);
	}
	{	// (the Vita, envset RBX_S10_PROF=1: lines a second, the sums and the frames' most)
		static uint32_t w, wmax, d, n;
		static uint64_t su, smax, mu, mmax, pu;
		static uint32_t ms;
		// (ADR-437) the frame's time and its parts; the TMP95C061's work; the file NANDs' cache
		static uint64_t fr, frmax, dm, nd, rd, rdmax, wt;
		static uint32_t mx, mc, ndb, ndi, tin, tidl, thl, lw, lst, cb, nbr, nba, nbh, nbt, nbl, fdr, fdb;
		static uint64_t tcl;
		// (ADR-454) the lookups (cached / read ahead), the longest wait, the frames the card stopped (over 1 ms) and
		// the worst one
		static uint32_t nlh, nla, nfs;
		static uint64_t wtmax, nfw;
		nlh += p->nb_look_hit;
		nla += p->nb_look_ahead;
		if (p->nb_wait_max_ns > wtmax)
			wtmax = p->nb_wait_max_ns;
		{
			const uint64_t st = p->nb_read_ns + p->nb_wait_ns;
			if (st > 1000000u)
				nfs++;
			if (st > nfw)
				nfw = st;
		}
		pu += p->mp3_ns;
		if (p->mcu_ns > mmax)
			mmax = p->mcu_ns;
		const uint32_t fw = p->nand_words + p->memm_words;
		w += fw;
		d += p->dec_words;
		su += psx_spu_prof_ns;
		mu += p->mcu_ns;
		ms += p->mcu_sync;
		if (fw > wmax)
			wmax = fw;
		if (psx_spu_prof_ns > smax)
			smax = psx_spu_prof_ns;
		fr += p->frame_ns;
		if (p->frame_ns > frmax)
			frmax = p->frame_ns;
		dm += p->dma_ns;
		nd += nns;
		ndb += nb;
		ndi += ni;
		mx += p->mcu_exec;
		mc += p->mcu_cyc;
		tin += ti;
		tidl += tid;
		tcl += tic;
		thl += th;
		lw += p->lc_whole;
		lst += p->lc_step;
		fdr += p->fd_run;
		fdb += p->fd_byte;
		cb += p->p3_cb;
		nbr += p->nb_reads;
		nba += p->nb_ahead;
		nbh += p->nb_hit;
		nbt += p->nb_taken;
		nbl += p->nb_late;
		rd += p->nb_read_ns;
		if (p->nb_read_max_ns > rdmax)
			rdmax = p->nb_read_max_ns;
		wt += p->nb_wait_ns;
		if (++n == 60) {
			rbx_log("s10: board reads %u words (frame max %u, decrypted %u), spu %.2f ms/f (max %.2f), mcu %.2f ms/f "
			        "(max %.2f, %u syncs/f), mp3 %.2f ms/f", w, wmax, d, su / 60e6, smax / 1e6, mu / 60e6, mmax / 1e6,
			        ms / 60, pu / 60e6);
			const double rest = (double)fr - (double)mu - (double)pu - (double)su - (double)dm - (double)nd;
			rbx_log("s10: frame %.2f ms/f (max %.2f) = mcu %.2f + mp3 %.2f + spu %.2f + nand dma %.2f + ndrc %.2f "
			        "(%u blocks, %u inv) + rest (PS1 CPU, GPU commands) %.2f; of these nand files %.2f", fr / 60e6,
			        frmax / 1e6, mu / 60e6, pu / 60e6, su / 60e6, dm / 60e6, nd / 60e6, ndb, ndi, rest / 60e6,
			        (rd + wt) / 60e6);
			if (mx)
				rbx_log("s10 mcu: %u runs/f %u Kclk/f: interpreted %u inst/f, idle passes %u/f (%u Kclk/f), native %u/f "
				        "(whole %u, step %u; feed runs %u, bytes %u), board callbacks %u/f", mx / 60, mc / 60000, tin / 60,
				        tidl / 60, (unsigned)(tcl / 60000), thl / 60, lw / 60, lst / 60, fdr / 60, fdb / 60, cb / 60);
			unsigned slots = 0, ahead = 0;
			if (s10_nb_conf(&slots, &ahead)) {
				rbx_log("s10 nand files: %u blocks read here/s (%.2f ms, longest %.2f), ahead %u/s: done %u, taken back %u, "
				        "waited %u (%.2f ms, longest %.2f); cache %u blocks, ahead %u, io worker %d", nbr, rd / 1e6,
				        rdmax / 1e6, nba, nbh, nbt, nbl, wt / 1e6, wtmax / 1e6, slots, ahead, rbx_io_on());
				const uint32_t look = nlh + nla + nbr;
				rbx_log("s10 nand files: lookups %u/s: cached %u, read ahead %u (ready %u%%), not cached %u; frames the card "
				        "stopped (> 1 ms) %u, worst %.2f ms", look, nlh, nla, nla ? nbh * 100 / nla : 0, nbr, nfs, nfw / 1e6);
			}
			w = wmax = d = n = ms = 0;
			su = smax = mu = mmax = pu = 0;
			fr = frmax = dm = nd = rd = rdmax = wt = tcl = 0;
			mx = mc = ndb = ndi = tin = tidl = thl = lw = lst = cb = nbr = nba = nbh = nbt = nbl = fdr = fdb = 0;
			nlh = nla = nfs = 0;
			wtmax = nfw = 0;
		}
	}
#endif
	memset(p, 0, sizeof(*p));
	psx_spu_prof_ns = 0;
	psx_spu_prof_n = 0;
}

static int s10_init(const rbx_game *g)
{
	memset(&s_cfg, 0, sizeof(s_cfg));
	s10_prof_on = getenv("RBX_S10_PROF") && atoi(getenv("RBX_S10_PROF"));
	psx_spu_prof = s10_prof_on;
#ifndef DRC_DISABLE
	rbx_ndrc_prof = s10_prof_on;
#endif
	s_prof_f = 0;
	memset(&s10_prof, 0, sizeof(s10_prof));
	{
		static const char *const names[S10_PA_END - S10_PA_PS1] = { "s10 ps1", "s10 mcu", "s10 p3 writes", "s10 nand dma",
		                                                            "s10 dma clear", "s10 mp3", "s10 spu" };
		rbx_prof_name(S10_PA_PS1, names, S10_PA_END - S10_PA_PS1);
	}
	s_cfg.m = s10_supported(g->machine) ? s10_machine(g->machine) : NULL;
	if (!s_cfg.m) {
		rbx_fail("%s: not supported", g->set);
		return -1;
	}
	s_cfg.set = g->set;
	s_cfg.main = rbx_region("maincpu:rom", &s_cfg.main_size);
	if (!s_cfg.main || s_cfg.main_size < 0x400000)
		return -1;
	if (s_cfg.m->mem == S10_MEM_MEMM) {
		s_cfg.nand = rbx_region("nand", &s_cfg.nand_size);
		s_cfg.data = rbx_region("data", &s_cfg.data_size);
		if (!s_cfg.nand || !s_cfg.data)
			return -1;
	} else {
		for (int i = 0; i < 16 && i < s_cfg.m->nand_count; i++) {
			char t[8];
			snprintf(t, sizeof(t), "nand%d", i);
			// (MEM(P3) Seishun-Quiz: NANDs past the set's ROMs are blank, as MAME's devices without a region)
			s_cfg.nands[i] = i ? rbx_region_opt(t, &s_cfg.nands_size[i]) : rbx_region(t, &s_cfg.nands_size[i]);
			// (ADR-436: a file region, kept out of memory: no bytes, its size)
			s_cfg.nand_file[i] = (uint8_t)(i && !s_cfg.nands[i] && s_cfg.nands_size[i] && rbx_region_file(t) != 0);
			if (!s_cfg.nands[i] && !s_cfg.nand_file[i] && (!i || s_cfg.m->mem != S10_MEM_MEMP3))
				return -1;
		}
	}
	s_cfg.nl = rbx_region_opt("decrypter:nonlinear_table", &s_cfg.nl_size);
	if (s_cfg.m->crypt == 3 && !s_cfg.nl)
		return -1;
	s_cfg.port_system = rbx_port_find("SYSTEM");
	s_cfg.port_in1 = rbx_port_find("IN1");
	s_cfg.port_exio_in1 = rbx_port_find("EXIO_IN1");
	s_cfg.port_exio_in2 = rbx_port_find("EXIO_IN2");
	for (int i = 0; i < 8; i++) {
		char t[16];
		snprintf(t, sizeof(t), "EXIO_ANALOG%d", i + 1);
		s_cfg.port_exio_an[i] = rbx_port_find(t);
	}
	s_cfg.port_memp3_dipsw = rbx_port_find("MEMP3_DIPSW");
	s_gun_on = s_cfg.m->io == S10_IO_EXIO && rbx_port_find("EXIO_LIGHTGUN1") >= 0 ? 1 :
	           s_cfg.m->mem == S10_MEM_MEMP3 && rbx_port_find("P3_ANALOG1") >= 0 ? 2 : 0;
	s_gun[0][0] = s_gun[0][1] = s_gun[1][0] = s_gun[1][1] = 0.5f;   // (the guns centred)

	s_board.desc = s_cfg.m->mem == S10_MEM_MEMM ? "MEM(M)" : s_cfg.m->mem == S10_MEM_MEMP3 ? "MEM(P3)" : "MEM(N)";
	if (psxdrv_alloc(g, &s_board))
		return -1;
	if (s_cfg.m->mem == S10_MEM_MEMP3) {   // (the mix of the SPU and the MP3 decoder)
		s_mix = (int32_t *)calloc(MIX_MAX * 2, sizeof(int32_t));
		s_mix_out = (int16_t *)calloc(MIX_MAX * 2, sizeof(int16_t));
		if (!s_mix || !s_mix_out) {
			rbx_fail("%s: out of memory", g->set);
			s10_exit();
			return -1;
		}
	}
	if (s10_attach(&s_cfg) || psx_spu_start(2)) {
		rbx_fail("%s: out of memory", g->set);
		s10_exit();
		return -1;
	}
	s_board.nv = s10_nv;
	s_board.nv_size = s10_nv_size;
	s_board.nv_dirty = s10_nv_dirty;
	if (s_gun_on)
		set_guns();
	psxdrv_nv_load();
	return psxdrv_start(NULL, 0);
}

static void s10_exit(void)
{
	psxdrv_exit();
	psx_spu_stop();   // (the core_down when the core did not start)
	s10_detach();
	free(s_mix);
	s_mix = NULL;
	free(s_mix_out);
	s_mix_out = NULL;
	s_board.nv = NULL;
	s_board.nv_dirty = NULL;
}

/* (ADR-436) The MEM(N) / MEM(P3) sets' NANDs past the first in files when the set's regions take more than
   S10_FILE_OVER: the Vita's heap (152 MB) holds the PS1's parts and 64 MB of regions with room left, not g13jnr's
   103 MB, nicetsuk's 136 or squizchs' 235 (the first NAND stays in memory: the BIOS and the settings come from it).
   RBX_S10_FILE=0 / 1: none / always */
#define S10_FILE_OVER (64u << 20)
static const char *const s10_file_regions[] = { "nand1", "nand2", "nand3", "nand4", "nand5", "nand6", "nand7", "nand8",
                                                 "nand9", "nand10", "nand11", "nand12", "nand13", "nand14", "nand15",
                                                 NULL };
static int s10_file_want(const rbx_game *g, const char *name)
{
	(void)name;
	const char *e = getenv("RBX_S10_FILE");
	if (e)
		return atoi(e) != 0;
	uint64_t total = 0;
	for (const rbx_rom_region *r = g->regions; r && r->name; r++)
		total += r->size;
	return total > S10_FILE_OVER;
}

const rbx_driver rbx_drv_namcos10 = { "Namco System 10", s10_init, s10_exit, psxdrv_reset, s10_frame, psxdrv_save,
                                      psxdrv_load, s10_supported, psxdrv_render, NULL, s10_file_regions, NULL, NULL,
                                      s10_file_want };
