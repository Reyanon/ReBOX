// Frontend view of the ReBOX core (core_api.h)
#include "frontend/core_api.h"

#include "platform/log.h"
#include "zip.h"
#include "platform/timer.h"
#include <psp2/io/fcntl.h>
#include <psp2/io/stat.h>
#include <psp2/kernel/threadmgr.h>
#include <stdio.h>
#include <stdlib.h>
#include <stddef.h>
#include <string.h>

static uint32_t s_in[4];
static uint32_t s_sys;
static int s_test_pulse;      // (frames the menu's "Test mode" still holds the test switch)
static uint32_t s_gen;        // (the general inputs held, 1 << RBX_GEN_*)

void rbx_core_set_general(uint32_t held) { s_gen = held; }
int rbx_core_general(int g)
{
	const int i = rbx_running_game();
	return i >= 0 && rbx_game_general(i, g);
}

void rbx_core_set_input(int index, int pressed)
{
	static const uint32_t base_bits[8] = { RBX_IN_COIN, RBX_IN_START, RBX_IN_UP, RBX_IN_DOWN, RBX_IN_LEFT, RBX_IN_RIGHT,
	                                       RBX_IN_B1, RBX_IN_B2 };
	int p = -1;
	uint32_t bit = 0;
	if (index >= RBX_IN_P1_COIN && index <= RBX_IN_P4_B2) {
		p = index / 8;
		bit = base_bits[index % 8];
	} else if (index >= RBX_IN_P1_B3 && index <= RBX_IN_P2_B6) {
		int k = index - RBX_IN_P1_B3;
		p = k / 4;
		bit = RBX_IN_B3 << (k % 4);
	} else if (index >= RBX_IN_P1_RUP && index <= RBX_IN_P2_RRIGHT) {
		int k = index - RBX_IN_P1_RUP;
		p = k / 4;
		bit = RBX_IN_RUP << (k % 4);
	} else if (index >= RBX_IN_P1_PEDAL1 && index <= RBX_IN_P2_PEDAL3) {
		int k = index - RBX_IN_P1_PEDAL1;
		p = k / 3;
		bit = RBX_IN_PEDAL1 << (k % 3);
	}
	if (p < 0)
		return;
	if (pressed)
		s_in[p] |= bit;
	else
		s_in[p] &= ~bit;
}

void rbx_core_set_service(int test, int coin)
{
	s_sys = (test ? RBX_SYS_TEST : 0) | (coin ? RBX_SYS_SERVICE : 0);
}

void rbx_core_test_pulse(void) { s_test_pulse = 8; }

int rbx_core_has_test(void)
{
	const int g = rbx_running_game();
	return g >= 0 && rbx_game_has_test(g);
}

const char *rbx_core_game_set(int i) { return rbx_game_set(i); }
const char *rbx_core_game_parent(int i) { return rbx_game_parent(i); }
const char *rbx_core_game_title(int i) { return rbx_game_title(i); }
const char *rbx_core_game_board(int i) { return rbx_game_board(i); }
int rbx_core_game_count(void) { return rbx_game_count(); }
int rbx_core_game_find(const char *set) { return rbx_game_find(set); }
int rbx_core_user_game_add(const char *set, const char *parent, const char *title) { return rbx_user_game_add(set, parent, title); }
const char *rbx_core_game_name(void) { int g = rbx_running_game(); return g >= 0 ? rbx_game_title(g) : ""; }
const char *rbx_core_set_name(void) { int g = rbx_running_game(); return g >= 0 ? rbx_game_set(g) : ""; }
const char *rbx_core_button_label(int b)
{
	const int g = rbx_running_game();
	return g >= 0 ? rbx_game_button_label(g, b) : NULL;
}

int rbx_core_twin_stick(void)   // (each frame: the answer kept for the game)
{
	static int last = -2, twin;
	const int g = rbx_running_game();
	if (g != last) {
		last = g;
		twin = g >= 0 && rbx_game_twin_stick(g);
	}
	return twin;
}
static int s_aim_last = -2, s_aim, s_aim_guns, s_aim_pl[2];
static void aim_take(void)   // (each frame: the answers kept for the game)
{
	const int g = rbx_running_game();
	if (g == s_aim_last)
		return;
	s_aim_last = g;
	s_aim = s_aim_pl[0] = s_aim_pl[1] = 0;
	s_aim_guns = g >= 0 ? rbx_game_gun(g) : 0;
	if (g < 0)
		return;
	const int wh = rbx_game_wheel(g), lv = rbx_game_lever(g);
	for (int p = 0; p < 2; p++)
		s_aim_pl[p] = ((s_aim_guns >> p & 1) ? RBX_AIM_GUN : 0) | ((wh >> p & 1) ? RBX_AIM_WHEEL : 0) |
			((lv >> p & 1) ? RBX_AIM_LEVER : 0);
	if (s_aim_guns)
		s_aim |= RBX_AIM_GUN;
	if (wh)
		s_aim |= RBX_AIM_WHEEL;
	if (lv)
		s_aim |= RBX_AIM_LEVER;
	if (rbx_game_dual_stick(g))
		s_aim |= RBX_AIM_DUAL;
}
int rbx_core_aim_player(int pl) { aim_take(); return pl >= 0 && pl < 2 ? s_aim_pl[pl] : 0; }
int rbx_core_aim(void) { aim_take(); return s_aim; }
int rbx_core_gun_players(void) { aim_take(); return s_aim_guns; }
int rbx_core_spin(void)   // (each frame: the answer kept for the game)
{
	static int last = -2, spin;
	const int g = rbx_running_game();
	if (g != last) {
		last = g;
		spin = g >= 0 ? rbx_game_spin(g) : 0;
	}
	return spin;
}
int rbx_core_pedals(int player)   // (each frame: kept for the game)
{
	static int last = -2, m[4];
	const int g = rbx_running_game();
	if (g != last) {
		last = g;
		for (int p = 0; p < 4; p++)
			m[p] = g >= 0 ? rbx_game_pedals(g, p + 1) : 0;
	}
	return player >= 1 && player <= 4 ? m[player - 1] : 0;
}
int rbx_core_button_count(void) { int g = rbx_running_game(); return g >= 0 ? rbx_game_buttons(g) : 2; }

void rbx_core_screen(int *w, int *h, int *flags)
{
	rbx_screen(w, h);
	int g = rbx_running_game();
	int rot = g >= 0 ? rbx_game_rot(g) : 0;
	// (MAME ROTn: shown turned n degrees clockwise; VERTICAL is a quarter turn counter-clockwise, FLIPPED a half turn)
	*flags = rot == 90 ? (RBX_SCREEN_VERTICAL | RBX_SCREEN_FLIPPED) : rot == 180 ? RBX_SCREEN_FLIPPED
	       : rot == 270 ? RBX_SCREEN_VERTICAL : 0;
	const int across = g >= 0 ? rbx_screens() : 1;
	*flags |= ((across > 16 ? 16 : across) - 1) << RBX_SCREEN_ACROSS_SHIFT;
}

int rbx_core_run_frame(void *fb, int pitch, int16_t *audio, int max)
{
	for (int p = 0; p < 4; p++)
		rbx_set_input(p, s_in[p]);
	uint32_t sys = s_sys;
	if (s_test_pulse > 0) {   // (pressed for a few frames, then let go: the boards' test switches are buttons)
		s_test_pulse--;
		sys |= RBX_SYS_TEST;
	}
	rbx_set_system(sys);
	for (int g = 0; g < RBX_GEN_COUNT; g++)
		rbx_set_general(g, (s_gen >> g) & 1);
	return rbx_run_frame(fb, pitch, audio, max);
}

// the state's file written by a thread of its own (12-04: a CV1000 state, 15-28 MB, took 2-4 s to write to the card with
// the game stopped): the save returns when the state is in memory. Any other use of the states (a load, another save,
// a slot's check, the game's end) waits for it first. Written to <path>.tmp, then renamed (a slot shows the old file
// until the new one is whole)
static SceUID s_wr_thread = -1, s_wr_go = -1, s_wr_done = -1;
static uint8_t *volatile s_wr_buf;
static uint32_t s_wr_n;
static char s_wr_path[160];
static int wr_main(SceSize args, void *argp)
{
	(void)args;
	(void)argp;
	for (;;) {
		sceKernelWaitSema(s_wr_go, 1, NULL);
		const uint64_t t0 = rbx_time_us();
		char tmp[176];
		snprintf(tmp, sizeof(tmp), "%s.tmp", s_wr_path);
		int rc = -1;
		const SceUID fd = sceIoOpen(tmp, SCE_O_WRONLY | SCE_O_CREAT | SCE_O_TRUNC, 0777);
		if (fd >= 0) {
			rc = 0;
			for (uint32_t o = 0; o < s_wr_n && !rc; o += 0x100000) {   // (in 1 MB parts)
				const uint32_t k = s_wr_n - o < 0x100000 ? s_wr_n - o : 0x100000;
				rc = sceIoWrite(fd, s_wr_buf + o, k) == (int)k ? 0 : -1;
			}
			sceIoClose(fd);
			if (!rc) {
				sceIoRemove(s_wr_path);
				rc = sceIoRename(tmp, s_wr_path) < 0 ? -1 : 0;
			} else
				sceIoRemove(tmp);
		}
		RBX_LOG("state: %s written (%u KB) rc %d, %u ms", s_wr_path, s_wr_n >> 10, rc, (unsigned)((rbx_time_us() - t0) / 1000));
		free(s_wr_buf);
		s_wr_buf = NULL;
		sceKernelSignalSema(s_wr_done, 1);
	}
	return 0;
}
void rbx_core_state_wait(void)
{
	if (s_wr_buf) {
		const uint64_t t0 = rbx_time_us();
		sceKernelWaitSema(s_wr_done, 1, NULL);
		sceKernelSignalSema(s_wr_done, 1);
		RBX_LOG("state: waited %u ms for the file", (unsigned)((rbx_time_us() - t0) / 1000));
	}
}
// buf (malloc'd, freed after) written to path behind; 0 when the thread could not be made (the caller writes it)
static int state_write_behind(const char *path, uint8_t *buf, uint32_t n)
{
	if (s_wr_thread < 0) {
		s_wr_go = sceKernelCreateSema("rbx_stw_go", 0, 0, 1, NULL);
		s_wr_done = sceKernelCreateSema("rbx_stw_done", 0, 1, 1, NULL);
		s_wr_thread = sceKernelCreateThread("rbx_state_write", wr_main, 0xA0, 0x4000, 0, SCE_KERNEL_CPU_MASK_USER_1, NULL);
		if (s_wr_go < 0 || s_wr_done < 0 || s_wr_thread < 0 || sceKernelStartThread(s_wr_thread, 0, NULL) < 0) {
			s_wr_thread = -1;
			return 0;
		}
	}
	sceKernelWaitSema(s_wr_done, 1, NULL);   // (taken: the thread's until it gives it back)
	snprintf(s_wr_path, sizeof(s_wr_path), "%s", path);
	s_wr_n = n;
	s_wr_buf = buf;
	sceKernelSignalSema(s_wr_go, 1);
	return 1;
}

int rbx_core_state_pending(const char *path) { return s_wr_buf && !strcmp(path, s_wr_path); }

int rbx_core_state_exists(const char *path)
{
	if (rbx_core_state_pending(path))   // (being written: there, without waiting)
		return 1;
	SceIoStat st;
	return sceIoGetstat(path, &st) >= 0;
}

// the state written in parts through a small buffer, when no buffer of its size is left (PGM2 orleg2: ROMs in 130 of
// the 152MB heap)
typedef struct { SceUID fd; uint32_t n; uint8_t b[8192]; } state_out;

static int state_flush(state_out *o)
{
	if (o->n && sceIoWrite(o->fd, o->b, o->n) != (int)o->n)
		return -1;
	o->n = 0;
	return 0;
}

static int state_put(void *user, const void *p, uint32_t n)
{
	state_out *o = (state_out *)user;
	const uint8_t *s = (const uint8_t *)p;
	if (n >= sizeof(o->b)) {
		if (state_flush(o))
			return -1;
		return sceIoWrite(o->fd, s, n) == (int)n ? 0 : -1;
	}
	if (o->n + n > sizeof(o->b) && state_flush(o))
		return -1;
	memcpy(o->b + o->n, s, n);
	o->n += n;
	return 0;
}

static int state_save_stream(const char *path)
{
	static state_out o;
	o.fd = sceIoOpen(path, SCE_O_WRONLY | SCE_O_CREAT | SCE_O_TRUNC, 0777);
	if (o.fd < 0)
		return -1;
	o.n = 0;
	int rc = rbx_state_stream(state_put, &o);
	if (!rc)
		rc = state_flush(&o);
	sceIoClose(o.fd);
	if (rc)
		sceIoRemove(path);
	RBX_LOG("state: no %u KB buffer free, written in parts: rc %d", rbx_state_size() >> 10, rc);
	return rc;
}

int rbx_core_state_save(const char *path)
{
	rbx_core_state_wait();
	const uint64_t t0 = rbx_time_us();
	const uint32_t n = rbx_state_size();
	if (!n)
		return -1;
	uint8_t *buf = (uint8_t *)malloc(n);
	if (!buf)
		return state_save_stream(path);
	int rc = -1;
	const uint64_t t1 = rbx_time_us();
	if (!rbx_state_write(buf, n)) {
		const uint64_t t2 = rbx_time_us();
		RBX_LOG("state: %u KB: size walk %u ms, write walk %u ms", n >> 10, (unsigned)((t1 - t0) / 1000), (unsigned)((t2 - t1) / 1000));
		if (state_write_behind(path, buf, n))
			return 0;   // (the file follows; buf is the thread's)
		const SceUID fd = sceIoOpen(path, SCE_O_WRONLY | SCE_O_CREAT | SCE_O_TRUNC, 0777);
		if (fd >= 0) {
			rc = sceIoWrite(fd, buf, n) == (int)n ? 0 : -1;
			sceIoClose(fd);
		}
		RBX_LOG("state: %u KB: size walk %u ms, write walk %u ms, file %u ms", n >> 10, (unsigned)((t1 - t0) / 1000),
			(unsigned)((t2 - t1) / 1000), (unsigned)((rbx_time_us() - t2) / 1000));
	}
	free(buf);
	return rc;
}

static int state_get(void *user, void *p, uint32_t n)
{
	return sceIoRead(*(SceUID *)user, p, n) == (int)n ? 0 : -1;
}

static int state_skip(void *user, uint32_t n)
{
	return sceIoLseek(*(SceUID *)user, n, SCE_SEEK_CUR) < 0 ? -1 : 0;
}

static int state_rewind(void *user)
{
	return sceIoLseek(*(SceUID *)user, 0, SCE_SEEK_SET) < 0 ? -1 : 0;
}

int rbx_core_state_load(const char *path)
{
	rbx_core_state_wait();
	const uint64_t t0 = rbx_time_us();
	SceIoStat st;
	if (sceIoGetstat(path, &st) < 0 || st.st_size <= 0)
		return -1;
	const SceUID fd = sceIoOpen(path, SCE_O_RDONLY, 0);
	if (fd < 0)
		return -1;
	const uint32_t n = (uint32_t)st.st_size;
	uint8_t *buf = (uint8_t *)malloc(n);
	int rc = -1;
	rbx_state_load_us[0] = (uint32_t)(rbx_time_us() - t0);
	const uint64_t t1 = rbx_time_us();
	if (!buf) {   // (no buffer of the state's size free: read in parts, as state_save_stream writes)
		SceUID f = fd;
		rc = rbx_state_unstream(state_get, state_skip, state_rewind, &f, n);
		RBX_LOG("state: no %u KB buffer free, read in parts: rc %d", n >> 10, rc);
		sceIoClose(fd);
		return rc;
	}
	if (sceIoRead(fd, buf, n) == (int)n) {
		rbx_state_load_us[1] = (uint32_t)(rbx_time_us() - t1);
		rc = rbx_state_read(buf, n);
	}
	sceIoClose(fd);
	free(buf);
	return rc;
}

// a file read whole (NUL after it), else NULL
static char *read_all(const char *path, uint32_t *n)
{
	SceIoStat st;
	if (sceIoGetstat(path, &st) < 0 || st.st_size <= 0 || st.st_size > 8 * 1024 * 1024)
		return NULL;
	const SceUID fd = sceIoOpen(path, SCE_O_RDONLY, 0);
	if (fd < 0)
		return NULL;
	*n = (uint32_t)st.st_size;
	char *b = (char *)malloc(*n + 1);
	if (b && sceIoRead(fd, b, *n) != (int)*n) {
		free(b);
		b = NULL;
	}
	sceIoClose(fd);
	if (b)
		b[*n] = 0;
	return b;
}

// the set's MAME cheat XML: cheats/<set>.xml, else <set>.xml in cheats/cheat.zip (MAME's cheat.7z repacked as a zip:
// one entry read, not the whole archive), else the same for the parent set
int rbx_core_cheats_load(const char *dir)
{
	const int g = rbx_running_game();
	if (g < 0)
		return 0;
	const char *sets[2] = { rbx_game_set(g), rbx_game_parent(g) };
	char path[192], *xml = NULL;
	uint32_t n = 0;
	for (int k = 0; k < 2 && !xml; k++) {
		if (!sets[k] || !sets[k][0])
			continue;
		snprintf(path, sizeof(path), "%s%s.xml", dir, sets[k]);
		xml = read_all(path, &n);
		if (xml) {
			RBX_LOG("cheats: %s", path);
			break;
		}
		snprintf(path, sizeof(path), "%scheat.zip", dir);
		rbx_zip *z = rbx_zip_open(path);
		if (!z)
			continue;
		char entry[48];
		snprintf(entry, sizeof(entry), "%s.xml", sets[k]);
		const int i = rbx_zip_find(z, entry, 0, 0);
		if (i >= 0 && rbx_zip_entry_size(z, i) > 0 && rbx_zip_entry_size(z, i) < 8 * 1024 * 1024) {
			n = rbx_zip_entry_size(z, i);
			xml = (char *)malloc(n + 1);
			if (xml && rbx_zip_read(z, i, (uint8_t *)xml)) {
				free(xml);
				xml = NULL;
			}
			if (xml) {
				xml[n] = 0;
				RBX_LOG("cheats: %s in %s", entry, path);
			}
		}
		rbx_zip_close(z);
	}
	if (!xml)
		return 0;
	const int c = rbx_cheat_load_xml(xml, n);
	free(xml);
	return c;
}
int rbx_core_cheat_count(void) { return rbx_cheat_count(); }
int rbx_core_cheat_unsupported(void) { return rbx_cheat_unsupported(); }
const char *rbx_core_cheat_name(int i) { return rbx_cheat_name(i); }
int rbx_core_cheat_options(int i) { return rbx_cheat_options(i); }
const char *rbx_core_cheat_option_name(int i, int o) { return rbx_cheat_option_name(i, o); }
int rbx_core_cheat_get(int i) { return rbx_cheat_get(i); }
void rbx_core_cheat_set(int i, int o) { rbx_cheat_set(i, o); }
