// Frontend view of the ReBOX core: the core API (rbx_core.h) plus the calls the shared Re frontend (menus, input,
// video, threads; carried over from ReiREM) makes, mapped onto it (core_api.c)
#ifndef RBX_FRONTEND_CORE_API_H
#define RBX_FRONTEND_CORE_API_H

#include <stdint.h>
#include "rbx_core.h"
#include "rbx_games.h"

#define RBX_SCREEN_W 320
#define RBX_SCREEN_H 240
#define RBX_SCREEN_VERTICAL 1   // shown turned 90 degrees counter-clockwise (MAME ROT270)
#define RBX_SCREEN_FLIPPED  2   // 180 degrees
// bits 4..7: monitors side by side in the screen, less one (rbx_screens: Darius 3 -> 2); each a 4:3 CRT
#define RBX_SCREEN_ACROSS_SHIFT 4
#define RBX_SCREEN_ACROSS(flags) ((((flags) >> RBX_SCREEN_ACROSS_SHIFT) & 15) + 1)

// logical inputs of the frontend (per player buttons, passed to the core as rbx_set_input bits)
enum {
	RBX_IN_P1_COIN, RBX_IN_P1_START, RBX_IN_P1_UP, RBX_IN_P1_DOWN,
	RBX_IN_P1_LEFT, RBX_IN_P1_RIGHT, RBX_IN_P1_B1, RBX_IN_P1_B2,
	RBX_IN_P2_COIN, RBX_IN_P2_START, RBX_IN_P2_UP, RBX_IN_P2_DOWN,
	RBX_IN_P2_LEFT, RBX_IN_P2_RIGHT, RBX_IN_P2_B1, RBX_IN_P2_B2,
	RBX_IN_P3_COIN, RBX_IN_P3_START, RBX_IN_P3_UP, RBX_IN_P3_DOWN,
	RBX_IN_P3_LEFT, RBX_IN_P3_RIGHT, RBX_IN_P3_B1, RBX_IN_P3_B2,
	RBX_IN_P4_COIN, RBX_IN_P4_START, RBX_IN_P4_UP, RBX_IN_P4_DOWN,
	RBX_IN_P4_LEFT, RBX_IN_P4_RIGHT, RBX_IN_P4_B1, RBX_IN_P4_B2,
	RBX_IN_X_RESET, RBX_IN_X_SERVICE,
	RBX_IN_P1_B3, RBX_IN_P1_B4, RBX_IN_P1_B5, RBX_IN_P1_B6,
	RBX_IN_P2_B3, RBX_IN_P2_B4, RBX_IN_P2_B5, RBX_IN_P2_B6,
	RBX_IN_P1_RUP, RBX_IN_P1_RDOWN, RBX_IN_P1_RLEFT, RBX_IN_P1_RRIGHT,   // (a twin-stick game's second joystick)
	RBX_IN_P2_RUP, RBX_IN_P2_RDOWN, RBX_IN_P2_RLEFT, RBX_IN_P2_RRIGHT,
	RBX_IN_P1_PEDAL1, RBX_IN_P1_PEDAL2, RBX_IN_P1_PEDAL3,   // (a player's pedals pressed fully, user 12-03: its own controls)
	RBX_IN_P2_PEDAL1, RBX_IN_P2_PEDAL2, RBX_IN_P2_PEDAL3,
	RBX_IN_DIGITAL_COUNT
};
void rbx_core_set_input(int index, int pressed);
int rbx_core_pedals(int player);   // the running game's pedals of player (1..): bit k = Pedal k + 1
int rbx_core_twin_stick(void);   // the running game has a second joystick (Smash TV): the right stick is it
// the running game's light guns (bit p: player p + 1), wheel, lever, two analog sticks (rbx_core.h rbx_game_gun ...;
// 0 without a game)
#define RBX_AIM_GUN 1
#define RBX_AIM_WHEEL 2
#define RBX_AIM_LEVER 4
#define RBX_AIM_DUAL 8
int rbx_core_aim(void);       // RBX_AIM_* of the running game
int rbx_core_gun_players(void);
int rbx_core_aim_player(int pl);   // RBX_AIM_GUN / WHEEL / LEVER of player pl (0: 1P)
int rbx_core_spin(void);   // its second stick turns a rotary joystick (1) or a dial (2): Rotate / Dial Left, Right
const char *rbx_core_button_label(int b);   // what the running game's button b (0..) works besides a button ("Pedal"), or NULL
void rbx_core_set_service(int test, int coin);   // test switch, service coin
void rbx_core_test_pulse(void);   // the test switch pressed for a few frames (the menu's "Test mode")
int rbx_core_has_test(void);      // the running game has a test switch (MAME IPT_SERVICE: the board's test menu)
// General Key Mapping: the general inputs (rbx_core.h RBX_GEN_*) held now (applied with the next frame), and those the
// running game has (none: no game)
void rbx_core_set_general(uint32_t held);
int rbx_core_general(int g);

const char *rbx_core_game_set(int i);
const char *rbx_core_game_parent(int i);
const char *rbx_core_game_title(int i);
const char *rbx_core_game_board(int i);
int rbx_core_game_count(void);
int rbx_core_game_find(const char *set);
int rbx_core_user_game_add(const char *set, const char *parent, const char *title);   // (ADR-235)
const char *rbx_core_game_name(void);   // running game
const char *rbx_core_set_name(void);
int rbx_core_button_count(void);
void rbx_core_screen(int *w, int *h, int *flags);
static inline uint32_t rbx_core_frame_mhz(void) { return rbx_frame_mhz(); }
static inline void rbx_core_set_native_pace(int on) { rbx_set_native_pace(on); }

// run one frame: fb (pitch in bytes) receives the screen, audio up to max stereo samples; returns the samples written
int rbx_core_run_frame(void *fb, int pitch, int16_t *audio, int max);
// frame skip: the next frame's picture not drawn when the board allows it; after the frame, 0 = it was not drawn
static inline void rbx_core_set_skip_draw(int skip) { rbx_set_skip_draw(skip); }
static inline int rbx_core_frame_drawn(void) { return rbx_frame_drawn(); }
int rbx_core_state_exists(const char *path);

static inline int rbx_core_dip_count(void) { return rbx_dip_count(); }
static inline const char *rbx_core_dip_name(int d) { return rbx_dip_name(d); }
static inline int rbx_core_dip_options(int d) { return rbx_dip_options(d); }
static inline const char *rbx_core_dip_option_name(int d, int o) { return rbx_dip_option_name(d, o); }
static inline int rbx_core_dip_get(int d) { return rbx_dip_get(d); }
static inline void rbx_core_dip_set(int d, int o) { rbx_dip_set(d, o); }
static inline void rbx_core_dip_defaults(void) { rbx_dip_defaults(); }
static inline int rbx_core_dip_raw(uint8_t *out, int max) { return rbx_dip_raw(out, max); }
static inline void rbx_core_dip_set_raw(const uint8_t *in, int n) { rbx_dip_set_raw(in, n); }
static inline const char *rbx_core_error(void) { return rbx_error(); }
static inline void rbx_core_reset(void) { rbx_reset(); }
static inline void rbx_core_paused(void) { rbx_paused(); }
int rbx_core_state_pending(const char *path);   // (its file still being written)
void rbx_core_state_wait(void);   // (a state's file still being written: done)
static inline void rbx_core_exit(void) { rbx_core_state_wait(); rbx_exit(); }
// save states through the system's file calls in one piece (newlib's fread took ~200 ms for a 100 KB state)
int rbx_core_state_save(const char *path);
int rbx_core_state_load(const char *path);

// cheats (later: MAME cheat.xml), start stage / infinite health (ReiREM nbbatman only): none yet
static inline int rbx_core_has_cheats(void) { return 0; }
int rbx_core_cheats_load(const char *dir);
int rbx_core_cheat_count(void);
int rbx_core_cheat_unsupported(void);   // (the cheat file has cheats this board cannot run)
const char *rbx_core_cheat_name(int i);
int rbx_core_cheat_options(int i);
const char *rbx_core_cheat_option_name(int i, int o);
int rbx_core_cheat_get(int i);
void rbx_core_cheat_set(int i, int o);
#define RBX_STAGE_COUNT 7
static inline void rbx_core_set_start_stage(int s) { (void)s; }
static inline void rbx_core_set_infinite_health(int on) { (void)on; }

// threads: drawing on the CPU2 render thread (rbx_render_frame); sound and CPUs inside rbx_core_run_frame
static inline int rbx_core_render_frame(void *fb, int pitch) { return rbx_render_frame(fb, pitch); }
static inline void rbx_core_sound_frame(int16_t *audio) { (void)audio; }
static inline int rbx_core_audio_len(void) { return 1024; }
static inline void rbx_core_stop(void) { rbx_render_stop(); }
// the CPU1 worker: the driver's rbx_aux job (F3: the ES5510 effects DSP)
static inline int rbx_core_ym_worker(void) { return rbx_aux_has_job(); }
static inline void rbx_core_ym_worker_enable(int on) { rbx_set_aux_thread(on); }
static inline void rbx_core_ym_worker_run(void) { while (rbx_aux_run()) {} }
static inline int rbx_core_z80_worker(void) { return 0; }
static inline void rbx_core_z80_worker_enable(int on) { (void)on; }
static inline void rbx_core_z80_worker_run(void) {}

#endif
