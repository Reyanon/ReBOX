#include "frontend/input.h"
#include "frontend/medal.h"

#include <math.h>
#include <string.h>

#include <psp2/ctrl.h>

#include "common/re_pad.h"
#include "frontend/settings.h"
#include "frontend/testpad.h"
#include "frontend/touch.h"
#include "frontend/video.h"
#include "frontend/core_api.h"
#include "platform/log.h"

#define STICK_DEAD 48 // distance from center (128) required to count as a direction
#define ANALOG_DEAD 24 // the same for the analog controls

void rbx_input_init(void)
{
	re_pad_init();
}

// game inputs of each player, in RBX_ACT_* order
static const int s_act_input[2][RBX_ACT_COUNT] = {
	{ RBX_IN_P1_B1, RBX_IN_P1_B2, RBX_IN_P1_COIN, RBX_IN_P1_START, RBX_IN_P1_B3, RBX_IN_P1_B4, RBX_IN_P1_B5, RBX_IN_P1_B6,
	  RBX_IN_P1_RUP, RBX_IN_P1_RDOWN, RBX_IN_P1_RLEFT, RBX_IN_P1_RRIGHT, RBX_IN_P1_PEDAL1, RBX_IN_P1_PEDAL2, RBX_IN_P1_PEDAL3 },
	{ RBX_IN_P2_B1, RBX_IN_P2_B2, RBX_IN_P2_COIN, RBX_IN_P2_START, RBX_IN_P2_B3, RBX_IN_P2_B4, RBX_IN_P2_B5, RBX_IN_P2_B6,
	  RBX_IN_P2_RUP, RBX_IN_P2_RDOWN, RBX_IN_P2_RLEFT, RBX_IN_P2_RRIGHT, RBX_IN_P2_PEDAL1, RBX_IN_P2_PEDAL2, RBX_IN_P2_PEDAL3 },
};
static const int s_dir_input[2][4] = {
	{ RBX_IN_P1_UP, RBX_IN_P1_DOWN, RBX_IN_P1_LEFT, RBX_IN_P1_RIGHT },
	{ RBX_IN_P2_UP, RBX_IN_P2_DOWN, RBX_IN_P2_LEFT, RBX_IN_P2_RIGHT },
};

// ---- light guns, wheels and levers (ReSys12 main.c analog_input, ADR-425): Controls > Gun / Wheel / Lever. The aim
// stick gives the gun position (stick position = screen position, or the stick moves the aim) and presses nothing else;
// the touch gun aims where the screen is touched (off the picture: a shot off the screen); the trigger key fires
// (button 1), the reload key fires off the screen. The wheel stick and the d-pad steer, the lever stick and the d-pad
// move a lever ----
static float stick_axis(int v, int centre, float dead)
{
	float a = (float)(v - centre) / (float)(v < centre ? centre : 255 - centre);
	if (a > 1.0f) a = 1.0f;
	if (a < -1.0f) a = -1.0f;
	if (a > -dead && a < dead)
		return 0.0f;
	return a > 0 ? (a - dead) / (1.0f - dead) : (a + dead) / (1.0f - dead);
}
// sticks rest off centre (a Vita: left 111,119): the first half second of a game gives each stick's centre (if near 128)
static int s_cal_game = -2, s_cal_n[2], s_cal[2][4], s_cen[2][4];
static void stick_calibrate(int pl, const SceCtrlData *pad)
{
	const int g = rbx_running_game();
	if (g != s_cal_game) {
		s_cal_game = g;
		for (int p = 0; p < 2; p++) {
			s_cal_n[p] = 0;
			for (int k = 0; k < 4; k++) {
				s_cal[p][k] = 0;
				s_cen[p][k] = 128;
			}
		}
	}
	if (s_cal_n[pl] >= 30)
		return;
	const int raw[4] = { pad->lx, pad->ly, pad->rx, pad->ry };
	for (int k = 0; k < 4; k++)
		s_cal[pl][k] += raw[k];
	if (++s_cal_n[pl] == 30)
		for (int k = 0; k < 4; k++) {
			const int m = s_cal[pl][k] / 30;
			if (m > 96 && m < 160)
				s_cen[pl][k] = m;
		}
}
// the stick a player's gun / wheel / lever uses (RBX_AIM_LEFT / RIGHT), or -1
static int aim_stick_of(int pl)
{
	const rbx_aim_cfg *c = &g_settings.aim[pl];
	const int a = rbx_core_aim_player(pl);
	if (a & RBX_AIM_GUN)
		return c->aim_stick;
	if (a & RBX_AIM_WHEEL)
		return c->wheel_stick;
	if (a & RBX_AIM_LEVER)
		return c->lever_stick;
	return -1;
}
// the player whose gun the touch aims: the one with Touch gun on (one player at a time: the menu turns the other's off)
static int touch_player(void) { return g_settings.aim[0].touch_gun ? 0 : g_settings.aim[1].touch_gun ? 1 : -1; }
// a player's gun, wheel or lever this frame; returns 1 when the trigger fires (button 1)
static int aim_player(int pl, const SceCtrlData *pad, uint32_t b)
{
	const rbx_aim_cfg *c = &g_settings.aim[pl];
	const int aim = rbx_core_aim_player(pl), gun = (aim & RBX_AIM_GUN) != 0;
	// only a player with a device (re_pad: a controller connected for 2P) aims, steers and has a crosshair; or the one
	// whose touch gun is on (the Vita's screen: no controller needed). Else nothing is given: the game reads its MAME
	// defaults (as with no input), and a controller connected later works at once (ADR-429)
	const int touch = gun && c->touch_gun && pl == touch_player();
#ifdef RBX_ENABLE_LOG
	extern int rbx_sw_gun[2];   // switchtest play 3: player 1's aim from main.c, 0..65535, or -1 for none
	if (pl == 0 && rbx_sw_gun[0] >= 0) {
		rbx_set_gun(0, rbx_sw_gun[0], rbx_sw_gun[1]);
		rbx_video_crosshair(0, 1, (float)rbx_sw_gun[0] / 65535.0f, (float)rbx_sw_gun[1] / 65535.0f);
		return 0;
	}
#endif
	if (re_pad_port(pl) < 0 && !touch) {
		rbx_set_gun(pl, RBX_GUN_OFF, 0);
		rbx_set_wheel(pl, RBX_WHEEL_OFF);
		rbx_set_lever(pl, RBX_WHEEL_OFF);
		rbx_video_crosshair(pl, 0, 0, 0);
		return 0;
	}
	if (re_pad_port(pl) >= 0)
		stick_calibrate(pl, pad);
	const int raw[4] = { pad->lx, pad->ly, pad->rx, pad->ry };
	const int st = aim_stick_of(pl), ix = st == RBX_AIM_RIGHT ? 2 : 0, iy = ix + 1;
	const int *cen = s_cen[pl];
	int fire = 0;
	if (!gun) {
		rbx_set_gun(pl, RBX_GUN_OFF, 0);
		rbx_video_crosshair(pl, 0, 0, 0);
	} else {
		static float gx[2] = { 0.5f, 0.5f }, gy[2] = { 0.5f, 0.5f };
		static int last_game[2] = { -2, -2 };
		if (last_game[pl] != rbx_running_game()) {   // (a new game: the aim in the middle)
			last_game[pl] = rbx_running_game();
			gx[pl] = gy[pl] = 0.5f;
		}
		const float sens = (float)c->gun_sens / 10.0f;
		int out = 0;
		if (c->touch_gun && pl == touch_player()) {
			// the touch point aims (where it is on the game picture, turned back through Rotate) and the trigger is
			// held while the screen is touched; the aim stays where it was when let go. Off the picture: off the screen
			int tx[6], ty[6];
			const int tn = rbx_touch_read(tx, ty);
			int ti = 0;   // (the first touch that is not on a touch button)
			while (ti < tn && g_settings.touch_keys && rbx_touch_on_area(tx[ti], ty[ti]))
				ti++;
			if (ti < tn) {
				float fx, fy;
				if (rbx_video_screen_to_game((float)tx[ti], (float)ty[ti], &fx, &fy)) {
					gx[pl] = fx < 0.0f ? 0.0f : fx > 1.0f ? 1.0f : fx;
					gy[pl] = fy < 0.0f ? 0.0f : fy > 1.0f ? 1.0f : fy;
				} else
					out = 1;
				fire = 1;
			}
		} else {
			const int move = c->aim_mode == RBX_AIM_MOVE;
			float ax = stick_axis(raw[ix], cen[ix], move ? 0.12f : 0.04f);
			float ay = stick_axis(raw[iy], cen[iy], move ? 0.12f : 0.04f);
			if (rbx_input_rot && re_pad_port(pl) == 0 && !re_pad_is_tv()) {   // (the Vita held turned: as the d-pad)
				const float x = ax, y = ay;
				ax = rbx_input_rot == 90 ? y : -y;
				ay = rbx_input_rot == 90 ? -x : x;
			}
			if (move) {   // full tilt at 10 crosses the screen in about 2/3 s
				gx[pl] += ax * 0.025f * sens;
				gy[pl] += ay * 0.025f * sens;
			} else {
				// sensitivity 10: the aim is where the stick points. Lower: the centre of the stick's range is slower
				// (power curve) and the aim follows it smoothly; the edges stay reachable
				const float e = 1.0f + (1.0f - sens) * 1.2f, follow = 0.15f + 0.85f * sens;
				ax = ax < 0 ? -powf(-ax, e) : powf(ax, e);
				ay = ay < 0 ? -powf(-ay, e) : powf(ay, e);
				// the aim chases the stick target with a speed cap: 10 = no cap, 5 = about 3/4 s across the screen
				float dx = (0.5f + ax * 0.55f - gx[pl]) * follow, dy = (0.5f + ay * 0.55f - gy[pl]) * follow;
				const float cap = 0.004f + 0.06f * sens * sens, d = sqrtf(dx * dx + dy * dy);
				if (ax == 0.0f && ay == 0.0f) {   // (the stick let go: back to the centre at once)
					dx = 0.5f - gx[pl];
					dy = 0.5f - gy[pl];
				} else if (sens < 1.0f && d > cap) {
					dx *= cap / d;
					dy *= cap / d;
				}
				gx[pl] += dx;
				gy[pl] += dy;
			}
			gx[pl] = gx[pl] < 0.0f ? 0.0f : gx[pl] > 1.0f ? 1.0f : gx[pl];
			gy[pl] = gy[pl] < 0.0f ? 0.0f : gy[pl] > 1.0f ? 1.0f : gy[pl];
		}
		if (b & rbx_key_mask(c->gun_fire))   // (the trigger key works with the touch gun too)
			fire = 1;
		if (b & rbx_key_mask(c->gun_reload)) {   // (a shot off the screen: reload)
			out = 1;
			fire = 1;
		}
		if (out)
			rbx_set_gun(pl, RBX_GUN_OUT, 0);
		else
			rbx_set_gun(pl, (int)(gx[pl] * 65535.0f + 0.5f), (int)(gy[pl] * 65535.0f + 0.5f));
		rbx_video_crosshair(pl, c->crosshair, gx[pl], gy[pl]);
	}
	if ((aim & RBX_AIM_WHEEL) && !gun) {
		// d-pad left / right turn the wheel gradually (full lock in 1/4 s), it comes back when released; the stick adds
		static float dsteer[2];
		float *ds = &dsteer[pl];
		if (b & SCE_CTRL_LEFT)
			*ds = *ds > -1.0f ? *ds - 0.07f : -1.0f;
		else if (b & SCE_CTRL_RIGHT)
			*ds = *ds < 1.0f ? *ds + 0.07f : 1.0f;
		else
			*ds = *ds > 0.1f ? *ds - 0.1f : *ds < -0.1f ? *ds + 0.1f : 0.0f;
		float steer = stick_axis(raw[ix], cen[ix], 0.08f) + *ds;
		steer = steer < -1.0f ? -1.0f : steer > 1.0f ? 1.0f : steer;
		rbx_set_wheel(pl, (int)(steer * 32767.0f));
	} else
		rbx_set_wheel(pl, RBX_WHEEL_OFF);
	if ((aim & RBX_AIM_LEVER) && !gun) {
		// the stick moves the lever and it springs back; d-pad up / down move it and it stays (a throttle) while the
		// stick is at rest
		static float dlever[2];
		float *dl = &dlever[pl];
		if (b & SCE_CTRL_UP)
			*dl = *dl < 1.0f ? *dl + 0.03f : 1.0f;
		else if (b & SCE_CTRL_DOWN)
			*dl = *dl > -1.0f ? *dl - 0.03f : -1.0f;
		const float v = -stick_axis(raw[iy], cen[iy], 0.08f);
		const float lv = v != 0.0f ? v : *dl;
		rbx_set_lever(pl, (int)((lv < -1.0f ? -1.0f : lv > 1.0f ? 1.0f : lv) * 32767.0f));
	} else
		rbx_set_lever(pl, RBX_WHEEL_OFF);
	return fire;
}

// The button pressed by the gun's trigger key: the one MAME labels "Trigger", otherwise button 1. g13jnr needs this
// because its trigger is button 2 and button 1 is Enter.
static int trigger_act(void)
{
	static const int act[6] = { RBX_ACT_ATTACK, RBX_ACT_JUMP, RBX_ACT_B3, RBX_ACT_B4, RBX_ACT_B5, RBX_ACT_B6 };
	static int last = -2, cached = RBX_ACT_ATTACK;
	const int g = rbx_running_game();
	if (g != last) {
		last = g;
		cached = RBX_ACT_ATTACK;
		for (int b = 0; b < 6 && g >= 0; b++) {
			const char *n = rbx_core_button_label(b);
			if (n && strstr(n, "Trigger")) {
				cached = act[b];
				break;
			}
		}
	}
	return cached;
}
// one player: its controller (re_pad) with its own port settings (keys, stick, turbo, combo keys). raw = the
// controller's buttons (system combos), b = with the touch buttons (1P)
// gmask = the keys a General Key Mapping key of two keys holds now (kept from the player's own keys)
// command touch areas touched now, by player (rbx_touch_cmds: command ids)
#define TCMD_MAX 8
static int s_tcmd[2][TCMD_MAX], s_tcmd_n[2];
static void map_player(int pl, const SceCtrlData *pad, uint32_t raw, uint32_t b, uint32_t gmask)
{
	// a gun, wheel or lever: its stick only aims / steers (no directions, no keys), the trigger and reload keys only fire
	const int aim = rbx_core_aim(), apl = rbx_core_aim_player(pl), ast = apl ? aim_stick_of(pl) : -1;
	const int gun = (apl & RBX_AIM_GUN) != 0;
	const int fire = apl ? aim_player(pl, pad, b) : 0;
	if (!apl) {
		rbx_set_gun(pl, RBX_GUN_OFF, 0);
		rbx_set_wheel(pl, RBX_WHEEL_OFF);
		rbx_set_lever(pl, RBX_WHEEL_OFF);
		rbx_video_crosshair(pl, 0, 0, 0);
	}
	if (pl == 0)
		rbx_set_dual_stick((aim & RBX_AIM_DUAL) != 0);
	// the sticks' directions count as keys
	b = ((b & ~RBX_STICK_BITS) | rbx_stick_bits(pad->lx, pad->ly, pad->rx, pad->ry)) & ~gmask;
	if (ast >= 0)
		b &= ~(ast ? RBX_STICK_BITS_R : RBX_STICK_BITS_L);
	if (gun)
		b &= ~(rbx_key_mask(g_settings.aim[pl].gun_fire) | rbx_key_mask(g_settings.aim[pl].gun_reload));
	// this player's buttons, stick, turbo and combo keys: those of the device it reads (they go with the device)
	const rbx_port *pr = &g_settings.port[re_pad_player_profile(pl)];
	// macro keys (issue #51) press nothing else; combo keys press their keys instead (the d-pad's and sticks'
	// directions among them move the player as the pad's do)
	const uint32_t bk = b;
	uint32_t cmd_keys = 0, csrc = 0, cadd = 0;
	for (int k = 0; k < RBX_KEY_COUNT; k++) {
		const uint32_t m = rbx_key_mask(k);
		if (pr->cmdk[k] && rbx_cmd_by_id(pr->cmdk[k]))
			cmd_keys |= m;
		else if (pr->combo[k]) {
			csrc |= m;
			if (b & m)
				for (int j = 0; j < RBX_KEY_ALL; j++)
					if (pr->combo[k] & (1 << j))
						cadd |= rbx_key_mask(j);
		}
	}
	b = (b & ~(cmd_keys | csrc)) | cadd;
	int up = (b & SCE_CTRL_UP) != 0, down = (b & SCE_CTRL_DOWN) != 0;
	int left = (b & SCE_CTRL_LEFT) != 0, right = (b & SCE_CTRL_RIGHT) != 0;
	// analog sticks, each on its own: tilting past STICK_DEAD gives that direction (diagonals included) and each direction
	// presses what the port says (a direction set as a key is that key, not what the stick page says)
	static const int s_btn_act[RBX_TURBO_BUTTONS] = { RBX_ACT_ATTACK, RBX_ACT_JUMP, RBX_ACT_B3, RBX_ACT_B4, RBX_ACT_B5, RBX_ACT_B6 };
	int stick_act[RBX_ACT_COUNT] = { 0 };
	// a twin-stick game (Smash TV): its second joystick is four actions (the right stick at first, any keys)
	// (and a game's pedals of this player: their keys, user 12-03)
	const int twin = rbx_core_twin_stick(), peds = rbx_core_pedals(pl + 1);
	const int spin = twin && rbx_core_spin(), nbtn = spin ? rbx_core_button_count() : 0;
#define ACT_ON(a) ((a) < RBX_ACT_R_UP || ((a) <= RBX_ACT_R_RIGHT ? twin : (peds >> ((a) - RBX_ACT_PEDAL1)) & 1))
	uint32_t keyed = rbx_key_mask(pr->turbo_key);
	for (int a = 0; a < RBX_ACT_COUNT; a++)
		if (ACT_ON(a))
			keyed |= rbx_act_bits(pr, a);
	const uint32_t own = keyed | cmd_keys | csrc;   // (stick directions that are keys of their own)
	for (int st = 0; st < 2; st++) {
		if (st == ast)   // (the aim / wheel / lever stick)
			continue;
		const int x = st ? pad->rx : pad->lx, y = st ? pad->ry : pad->ly;
		const int on[RBX_SDIR_COUNT] = { y < 128 - STICK_DEAD, y > 128 + STICK_DEAD, x < 128 - STICK_DEAD, x > 128 + STICK_DEAD };
		for (int d = 0; d < RBX_SDIR_COUNT; d++) {
			const uint32_t sm = rbx_key_mask(RBX_KEY_LUP + st * RBX_SDIR_COUNT + d);
			const int t = ((on[d] && !(own & sm)) || ((cadd & sm) && !(keyed & sm))) ? pr->smap[st][d] : RBX_STGT_NONE;
			if (t == RBX_STGT_UP) up = 1;
			else if (t == RBX_STGT_DOWN) down = 1;
			else if (t == RBX_STGT_LEFT) left = 1;
			else if (t == RBX_STGT_RIGHT) right = 1;
			else if (t >= RBX_STGT_B1 && t <= RBX_STGT_B6) stick_act[s_btn_act[t - RBX_STGT_B1]] = 1;
			else if (t == RBX_STGT_COIN) stick_act[RBX_ACT_COIN] = 1;
			else if (t == RBX_STGT_START) stick_act[RBX_ACT_START] = 1;
		}
	}
	if (rbx_input_rot && re_pad_port(pl) == 0 && !re_pad_is_tv()) {
		// the Vita is held turned (Rotate Vertical L / R): screen directions back to the game's
		// (90: screen right = game up; 270: screen left = game up). Its own controls only, not a controller
		const int u = up, d = down, l = left, r = right;
		if (rbx_input_rot == 90) {
			up = r; down = l; left = u; right = d;
		} else {
			up = l; down = r; left = d; right = u;
		}
	}
	// analog controls (dial, paddle, steering, trackball, light gun, pedal): the left stick as counts per frame
	// (up to +-8; the drivers fall back to the d-pad while it is centred)
	// (a wheel's or lever's chosen stick for the drivers that read these counts)
	int ax = (ast == RBX_AIM_RIGHT ? pad->rx : pad->lx) - 128, ay = (ast == RBX_AIM_RIGHT ? pad->ry : pad->ly) - 128;
	ax = ax > ANALOG_DEAD ? (ax - ANALOG_DEAD) / 12 + 1 : ax < -ANALOG_DEAD ? (ax + ANALOG_DEAD) / 12 - 1 : 0;
	ay = ay > ANALOG_DEAD ? (ay - ANALOG_DEAD) / 12 + 1 : ay < -ANALOG_DEAD ? (ay + ANALOG_DEAD) / 12 - 1 : 0;
	rbx_set_analog(pl, 0, ax);
	rbx_set_analog(pl, 1, ay);
	// the right stick as it is, for rotary joysticks (aim) and dials (turn) of the "second stick" games: while the
	// second stick's left / right are the right stick's (as they are at first), in the screen's directions
	int rx = 0, ry = 0;
	if ((aim & RBX_AIM_DUAL) || (twin && (rbx_act_bits(pr, RBX_ACT_R_LEFT) & rbx_key_mask(RBX_KEY_RLEFT)) &&
	    (rbx_act_bits(pr, RBX_ACT_R_RIGHT) & rbx_key_mask(RBX_KEY_RRIGHT)))) {
		rx = pad->rx - 128;
		ry = pad->ry - 128;
		if (rbx_input_rot && re_pad_port(pl) == 0 && !re_pad_is_tv()) {   // (as the d-pad above)
			const int x = rx, y = ry;
			if (rbx_input_rot == 90) {
				rx = y;
				ry = -x;
			} else {
				rx = -y;
				ry = x;
			}
		}
	}
	rbx_set_rstick(pl, rx, ry);
	// command keys (issue #51): a press plays the key's command once (Controls > Commands), its directions over the
	// player's while it runs, its buttons with the player's; written facing right, mirrored when left is held at the press
	// or before the command first plays left or right
	static rbx_cmd_run cmd_run[2];
	static uint32_t cmd_prev[2];
	int cmd_btns = 0;
	for (int k = 0; k < RBX_KEY_COUNT; k++) {
		const rbx_cmd *cm = pr->cmdk[k] ? rbx_cmd_by_id(pr->cmdk[k]) : NULL;
		if (!cm)
			continue;
		const uint32_t m = rbx_key_mask(k);
		if ((bk & m) && !(cmd_prev[pl] & m) && cm->seq[0]) {
			rbx_cmd_start(&cmd_run[pl], cm, k, left && !right);
			RBX_LOG("cmd: %dP key %d plays command %d (%d steps, mirrored %d)", pl + 1, k, cm->id, cmd_run[pl].n,
				cmd_run[pl].mirror);
		}
	}
	cmd_prev[pl] = bk & cmd_keys;
	{   // command touch areas (front, rear): a new touch plays the area's command
		static int tprev[2][TCMD_MAX], tprev_n[2];
		for (int i = 0; i < s_tcmd_n[pl]; i++) {
			int was = 0;
			for (int j = 0; j < tprev_n[pl]; j++)
				was |= tprev[pl][j] == s_tcmd[pl][i];
			const rbx_cmd *cm = was ? NULL : rbx_cmd_by_id(s_tcmd[pl][i]);
			if (cm && cm->seq[0]) {
				rbx_cmd_start(&cmd_run[pl], cm, -1, left && !right);
				RBX_LOG("cmd: %dP touch plays command %d (%d steps, mirrored %d)", pl + 1, cm->id, cmd_run[pl].n,
					cmd_run[pl].mirror);
			}
		}
		memcpy(tprev[pl], s_tcmd[pl], sizeof(tprev[pl]));
		tprev_n[pl] = s_tcmd_n[pl];
	}
	// left held to turn a command around is not the game's until it is let go (no walking back or guarding after it)
	static int face_hold[2];
	const int back = left && !right;
	if (!left && face_hold[pl]) {
		face_hold[pl] = 0;
		RBX_LOG("cmd: %dP left let go", pl + 1);
	}
	int cmd_dirs;
	const int was_mirror = cmd_run[pl].mirror;
	if (rbx_cmd_tick(&cmd_run[pl], &cmd_dirs, &cmd_btns, back)) {
		if (cmd_run[pl].mirror && !was_mirror)
			RBX_LOG("cmd: %dP turned around at step %d", pl + 1, cmd_run[pl].step);
		if (cmd_run[pl].mirror && back)
			face_hold[pl] = 1;
		up = (cmd_dirs & RBX_CMD_UP) != 0;
		down = (cmd_dirs & RBX_CMD_DOWN) != 0;
		left = (cmd_dirs & RBX_CMD_LEFT) != 0;
		right = (cmd_dirs & RBX_CMD_RIGHT) != 0;
	} else {
		if (face_hold[pl])
			left = 0;
		// played to its end with its key or touch still held: the last step's buttons stay pressed until let go (a
		// held attack after the motion)
		rbx_cmd_run *cr = &cmd_run[pl];
		int still = 0;
		if (cr->n > 0 && cr->key >= 0)
			still = (bk & rbx_key_mask(cr->key)) != 0;
		else if (cr->n > 0)
			for (int i = 0; i < s_tcmd_n[pl] && !still; i++)
				still = s_tcmd[pl][i] == cr->id;
		if (still)
			cmd_btns = cr->steps[cr->n - 1].btns;
		else if (cr->n > 0) {
			RBX_LOG("cmd: %dP macro done, key let go", pl + 1);
			cr->n = 0;
		}
	}
	rbx_core_set_input(s_dir_input[pl][0], up);
	rbx_core_set_input(s_dir_input[pl][1], down);
	rbx_core_set_input(s_dir_input[pl][2], left);
	rbx_core_set_input(s_dir_input[pl][3], right);

	// system combos are not passed to the game: SELECT+START options, SELECT+L quick save, SELECT+R quick load
	uint32_t blocked = 0;
	if ((raw & SCE_CTRL_SELECT) && (raw & SCE_CTRL_START))
		blocked |= SCE_CTRL_SELECT | SCE_CTRL_START;
	if ((raw & SCE_CTRL_SELECT) && (raw & SCE_CTRL_LTRIGGER))
		blocked |= SCE_CTRL_SELECT | SCE_CTRL_LTRIGGER;
	if ((raw & SCE_CTRL_SELECT) && (raw & SCE_CTRL_RTRIGGER))
		blocked |= SCE_CTRL_SELECT | SCE_CTRL_RTRIGGER;
	uint32_t game = b & ~(blocked & ~cadd);   // (combo keys and macro keys: above)

	// turbo: while the turbo key is held, the chosen game button is pressed only during the first half of each period.
	// counting starts at the press frame, so the first press registers immediately
	static int turbo_t[2];
	int turbo_on = 0;
	const uint32_t tm = rbx_key_mask(pr->turbo_key);
	if (tm && (game & tm)) {
		const int period = rbx_turbo_period(pl);
		turbo_on = turbo_t[pl] < period / 2;
		turbo_t[pl] = (turbo_t[pl] + 1) % period;
	} else
		turbo_t[pl] = 0;
	const int turbo_act = rbx_turbo_act(pl);

	const int medal = rbx_medal_game();
	int on_act[RBX_ACT_COUNT] = { 0 };
	for (int a = 0; a < RBX_ACT_COUNT; a++) {
		if (!ACT_ON(a))
			continue;
		// if the turbo key is also mapped as a normal key, turbo wins (its normal mapping is ignored)
		int on = ((game & ~tm) & rbx_act_bits(pr, a)) != 0 || stick_act[a];
		// a rotary joystick or dial: Button 5 / 6's keys (L / R at first) turn it too when the game has no such button
		if (spin && (a == RBX_ACT_R_LEFT || a == RBX_ACT_R_RIGHT) && nbtn < (a == RBX_ACT_R_LEFT ? 5 : 6))
			on |= ((game & ~tm) & rbx_act_bits(pr, a == RBX_ACT_R_LEFT ? RBX_ACT_B5 : RBX_ACT_B6)) != 0;
		if (a == turbo_act)
			on |= turbo_on;
		if (a == RBX_ACT_COIN && medal) {   // (medal cabinets: one medal a press; held, the opto sensor saw a jam
			static int coin_t[2];            // and the game showed COIN ERROR)
			coin_t[pl] = on ? coin_t[pl] + 1 : 0;
			on = on && coin_t[pl] <= 6;
		}
		if (a == trigger_act() && fire)   // (the gun's trigger)
			on = 1;
		on_act[a] = on;
	}
	for (int i = 0; i < RBX_TURBO_BUTTONS; i++)   // (a running macro's game buttons, Coin, Start)
		if (cmd_btns & (1 << i))
			on_act[s_btn_act[i]] = 1;
	if (cmd_btns & RBX_CMD_COIN)
		on_act[RBX_ACT_COIN] = 1;
	if (cmd_btns & RBX_CMD_START)
		on_act[RBX_ACT_START] = 1;
	if (rbx_input_rot && re_pad_port(pl) == 0 && !re_pad_is_tv() && !spin) {
		// the second joystick turned like the first (Rotate Vertical L / R; a rotary's or dial's left / right are turns,
		// not screen directions)
		int *r = on_act + RBX_ACT_R_UP;
		const int ru = r[0], rd = r[1], rl = r[2], rr = r[3];
		if (rbx_input_rot == 90) {
			r[0] = rr; r[1] = rl; r[2] = ru; r[3] = rd;
		} else {
			r[0] = rl; r[1] = rr; r[2] = rd; r[3] = ru;
		}
	}
	for (int a = 0; a < RBX_ACT_COUNT; a++)
		rbx_core_set_input(s_act_input[pl][a], on_act[a]);
#ifdef RBX_ENABLE_LOG
	{   // (log builds: game buttons 1-6, how long each press was held, and a release of one frame inside a hold)
		static int held[2][RBX_TURBO_BUTTONS], gap[2][RBX_TURBO_BUTTONS];
		for (int i = 0; i < RBX_TURBO_BUTTONS; i++) {
			const int on = on_act[s_btn_act[i]];
			if (on) {
				if (gap[pl][i] == 1 && held[pl][i] > 0)
					RBX_LOG("pad: %dP button %d let go for one frame after %d", pl + 1, i + 1, held[pl][i]);
				if (gap[pl][i])
					held[pl][i] = 0;
				gap[pl][i] = 0;
				held[pl][i]++;
			} else if (held[pl][i] && !gap[pl][i]++)
				RBX_LOG("pad: %dP button %d held %d frames%s", pl + 1, i + 1, held[pl][i], cmd_btns ? " (macro)" : "");
		}
	}
#endif
}

// General Key Mapping (MAME's general inputs): the general inputs held on the players' devices, 1 << RBX_GEN_*. A key of
// two keys holds while both are held; then a key of one of those two keys alone (on that device) does not, and the two
// are kept from the player's own keys (gmask, SCE bits: SELECT+Triangle as the test switch inserts no coin while held).
// pd / bb: players 0..3's pads and buttons (with the touch buttons)
static uint32_t general_poll(const SceCtrlData *const *pd, const uint32_t *bb, uint32_t *gmask)
{
	uint32_t held = 0;
	for (int pl = 0; pl < 4; pl++) {
		gmask[pl] = 0;
		if (re_pad_port(pl) < 0)
			continue;
		const int prof = re_pad_player_profile(pl);
		const uint32_t keys = rbx_keys_of((bb[pl] & ~RBX_STICK_BITS) |
			rbx_stick_bits(pd[pl]->lx, pd[pl]->ly, pd[pl]->rx, pd[pl]->ry));
		uint32_t pair = 0;   // (the keys of the two-key ones held)
		for (int g = 0; g < RBX_GEN_COUNT * RBX_GEN_KEYS; g++) {   // (every key of every general input)
			const rbx_gen_key *k = &g_settings.gen[g / RBX_GEN_KEYS][g % RBX_GEN_KEYS];
			if (k->keys && k->prof == prof && (k->keys & (k->keys - 1)) && (keys & k->keys) == k->keys) {
				held |= 1u << (g / RBX_GEN_KEYS);
				pair |= k->keys;
			}
		}
		for (int g = 0; g < RBX_GEN_COUNT * RBX_GEN_KEYS; g++) {
			const rbx_gen_key *k = &g_settings.gen[g / RBX_GEN_KEYS][g % RBX_GEN_KEYS];
			if (k->keys && k->prof == prof && !(k->keys & (k->keys - 1)) && (keys & k->keys) && !(pair & k->keys))
				held |= 1u << (g / RBX_GEN_KEYS);
		}
		for (int i = 0; i < RBX_KEY_LANY; i++)
			if (pair & (1u << i))
				gmask[pl] |= rbx_key_mask(i);
	}
	return held;
}

uint32_t rbx_input_poll(void)
{
	// the players' controllers from the settings (loaded, or changed in the menu)
	static int src[2] = { -1, -1 };
	re_pad_set_added_players(g_settings.p2_added ? 2 : 0);   // (a 2P row added by hand takes its device)
	for (int p = 0; p < 2; p++)
		if (src[p] != g_settings.pad_src[p]) {
			src[p] = g_settings.pad_src[p];
			re_pad_set_source(p, src[p]);
		}
	re_pad_poll();
	SceCtrlData p1, p2, all;
	re_pad_read(0, &p1);
	re_pad_read(1, &p2);
	re_pad_read_all(&all);
	const uint32_t test = rbx_testpad_step(); // (log builds: the test input script)
	p1.buttons |= test;
	all.buttons |= test;
	uint32_t b = p1.buttons, b2 = p2.buttons;
	// touch buttons press their Vita keys (in the game only: the value returned is the pads alone), for the player on the
	// Vita's own controls (as ReST-V: 1P on a controller, 2P on the Vita: the touch is 2P's); 1P's when nobody reads it
	// (the rear touch pad's quarters, issue #47: the same player's)
	{
		const uint32_t tb = (g_settings.touch_keys ? rbx_touch_buttons() : 0) | rbx_touch_rear_buttons();
		const int tp = re_pad_port(0) != 0 && re_pad_port(1) == 0;
		if (tp)
			b2 |= tb;
		else
			b |= tb;
		s_tcmd_n[!tp] = 0;   // (command touch areas: the same player's)
		s_tcmd_n[tp] = rbx_touch_cmds(s_tcmd[tp], TCMD_MAX, g_settings.touch_keys);
	}
	// General Key Mapping: every player's device (3P / 4P read for these alone)
	SceCtrlData p3, p4;
	re_pad_read(2, &p3);
	re_pad_read(3, &p4);
	const SceCtrlData *pd[4] = { &p1, &p2, &p3, &p4 };
	const uint32_t bb[4] = { b, b2, p3.buttons, p4.buttons };
	uint32_t gmask[4];
	rbx_core_set_general(general_poll(pd, bb, gmask));
	map_player(0, &p1, p1.buttons, b, gmask[0]);
	map_player(1, &p2, p2.buttons, b2, gmask[1]);
	return all.buttons;
}

void rbx_input_release(void)
{
	rbx_core_set_general(0);
	for (int i = 0; i < RBX_IN_DIGITAL_COUNT; i++)
		rbx_core_set_input(i, 0);
	for (int p = 0; p < 2; p++) {
		rbx_set_analog(p, 0, 0);
		rbx_set_analog(p, 1, 0);
		rbx_set_rstick(p, 0, 0);
		rbx_set_gun(p, RBX_GUN_OFF, 0);
		rbx_set_wheel(p, RBX_WHEEL_OFF);
		rbx_set_lever(p, RBX_WHEEL_OFF);
		rbx_video_crosshair(p, 0, 0, 0);
	}
	rbx_set_dual_stick(0);
}
