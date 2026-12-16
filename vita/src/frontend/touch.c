// Touch screen buttons and rear touch pad areas, and the touch points. See touch.h.
#include "frontend/touch.h"

#include <psp2/ctrl.h>
#include <psp2/touch.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "frontend/lang.h"
#include "frontend/settings.h"
#include "frontend/testpad.h"
#include "platform/log.h"
#include "platform/timer.h"

#define TOUCH_PATH RBX_DATA_DIR "touch.cfg"
#define REAR_PATH RBX_DATA_DIR "rear.cfg"

// the two layouts: the touch screen's buttons (0) and the rear pad's areas (1, in screen pixels as seen from the front)
typedef struct {
	ReiTouchArea *a;
	int n, cap;
	char path[96]; // the layout file in use: the global one, or the game's (per-game settings)
} Layout;
static Layout s_lay[2] = { { NULL, 0, 0, TOUCH_PATH }, { NULL, 0, 0, REAR_PATH } };
static int s_ed, s_gen; // the layout the editing calls work on; changes whenever a layout changes

static int lay_add(Layout *l, int x, int y, int w, int h, int key)
{
	if (l->n == l->cap) {
		const int cap = l->cap ? l->cap * 2 : 16;
		ReiTouchArea *a = (ReiTouchArea *)realloc(l->a, (size_t)cap * sizeof(*a));
		if (!a)
			return -1;
		l->a = a;
		l->cap = cap;
	}
	ReiTouchArea *a = &l->a[l->n];
	a->x = (int16_t)x;
	a->y = (int16_t)y;
	a->w = (int16_t)w;
	a->h = (int16_t)h;
	a->key = (key >= 0 && key < RBX_TKEY_COUNT) || (RBX_TKEY_IS_COMBO(key) && RBX_TKEY_COMBO_MASK(key) > 0 &&
		RBX_TKEY_COMBO_MASK(key) < (1 << RBX_KEY_ALL)) || (key > RBX_TKEY_CMD && key <= RBX_TKEY_CMD_MAX) ? key : RBX_KEY_CROSS;
	s_gen++;
	return l->n++;
}

// read a layout file over the areas now (0 if it is not there)
static int lay_read(Layout *l, const char *path)
{
	FILE *f = fopen(path, "r");
	if (!f)
		return 0;
	l->n = 0;
	s_gen++;
	int x, y, w, h, k;
	while (fscanf(f, "%d %d %d %d %d", &x, &y, &w, &h, &k) == 5)
		lay_add(l, x, y, w, h, k);
	fclose(f);
	return 1;
}

static void lay_save(const Layout *l)
{
	FILE *f = fopen(l->path, "w");
	if (!f) {
		RBX_LOG("touch: save failed %s", l->path);
		return;
	}
	for (int i = 0; i < l->n; i++)
		fprintf(f, "%d %d %d %d %d\n", l->a[i].x, l->a[i].y, l->a[i].w, l->a[i].h, l->a[i].key);
	fclose(f);
}

// the rear layout without a file: its four quarters, L2 R2 / L3 R3 (grips with rear buttons, issue #47)
static void rear_default(void)
{
	Layout *l = &s_lay[1];
	l->n = 0;
	lay_add(l, 0, 0, RBX_TOUCH_W / 2, RBX_TOUCH_H / 2, RBX_TKEY_L2);
	lay_add(l, RBX_TOUCH_W / 2, 0, RBX_TOUCH_W / 2, RBX_TOUCH_H / 2, RBX_TKEY_R2);
	lay_add(l, 0, RBX_TOUCH_H / 2, RBX_TOUCH_W / 2, RBX_TOUCH_H / 2, RBX_TKEY_L3);
	lay_add(l, RBX_TOUCH_W / 2, RBX_TOUCH_H / 2, RBX_TOUCH_W / 2, RBX_TOUCH_H / 2, RBX_TKEY_R3);
}

// the rear pad's active area (its reported range; mapped onto the screen's pixels)
static int s_rx0, s_ry0, s_rx1 = 1919, s_ry1 = 889;

void rbx_touch_init(void)
{
	sceTouchSetSamplingState(SCE_TOUCH_PORT_FRONT, SCE_TOUCH_SAMPLING_STATE_START);
	sceTouchSetSamplingState(SCE_TOUCH_PORT_BACK, SCE_TOUCH_SAMPLING_STATE_START);
	SceTouchPanelInfo pi;
	if (sceTouchGetPanelInfo(SCE_TOUCH_PORT_BACK, &pi) >= 0 && pi.maxAaX > pi.minAaX && pi.maxAaY > pi.minAaY) {
		s_rx0 = pi.minAaX;
		s_ry0 = pi.minAaY;
		s_rx1 = pi.maxAaX;
		s_ry1 = pi.maxAaY;
	}
	RBX_LOG("touch: rear pad %d,%d - %d,%d", s_rx0, s_ry0, s_rx1, s_ry1);
	if (lay_read(&s_lay[0], TOUCH_PATH))
		RBX_LOG("touch: %d key areas", s_lay[0].n);
	if (!lay_read(&s_lay[1], REAR_PATH))
		rear_default();
}

void rbx_touch_select(const char *game_path, int keep)
{
	// (the game's rear file: its touch file's name with _rear.cfg for _touch.cfg)
	char rp[96];
	snprintf(rp, sizeof(rp), "%s", game_path ? game_path : REAR_PATH);
	char *u = game_path ? strstr(rp, "_touch.cfg") : NULL;
	if (u)
		snprintf(u, sizeof(rp) - (size_t)(u - rp), "_rear.cfg");
	snprintf(s_lay[0].path, sizeof(s_lay[0].path), "%s", game_path ? game_path : TOUCH_PATH);
	snprintf(s_lay[1].path, sizeof(s_lay[1].path), "%s", rp);
	if (keep) { // the layouts now go on in those files
		lay_save(&s_lay[0]);
		lay_save(&s_lay[1]);
		return;
	}
	s_lay[0].n = 0;
	s_gen++;
	// a game without its own layout yet starts from the global one
	if (!lay_read(&s_lay[0], s_lay[0].path) && game_path)
		lay_read(&s_lay[0], TOUCH_PATH);
	if (!lay_read(&s_lay[1], s_lay[1].path) && !(game_path && lay_read(&s_lay[1], REAR_PATH)))
		rear_default();
	RBX_LOG("touch: %d key areas, %d rear (%s)", s_lay[0].n, s_lay[1].n, s_lay[0].path);
}

void rbx_touch_edit_layout(int rear) { s_ed = rear ? 1 : 0; s_gen++; }
int rbx_touch_editing_rear(void) { return s_ed; }
int rbx_touch_count(void) { return s_lay[s_ed].n; }
ReiTouchArea *rbx_touch_area(int i) { return i >= 0 && i < s_lay[s_ed].n ? &s_lay[s_ed].a[i] : NULL; }
int rbx_touch_gen(void) { return s_gen; }
void rbx_touch_changed(void) { s_gen++; }
int rbx_touch_add(int x, int y, int w, int h, int key) { return lay_add(&s_lay[s_ed], x, y, w, h, key); }

void rbx_touch_remove(int i)
{
	Layout *l = &s_lay[s_ed];
	if (i < 0 || i >= l->n)
		return;
	memmove(&l->a[i], &l->a[i + 1], (size_t)(l->n - i - 1) * sizeof(*l->a));
	l->n--;
	s_gen++;
}

void rbx_touch_clear(void)
{
	s_lay[s_ed].n = 0;
	s_gen++;
}

void rbx_touch_save(void) { lay_save(&s_lay[s_ed]); }

static int s_menu_hit, s_menu_held; // a menu touch button (RBX_TKEY_MENU): touched since the last take, still held
static uint64_t s_pressed;           // (the overlay shows these pressed)
#define TCMDS 8
static int s_cmd_ids[2][TCMDS], s_cmd_n[2];   // command areas touched now: the screen's, the rear's (rbx_touch_cmds)
static void cmd_touched(int side, int key)
{
	if (!RBX_TKEY_IS_CMD(key) || s_cmd_n[side] >= TCMDS)
		return;
	for (int i = 0; i < s_cmd_n[side]; i++)
		if (s_cmd_ids[side][i] == key - RBX_TKEY_CMD)
			return;
	s_cmd_ids[side][s_cmd_n[side]++] = key - RBX_TKEY_CMD;
}
int rbx_touch_cmds(int *ids, int max, int front)
{
	int n = 0;
	for (int side = front ? 0 : 1; side < 2; side++)
		for (int i = 0; i < s_cmd_n[side] && n < max; i++)
			ids[n++] = s_cmd_ids[side][i];
	return n;
}

uint32_t rbx_touch_key_code(int key)
{
	static const uint32_t dirs[4] = { SCE_CTRL_UP, SCE_CTRL_DOWN, SCE_CTRL_LEFT, SCE_CTRL_RIGHT };
	if (key == RBX_TKEY_MENU || key == RBX_TKEY_NONE || RBX_TKEY_IS_CMD(key))
		return 0; // (rbx_touch_menu_take; none; a command: rbx_touch_cmds)
	if (key >= RBX_TKEY_L2 && key <= RBX_TKEY_R3)
		return rbx_key_mask(RBX_KEY_L2 + (key - RBX_TKEY_L2));
	if (key >= RBX_TKEY_UP && key < RBX_TKEY_COUNT)
		return dirs[key - RBX_TKEY_UP];
	if (RBX_TKEY_IS_COMBO(key)) {
		uint32_t b = 0;
		for (int k = 0; k < RBX_KEY_ALL; k++)
			if (RBX_TKEY_COMBO_MASK(key) & (1 << k))
				b |= rbx_key_mask(k);
		return b;
	}
	return rbx_key_mask(key);
}

const char *rbx_touch_key_name(int key)
{
	static const char *const dirs[4] = { "Up", "Down", "Left", "Right" };
	if (key == RBX_TKEY_MENU)
		return "Menu";
	if (key == RBX_TKEY_NONE)
		return "None";
	if (RBX_TKEY_IS_CMD(key)) {   // (the command's name, or "Command <id>")
		static char cn[RBX_CMD_NAME + 16];
		const rbx_cmd *c = rbx_cmd_by_id(key - RBX_TKEY_CMD);
		if (c && c->name[0])
			snprintf(cn, sizeof(cn), RBX_NO_TR "%s", c->name);
		else
			snprintf(cn, sizeof(cn), T("Macro %d"), key - RBX_TKEY_CMD);
		return cn;
	}
	if (key >= RBX_TKEY_L2 && key <= RBX_TKEY_R3)
		return rbx_key_name(RBX_KEY_L2 + (key - RBX_TKEY_L2));
	if (key >= RBX_TKEY_UP && key < RBX_TKEY_COUNT)
		return dirs[key - RBX_TKEY_UP];
	if (RBX_TKEY_IS_COMBO(key)) {
		static char nm[96];
		nm[0] = 0;
		for (int k = 0; k < RBX_KEY_ALL; k++)
			if (RBX_TKEY_COMBO_MASK(key) & (1 << k))
				snprintf(nm + strlen(nm), sizeof(nm) - strlen(nm), "%s%s", nm[0] ? "+" : "", rbx_key_name(k));
		return nm;
	}
	return rbx_key_name(key);
}

int rbx_touch_read(int *x, int *y)
{
	SceTouchData t;
	int n = 0;
	if (rbx_testpad_touch(&x[0], &y[0])) // (log builds: the test input script)
		return 1;
	if (sceTouchPeek(SCE_TOUCH_PORT_FRONT, &t, 1) < 1)
		return 0;
	for (unsigned i = 0; i < t.reportNum && n < 6; i++, n++) { // panel 1920x1088 -> screen 960x544
		x[n] = t.report[i].x / 2;
		y[n] = t.report[i].y / 2;
	}
	return n;
}

int rbx_touch_on_area(int x, int y)
{
	const Layout *l = &s_lay[0];
	for (int i = 0; i < l->n; i++) {
		const ReiTouchArea *a = &l->a[i];
		if (x >= a->x && x < a->x + a->w && y >= a->y && y < a->y + a->h)
			return 1;
	}
	return 0;
}

uint32_t rbx_touch_buttons(void)
{
	const Layout *l = &s_lay[0];
	if (!l->n)
		return 0;
	int x[6], y[6];
	const int n = rbx_touch_read(x, y);
	// (as ReST-V: a coin went in by itself when a game started, the finger that tapped Play still down.) After a pause in
	// these calls (a game start, a closed menu, loading: over 100 ms) the touch buttons wait until no finger is down
	static uint64_t last;
	static int hold;
	const uint64_t now = rbx_time_us();
	if (now - last > 100000)
		hold = 1;
	last = now;
	s_cmd_n[0] = 0;
	if (hold) {
		if (n == 0)
			hold = 0;
		s_menu_held = n > 0; // (the finger that was down before the pause is not a new touch)
		s_pressed = 0;
		return 0;
	}
	uint32_t b = 0;
	int menu = 0;
	uint64_t pm = 0;
	for (int k = 0; k < n; k++)
		for (int i = 0; i < l->n; i++) {
			const ReiTouchArea *a = &l->a[i];
			if (x[k] >= a->x && x[k] < a->x + a->w && y[k] >= a->y && y[k] < a->y + a->h) {
				b |= rbx_touch_key_code(a->key);
				menu |= a->key == RBX_TKEY_MENU;
				cmd_touched(0, a->key);
				if (i < 64)
					pm |= 1ull << i;
			}
		}
	s_pressed = pm;
	if (menu && !s_menu_held)
		s_menu_hit = 1; // (once a touch: the menu opens on the touch, not again while the finger stays)
	s_menu_held = menu;
	return b;
}

uint64_t rbx_touch_pressed(void) { return s_pressed; }

int rbx_touch_rear_read(int *x, int *y)
{
	if (rbx_testpad_rear(&x[0], &y[0])) // (log builds: the test input script, in screen pixels)
		return 1;
	SceTouchData t;
	if (sceTouchPeek(SCE_TOUCH_PORT_BACK, &t, 1) < 1)
		return 0;
	int n = 0;
	const int w = s_rx1 - s_rx0 > 0 ? s_rx1 - s_rx0 : 1, h = s_ry1 - s_ry0 > 0 ? s_ry1 - s_ry0 : 1;
	for (unsigned i = 0; i < t.reportNum && n < 4; i++, n++) {
		const int px = (t.report[i].x - s_rx0) * RBX_TOUCH_W / w, py = (t.report[i].y - s_ry0) * RBX_TOUCH_H / h;
		x[n] = px < 0 ? 0 : px >= RBX_TOUCH_W ? RBX_TOUCH_W - 1 : px;
		y[n] = py < 0 ? 0 : py >= RBX_TOUCH_H ? RBX_TOUCH_H - 1 : py;
	}
	return n;
}

// the rear areas touched now: their keys' bits; *menu: a Menu area is touched; n: the touches
static uint32_t rear_bits(int *menu, int *n)
{
	int x[4], y[4];
	*n = rbx_touch_rear_read(x, y);
	*menu = 0;
	s_cmd_n[1] = 0;
	uint32_t b = 0;
	const Layout *l = &s_lay[1];
	for (int k = 0; k < *n; k++)
		for (int i = 0; i < l->n; i++) {
			const ReiTouchArea *a = &l->a[i];
			if (x[k] >= a->x && x[k] < a->x + a->w && y[k] >= a->y && y[k] < a->y + a->h) {
				b |= rbx_touch_key_code(a->key);
				*menu |= a->key == RBX_TKEY_MENU;
				cmd_touched(1, a->key);
			}
		}
	return b;
}

uint32_t rbx_touch_rear_peek(void)
{
	int menu, n;
	return g_settings.rear.on ? rear_bits(&menu, &n) : 0;
}

uint32_t rbx_touch_rear_buttons(void)
{
	static uint64_t last;
	static int hold, menu_held;
	if (!g_settings.rear.on) {
		s_cmd_n[1] = 0;
		return 0;
	}
	int menu, n;
	const uint32_t b = rear_bits(&menu, &n);
	// (as the touch buttons: after a pause in these calls, a game start or a closed menu, wait until no finger is down)
	const uint64_t now = rbx_time_us();
	if (now - last > 100000)
		hold = 1;
	last = now;
	if (hold) {
		if (n == 0)
			hold = 0;
		menu_held = n > 0;
		s_cmd_n[1] = 0;
		return 0;
	}
	if (menu && !menu_held)
		s_menu_hit = 1;
	menu_held = menu;
	return b;
}

int rbx_touch_menu_take(void)
{
	const int h = s_menu_hit;
	s_menu_hit = 0;
	return h;
}
