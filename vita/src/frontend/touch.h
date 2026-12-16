// Front touch screen: on-screen key areas (any number, made in the menu's touch layout editor). Ported from ReSys12
#ifndef RBX_FRONTEND_TOUCH_H
#define RBX_FRONTEND_TOUCH_H

#include <stdint.h>

// keys an area can press: RBX_KEY_* (Cross .. Start), then the d-pad
// RBX_TKEY_MENU (as ReST-V): opens the menu, as SELECT+START (no key goes to the game)
// then a controller's L2 / R2 / L3 / R3 (added after the others: layout files keep their numbers)
enum { RBX_TKEY_UP = 8, RBX_TKEY_DOWN, RBX_TKEY_LEFT, RBX_TKEY_RIGHT, RBX_TKEY_MENU, RBX_TKEY_L2, RBX_TKEY_R2, RBX_TKEY_L3,
	RBX_TKEY_R3, RBX_TKEY_COUNT };
#define RBX_TKEY_NONE RBX_TKEY_COUNT // (no key)
// a touch button can also press two keys together (its own, apart from Controls > Combo keys):
// key = RBX_TKEY_COMBO + bit mask (1 << RBX_KEY_*) of its keys, two or more (as in ReST-V); masks with keys past R3
// (Select, Start, the sticks' and the d-pad's directions): RBX_TKEY_COMBOX | mask
#define RBX_TKEY_COMBO 256
#define RBX_TKEY_COMBOX (1 << 28)
#define RBX_TKEY_IS_COMBO(k) (((k) >= RBX_TKEY_COMBO && (k) < RBX_TKEY_CMD) || ((k) & RBX_TKEY_COMBOX))
#define RBX_TKEY_COMBO_MASK(k) (((k) & RBX_TKEY_COMBOX) ? (k) & ~RBX_TKEY_COMBOX : (k) - RBX_TKEY_COMBO)
#define RBX_TKEY_OF_COMBO(m) ((m) < RBX_TKEY_CMD - RBX_TKEY_COMBO ? RBX_TKEY_COMBO + (m) : RBX_TKEY_COMBOX | (m))
// or play a command (Controls > Commands, issue #51): key = RBX_TKEY_CMD + the command's id
#define RBX_TKEY_CMD 8192
#define RBX_TKEY_CMD_MAX 32767
#define RBX_TKEY_IS_CMD(k) ((k) >= RBX_TKEY_CMD && (k) <= RBX_TKEY_CMD_MAX)

typedef struct { int16_t x, y, w, h; int32_t key; } ReiTouchArea; // screen pixels (960x544)
#define RBX_TOUCH_W 960
#define RBX_TOUCH_H 544

void rbx_touch_init(void);                 // start sampling, read the layouts (ux0:data/rebox/touch.cfg, rear.cfg)
// Two layouts: the touch screen's buttons, and the rear touch pad's areas (rear.cfg; in screen pixels as seen from the
// front, the pad stretched over the screen; without a file its four quarters press L2, R2, L3, R3: issue #47). The calls
// below (count .. save) work on the one being edited: the screen's, or the rear's while the layout editor shows it
void rbx_touch_edit_layout(int rear);
int rbx_touch_editing_rear(void);
int rbx_touch_count(void);
ReiTouchArea *rbx_touch_area(int i);
int rbx_touch_add(int x, int y, int w, int h, int key); // index of the new area (-1: no memory)
void rbx_touch_remove(int i);
void rbx_touch_clear(void);
void rbx_touch_save(void);                 // to the layout file in use
// the layout files in use: the game's (per-game settings on; game_path, its rear file <set>_rear.cfg) or the global ones
// (NULL). keep: the layouts now are saved to them (per-game settings made); else they are read (a game without its own
// yet: the global layouts)
void rbx_touch_select(const char *game_path, int keep);
int rbx_touch_on_area(int x, int y);       // a touch point on a button
int rbx_touch_gen(void);                   // changes whenever the layout changes
void rbx_touch_changed(void);              // an area was edited in place
uint32_t rbx_touch_key_code(int key);      // RBX_TKEY / RBX_KEY -> SCE_CTRL_* bits
const char *rbx_touch_key_name(int key);

// the touches now (screen pixels, up to 6); returns the count
int rbx_touch_read(int *x, int *y);
// SCE_CTRL_* bits of the areas touched now
uint32_t rbx_touch_buttons(void);
// the rear pad's touches now (screen pixels as seen from the front, up to 4); returns the count
int rbx_touch_rear_read(int *x, int *y);
// SCE_CTRL_* bits of the rear areas touched now (g_settings.rear.on); a Menu area opens the menu through
// rbx_touch_menu_take
uint32_t rbx_touch_rear_buttons(void);
// the same bits now, without the wait after a pause and without Menu (the menus' key capture)
uint32_t rbx_touch_rear_peek(void);
// the command ids (RBX_TKEY_CMD areas) touched in the last rbx_touch_buttons (with front) and rbx_touch_rear_buttons
int rbx_touch_cmds(int *ids, int max, int front);
// 1 once when a menu touch button was touched (in rbx_touch_buttons since the last call)
int rbx_touch_menu_take(void);
// the areas touched in the last rbx_touch_buttons (bit i = area i, the first 64); 0 while the buttons wait for a release
uint64_t rbx_touch_pressed(void);

#endif
