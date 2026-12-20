/*  Command keys (issue #51): a key that plays a short input sequence, as a fighting game's motions (a dash, a quarter
    circle, a 360). This file is part of ReBOX. GPL-2.0-or-later.

    A command is text in numpad notation, written for a player facing right:
      1-9  a direction (2 down, 6 right, 3 down-right, 5 none), a-f  game buttons 1-6, g  Coin, h  Start (pressed with
           that step)
      *N   after a step: held N ticks (frames, 1/60 s); a step with no keys ("5*N") waits N ticks
      steps are separated by spaces ("2 3 6a": down, down-right, right with button 1)
    The buttons are game buttons, not Vita keys: a command stays right when the keys are mapped again.
*/
#ifndef RBX_COMMAND_H
#define RBX_COMMAND_H

#include <stdint.h>

#define RBX_CMDS_MAX 999    // commands the player makes (Controls > Commands): as many as wanted, a file guard only
#define RBX_CMD_NAME 24
#define RBX_CMD_SEQ 512
#define RBX_CMD_STEPS 128
#define RBX_CMD_HOLD_MAX 255   // ticks a step can be held
#define RBX_CMD_FRAMES_MAX 8   // a step's time: 1..8 frames
#define RBX_CMD_FRAMES_DEF 3

enum { RBX_CMD_UP = 1, RBX_CMD_DOWN = 2, RBX_CMD_LEFT = 4, RBX_CMD_RIGHT = 8 };
// a step's buttons: game buttons 1-6 (bits 0-5), then Coin and Start
#define RBX_CMD_BTNS 8
enum { RBX_CMD_COIN = 1 << 6, RBX_CMD_START = 1 << 7 };

typedef struct {
	int id;   // kept for good: the ports' command keys name a command by it
	char name[RBX_CMD_NAME];
	char seq[RBX_CMD_SEQ];
	int frames;   // each step's time, 1..RBX_CMD_FRAMES_MAX
	char game[16];   // the game family it was made in (shown there only); "" an older one, shown in every game
} rbx_cmd;

typedef struct {
	uint8_t dirs;   // RBX_CMD_UP..RIGHT
	uint8_t btns;   // 1 << (game button - 1), RBX_CMD_COIN, RBX_CMD_START
	uint8_t hold;   // ticks (0: the command's step time, older texts)
} rbx_cmd_step;

// steps of a command's text (at most max); 0 for an empty or unreadable text
int rbx_cmd_parse(const char *seq, rbx_cmd_step *steps, int max);

// steps back to text ("2*3 3*2 6a*4"); returns out
char *rbx_cmd_text(const rbx_cmd_step *steps, int n, char *out, int size);

// a command key running (input.c, each frame): starts on the key's press, plays its steps once. Returns the
// directions and game buttons to press this frame (*dirs, *btns) while it runs, 0 when idle. back: left held (and not
// right) this frame; until the first step with left or right plays, it turns the command around (facing left), so
// left pressed a little after the key still counts
typedef struct {
	rbx_cmd_step steps[RBX_CMD_STEPS];
	int n, step, t, frames, mirror, key, fixed, id;   // (key: the pad key that started it, -1 a touch; id: the command)
} rbx_cmd_run;
// the text written again from its steps: a step without its own ticks given the command's step time (older
// texts), ticks past the most cut to it
void rbx_cmd_fill_hold(rbx_cmd *c);
void rbx_cmd_start(rbx_cmd_run *r, const rbx_cmd *c, int key, int mirror);
int rbx_cmd_tick(rbx_cmd_run *r, int *dirs, int *btns, int back);

#endif
