/*  Command keys (issue #51): parse and play a command (command.h). This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "frontend/command.h"

#include <stdio.h>
#include <string.h>

static const uint8_t s_numpad[10] = {   // numpad digit -> directions (0 unused)
	0,
	RBX_CMD_DOWN | RBX_CMD_LEFT, RBX_CMD_DOWN, RBX_CMD_DOWN | RBX_CMD_RIGHT,
	RBX_CMD_LEFT, 0, RBX_CMD_RIGHT,
	RBX_CMD_UP | RBX_CMD_LEFT, RBX_CMD_UP, RBX_CMD_UP | RBX_CMD_RIGHT,
};

int rbx_cmd_parse(const char *s, rbx_cmd_step *steps, int max)
{
	int n = 0;
	if (!s)
		return 0;
	while (*s && n < max) {
		while (*s == ' ' || *s == ',' || *s == '+')
			s++;
		if (!*s)
			break;
		rbx_cmd_step st = { 0, 0, 0 };
		int any = 0;
		while (*s && *s != ' ' && *s != ',') {
			const char ch = *s++;
			if (ch >= '1' && ch <= '9') {
				st.dirs = s_numpad[ch - '0'];
				any = 1;
			} else if (ch >= 'a' && ch < 'a' + RBX_CMD_BTNS) {
				st.btns |= (uint8_t)(1 << (ch - 'a'));
				any = 1;
			} else if (ch >= 'A' && ch < 'A' + RBX_CMD_BTNS) {
				st.btns |= (uint8_t)(1 << (ch - 'A'));
				any = 1;
			} else if (ch == '*') {
				int v = 0;
				while (*s >= '0' && *s <= '9')
					v = v * 10 + (*s++ - '0');
				st.hold = (uint8_t)(v < 1 ? 1 : v > RBX_CMD_HOLD_MAX ? RBX_CMD_HOLD_MAX : v);
			} else if (ch != '+')
				return 0;   // (anything else: not a command)
		}
		if (any)
			steps[n++] = st;
	}
	return n;
}

char *rbx_cmd_text(const rbx_cmd_step *st, int n, char *out, int size)
{
	int o = 0;
	out[0] = 0;
	for (int i = 0; i < n && o < size - 12; i++) {
		if (i)
			out[o++] = ' ';
		int dg = 0;
		for (int d = 1; d <= 9; d++)
			if (d != 5 && s_numpad[d] == st[i].dirs)
				dg = d;
		if (dg || !st[i].btns)
			out[o++] = (char)('0' + (dg ? dg : 5));
		for (int k = 0; k < RBX_CMD_BTNS; k++)
			if (st[i].btns & (1 << k))
				out[o++] = (char)('a' + k);
		if (st[i].hold)
			o += snprintf(out + o, (size_t)(size - o), "*%d", st[i].hold);
	}
	out[o] = 0;
	return out;
}

void rbx_cmd_fill_hold(rbx_cmd *c)
{
	rbx_cmd_step st[RBX_CMD_STEPS];
	char t[RBX_CMD_SEQ * 2];
	const int n = rbx_cmd_parse(c->seq, st, RBX_CMD_STEPS);
	const int fr = c->frames < 1 ? RBX_CMD_FRAMES_DEF : c->frames > RBX_CMD_FRAMES_MAX ? RBX_CMD_FRAMES_MAX : c->frames;
	if (n <= 0)
		return;   // (empty or not a command: left as it is)
	for (int i = 0; i < n; i++)
		if (!st[i].hold)
			st[i].hold = (uint8_t)fr;
	rbx_cmd_text(st, n, t, sizeof(t));
	if (strlen(t) < sizeof(c->seq))
		memcpy(c->seq, t, strlen(t) + 1);
}

void rbx_cmd_start(rbx_cmd_run *r, const rbx_cmd *c, int key, int mirror)
{
	rbx_cmd_step in[RBX_CMD_STEPS];
	const int m = rbx_cmd_parse(c->seq, in, RBX_CMD_STEPS);
	r->n = 0;
	for (int i = 0; i < m && r->n < RBX_CMD_STEPS; i++)   // (as written: a release between two presses is a wait step)
		r->steps[r->n++] = in[i];
	r->step = r->t = 0;
	r->frames = c->frames < 1 ? RBX_CMD_FRAMES_DEF : c->frames > RBX_CMD_FRAMES_MAX ? RBX_CMD_FRAMES_MAX : c->frames;
	r->mirror = mirror;
	r->fixed = 0;
	r->key = key;
	r->id = c->id;
}

int rbx_cmd_tick(rbx_cmd_run *r, int *dirs, int *btns, int back)
{
	if (r->step >= r->n)
		return 0;
	const rbx_cmd_step *s = &r->steps[r->step];
	int d = s->dirs;
	if (!r->fixed) {   // (the facing stays open until left or right is first played)
		if (back)
			r->mirror = 1;
		if (d & (RBX_CMD_LEFT | RBX_CMD_RIGHT))
			r->fixed = 1;
	}
	if (r->mirror)   // (facing left: right and left swapped)
		d = (d & (RBX_CMD_UP | RBX_CMD_DOWN)) | ((d & RBX_CMD_LEFT) ? RBX_CMD_RIGHT : 0) | ((d & RBX_CMD_RIGHT) ? RBX_CMD_LEFT : 0);
	*dirs = d;
	*btns = s->btns;
	if (++r->t >= (s->hold ? s->hold : r->frames)) {
		r->t = 0;
		r->step++;
	}
	return 1;
}
