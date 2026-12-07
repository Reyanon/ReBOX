/*  Atari Digital / Analog Vector Generators (DVG: Asteroids, Lunar Lander; AVG: Battlezone, Red Baron, Tempest, Black
    Widow, Gravitar, Space Duel, Star Wars, Major Havoc), after MAME src/devices/video/avgdvg.cpp (BSD-3-Clause,
    copyright-holders: Brad Oliver, Bernd Wiebelt, Allard van der Bas; the state machine rewrite by Mario Montminy).
    The vector generator is a state machine whose next state comes from a PROM (the set's "dvg:prom" / "avg:prom"):
    every step costs 8 master clocks (12.096 MHz), the steps with bit 3 set read the vector memory and run one of eight
    handlers (latches, stack, beam strobes). GO runs it at once for up to 10000 clocks a slice (MAME's VGSLICE); the
    HALT it reaches is seen by the CPU only that many clocks after the slice began (MAME's halt timer). Its beam
    moves are buffered (with the clip windows) and handed to the vector list at the next GO: the list is cleared first
    when the last run had halted with more than 10 vectors (MAME's go_w), else added to.
    Times are master clocks from any fixed origin (the driver's CPU clock times its divider).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_AVGDVG_H
#define RBX_AVGDVG_H

#include <stdint.h>
#include "../../video/vector.h"

enum { VG_DVG, VG_AVG, VG_AVG_TEMPEST, VG_AVG_BZONE, VG_AVG_STARWARS, VG_AVG_MHAVOC };

#define VG_MAXVECT 10000

typedef struct {
	int32_t x, y;
	uint32_t color;
	int32_t intensity;
	int32_t arg1, arg2;
	uint8_t status;   // 0 a vector, 1 a clip window
	uint8_t pad_[3];
} vg_vec;

typedef struct {
	// ---- state (saved up to state_end) ----
	int64_t resume_at;      // the next slice's time (-1: stopped)
	int64_t halt_at;        // the halt timer (-1: none)
	int64_t last_ev;        // the last timer event's time (a slice or the halt: a scheduler sync point in MAME)
	int32_t xpos, ypos;
	int32_t clipx_min, clipy_min, clipx_max, clipy_max;
	uint16_t pc, dvx, dvy, timer, data, hst, lst, izblank;
	uint16_t stack[4];
	uint16_t xdac_xor, ydac_xor;
	uint8_t sp, dvy12, state_latch, int_latch, scale, bin_scale, intensity, color, enspkl, spkl_shift, map, op, halt,
	        sync_halt, flip_x, flip_y;
	int32_t nvect;
	uint8_t state_end;
	// ---- not saved (the buffered vectors are empty at the frame's end: see avgdvg_state) ----
	vg_vec *vectbuf;
	rbx_vpoint *list;       // the vector list (MAME's vector_device)
	int count;
	// ---- configuration ----
	int type;
	const uint8_t *prom;
	uint8_t (*read)(void *ctx, uint32_t a);   // the CPU's space at membase + offset
	void *ctx;
	uint32_t membase;
	const uint8_t *colorram;                   // (Tempest, Major Havoc)
	const uint8_t *bankrom;                    // (Major Havoc: the paged vector ROM, 4 x 0x2000)
	int32_t xmin, ymin, xcenter, ycenter;      // (visible area)
	int32_t dvg_xoff, dvg_yoff;                // (DVG: beam position to screen)
} avgdvg_t;

// type VG_*; vis the screen's visible area (min_x, max_x, min_y, max_y). 0 = done, -1 = out of memory
int avgdvg_init(avgdvg_t *vg, int type, const uint8_t *prom, uint8_t (*read)(void *ctx, uint32_t a), void *ctx,
                uint32_t membase, int vminx, int vmaxx, int vminy, int vmaxy);
void avgdvg_exit(avgdvg_t *vg);
void avgdvg_reset(avgdvg_t *vg);                 // (MAME device_reset)
void avgdvg_reset_w(avgdvg_t *vg);               // (the board's VG reset write: run to now first)
void avgdvg_run(avgdvg_t *vg, int64_t now);      // the slices due by now
void avgdvg_go(avgdvg_t *vg, int64_t now);       // go_w at now
int avgdvg_done(avgdvg_t *vg, int64_t now);      // done_r at now (the halt seen)
// the next time the generator has work (a slice or the halt timer), -1 = none
static inline int64_t avgdvg_next(const avgdvg_t *vg)
{
	int64_t t = vg->resume_at;
	if (vg->halt_at >= 0 && (t < 0 || vg->halt_at < t))
		t = vg->halt_at;
	return t;
}
// move the time origin back by d (the driver's frame base)
void avgdvg_rebase(avgdvg_t *vg, int64_t d);
int avgdvg_state(avgdvg_t *vg, void *ctx, int load);

#endif
