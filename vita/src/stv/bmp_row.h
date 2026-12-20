/*  ReBOX: one row of a VDP2 bitmap layer converted to the bitmap texture (gvdp2.c bmp_texture). The per-dot
    loop used to test the colour mode, the final-pixel and palette-index cases on every dot and store bytes one by one
    (batmanfr's movie bitmap: 12.6 ms a frame on the prep worker). Here each (colour mode, final, palette index) case
    is its own loop and a dot is one 32-bit store; the texels are the same (tools/tests/bmp_row_test.c checks them
    against the old loop).
    This file is part of ReBOX. GPL-2.0-or-later. */
#ifndef RBX_STV_BMP_ROW_H
#define RBX_STV_BMP_ROW_H

#include <stdint.h>

typedef struct {
	const uint8_t *vram;   // VDP2 VRAM snapshot (512 KB, big-endian words)
	uint32_t a0;           // the row's VRAM byte address
	int w;                 // dots
	int cn;                // colour mode 0-4
	int fin;               // final pixels (prio >= 0)
	int pidx;              // palette addresses instead of colours (cn < 3)
	int prio, tr, scm, scf, ccr, layer;
	uint32_t specialcode;
	uint32_t pal;          // colour offset (+ bitmap palette)
	const uint8_t *palc;   // CPU palette, 4 bytes an entry (r, g, b, a with the colour MSB in a > 127)
} BmpRowArgs;

static inline uint32_t bmp_rd16(const uint8_t *v, uint32_t a)
{
	return __builtin_bswap16(*(const uint16_t *)(v + (a & 0x7FFFE))); // (T1ReadWord)
}

static inline __attribute__((always_inline)) void bmp_row_t(uint32_t *out, const BmpRowArgs *A, const int cn,
	const int fin, const int pidx)
{
	const uint8_t *v = A->vram;
	const uint32_t a0 = A->a0, pal = A->pal;
	const int w = A->w, prio = A->prio, tr = A->tr, scm = A->scm, scf = A->scf, ccr = A->ccr;
	const uint32_t spc = A->specialcode, key = (uint32_t)(prio * 8 + A->layer);
	for (int x = 0; x < w; x++) {
		uint32_t dot, opaque, msb = 0, rgb;
		if (cn <= 2) {
			if (cn == 0) {
				const uint8_t b = v[(a0 + (uint32_t)x / 2) & 0x7FFFF];
				dot = (x & 1) ? (b & 15u) : (uint32_t)(b >> 4);
			} else if (cn == 1)
				dot = v[(a0 + (uint32_t)x) & 0x7FFFF];
			else
				dot = bmp_rd16(v, a0 + (uint32_t)x * 2);
			const uint8_t *pc = A->palc + ((pal + dot) & 2047) * 4;
			rgb = (uint32_t)pc[0] | (uint32_t)pc[1] << 8 | (uint32_t)pc[2] << 16;
			msb = pc[3] > 127;
			opaque = dot != 0;
		} else if (cn == 3) {
			dot = bmp_rd16(v, a0 + (uint32_t)x * 2);
			rgb = ((dot & 31) * 8) | (((dot >> 5) & 31) * 8) << 8 | (((dot >> 10) & 31) * 8) << 16;
			opaque = (dot & 0x8000) != 0;
		} else {
			const uint32_t hi = bmp_rd16(v, a0 + (uint32_t)x * 4), lo = bmp_rd16(v, a0 + (uint32_t)x * 4 + 2);
			dot = lo;
			rgb = (lo & 0xFF) | (lo >> 8) << 8 | (hi & 0xFF) << 16;
			opaque = (hi & 0x8000) != 0;
		}
		if (!fin) {
			out[x] = rgb | (uint32_t)((opaque ? 128 : 0) | (msb ? 64 : 0) | (dot & 15)) << 24;
			continue;
		}
		if (prio == 0 || (!opaque && tr)) {
			out[x] = 0;
			continue;
		}
		if (pidx) {
			const uint32_t pa = (pal + dot) & 2047;
			int fl = 0;
			if (ccr) {
				if (scm == 0)
					fl = 1;
				else if (scm == 1)
					fl = scf ? 1 : 0;
				else if (scm == 2)
					fl = (scf && ((spc >> ((dot & 15) >> 1)) & 1)) ? 1 : 0;
				else
					fl = 2;
			}
			out[x] = (pa & 0xFF) | (((pa >> 8) + (uint32_t)fl * 8) & 0xFF) << 8 | (key & 0xFF) << 24;
			continue;
		}
		int use = 1;
		if ((scm == 1 || scm == 2) && !scf)
			use = 0;
		else if (scm == 2) {
			if (!((spc >> ((dot & 15) >> 1)) & 1))
				use = 0;
		} else if (scm == 3 && !msb)
			use = 0;
		out[x] = rgb | ((key + ((use && ccr) ? 128 : 0)) & 0xFF) << 24;
	}
}

static void bmp_conv_row(uint32_t *out, const BmpRowArgs *A)
{
	const int f = A->fin != 0, p = A->pidx != 0;
#define BMP_CASE(c) \
	case c: \
		if (!f) bmp_row_t(out, A, c, 0, 0); \
		else if (p) bmp_row_t(out, A, c, 1, 1); \
		else bmp_row_t(out, A, c, 1, 0); \
		break;
	switch (A->cn) {
	BMP_CASE(0)
	BMP_CASE(1)
	BMP_CASE(2)
	BMP_CASE(3)
	default:
		if (!f) bmp_row_t(out, A, 4, 0, 0);
		else if (p) bmp_row_t(out, A, 4, 1, 1);
		else bmp_row_t(out, A, 4, 1, 0);
		break;
	}
#undef BMP_CASE
}

#endif
