/*  Sega Model 2 video. Ported from MAME src/mame/sega/model2_v.cpp, model2rd.ipp and segaic24.cpp, the polygon filling
    rules after src/devices/video/poly.h (BSD-3-Clause, copyright-holders: R. Belmont, Olivier Galibert, ElSemi, Angelo
    Salese, Matthew Daniels, Aaron Giles). The geometry engine calls the rasterizer's polygon input directly instead of
    pushing words through MAME's input port; coordinates lose their low 8 bits there as on the port.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "model2_v.h"
#include "model2_gpu.h"
#include "../../rbx.h"

#include <float.h>
#include <math.h>
#include <stdlib.h>
#ifdef __ARM_NEON
#include <arm_neon.h>
#endif
#include <string.h>

#define MAX_POLYS 16384
#define MAX_VERTS (MAX_POLYS * 5)
#define STRIDE 512

m2v_ram *m2v;
uint32_t *m2v_out;

typedef m2v_vert vert;
typedef struct { float nx, ny, nz; } plane;   // (through the origin)

typedef m2v_poly poly;

// what the lists set, in the parts that change together
typedef struct { float matrix[12], focus[2], light[3], lod; int32_t z_adjust; } xform;
typedef struct { float coef[32]; struct { float diffuse, ambient, specular_scale; uint32_t specular_control; } tp[32]; } material;
typedef struct { int16_t viewport[4], center[4][2]; plane clip[4][4]; int no; } window;

static struct geo_t {
	// geometry engine
	uint32_t mode;            // bit 0: specular, bit 1: normals calculated
	xform x;
	material t;
	uint32_t ram0[0x8000], ram1[0x8000];
	// rasterizer input
	window w;
	uint32_t master_z_clip;
	uint16_t texture_ram[0x10000];
	uint8_t log_ram[0x8000];
} *G;

static poly *s_poly;
static vert *s_vert;
static uint32_t s_npoly;
static uint32_t *s_order, *s_order2, *s_key;
// the drawing side (the render thread and its helpers): a copy of what the board wrote, taken by m2v_capture
static struct {
	uint16_t tileram[0x8000], charram[0x40000], palram[0x2000], colorxlat[0x6000], fb[0x40000];
	uint8_t lumaram[0x8000];
	uint8_t tex[2][0x200000];   // the sheets as 2048 x 1024 texels, a byte each (the texel << 4)
	int32_t crtc_x, crtc_y, test_mode, frame;
} *D;
static poly *d_poly;
static vert *d_vert;
static uint32_t d_npoly;
static uint32_t d_list_no;      // another number for each list
static int d_drawn;             // the list has been drawn into s_dest
static int d_sorted;            // s_order is its
static int d_new;               // ... is to be drawn by this frame's bands
static int s_fresh;             // a list parsed since the last capture
static struct { float lo, hi; } *d_yr;   // each polygon's lines
uint8_t m2v_tex_dirty[2][M2V_TEX_BLOCKS];
uint8_t m2v_char_dirty[M2V_CHAR_BLOCKS];
static uint8_t d_char[M2V_CHAR_BLOCKS];   // copied since the tilemaps were last drawn for the GPU
uint8_t m2v_dirty;              // M2V_D_*: written since the last capture
static uint8_t d_dirty;         // ... since the last picture drawn
static m2v_gpu_fn s_gpu;
static uint16_t *s_under, *s_over;   // the tilemaps for the GPU
static uint8_t d_gpu_tex[2][M2V_TEX_BLOCKS];
static uint32_t *s_dest;        // the 3D picture (0: nothing drawn)
static float s_polygon_z;

// the lists' objects, worked on by the drawing side and its helper: each with the state it was sent with
typedef struct {
	uint32_t tpa, tha;
	const uint32_t *in, *end;
	uint32_t count;
	uint16_t x, t, w;               // its state's places
	uint8_t center_sel, mode;       // mode 4: direct data
	uint8_t slot, zset;             // whose lists it is in; its last polygon's depth is known
	uint32_t first, n, unset;       // its polygons there; the first ones with the depth of the polygon before the object
	float z;
} job;
#define MAX_JOBS 1024
#define MAX_MATS 64
static struct {
	job j[MAX_JOBS];
	xform x[MAX_JOBS];
	material t[MAX_MATS];
	window w[MAX_MATS];
	int nj, nx, nt, nw, dx, dt, dw;   // d*: changed since the last object
} *Q;
// one side's work
typedef struct {
	const xform *x;
	const material *t;
	const window *w;
	poly *p;
	uint32_t np, nv, vbase;
	float z;
	int zset;
	uint32_t unset;
} side;
static side s_side[2];
static poly *s_tmp;             // [2][MAX_POLYS]
static uint8_t s_gamma[256];
static const uint16_t *s_tex_rom;
static const uint32_t *s_poly_rom;
static uint32_t s_tex_mask, s_poly_mask;

static inline float u2f(uint32_t v) { float f; memcpy(&f, &v, 4); return f; }
static inline uint32_t f2u(float f) { uint32_t v; memcpy(&v, &f, 4); return v; }
static inline float trunc8(float f) { return u2f(f2u(f) & 0xffffff00u); }   // (the port's 24 bits)

// ---- two threads ----
// fn(ctx, i, slot) for i in [0, n): here and on the board's second worker, whoever is free next; the worker is not waited
// for when it is late. slot: 0 or 1, one thread each
static struct {
	void (*fn)(void *ctx, int i, int slot);
	void *ctx;
	int n, next, open, in;
	uint32_t helped;
} s_par;

static void par_help(void)
{
	__atomic_add_fetch(&s_par.in, 1, __ATOMIC_SEQ_CST);
	if (__atomic_load_n(&s_par.open, __ATOMIC_SEQ_CST))
		for (int i; (i = __atomic_fetch_add(&s_par.next, 1, __ATOMIC_ACQ_REL)) < s_par.n; s_par.helped++)
			s_par.fn(s_par.ctx, i, 1);
	__atomic_sub_fetch(&s_par.in, 1, __ATOMIC_SEQ_CST);
}

static void m2v_parallel(void (*fn)(void *ctx, int i, int slot), void *ctx, int n)
{
	s_par.fn = fn;
	s_par.ctx = ctx;
	s_par.n = n;
	s_par.next = 0;
	__atomic_store_n(&s_par.open, 1, __ATOMIC_SEQ_CST);
	if (n > 1)
		rbx_aux2_kick();
	for (int i; (i = __atomic_fetch_add(&s_par.next, 1, __ATOMIC_ACQ_REL)) < n;)
		fn(ctx, i, 0);
	__atomic_store_n(&s_par.open, 0, __ATOMIC_SEQ_CST);
	while (__atomic_load_n(&s_par.in, __ATOMIC_SEQ_CST))
		;   // (it finishes what it has taken)
}

// ---- rasterizer input ----
// 1.8.23 float to 4.12 float
static uint16_t float_to_zval(float v, int32_t z_adjust)
{
	const int32_t fpint = (int32_t)f2u(v);
	int32_t exponent = ((fpint >> 23) & 0xff) - ((z_adjust >> 23) & 0xff);
	uint32_t mantissa = (uint32_t)fpint & 0x7fffff;
	mantissa += 0x400;
	if (mantissa > 0x7fffff) {
		exponent++;
		mantissa = (mantissa & 0x7fffff) >> 1;
	}
	mantissa >>= 11;
	if (fpint < 0 || exponent < -12)
		return 0;
	if (exponent < 0)
		return (uint16_t)((mantissa | 0x1000) >> -exponent);
	if (exponent < 15)
		return (uint16_t)((uint32_t)(exponent + 1) << 12 | mantissa);
	return 0xffff;
}

static inline float dot(const vert *v, const plane *p) { return v->x * p->nx + v->y * p->ny + v->z * p->nz; }

static int clip_polygon(const vert *v, int n, vert *out, const plane *p)
{
	int cnt = 0;
	float curdot = dot(&v[0], p);
	int curin = curdot >= 0.0f;
	for (int i = 0; i < n; i++) {
		const vert *c = &v[i], *x = &v[i + 1 == n ? 0 : i + 1];
		if (curin)
			out[cnt++] = *c;
		const float nextdot = dot(x, p);
		const int nextin = nextdot >= 0.0f;
		if (curin != nextin && !isnan(curdot) && !isnan(nextdot)) {
			const float s = (0.0f - curdot) / (nextdot - curdot);
			vert *o = &out[cnt++];
			o->x = c->x + (x->x - c->x) * s;
			o->y = c->y + (x->y - c->y) * s;
			o->z = c->z + (x->z - c->z) * s;
			o->u = c->u + (x->u - c->u) * s;
			o->v = c->v + (x->v - c->v) * s;
		}
		curdot = nextdot;
		curin = nextin;
	}
	return cnt;
}

// an object being sent: the last link's two points, the texture point and header addresses
typedef struct {
	vert p0, p1;              // P0(n-1), P1(n-1)
	uint32_t tpa, tha;
	int center_sel;
} object;

static inline uint16_t tex_word(uint32_t a, uint32_t i)
{
	return a & 0x800000 ? G->texture_ram[((a & 0xffff) + i) & 0xffff] : s_tex_rom[((a & s_tex_mask) + i) & s_tex_mask];
}

// a linked polygon: P0(n), P1(n) (q1 unused for a triangle), the luma word (bit 23: rear face) and the distance word
static void process_polygon(side *g, object *o, uint32_t attr, const vert *q0, const vert *q1, uint32_t luma, uint32_t dist)
{
	const int nv = attr & 1 ? 4 : 3;
	vert v[4];
	v[0] = o->p1;
	v[1] = o->p0;
	v[2] = *q0;
	v[3] = nv == 4 ? *q1 : *q0;
	float min_z = v[0].z, max_z = v[0].z;
	for (int i = 1; i < nv; i++) {
		if (v[i].z < min_z) min_z = v[i].z;
		if (v[i].z > max_z) max_z = v[i].z;
	}
	const uint32_t tpa = o->tpa, tha = o->tha;
	o->tpa += (uint32_t)nv * 2;
	int tho = (attr >> 12) & 0x1f;
	if (tho & 0x10)
		tho |= -16;
	o->tha += (uint32_t)(tho * 4);

	float z = 1e10f;
	switch ((attr >> 10) & 3) {
	case 0: z = g->z; break;
	case 1: z = min_z; g->zset = 1; break;
	case 2: z = max_z; g->zset = 1; break;
	default: g->zset = 1; break;
	}
	g->z = z;

	int cull = 0;
	if (!(attr & 0x20000) && (luma & 0x00800000))   // not double sided, the rear face
		cull = 1;
	else if (!(attr & 0x300))
		cull = 1;
	else if (G->master_z_clip != 0xff) {
		// ((int)(1.0 / min_z) > the clip value; out of an int's range: x86's INT_MIN, not clipped)
		if (min_z > 1.0f / 2147483648.0f && (double)min_z * (double)(G->master_z_clip + 1) <= 1.0)
			cull = 1;
	}
	if (max_z < 0)
		cull = 1;

	if (!cull) {
		vert a[10], b[10];
		const plane *pl = g->w->clip[o->center_sel];
		int n = nv, k = 0;
		for (; k < 4; k++) {     // the planes all the corners are inside of change nothing
			int in = 0;
			for (int i = 0; i < nv; i++)
				in += dot(&v[i], &pl[k]) >= 0.0f;
			if (in == nv)
				continue;
			if (!in && !isnan(v[0].x + v[1].x + v[2].x + v[3].x + v[0].y + v[1].y + v[2].y + v[3].y + v[0].z + v[1].z + v[2].z + v[3].z))
				n = 0;
			break;
		}
		if (n) {
			for (int i = 0; i < nv; i++) {
				v[i].v = tex_word(tpa, (uint32_t)i * 2);
				v[i].u = tex_word(tpa, (uint32_t)i * 2 + 1);
				a[i] = v[i];
			}
			for (; k < 4 && n; k++) {
				n = clip_polygon(a, n, b, &pl[k]);
				memcpy(a, b, sizeof(vert) * (size_t)n);
			}
		}
		if (n > 2 && n <= 8 && g->np < MAX_POLYS && g->nv + 8 <= MAX_VERTS) {
			poly *p = &g->p[g->np++];
			p->first = g->vbase + g->nv;
			memcpy(&s_vert[p->first], a, sizeof(vert) * (size_t)n);
			g->nv += (uint32_t)n;
			p->n = (uint8_t)n;
			g->unset += !g->zset;
			p->z = float_to_zval(z, g->x->z_adjust);
			for (int i = 0; i < 4; i++)
				p->th[i] = tex_word(tha, (uint32_t)i);
			p->luma = (uint8_t)(luma >> 15);
			p->texlod = (int32_t)((dist >> 8) & 0x7f80) - 0x3f80 + G->log_ram[dist & 0x7fff];
			memcpy(p->viewport, g->w->viewport, sizeof(p->viewport));
			memcpy(p->center, g->w->center[o->center_sel], sizeof(p->center));
			p->window = (uint8_t)g->w->no;
		}
	}

	switch ((attr >> 8) & 3) {   // the link to the next polygon
	case 0: case 2:
		o->p0 = v[2];
		o->p1 = v[3];
		break;
	case 1:
		o->p1 = v[2];
		break;
	case 3:
		o->p0 = v[3];
		break;
	}
}

static inline int16_t s12(uint32_t v) { return (int16_t)((v & 0x800) ? (int)(v & 0xfff) - 0x1000 : (int)(v & 0xfff)); }

static void window_data(const uint32_t *in)
{
	// (six coordinates 0XXX0YYY: start, end, four vanishing points)
	G->w.viewport[0] = s12(in[0] >> 16);
	G->w.viewport[1] = s12(in[0]);
	G->w.viewport[2] = s12(in[1] >> 16);
	G->w.viewport[3] = s12(in[1]);
	for (int i = 0; i < 4; i++) {
		G->w.center[i][0] = s12(in[2 + i] >> 16);
		G->w.center[i][1] = s12(in[2 + i]);
		const float l = (float)(G->w.center[i][0] - G->w.viewport[0]), r = (float)(G->w.viewport[2] - G->w.center[i][0]);
		const float t = (float)(G->w.viewport[3] - G->w.center[i][1]), b = (float)(G->w.center[i][1] - G->w.viewport[1]);
		plane *p = G->w.clip[i];
		p[0] = (plane){ 1.0f / hypotf(1.0f, l), 0.0f, l / hypotf(1.0f, l) };
		p[1] = (plane){ -1.0f / hypotf(1.0f, r), 0.0f, r / hypotf(1.0f, r) };
		p[2] = (plane){ 0.0f, -1.0f / hypotf(1.0f, t), t / hypotf(1.0f, t) };
		p[3] = (plane){ 0.0f, 1.0f / hypotf(1.0f, b), b / hypotf(1.0f, b) };
	}
}

// ---- geometry engine ----
static inline void transform_point(vert *o, const uint32_t *in, const float *m)
{
	const float x = u2f(in[0]), y = u2f(in[1]), z = u2f(in[2]);
	o->x = x * m[0] + y * m[3] + z * m[6] + m[9];
	o->y = x * m[1] + y * m[4] + z * m[7] + m[10];
	o->z = x * m[2] + y * m[5] + z * m[8] + m[11];
}
static inline vert focused(const xform *g, const vert *p)
{
	const vert r = { trunc8(p->x * g->focus[0]), trunc8(p->y * g->focus[1]), trunc8(p->z), 0, 0 };
	return r;
}

#ifdef __ARM_NEON
// The same on vectors, the results bit for bit those of the plain version below: on the Cortex-A9 a float compared or
// moved to an integer register stops the pipeline, some fifty times a polygon there
typedef float32x4_t v4;   // x, y, z, -
static inline v4 v4_mat(const uint32_t *in, const v4 *m)
{
	const float32x2_t xy = vld1_f32((const float *)(const void *)in), z = vld1_dup_f32((const float *)(const void *)(in + 2));
	return vmlaq_lane_f32(vmlaq_lane_f32(vmulq_lane_f32(m[0], xy, 0), m[1], xy, 1), m[2], z, 0);
}
static inline float v4_dot(v4 a, v4 b)
{
	const v4 p = vmulq_f32(a, b);
	const float32x2_t l = vget_low_f32(p);
	return vget_lane_f32(vadd_f32(vpadd_f32(l, l), vget_high_f32(p)), 0);
}
static inline v4 v4_yzx(v4 a)
{
	const float32x2_t l = vget_low_f32(a);
	return vcombine_f32(vext_f32(l, vget_high_f32(a), 1), l);
}
static inline v4 v4_focus(v4 p, v4 f)
{
	return vreinterpretq_f32_u32(vandq_u32(vreinterpretq_u32_f32(vmulq_f32(p, f)), vdupq_n_u32(0xffffff00u)));
}

static void parse_object(side *g, object *o, const uint32_t *in, const uint32_t *end, uint32_t count, int nn, int spec)
{
	const xform *x = g->x;
	const material *mt = g->t;
	const window *w = g->w;
	const plane *pl = w->clip[o->center_sel];
	const float *f = x->matrix;
	const v4 m[4] = { { f[0], f[1], f[2], 0 }, { f[3], f[4], f[5], 0 }, { f[6], f[7], f[8], 0 }, { f[9], f[10], f[11], 0 } };
	const v4 fo = { x->focus[0], x->focus[1], 1, 1 }, li = { x->light[0], x->light[1], x->light[2], 0 };
	if (end - in < 6)
		return;
	v4 t0 = vaddq_f32(v4_mat(in, m), m[3]), t1 = vaddq_f32(v4_mat(in + 3, m), m[3]);
	v4 p0 = v4_focus(t0, fo), p1 = v4_focus(t1, fo);
	in += 6;
	uint32_t tpa = o->tpa, tha = o->tha;
	for (uint32_t i = 0; i < count && end - in >= 10; i++, in += 10) {
		const uint32_t attr = in[0];
		if (!(attr & 3))
			break;
		__builtin_prefetch(in + 32);
		const v4 t2 = vaddq_f32(v4_mat(in + 4, m), m[3]);
		v4 no;
		if (nn) {
			const v4 a = vsubq_f32(t1, t0), b = vsubq_f32(t2, t0);
			no = v4_yzx(vmlsq_f32(vmulq_f32(a, v4_yzx(b)), v4_yzx(a), b));
			const float n = sqrtf(v4_dot(no, no));
			if (n != 0.0f)
				no = vmulq_n_f32(no, 1.0f / n);
		} else
			no = v4_mat(in + 1, m);
		const float dotp = v4_dot(no, t2);
		const v4 q0 = v4_focus(t2, fo);
		v4 t3 = t2, q1 = q0;
		if (attr & 1) {
			t3 = vaddq_f32(v4_mat(in + 7, m), m[3]);
			q1 = v4_focus(t3, fo);
		}
		// the polygon p1, p0, q0, q1
		const uint32_t ta = tpa, th = tha;
		tpa += attr & 1 ? 8 : 6;
		tha += (uint32_t)(((int32_t)(attr << 15) >> 27) * 4);
		const float32x4x2_t a01 = vtrnq_f32(p1, p0), a23 = vtrnq_f32(q0, q1);
		const v4 zs = vcombine_f32(vget_high_f32(a01.val[0]), vget_high_f32(a23.val[0]));
		float z = 1e10f, min_z = 0;
		const float32x2_t mn = vpmin_f32(vget_low_f32(zs), vget_high_f32(zs)), mx = vpmax_f32(vget_low_f32(zs), vget_high_f32(zs));
		switch ((attr >> 10) & 3) {
		case 0: z = g->z; break;
		case 1: z = vget_lane_f32(vpmin_f32(mn, mn), 0); g->zset = 1; break;
		case 2: z = vget_lane_f32(vpmax_f32(mx, mx), 0); g->zset = 1; break;
		default: g->zset = 1; break;
		}
		g->z = z;
		if (!(attr & 0x300) || !(dotp >= 0 || (attr & 0x20000)))
			goto link;   // (not drawn, or a rear face not to be seen)
		if (vget_lane_f32(vpmax_f32(mx, mx), 0) < 0)
			goto link;
		if (G->master_z_clip != 0xff) {
			min_z = vget_lane_f32(vpmin_f32(mn, mn), 0);
			if (min_z > 1.0f / 2147483648.0f && (double)min_z * (double)(G->master_z_clip + 1) <= 1.0)
				goto link;
		}
		{
			const v4 xs = vcombine_f32(vget_low_f32(a01.val[0]), vget_low_f32(a23.val[0]));
			const v4 ys = vcombine_f32(vget_low_f32(a01.val[1]), vget_low_f32(a23.val[1]));
			uint16x4_t c[4];
			for (int k = 0; k < 4; k++)
				c[k] = vmovn_u32(vcgeq_f32(vmlaq_n_f32(vmlaq_n_f32(vmulq_n_f32(xs, pl[k].nx), ys, pl[k].ny), zs, pl[k].nz),
					vdupq_n_f32(0)));
			const uint32x2_t c0 = vreinterpret_u32_u8(vmovn_u16(vcombine_u16(c[0], c[1])));
			const uint32x2_t c1 = vreinterpret_u32_u8(vmovn_u16(vcombine_u16(c[2], c[3])));
			const uint32x2_t all = vand_u32(c0, c1);
			int k = 4, n = attr & 1 ? 4 : 3;
			if (vget_lane_u32(vpmin_u32(all, all), 0) != ~0u) {   // (the first plane with a corner outside)
				uint32_t in4[4];
				vst1_u32(in4, c0);
				vst1_u32(in4 + 2, c1);
				for (k = 0; in4[k] == ~0u; k++)
					;
				if (!in4[k])
					goto link;
			}
			if (g->np >= MAX_POLYS || g->nv + 8 > MAX_VERTS)
				goto link;
			uint16_t tw[8];
			const uint16_t *tc = tw;
			if (!(ta & 0x800000) && (ta & s_tex_mask) + 8 <= s_tex_mask)
				tc = s_tex_rom + (ta & s_tex_mask);
			else
				for (uint32_t q = 0; q < 8; q++)
					tw[q] = tex_word(ta, q);
			const uint16x8_t uv = vld1q_u16(tc);
			const v4 u0 = vrev64q_f32(vcvtq_f32_u32(vmovl_u16(vget_low_u16(uv))));
			const v4 u1 = vrev64q_f32(vcvtq_f32_u32(vmovl_u16(vget_high_u16(uv))));
			vert *const d = &s_vert[g->vbase + g->nv], a[10], b[10], *e = k == 4 ? d : a;
			vst1q_f32(&e[0].x, p1);
			vst1_f32(&e[0].u, vget_low_f32(u0));
			vst1q_f32(&e[1].x, p0);
			vst1_f32(&e[1].u, vget_high_f32(u0));
			vst1q_f32(&e[2].x, q0);
			vst1_f32(&e[2].u, vget_low_f32(u1));
			if (n == 4) {
				vst1q_f32(&e[3].x, q1);
				vst1_f32(&e[3].u, vget_high_f32(u1));
			}
			if (k < 4) {
				for (; k < 4 && n; k++) {
					n = clip_polygon(a, n, b, &pl[k]);
					memcpy(a, b, sizeof(vert) * (size_t)n);
				}
				if (n <= 2 || n > 8)
					goto link;
				memcpy(d, a, sizeof(vert) * (size_t)n);
			}
			const float dotl = v4_dot(no, li);
			const int ti = (attr >> 18) & 0x1f;
			float lum = dotl * dotp < 0 ? 0 : fabsf(dotl);
			lum = lum * mt->tp[ti].diffuse + mt->tp[ti].ambient;
			if (spec) {
				const uint32_t sc = mt->tp[ti].specular_control;
				float s = 2 * dotl * vgetq_lane_f32(no, 2) - x->light[2];
				if (s < 0 || sc == 0) s = 0;
				if (sc >> 1) s *= s;
				if (sc >> 2) s *= s;
				if ((sc + 1) >> 3) s *= s;
				lum += s * mt->tp[ti].specular_scale;
			}
			lum = lum > 0.0f ? lum > 255.0f ? 255.0f : lum : 0.0f;
			const uint32_t dist = f2u((float)(mt->coef[attr >> 27] * fabs(dotp) * x->lod)) >> 8;
			poly *p = &g->p[g->np++];
			p->first = g->vbase + g->nv;
			g->nv += (uint32_t)n;
			p->n = (uint8_t)n;
			g->unset += !g->zset;
			p->z = float_to_zval(z, x->z_adjust);
			for (int q = 0; q < 4; q++)
				p->th[q] = tex_word(th, (uint32_t)q);
			p->luma = (uint8_t)(int32_t)lum;
			p->texlod = (int32_t)((dist >> 8) & 0x7f80) - 0x3f80 + G->log_ram[dist & 0x7fff];
			memcpy(p->viewport, w->viewport, sizeof(p->viewport));
			memcpy(p->center, w->center[o->center_sel], sizeof(p->center));
			p->window = (uint8_t)w->no;
		}
	link:
		switch ((attr >> 8) & 3) {   // the link to the next polygon
		case 0: case 2: p0 = q0; p1 = q1; t0 = t2; t1 = t3; break;
		case 1: p1 = q0; t1 = t2; break;
		case 3: p0 = q1; t0 = t3; break;
		}
	}
}
#else
// an object's polygons: with their normals or without (nn: calculated here), spec: the specular light
static void parse_object(side *g, object *o, const uint32_t *in, const uint32_t *end, uint32_t count, int nn, int spec)
{
	const xform *x_ = g->x;
	const material *mt = g->t;
	const float *m = x_->matrix;
	vert t0, t1, t2, t3;   // (transformed, before the focus: the normals' calculation)
	if (end - in < 6)
		return;
	transform_point(&t0, in, m);
	transform_point(&t1, in + 3, m);
	in += 6;
	o->p0 = focused(x_, &t0);
	o->p1 = focused(x_, &t1);
	for (uint32_t i = 0; i < count && end - in >= 10; i++, in += 10) {
		const uint32_t attr = in[0];
		if (!(attr & 3))
			break;
		transform_point(&t2, in + 4, m);
		__builtin_prefetch(in + 32);
		float nx, ny, nz;
		if (nn) {
			const float ax = t1.x - t0.x, ay = t1.y - t0.y, az = t1.z - t0.z;
			const float bx = t2.x - t0.x, by = t2.y - t0.y, bz = t2.z - t0.z;
			nx = ay * bz - az * by;
			ny = az * bx - ax * bz;
			nz = ax * by - ay * bx;
			const float n = sqrtf(nx * nx + ny * ny + nz * nz);
			if (n != 0.0f) {
				const float oon = 1.0f / n;
				nx *= oon;
				ny *= oon;
				nz *= oon;
			}
		} else {
			const float x = u2f(in[1]), y = u2f(in[2]), z = u2f(in[3]);
			nx = x * m[0] + y * m[3] + z * m[6];
			ny = x * m[1] + y * m[4] + z * m[7];
			nz = x * m[2] + y * m[5] + z * m[8];
		}
		const float dotl = nx * x_->light[0] + ny * x_->light[1] + nz * x_->light[2];
		const float dotp = nx * t2.x + ny * t2.y + nz * t2.z;
		uint32_t luma = 0x00800000, dist = 0;
		if (dotp >= 0 || (attr & 0x20000)) {   // (else a rear face not to be seen: only linked on)
			const int ti = (attr >> 18) & 0x1f;
			float lum = dotl * dotp < 0 ? 0 : fabsf(dotl);
			lum = lum * mt->tp[ti].diffuse + mt->tp[ti].ambient;
			if (spec) {
				const uint32_t sc = mt->tp[ti].specular_control;
				float s = 2 * dotl * nz - x_->light[2];
				if (s < 0 || sc == 0) s = 0;
				if (sc >> 1) s *= s;
				if (sc >> 2) s *= s;
				if ((sc + 1) >> 3) s *= s;
				lum += s * mt->tp[ti].specular_scale;
			}
			lum = lum > 0.0f ? lum > 255.0f ? 255.0f : lum : 0.0f;
			luma = (uint32_t)((int32_t)lum + (dotp >= 0 ? 0 : 0x100)) << 15;
			dist = f2u((float)(mt->coef[attr >> 27] * fabs(dotp) * x_->lod)) >> 8;
		}
		const vert q0 = focused(x_, &t2);
		vert q1 = q0;
		if (attr & 1) {
			transform_point(&t3, in + 7, m);
			q1 = focused(x_, &t3);
		} else
			t3 = t2;
		process_polygon(g, o, attr & 0x0003ffff, &q0, &q1, luma, dist);
		switch ((attr >> 8) & 3) {
		case 0: case 2: t0 = t2; t1 = t3; break;
		case 1: t1 = t2; break;
		case 3: t0 = t3; break;
		}
	}
}
#endif

static inline vert port_point(const uint32_t *in)
{
	const vert r = { u2f(in[0] & 0xffffff00u), u2f(in[1] & 0xffffff00u), u2f(in[2] & 0xffffff00u), 0, 0 };
	return r;
}

static void geo_job(void *ctx, int i, int slot)
{
	(void)ctx;
	job *q = &Q->j[i];
	side *g = &s_side[slot];
	g->x = &Q->x[q->x];
	g->t = &Q->t[q->t];
	g->w = &Q->w[q->w];
	g->z = 1e10f;
	g->zset = 0;
	g->unset = 0;
	q->slot = (uint8_t)slot;
	q->first = g->np;
	object o;
	memset(&o, 0, sizeof(o));
	o.tpa = q->tpa;
	o.tha = q->tha;
	o.center_sel = q->center_sel;
	const uint32_t *in = q->in;
	switch (q->mode) {
	case 0: parse_object(g, &o, in, q->end, q->count, 0, 0); break;
	case 1: parse_object(g, &o, in, q->end, q->count, 0, 1); break;
	case 2: parse_object(g, &o, in, q->end, q->count, 1, 0); break;
	case 3: parse_object(g, &o, in, q->end, q->count, 1, 1); break;
	case 4:   // direct data (its end found by geo_parse)
		o.p0 = port_point(in);
		o.p1 = port_point(in + 3);
		in += 6;
		while (in < q->end) {
			const uint32_t attr = in[0], luma = in[1] >> 8, dist = in[2] >> 8;
			const vert q0 = port_point(in + 3);
			in += 6;
			vert q1 = q0;
			if (attr & 1) {
				q1 = port_point(in);
				in += 3;
			}
			process_polygon(g, &o, attr & 0x00ffffff, &q0, &q1, luma, dist);
		}
		break;
	}
	q->n = g->np - q->first;
	q->unset = g->unset;
	q->zset = (uint8_t)g->zset;
	q->z = g->z;
}

// the objects waiting, their polygons then in the list's order
static void geo_flush(void)
{
	if (!Q->nj)
		return;
	m2v_parallel(geo_job, NULL, Q->nj);
	for (int i = 0; i < Q->nj; i++) {
		const job *q = &Q->j[i];
		const uint32_t n = q->n < MAX_POLYS - s_npoly ? q->n : MAX_POLYS - s_npoly;
		poly *d = &s_poly[s_npoly];
		memcpy(d, &s_side[q->slot].p[q->first], n * sizeof(*d));
		for (uint32_t k = 0; k < q->unset && k < n; k++)
			d[k].z = float_to_zval(s_polygon_z, Q->x[q->x].z_adjust);
		if (q->zset)
			s_polygon_z = q->z;
		s_npoly += n;
	}
	Q->nj = Q->nx = Q->nt = Q->nw = 0;
	Q->dx = Q->dt = Q->dw = 1;
	s_side[0].np = s_side[1].np = 0;
}

static job *geo_add(uint32_t tpa, uint32_t tha, int center_sel, int mode)
{
	if (Q->nj == MAX_JOBS || (Q->dt && Q->nt == MAX_MATS) || (Q->dw && Q->nw == MAX_MATS))
		geo_flush();
	if (Q->dx)
		Q->x[Q->nx++] = G->x;
	if (Q->dt)
		Q->t[Q->nt++] = G->t;
	if (Q->dw)
		Q->w[Q->nw++] = G->w;
	Q->dx = Q->dt = Q->dw = 0;
	job *q = &Q->j[Q->nj++];
	q->tpa = tpa;
	q->tha = tha;
	q->center_sel = (uint8_t)center_sel;
	q->mode = (uint8_t)mode;
	q->x = (uint16_t)(Q->nx - 1);
	q->t = (uint16_t)(Q->nt - 1);
	q->w = (uint16_t)(Q->nw - 1);
	return q;
}

static void geo_list_parse(const uint32_t *ram, uint32_t start);
static void geo_parse(const uint32_t *ram, uint32_t start)
{
	for (int k = 0; k < 2; k++) {
		s_side[k].p = s_tmp + k * MAX_POLYS;
		s_side[k].vbase = (uint32_t)k * MAX_VERTS;
		s_side[k].np = s_side[k].nv = 0;
	}
	Q->nj = Q->nx = Q->nt = Q->nw = 0;
	Q->dx = Q->dt = Q->dw = 1;
	s_npoly = 0;
	s_polygon_z = 1e10f;
	G->w.no = 0;
	geo_list_parse(ram, start);
	geo_flush();
	s_fresh = 1;   // (the frame's lists start anew)
}

static void geo_list_parse(const uint32_t *ram, uint32_t start)
{
	const uint32_t *in = ram + (start & 0x1ffff) / 4, *const end = ram + 0x8000;
	uint32_t ops = 0;
#define NEED(n) if ((uint32_t)(end - in) < (uint32_t)(n)) return
	while (in < end && ops++ < 0x8000) {
		const uint32_t op = *in++;
		if (op & 0x80000000) {
			in = ram + (op & 0x1ffff) / 4;
			continue;
		}
		const int cmd = (op >> 23) & 0x1f;
		switch (cmd) {
		case 0x00:   // nop
			break;
		case 0x01: case 0x11: {   // object data
			NEED(4);
			const uint32_t tpa = in[0], tha = in[1];
			const uint32_t oba = in[2], obc = in[3] ? in[3] : 0xfffff;
			in += 4;
			const uint32_t *p, *e;
			if (oba & 0x01000000) {
				p = G->ram1 + (oba & 0x7fff);
				e = G->ram1 + 0x8000;
			} else if (oba & 0x00800000) {
				p = s_poly_rom + (oba & s_poly_mask);
				e = s_poly_rom + s_poly_mask + 1;
			} else {
				p = G->ram0 + (oba & 0x7fff);
				e = G->ram0 + 0x8000;
			}
			job *q = geo_add(tpa, tha, (op >> 29) & 3, G->mode & 3);
			q->in = p;
			q->end = e;
			q->count = obc;
			break;
		}
		case 0x02: case 0x12: {   // direct data
			NEED(9);
			job *q = geo_add(in[0], in[1], (op >> 29) & 3, 4);
			q->in = in + 2;
			in += 8;
			uint32_t attr;
			for (;;) {
				q->end = in;
				attr = *in++;
				if (!(attr & 3))
					break;
				NEED(attr & 1 ? 9 : 6);
				in += attr & 1 ? 8 : 5;
			}
			break;
		}
		case 0x03: case 0x13:   // window
			NEED(6);
			G->w.no = (G->w.no + 1) & 0xff;
			Q->dw = 1;
			window_data(in);
			in += 6;
			break;
		case 0x04: {   // texture data
			NEED(2);
			uint32_t a = in[0], n = in[1];
			in += 2;
			NEED(n);
			geo_flush();
			for (; n; n--, a++, in++)
				if (a & 0x800000)
					G->texture_ram[a & 0xffff] = (uint16_t)*in;
				else
					G->log_ram[a & 0x7fff] = (uint8_t)*in;
			break;
		}
		case 0x14: {   // log data: four bytes a word
			NEED(2);
			uint32_t a = in[0], n = in[1];
			in += 2;
			NEED(n);
			geo_flush();
			for (; n; n--, in++)
				for (int i = 0; i < 4; i++, a++)
					if (a & 0x800000)
						G->texture_ram[a & 0xffff] = (uint8_t)(*in >> (i * 8));
					else
						G->log_ram[a & 0x7fff] = (uint8_t)(*in >> (i * 8));
			break;
		}
		case 0x05: case 0x15: {   // polygon data
			NEED(2);
			const uint32_t a = in[0], n = in[1];
			in += 2;
			NEED(n);
			uint32_t *p = a & 0x01000000 ? G->ram1 : G->ram0;
			geo_flush();
			for (uint32_t i = 0; i < n && (a & 0x7fff) + i < 0x8000; i++)
				p[(a & 0x7fff) + i] = in[i];
			in += n;
			break;
		}
		case 0x06: {   // texture parameters
			NEED(2);
			uint32_t ix = (in[0] >> 2) & 0x1f;
			const uint32_t n = in[1];
			in += 2;
			Q->dt = 1;
			for (uint32_t i = 0; i < n; i++, in += 2, ix = (ix + 1) & 0x1f) {
				NEED(2);
				G->t.tp[ix].diffuse = (float)(in[0] & 0xff);
				G->t.tp[ix].ambient = (float)((in[0] >> 8) & 0xff);
				G->t.tp[ix].specular_control = in[0] >> 24;
				G->t.tp[ix].specular_scale = (float)((in[0] >> 16) & 0xff);
				G->t.coef[ix] = u2f(in[1]);
			}
			break;
		}
		case 0x07: case 0x17:   // mode
			NEED(1);
			G->mode = *in++;
			break;
		case 0x08: case 0x18:   // Z sort mode
			NEED(1);
			Q->dx = 1;
			G->x.z_adjust = (int32_t)(*in++ & 0xffffff00u);
			break;
		case 0x09: case 0x19:   // focal distance
			NEED(2);
			Q->dx = 1;
			G->x.focus[0] = u2f(in[0]);
			G->x.focus[1] = u2f(in[1]);
			in += 2;
			break;
		case 0x0a: case 0x1a:   // light vector
			NEED(3);
			Q->dx = 1;
			for (int i = 0; i < 3; i++)
				G->x.light[i] = u2f(*in++);
			break;
		case 0x0b: case 0x1b:   // matrix
			NEED(12);
			Q->dx = 1;
			for (int i = 0; i < 12; i++)
				G->x.matrix[i] = u2f(*in++);
			break;
		case 0x0c: case 0x1c:   // translation
			NEED(3);
			Q->dx = 1;
			for (int i = 0; i < 3; i++)
				G->x.matrix[i + 9] = u2f(*in++);
			break;
		case 0x0d:   // data memory push (not known to be used)
			NEED(2);
			in += 2;
			break;
		case 0x0e: {   // FIFO and polygon ROM test (its result is only shown by LEDs)
			NEED(33);
			const uint32_t blocks = in[32];
			in += 33;
			if (blocks >= 0x4000)
				return;
			NEED(blocks * 3);
			in += blocks * 3;
			break;
		}
		case 0x0f: case 0x1f:   // end
			return;
		case 0x10: case 0x1e:   // dummy, code jump
			NEED(1);
			in++;
			break;
		case 0x16:   // LOD
			NEED(1);
			Q->dx = 1;
			G->x.lod = u2f(*in++);
			break;
		case 0x1d: {   // code upload
			NEED(2);
			const uint32_t n = in[1];
			in += 2;
			if (n >= 0x4000)
				return;
			NEED(n * 3);
			in += n * 3;
			break;
		}
		}
	}
#undef NEED
}

// The geometry engine gives nothing back to the board: at the vertical blank its list is only copied, the drawing side
// runs it before it draws the frame
typedef struct { uint32_t ram[0x8000], start, zclip; int full; } geo_list;
static geo_list *s_list, *d_list;   // the emulation's, the drawing side's
static uint32_t s_zclip;

// A list sent again and again (the games do while a scene fades): what a list writes into the engine is what it holds,
// so its second run leaves the engine as it was before it, and the third gives the second's polygons
static geo_list *s_ran;         // the last one run
static int s_ran_n;             // how many times in a row (0: the engine's state is another's)
static int s_again;             // one not run since the last frame taken
static void geo_run(geo_list **pl)
{
	geo_list *l = *pl;
	if (!l->full)
		return;
	l->full = 0;
	if (s_ran_n && l->start == s_ran->start && l->zclip == s_ran->zclip && !memcmp(l->ram, s_ran->ram, sizeof(l->ram))) {
		if (s_ran_n > 1) {
			s_again = 1;
			return;
		}
		s_ran_n++;
	} else
		s_ran_n = 1;
	G->master_z_clip = l->zclip;
	geo_parse(l->ram, l->start);
	*pl = s_ran;
	s_ran = l;
}

void m2v_geo_list(const uint32_t *ram, uint32_t start)
{
	memcpy(s_list->ram, ram, sizeof(s_list->ram));
	s_list->start = start;
	s_list->zclip = s_zclip;
	s_list->full = 1;
}

// a frame not drawn (the drawing side idle): its list runs all the same, the lists build on each other
void m2v_geo_skip(void)
{
	geo_run(&d_list);
	geo_run(&s_list);
}

// the drawing side: the frame's polygons
static void geo_take(void)
{
	geo_run(&d_list);
	if (s_fresh) {
		poly *p = s_poly;
		s_poly = d_poly;
		d_poly = p;
		vert *v = s_vert;
		s_vert = d_vert;
		d_vert = v;
		d_npoly = s_npoly;
		d_list_no++;
		d_drawn = 0;
		d_sorted = 0;
		s_fresh = 0;
	} else if (s_again)
		d_drawn = 0;   // (the colours and the textures may be others)
	s_again = 0;
}

// ---- rasterizer ----
typedef struct {
	int checker, trans;
	int32_t texlod;
	int utex, utexminlod;
	int mirrx, mirry, wrapx, wrapy;
	const uint8_t *sheet[2];
	struct lv { const uint8_t *base; int wm, hm; int tx, ty; } lv[13];   // the levels, the microtexture last (LV_U)
	int w, h, x, y, ux, uy, max_level;
	uint32_t solid;           // the solid colour
	uint32_t color[128];      // the colour of each (filtered texel >> 1)
} texinfo;

typedef struct { int x0, y0, x1, y1; } rect;   // (inclusive)
typedef struct { float start[3], d[3]; } params;

static inline int round_coord(float v)
{
	if (v >= 2147483648.0f)
		return INT32_MAX;
	const float i = floorf(v);
	if (!(i >= -2147483648.0f))
		return INT32_MIN;
	return (int)i + (v - i > 0.5f ? 1 : 0);
}

#define LV_U 12
// a texel beyond the sheet's edge (the address wraps as the memory does) or of a level at an odd place (as in MAME the
// texel within the word goes by the place in the texture, not in the sheet)
static uint32_t texel_wrap(const uint8_t *sheet, int tx, int ty, int x, int y)
{
	int x2 = tx + x, y2 = ty + y;
	if (x2 >= 1024) {   // (the sheets are mapped as 2048 x 1024 and stored as 1024 x 2048)
		x2 -= 1024;
		y2 ^= 1024;
	}
	const uint32_t w = ((uint32_t)(y2 >> 1) * 512 + (uint32_t)(x2 >> 1)) & 0x7ffff, l = w >> 9;
	return sheet[((l & 511) * 2 + (uint32_t)(y & 1)) * 2048 + (l >> 9) * 1024 + (w & 511) * 2 + (uint32_t)(x & 1)];
}

static void set_level(texinfo *t, int i, const uint8_t *sheet, int w, int h, int tx, int ty)
{
	struct lv *l = &t->lv[i];
	l->wm = w - 1;
	l->hm = h - 1;
	l->tx = tx;
	l->ty = ty;
	l->base = !((tx | ty) & 1) && tx + w <= 2048 && ty + h <= 1024 ? sheet + ty * 2048 + tx : NULL;
}

static inline uint32_t lerp(uint32_t x, uint32_t y, uint32_t a) { return (x + (((y - x) * a) >> 8)) & 0x00ff00ff; }

static inline __attribute__((always_inline)) uint32_t bilinear(const texinfo *t, int level, uint32_t u, uint32_t v, int trans)
{
	const struct lv *l;
	if (level < 0) {   // the microtexture
		l = &t->lv[LV_U];
		u <<= 1 << t->utexminlod;
		v <<= 1 << t->utexminlod;
	} else {
		l = &t->lv[level];
		u = (uint32_t)((int32_t)u >> level);
		v = (uint32_t)((int32_t)v >> level);
	}
	const int wm = l->wm, hm = l->hm;
	if (t->mirrx && (u & ((uint32_t)(wm + 1) << 8)))
		u = ~u;
	if (t->mirry && (v & ((uint32_t)(hm + 1) << 8)))
		v = ~v;
	u -= 0x80;
	v -= 0x80;
	uint32_t uf = u & 0xff, vf = v & 0xff;
	int u0 = (int)(u >> 8) & wm, u1 = (u0 + 1) & wm;
	int v0 = (int)(v >> 8) & hm, v1 = (v0 + 1) & hm;
	if (u1 == 0 && !t->wrapx) {
		if (uf >= 0x80) {   // the left edge
			u0 = 0;
			u1 = 1;
			uf = 0;
		} else {            // the right edge
			u1 = u0;
			u0--;
			uf = 0x100;
		}
	}
	if (v1 == 0 && !t->wrapy) {
		if (vf >= 0x80) {
			v0 = 0;
			v1 = 1;
			vf = 0;
		} else {
			v1 = v0;
			v0--;
			vf = 0x100;
		}
	}
	uint32_t a, b, c, d;
	if (l->base) {
		const uint8_t *r0 = l->base + v0 * 2048, *r1 = l->base + v1 * 2048;
		a = r0[u0];
		b = r0[u1];
		c = r1[u0];
		d = r1[u1];
	} else {
		const uint8_t *sheet = level < 0 ? t->sheet[1] : t->sheet[level & 1];
		a = texel_wrap(sheet, l->tx, l->ty, u0, v0);
		b = texel_wrap(sheet, l->tx, l->ty, u1, v0);
		c = texel_wrap(sheet, l->tx, l->ty, u0, v1);
		d = texel_wrap(sheet, l->tx, l->ty, u1, v1);
	}
	if (!trans) {
		const int p = (int)(a << 8) + ((int)b - (int)a) * (int)uf, q = (int)(c << 8) + ((int)d - (int)c) * (int)uf;
		return (uint32_t)((p >> 8) + ((((q >> 8) - (p >> 8)) * (int)vf) >> 8));
	}
	// texel 15 is transparent: it takes its neighbour's luma, the alpha is in the upper half
	if (a != 0xf0) a |= 0x00800000;
	if (b != 0xf0) b |= 0x00800000;
	if (c != 0xf0) c |= 0x00800000;
	if (d != 0xf0) d |= 0x00800000;
	if (a == 0xf0) a = b & 0xff;
	if (b == 0xf0) b = a & 0xff;
	if (c == 0xf0) c = d & 0xff;
	if (d == 0xf0) d = c & 0xff;
	uint32_t p = lerp(a, b, uf), q = lerp(c, d, uf);
	if (p == 0xf0) p = q & 0xff;
	if (q == 0xf0) q = p & 0xff;
	return lerp(p, q, vf);
}

static inline int fast_log2(float value)
{
	static const uint8_t tab[128] = {
		  0,   2,   5,   8,  11,  14,  16,  19,  22,  25,  27,  30,  33,  35,  38,  40,
		 43,  46,  48,  51,  53,  56,  58,  61,  63,  65,  68,  70,  73,  75,  77,  80,
		 82,  84,  87,  89,  91,  93,  96,  98, 100, 102, 104, 106, 109, 111, 113, 115,
		117, 119, 121, 123, 125, 127, 129, 132, 134, 136, 138, 140, 141, 143, 145, 147,
		149, 151, 153, 155, 157, 159, 161, 162, 164, 166, 168, 170, 172, 173, 175, 177,
		179, 181, 182, 184, 186, 188, 189, 191, 193, 194, 196, 198, 200, 201, 203, 205,
		206, 208, 209, 211, 213, 214, 216, 218, 219, 221, 222, 224, 225, 227, 229, 230,
		232, 233, 235, 236, 238, 239, 241, 242, 244, 245, 247, 248, 250, 251, 253, 254
	};
	if (value < 0.0f)
		return 0;
	const int iv = (int)(f2u(value) >> 16);
	return ((iv >> 7) - 127) * 256 + tab[iv & 127];
}

static inline int32_t ftoi(float f) { return f >= -2147483648.0f && f < 2147483648.0f ? (int32_t)f : INT32_MIN; }

static void span_solid(const texinfo *t, int y, int x, int xe)
{
	uint32_t *p = s_dest + y * STRIDE;
	const int dx = t->checker ? 2 : 1;
	if (t->checker && !((x ^ y) & 1))
		x++;
	for (; x < xe; x += dx)
		if (!p[x])
			p[x] = t->solid;
}

static inline __attribute__((always_inline)) void span_tex(const texinfo *t, int y, int x, int xe, const params *pr, int trans)
{
	uint32_t *p = s_dest + y * STRIDE;
	float ooz = pr->start[0], uoz = pr->start[1], voz = pr->start[2];
	float dz = pr->d[0], du = pr->d[1], dv = pr->d[2];
	int dx = 1;
	if (t->checker) {
		if (!((x ^ y) & 1)) {
			x++;
			ooz += dz;
			uoz += du;
			voz += dv;
		}
		dx = 2;
		dz *= 2.0f;
		du *= 2.0f;
		dv *= 2.0f;
	}
	for (; x < xe; x += dx, ooz += dz, uoz += du, voz += dv) {
		if (p[x])
			continue;
		const float z = 1.0f / ooz;
		const int mml = fast_log2(z) - t->texlod;   // (log2 of z squared)
		int level = mml >> 7;
		level = level < 0 ? 0 : level > t->max_level ? t->max_level : level;
		const uint32_t u = (uint32_t)ftoi(uoz * z * 256.0f), v = (uint32_t)ftoi(voz * z * 256.0f);
		uint32_t c = bilinear(t, level, u, v, trans);
		if (mml > 0 && level < t->max_level)
			c = lerp(c, bilinear(t, level + 1, u, v, trans), (uint32_t)(mml & 127) << 1);
		else if (t->utex && mml < 0) {
			const int f = -mml >> t->utexminlod;
			c = lerp(c, bilinear(t, -1, u, v, trans), (uint32_t)(f > 127 ? 127 : f));
		}
		if (trans) {
			if (c < 0x00400000)
				continue;
			c &= 0xff;
		}
		p[x] = t->color[(c >> 1) & 0x7f];
	}
}

static void span_opaque(const texinfo *t, int y, int x, int xe, const params *pr) { span_tex(t, y, x, xe, pr, 0); }
static void span_trans(const texinfo *t, int y, int x, int xe, const params *pr) { span_tex(t, y, x, xe, pr, 1); }

static inline void span(const texinfo *t, int tex, int y, int x0, int x1, const params *pr)
{
	if (tex && t->trans)
		span_trans(t, y, x0, x1, pr);
	else if (tex)
		span_opaque(t, y, x0, x1, pr);
	else
		span_solid(t, y, x0, x1);
}

// (a vertex's interpolated values by number: 1/z, u/z, v/z)
static inline float par(const vert *v, int i) { return i == 0 ? v->z : i == 1 ? v->u : v->v; }

static void fill_triangle(const rect *cr, const texinfo *t, int tex, const vert *v1, const vert *v2, const vert *v3)
{
	const vert *s;
	if (v2->y < v1->y) {
		s = v1; v1 = v2; v2 = s;
	}
	if (v3->y < v2->y) {
		s = v2; v2 = v3; v3 = s;
		if (v2->y < v1->y) {
			s = v1; v1 = v2; v2 = s;
		}
	}
	int y0 = round_coord(v1->y), y1 = round_coord(v3->y);
	if (y0 < cr->y0) y0 = cr->y0;
	if (y1 > cr->y1 + 1) y1 = cr->y1 + 1;
	if (y1 <= y0)
		return;
	const float d12 = v2->y == v1->y ? 0.0f : (v2->x - v1->x) / (v2->y - v1->y);
	const float d13 = v3->y == v1->y ? 0.0f : (v3->x - v1->x) / (v3->y - v1->y);
	const float d23 = v3->y == v2->y ? 0.0f : (v3->x - v2->x) / (v3->y - v2->y);
	params pr = { { 0 }, { 0 } };
	float st[3] = { 0 }, dy[3] = { 0 };
	if (tex) {
		const float a00 = v2->y - v3->y, a01 = v3->x - v2->x, a02 = v2->x * v3->y - v3->x * v2->y;
		const float a10 = v3->y - v1->y, a11 = v1->x - v3->x, a12 = v3->x * v1->y - v1->x * v3->y;
		const float a20 = v1->y - v2->y, a21 = v2->x - v1->x, a22 = v1->x * v2->y - v2->x * v1->y;
		const float det = a02 + a12 + a22;
		if (fabsf(det) < 0.00001f)
			for (int i = 0; i < 3; i++)
				st[i] = par(v1, i);
		else {
			const float id = 1.0f / det;
			for (int i = 0; i < 3; i++) {
				const float p1 = par(v1, i), p2 = par(v2, i), p3 = par(v3, i);
				pr.d[i] = id * (p1 * a00 + p2 * a10 + p3 * a20);
				dy[i] = id * (p1 * a01 + p2 * a11 + p3 * a21);
				st[i] = id * (p1 * a02 + p2 * a12 + p3 * a22);
			}
		}
	}
	for (int y = y0; y < y1; y++) {
		const float fy = (float)y + 0.5f;
		const float sx = v1->x + (fy - v1->y) * d13;
		const float ex = fy < v2->y ? v1->x + (fy - v1->y) * d12 : v2->x + (fy - v2->y) * d23;
		int x0 = round_coord(sx), x1 = round_coord(ex);
		if (x0 > x1) {
			const int k = x0;
			x0 = x1;
			x1 = k;
		}
		if (x0 < cr->x0) x0 = cr->x0;
		if (x1 > cr->x1 + 1) x1 = cr->x1 + 1;
		if (x0 >= x1)
			continue;
		if (tex)
			for (int i = 0; i < 3; i++)
				pr.start[i] = st[i] + ((float)x0 + 0.5f) * pr.d[i] + fy * dy[i];
		span(t, tex, y, x0, x1, &pr);
	}
}

typedef struct { const vert *v1, *v2; float dxdy, dp[3]; } edge;

static int edge_list(edge *e, const vert *v, int n, int from, int to, int step, int tex)
{
	int k = 0;
	for (int c = from; c != to; ) {
		const int d = step > 0 ? (c == n - 1 ? 0 : c + 1) : (c == 0 ? n - 1 : c - 1);
		if (v[c].y != v[d].y) {
			e[k].v1 = &v[c];
			e[k].v2 = &v[d];
			const float ooy = 1.0f / (v[d].y - v[c].y);
			e[k].dxdy = (v[d].x - v[c].x) * ooy;
			if (tex)
				for (int i = 0; i < 3; i++)
					e[k].dp[i] = (par(&v[d], i) - par(&v[c], i)) * ooy;
			k++;
		}
		c = d;
	}
	return k;
}

static void fill_polygon(const rect *cr, const texinfo *t, int tex, const vert *v, int n)
{
	int minv = 0, maxv = 0;
	for (int i = 1; i < n; i++)
		if (v[i].y < v[minv].y)
			minv = i;
		else if (v[i].y > v[maxv].y)
			maxv = i;
	int y0 = round_coord(v[minv].y), y1 = round_coord(v[maxv].y);
	if (y0 < cr->y0) y0 = cr->y0;
	if (y1 > cr->y1 + 1) y1 = cr->y1 + 1;
	if (y1 <= y0)
		return;
	edge fe[8], be[8];
	const int nf = edge_list(fe, v, n, minv, maxv, 1, tex), nb = edge_list(be, v, n, minv, maxv, -1, tex);
	if (!nf || !nb)
		return;
	const edge *l = be, *r = fe, *le = be + nb - 1, *re = fe + nf - 1;
	if ((fe[0].v1 == be[0].v1 && fe[0].dxdy < be[0].dxdy) || (fe[0].v1 != be[0].v1 && fe[0].v1->x < be[0].v1->x)) {
		l = fe;
		r = be;
		le = fe + nf - 1;
		re = be + nb - 1;
	}
	for (int y = y0; y < y1; y++) {
		const float fy = (float)y + 0.5f;
		while (l < le && fy > l->v2->y && fy < v[maxv].y)
			l++;
		while (r < re && fy > r->v2->y && fy < v[maxv].y)
			r++;
		const float ldy = fy - l->v1->y, rdy = fy - r->v1->y;
		const float sx = l->v1->x + ldy * l->dxdy, ex = r->v1->x + rdy * r->dxdy;
		int x0 = round_coord(sx), x1 = round_coord(ex);
		if (x0 > x1) {
			const int k = x0;
			x0 = x1;
			x1 = k;
		}
		if (x1 > cr->x1 + 1) x1 = cr->x1 + 1;
		const int xs = x0 < cr->x0 ? cr->x0 : x0;
		if (xs >= x1)
			continue;
		params pr;
		if (tex) {
			const float oox = 1.0f / (ex - sx);
			for (int i = 0; i < 3; i++) {
				const float lp = par(l->v1, i) + ldy * l->dp[i], rp = par(r->v1, i) + rdy * r->dp[i];
				const float d = (rp - lp) * oox;
				pr.d[i] = d;
				pr.start[i] = lp + ((float)x0 + 0.5f - sx) * d;
				if (xs != x0)
					pr.start[i] += (float)(xs - x0) * d;
			}
		}
		span(t, tex, y, xs, x1, &pr);
	}
}

static void draw_poly(const poly *p, const rect *clip)
{
	const int trans = (p->th[0] >> 13) & 1, tex = (p->th[0] >> 14) & 1;
	if (trans && !tex)   // (nothing to draw)
		return;
	const int xo = D->crtc_x, yo = D->crtc_y;
	rect cr = { p->viewport[0] + xo, 384 - p->viewport[3] + yo, p->viewport[2] + xo, 384 - p->viewport[1] + yo };
	if (cr.x0 < clip->x0) cr.x0 = clip->x0;
	if (cr.y0 < clip->y0) cr.y0 = clip->y0;
	if (cr.x1 > clip->x1) cr.x1 = clip->x1;
	if (cr.y1 > clip->y1) cr.y1 = clip->y1;
	if (cr.x0 > cr.x1 || cr.y0 > cr.y1)
		return;

	vert v[8];
	const vert *s = d_vert + p->first;
	for (int i = 0; i < p->n; i++) {   // projection
		const float z = s[i].z + FLT_MIN;
		v[i].x = (float)(xo + p->center[0]) + s[i].x / z;
		v[i].y = (float)(384 - p->center[1] + yo) - s[i].y / z;
		v[i].z = v[i].u = v[i].v = 0;
		if (tex) {
			v[i].z = 1.0f / z;
			v[i].u = s[i].u * v[i].z * (1.0f / 8.0f);
			v[i].v = s[i].v * v[i].z * (1.0f / 8.0f);
		}
	}

	texinfo t;
	t.checker = p->th[0] >> 15;
	t.trans = trans;
	const uint32_t col = D->palram[0x1000 + ((p->th[3] >> 6) & 0x3ff)];
	const uint16_t *cx_r = D->colorxlat + ((col & 0x1f) << 8);
	const uint16_t *cx_g = D->colorxlat + 0x2000 + (((col >> 5) & 0x1f) << 8);
	const uint16_t *cx_b = D->colorxlat + 0x4000 + (((col >> 10) & 0x1f) << 8);
#define COLOR(l) (0xff000000u | (uint32_t)s_gamma[cx_r[l] & 0xff] << 16 | (uint32_t)s_gamma[cx_g[l] & 0xff] << 8 | \
	s_gamma[cx_b[l] & 0xff])
	if (!tex)
		t.solid = COLOR(p->luma >> 2);
	else {
		const uint8_t *lr = D->lumaram + ((p->th[1] & 0xff) << 7);
		for (int i = 0; i < 128; i++) {
			uint32_t l = (uint8_t)((uint32_t)lr[i] * p->luma / 256);
			if (l > 0x3f)
				l = 0x3f;
			t.color[i] = COLOR(l);
		}
		t.texlod = p->texlod;
		t.mirrx = (p->th[0] >> 8) & 1;
		t.mirry = (p->th[0] >> 9) & 1;
		t.wrapx = (p->th[0] >> 6) & 1 & ~t.mirrx;   // (no smooth wrap when mirrored)
		t.wrapy = (p->th[0] >> 7) & 1 & ~t.mirry;
		const int bank = (p->th[2] >> 12) & 1;
		t.sheet[0] = D->tex[bank];
		t.sheet[1] = D->tex[bank ^ 1];
		t.w = 32 << (p->th[0] & 7);
		t.h = 32 << ((p->th[0] >> 3) & 7);
		t.x = 32 * (p->th[2] & 0x3f);
		t.y = 32 * ((p->th[2] >> 6) & 0x1f);
		t.utex = (p->th[0] >> 12) & 1;
		t.utexminlod = (p->th[0] >> 10) & 3;
		t.ux = ((p->th[2] >> 13) & 1) * 128;
		t.uy = ((p->th[2] >> 14) & 3) * 128;
		t.max_level = 30 - __builtin_clz((unsigned)(t.w < t.h ? t.w : t.h));   // (down to 2 x 2)
		for (int i = 0; i <= t.max_level; i++)
			set_level(&t, i, t.sheet[i & 1], t.w >> i, t.h >> i, ((t.x - 2048) >> i) & 2047, ((t.y - 1024) >> i) & 1023);
		if (t.utex)
			set_level(&t, LV_U, t.sheet[1], 128, 128, t.ux, t.uy);
	}
#undef COLOR
	if (p->n == 3)
		fill_triangle(&cr, &t, tex, &v[0], &v[1], &v[2]);
	else
		fill_polygon(&cr, &t, tex, v, p->n);
}

// the drawing order, front to back: windows from the last, then the z value, then the last given first
static void sort_polys(void)
{
	d_sorted = 1;
	uint32_t *a = s_order, *b = s_order2;
	const uint32_t n = d_npoly;
	static uint32_t cnt[3][256];
	memset(cnt, 0, sizeof(cnt));
	for (uint32_t i = 0; i < n; i++) {
		const poly *p = &d_poly[i];
		const uint32_t k = p->z | (255u - p->window) << 16;
		s_key[i] = k;
		cnt[0][k & 255]++;
		cnt[1][(k >> 8) & 255]++;
		cnt[2][k >> 16]++;
		a[i] = n - 1 - i;
	}
	for (int pass = 0; pass < 3; pass++) {
		const int sh = pass * 8;
		uint32_t *c = cnt[pass], at = 0;
		if (c[(s_key[0] >> sh) & 255] == n)
			continue;   // (all the same)
		for (int i = 0; i < 256; i++) {
			const uint32_t m = c[i];
			c[i] = at;
			at += m;
		}
		for (uint32_t i = 0; i < n; i++)
			b[c[(s_key[a[i]] >> sh) & 255]++] = a[i];
		uint32_t *k = a;
		a = b;
		b = k;
	}
	if (a != s_order)
		memcpy(s_order, a, n * sizeof(*a));
}

// ---- tilemaps ----
static uint32_t s_pens[0x1000];
static int s_pen_no;            // tile_span writes 16-bit numbers instead, 0x1000 | the pen: the GPU's pictures

// tile_span with the pens' numbers
static void tile_span16(uint16_t *d, const uint16_t *tr, int x0, int x1, int dx, int fy, int pri, int opaque)
{
	for (int x = x0; x < x1; ) {
		const int sx = (x + dx) & 511, px = sx & 7;
		int n = 8 - px;
		if (n > x1 - x)
			n = x1 - x;
		const uint16_t v = tr[sx >> 3];
		if (pri >= 0 && (v >> 15) != pri) {
			x += n;
			continue;
		}
		const uint16_t *c = D->charram + ((v & 0x3fff) << 4) + (fy << 1);
		const uint32_t w = (uint32_t)c[0] << 16 | c[1];
		const uint16_t base = (uint16_t)(0x1000 | ((v >> 7) & 0xff) << 4);
		if (w || opaque) {
#ifdef __ARM_NEON
			if (n == 8) {
				const uint8x8_t b = vreinterpret_u8_u32(vdup_n_u32(__builtin_bswap32(w)));
				const uint8x8x2_t z = vzip_u8(vshr_n_u8(b, 4), vand_u8(b, vdup_n_u8(15)));
				const uint16x8_t pen = vmovl_u8(z.val[0]), pix = vorrq_u16(pen, vdupq_n_u16(base));
				vst1q_u16(d + x, opaque ? pix : vbslq_u16(vtstq_u16(pen, pen), pix, vld1q_u16(d + x)));
				x += 8;
				continue;
			}
#endif
			for (int i = 0; i < n; i++) {
				const uint32_t pen = (w >> (28 - 4 * (px + i))) & 0xf;
				if (pen || opaque)
					d[x + i] = (uint16_t)(base | pen);
			}
		}
		x += n;
	}
}

// columns [x0, x1) of a row of tilemap t: src x = x + dx, row sy; pri: the tiles of that category (-1: all), opaque:
// pen 0 too
static void tile_span(uint32_t *d, int t, int x0, int x1, int dx, int sy, int pri, int opaque)
{
	const uint16_t *tr = D->tileram + ((t << 12) | ((sy >> 3) << 6));
	if (s_pen_no) {
		tile_span16((uint16_t *)(void *)d, tr, x0, x1, dx, sy & 7, pri, opaque);
		return;
	}
	for (int x = x0; x < x1; ) {
		const int sx = (x + dx) & 511, px = sx & 7;
		int n = 8 - px;
		if (n > x1 - x)
			n = x1 - x;
		const uint16_t v = tr[sx >> 3];
		if (pri < 0 || (v >> 15) == pri) {
			const uint16_t *c = D->charram + ((v & 0x3fff) << 4) + ((sy & 7) << 1);
			const uint32_t w = (uint32_t)c[0] << 16 | c[1];
			const uint32_t *pens = s_pens + (((v >> 7) & 0xff) << 4);
			if (w || opaque)
				for (int i = 0; i < n; i++) {
					const uint32_t pen = (w >> (28 - 4 * (px + i))) & 0xf;
					if (pen || opaque)
						d[x + i] = pens[pen];
				}
		}
		x += n;
	}
}

static void draw_layer(uint32_t *out, int layer, int pri, int opaque, int y0, int y1)
{
	out += y0 * M2_W;
	const uint16_t *ram = D->tileram;
	const uint16_t hreg = ram[0x5000 + layer], vscr = ram[0x5004 + layer], ctrl = ram[0x5004 + (layer & 2)];
	const uint16_t *hs = ram + 0x4000 + 0x200 * layer;
	if (vscr & 0x8000)
		return;
	if (ctrl & 0x6000) {   // the window / scroll modes: the pair of tilemaps split by a row or a column
		if (layer & 1)
			return;
		const int split_v = ((ctrl & 0x6000) >> 13) == 1, v = -vscr & 0x1ff, vflip = !(-vscr & 0x200);
		for (int y = y0; y < y1; y++, out += M2_W) {
			const uint16_t h1 = hreg & 0x8000 ? hs[y] : hreg;
			const int h = h1 & 0x1ff, sy = (y + (vscr & 0x1ff)) & 511;
			if (split_v)
				tile_span(out, layer ^ vflip ^ (y >= v), 0, M2_W, -h, sy, pri, opaque);
			else {
				const int l = layer ^ !(h1 & 0x200), hx = h < M2_W ? h : M2_W;
				tile_span(out, l, 0, hx, -h, sy, pri, opaque);
				tile_span(out, l ^ 1, hx, M2_W, -h, sy, pri, opaque);
			}
		}
		return;
	}
	const uint16_t *mask = ram + (layer & 2 ? 0x6800 : 0x6000) + y0 * 4;
	const uint32_t win = layer & 1 ? 0xffff : 0;
	for (int y = y0; y < y1; y++, out += M2_W, mask += 4) {
		const uint16_t hscr = hreg & 0x8000 ? hs[y] : hreg;
		const int dx = -hscr & 0x1ff, sy = (y + vscr) & 511;
		for (int g = 0; g < M2_W / 8; ) {
			if (((mask[g >> 4] ^ win) >> (15 - (g & 15))) & 1) {
				g++;
				continue;
			}
			int e = g + 1;
			while (e < M2_W / 8 && !(((mask[e >> 4] ^ win) >> (15 - (e & 15))) & 1))
				e++;
			tile_span(out, layer, g * 8, e * 8, dx, sy, opaque ? -1 : pri, opaque);
			g = e;
		}
	}
}

// ---- the frame ----
static void draw_3d(int y0, int y1)
{
	if (d_new) {
		memset(s_dest + y0 * STRIDE, 0, (size_t)(y1 - y0) * STRIDE * sizeof(*s_dest));
		const rect clip = { 0, y0, M2_W - 1, y1 - 1 };
		const float lo = (float)(y0 - 2), hi = (float)(y1 + 2);
		for (uint32_t i = 0; i < d_npoly; i++) {
			const uint32_t k = s_order[i];
			if (d_yr[k].lo < hi && d_yr[k].hi > lo)
				draw_poly(&d_poly[k], &clip);
		}
	} else if (!d_drawn)
		return;
	for (int y = y0; y < y1; y++) {
		const uint32_t *s = s_dest + y * STRIDE;
		uint32_t *d = m2v_out + y * M2_W;
		for (int x = 0; x < M2_W; x++)
			if (s[x])
				d[x] = s[x];
	}
}

static inline uint32_t scroll_color(uint32_t r, uint32_t g, uint32_t b)
{
	const uint16_t *cx = D->colorxlat;
	return 0xff000000u | (uint32_t)s_gamma[cx[0x0040 + r * 0x100] & 0xff] << 16 |
	       (uint32_t)s_gamma[cx[0x2040 + g * 0x100] & 0xff] << 8 | s_gamma[cx[0x4040 + b * 0x100] & 0xff];
}

// the frame buffer (render test mode)
static void draw_framebuffer(int y0, int y1)
{
	const uint16_t *fb = D->fb;
	for (int y = y0; y < y1 && y < M2_H - 1; y++)
		for (int x = 0; x < M2_W - 1; x++) {
			const int o = x - D->crtc_x + (y + 128 - D->crtc_y) * 512;
			const uint32_t c = o >= 0 && o < 0x40000 ? fb[o] : 0;
			m2v_out[y * M2_W + x] = scroll_color((c >> 5) & 0x1f, (c >> 10) & 0x1f, c & 0x1f);
		}
}

// the lines each polygon can touch (draw_poly's projection)
static void poly_lines(void)
{
	for (uint32_t i = 0; i < d_npoly; i++) {
		const poly *p = &d_poly[i];
		const vert *s = d_vert + p->first;
		float lo = INFINITY, hi = -INFINITY;
		int bad = 0;
		for (int k = 0; k < p->n; k++) {
			const float y = (float)(384 - p->center[1] + D->crtc_y) - s[k].y / (s[k].z + FLT_MIN);
			bad |= !(y > -1e9f && y < 1e9f);
			if (y < lo) lo = y;
			if (y > hi) hi = y;
		}
		d_yr[i].lo = bad ? -INFINITY : lo;
		d_yr[i].hi = bad ? INFINITY : hi;
	}
}

// words of 2 x 2 texels, 512 a line, the sheet's right half below its left one
static void tex_unpack(uint8_t *d, const uint16_t *s, uint32_t w, uint32_t n)
{
#ifdef __ARM_NEON
	const uint8x16_t hi = vdupq_n_u8(0xf0);
	for (; n >= 16 && !(w & 15); n -= 16, w += 16) {
		const uint32_t y = w >> 9;
		uint8_t *o = d + (y & 511) * 4096 + (y >> 9) * 1024 + (w & 511) * 2;
		const uint8x16x2_t t = vld2q_u8((const uint8_t *)(s + w));
		const uint8x16x2_t a = { { vandq_u8(t.val[1], hi), vshlq_n_u8(t.val[1], 4) } };
		const uint8x16x2_t b = { { vandq_u8(t.val[0], hi), vshlq_n_u8(t.val[0], 4) } };
		vst2q_u8(o, a);
		vst2q_u8(o + 2048, b);
	}
#endif
	for (; n; n--, w++) {
		const uint32_t t = s[w], y = w >> 9;
		uint8_t *o = d + (y & 511) * 4096 + (y >> 9) * 1024 + (w & 511) * 2;
		o[0] = (t >> 8) & 0xf0;
		o[1] = (t >> 4) & 0xf0;
		o[2048] = t & 0xf0;
		o[2049] = (t << 4) & 0xf0;
	}
}

// A frame that ends while the drawing side still draws the one before: what was written since the last capture waits in
// a snapshot, and the drawing side takes it in before it draws that frame. (A heavy list takes longer to draw than a
// frame, but the game gives one every second frame only: the emulation, waiting for the drawing at the light frame's
// end, was late for the next heavy one.) Two of them, by the frame's number (rbx_video_set_depth(2))
#define SHOT_PIECES 256        // of 4 KB: the characters' and the textures' blocks written
typedef struct {
	int full;
	uint8_t dirty;
	uint16_t nchar, ntex;      // the blocks, the characters' first
	uint16_t block[SHOT_PIECES];
	int32_t crtc_x, crtc_y, frame;
	uint16_t tileram[0x8000], palram[0x2000], colorxlat[0x6000];
	uint8_t lumaram[0x8000];
	uint16_t piece[SHOT_PIECES][2048];
	geo_list *list;
} shot;
static shot *s_shot[2];

static void shot_apply(shot *h)   // (the drawing side, or that idle)
{
	if (!h || !h->full)
		return;
	if (h->dirty & M2V_D_TILE)
		memcpy(D->tileram, h->tileram, sizeof(D->tileram));
	if (h->dirty & (M2V_D_PENS | M2V_D_PAL3D))
		memcpy(D->palram, h->palram, sizeof(D->palram));
	if (h->dirty & M2V_D_XLAT)
		memcpy(D->colorxlat, h->colorxlat, sizeof(D->colorxlat));
	if (h->dirty & M2V_D_LUMA)
		memcpy(D->lumaram, h->lumaram, sizeof(D->lumaram));
	d_dirty |= h->dirty;
	int at = 0;
	for (int i = 0; i < h->nchar; i++, at++) {
		d_char[h->block[i]] = 1;
		memcpy(D->charram + h->block[i] * 2048, h->piece[at], 4096);
	}
	for (int i = 0; i < h->ntex; i++, at += 2) {
		const uint32_t b = h->block[h->nchar + i], s = b / M2V_TEX_BLOCKS, w = (b % M2V_TEX_BLOCKS) << M2V_TEX_SHIFT;
		d_gpu_tex[s][b % M2V_TEX_BLOCKS] = 1;
		tex_unpack(D->tex[s], h->piece[at] - w, w, 1u << M2V_TEX_SHIFT);
	}
	D->crtc_x = h->crtc_x;
	D->crtc_y = h->crtc_y;
	D->test_mode = 0;
	D->frame = h->frame;
	geo_run(&d_list);
	geo_list *l = d_list;
	d_list = h->list;
	h->list = l;
	h->full = 0;
}

static int shot_take(shot *h)   // 0: more was written than it holds
{
	int nc = 0, nt = 0;
	if (m2v_dirty & M2V_D_CHAR)
		for (int b = 0; b < M2V_CHAR_BLOCKS; b++)
			nc += m2v_char_dirty[b] != 0;
	for (int s = 0; s < 2; s++)
		for (int b = 0; b < M2V_TEX_BLOCKS; b++)
			nt += m2v_tex_dirty[s][b] != 0;
	if (m2v->test_mode || nc + nt * 2 > SHOT_PIECES)
		return 0;
	h->nchar = (uint16_t)nc;
	h->ntex = (uint16_t)nt;
	int at = 0, n = 0;
	if (nc)
		for (int b = 0; b < M2V_CHAR_BLOCKS; b++)
			if (m2v_char_dirty[b]) {
				m2v_char_dirty[b] = 0;
				h->block[n++] = (uint16_t)b;
				memcpy(h->piece[at++], m2v->charram + b * 2048, 4096);
			}
	for (int s = 0; s < 2 && nt; s++)
		for (int b = 0; b < M2V_TEX_BLOCKS; b++)
			if (m2v_tex_dirty[s][b]) {
				m2v_tex_dirty[s][b] = 0;
				h->block[n++] = (uint16_t)(s * M2V_TEX_BLOCKS + b);
				memcpy(h->piece[at], m2v->tex[s] + ((uint32_t)b << M2V_TEX_SHIFT), 8192);
				at += 2;
			}
	if (m2v_dirty & M2V_D_TILE)
		memcpy(h->tileram, m2v->tileram, sizeof(h->tileram));
	if (m2v_dirty & (M2V_D_PENS | M2V_D_PAL3D))
		memcpy(h->palram, m2v->palram, sizeof(h->palram));
	if (m2v_dirty & M2V_D_XLAT)
		memcpy(h->colorxlat, m2v->colorxlat, sizeof(h->colorxlat));
	if (m2v_dirty & M2V_D_LUMA)
		memcpy(h->lumaram, m2v->lumaram, sizeof(h->lumaram));
	h->dirty = m2v_dirty;
	m2v_dirty = 0;
	h->crtc_x = m2v->crtc_x;
	h->crtc_y = m2v->crtc_y;
	h->frame = m2v->frame;
	geo_list *l = h->list;     // (empty: run before it was given back)
	h->list = s_list;
	s_list = l;
	h->full = 1;
	return 1;
}

void m2v_drawing(unsigned seq)
{
	shot_apply(s_shot[seq & 1]);
}

// the frame's end: what drawing reads is copied, straight to the drawing side if that is idle
void m2v_capture(void)
{
	rbx_video_wait_slot();
	const unsigned seq = rbx_video_post_seq();
	if (seq != rbx_video_render_seq()) {
		if (shot_take(s_shot[seq & 1]))
			return;
		rbx_video_wait_idle();
	}
	if (m2v_dirty & M2V_D_TILE)
		memcpy(D->tileram, m2v->tileram, sizeof(D->tileram));
	if (m2v_dirty & M2V_D_CHAR)
		for (int b = 0; b < M2V_CHAR_BLOCKS; b++)
			if (m2v_char_dirty[b]) {
				m2v_char_dirty[b] = 0;
				d_char[b] = 1;
				memcpy(D->charram + b * 2048, m2v->charram + b * 2048, 4096);
			}
	if (m2v_dirty & (M2V_D_PENS | M2V_D_PAL3D))
		memcpy(D->palram, m2v->palram, sizeof(D->palram));
	if (m2v_dirty & M2V_D_XLAT)
		memcpy(D->colorxlat, m2v->colorxlat, sizeof(D->colorxlat));
	if (m2v_dirty & M2V_D_LUMA)
		memcpy(D->lumaram, m2v->lumaram, sizeof(D->lumaram));
	d_dirty |= m2v_dirty;
	m2v_dirty = 0;
	for (int s = 0; s < 2; s++)
		for (int b = 0; b < M2V_TEX_BLOCKS; b++)
			if (m2v_tex_dirty[s][b]) {
				m2v_tex_dirty[s][b] = 0;
				d_gpu_tex[s][b] = 1;
				tex_unpack(D->tex[s], m2v->tex[s], (uint32_t)b << M2V_TEX_SHIFT, 1u << M2V_TEX_SHIFT);
			}
	D->crtc_x = m2v->crtc_x;
	D->crtc_y = m2v->crtc_y;
	D->test_mode = m2v->test_mode;
	D->frame = m2v->frame;
	if (D->test_mode)
		memcpy(D->fb, m2v->fb[D->frame & 1], sizeof(D->fb));
	geo_run(&d_list);   // (none left by a frame drawn)
	geo_list *l = d_list;
	d_list = s_list;
	s_list = l;
}

static void make_pens(void)
{
	for (int i = 0; i < 0x1000; i++) {
		const uint32_t c = D->palram[i];
		s_pens[i] = scroll_color(c & 0x1f, (c >> 5) & 0x1f, (c >> 10) & 0x1f);
	}
}

// ---- the GPU renderer ----
static struct { uint32_t k; int slot; } s_hist[16];
void rbx_m2_set_gpu(m2v_gpu_fn fn)
{
	s_gpu = fn;
	d_dirty = 0xff;
	memset(d_gpu_tex, 1, sizeof(d_gpu_tex));
	for (int i = 0; i < 16; i++)
		s_hist[i].slot = -1;
}
void rbx_m2_frame_drawn(uint32_t k, int slot)
{
	__atomic_store_n(&s_hist[k & 15].slot, -1, __ATOMIC_RELEASE);
	s_hist[k & 15].k = k;
	__atomic_store_n(&s_hist[k & 15].slot, slot, __ATOMIC_RELEASE);
}
int rbx_m2_frame_slot(uint64_t k)
{
	const int slot = __atomic_load_n(&s_hist[k & 15].slot, __ATOMIC_ACQUIRE);
	return s_hist[k & 15].k == (uint32_t)k ? slot : -1;
}

// The tilemaps' two pictures, a line at a time: the lines whose tiles, scroll and window are as when last drawn stay
// (most frames change a few digits of a map)
static struct lines {
	uint16_t shadow[4][64][64];    // the maps as last seen
	uint32_t ver[4][64];           // a row's changes
	uint8_t pri[4][64];            // a row's tiles not blank: bit 0, 1 = category 0, 1
	uint8_t solid[0x4000];         // the characters with a pen other than 0
	uint32_t key[M2_H][24], gen[M2_H], n;
	int valid;
} *s_lines;

static void tile_line(uint16_t *d, int layer, int pri, int opaque, int y);
static int tile_lines(int all)
{
	struct lines *l = s_lines;
	const uint16_t *ram = D->tileram;
	if (!l->valid)
		all = 1;
	if (all)
		memset(d_char, 1, sizeof(d_char));
	const int chars = memchr(d_char, 1, sizeof(d_char)) != NULL;
	if (chars)
		for (int i = 0; i < 0x4000; i++) {
			if (!d_char[i >> 7]) {
				i |= 127;
				continue;
			}
			const uint16_t *c = D->charram + (i << 4);
			uint32_t v = 0;
			for (int k = 0; k < 16; k++)
				v |= c[k];
			l->solid[i] = v != 0;
		}
	for (int t = 0; t < 4; t++)
		for (int r = 0; r < 64; r++) {
			const uint16_t *m = ram + (t << 12 | r << 6);
			int same = !all && !memcmp(l->shadow[t][r], m, 128);
			if (same && chars)
				for (int i = 0; i < 64; i++)
					same &= !d_char[(m[i] & 0x3fff) >> 7];
			if (same)
				continue;
			memcpy(l->shadow[t][r], m, 128);
			l->ver[t][r]++;
			int p = 0;
			for (int i = 0; i < 64; i++)
				if (l->solid[m[i] & 0x3fff])
					p |= 1 << (m[i] >> 15);
			l->pri[t][r] = (uint8_t)p;
		}
	memset(d_char, 0, sizeof(d_char));
	const uint32_t gen = ++l->n;
	s_pen_no = 1;
	int any = 0;
	for (int y = 0; y < M2_H; y++) {
		uint32_t k[24];
		int see[4], full = 0;      // the categories a layer shows on this line (bits); layer 2 hides what is behind
		for (int t = 0; t < 4; t++) {
			const uint16_t hreg = ram[0x5000 + t], vscr = ram[0x5004 + t], ctrl = ram[0x5004 + (t & 2)];
			const uint16_t h = hreg & 0x8000 ? ram[0x4000 + 0x200 * t + y] : hreg;
			const uint16_t *mask = ram + (t & 2 ? 0x6800 : 0x6000) + y * 4;
			const int split = (ctrl & 0x6000) != 0, row = ((y + vscr) & 511) >> 3;
			uint32_t *q = k + t * 6;
			q[0] = l->ver[t][row];
			q[1] = split ? l->ver[t ^ 1][row] : 0;
			q[2] = (uint32_t)h << 16 | vscr;
			q[3] = ctrl;
			q[4] = (uint32_t)mask[0] << 16 | mask[1];
			q[5] = (uint32_t)mask[2] << 16 | mask[3];
			see[t] = vscr & 0x8000 ? 0 : split ? 3 : l->pri[t][row];
			if (t == 2 && !(vscr & 0x8000) && !split && !q[4] && !(q[5] & ~3u))
				full = 1;
		}
		if (!all && !memcmp(l->key[y], k, sizeof(k)))
			continue;
		memcpy(l->key[y], k, sizeof(k));
		l->gen[y] = gen;
		any = 1;
		uint16_t *u = s_under + y * M2_W, *o = s_over + y * M2_W;
		if (!full) {
			for (int x = 0; x < M2_W; x++)
				u[x] = 0x1000;
			tile_line(u, 3, 0, 1, y);
		}
		tile_line(u, 2, 0, 1, y);
		if (see[1] & 1)
			tile_line(u, 1, 0, 0, y);
		if (see[0] & 1)
			tile_line(u, 0, 0, 0, y);
		memset(o, 0, M2_W * 2);
		for (int t = 3; t >= 0; t--)
			if (see[t] & 2)
				tile_line(o, t, 1, 0, y);
	}
	s_pen_no = 0;
	l->valid = 1;
	return any;
}

// draw_layer's line y at d
static void tile_line(uint16_t *d, int layer, int pri, int opaque, int y)
{
	draw_layer((uint32_t *)(void *)d - y * M2_W, layer, pri, opaque, y, y + 1);   // (tile_span16 takes the line)
}

// the tilemaps' part of a frame for the GPU, beside the geometry on the board's second worker (nothing to do: returns)
static int s_tile_go, s_tiles_new;
static void tile_job(void)
{
	if (!s_tile_go)
		return;
	if (d_dirty & (M2V_D_PENS | M2V_D_XLAT))
		make_pens();
	if (d_dirty & (M2V_D_TILE | M2V_D_CHAR))
		s_tiles_new = tile_lines(d_dirty == 0xff);
	s_tile_go = 0;
}

// the second worker's job
void m2v_help_job(void)
{
	tile_job();
	par_help();
}

static int tiles_done(void)   // (the renderer calls it before it takes the tilemaps)
{
	rbx_aux2_sync();
	tile_job();   // (no worker's job set: here)
	return s_tiles_new;
}

// the whole frame by the GPU: its slot, or -1 (the bands then draw it)
int m2v_draw_gpu(void)
{
	const uint64_t t0 = rbx_clock_us();
	const uint32_t h0 = s_par.helped;
	if (!s_gpu || D->test_mode) {
		geo_take();
		return -1;
	}
	if (!s_under) {
		s_under = (uint16_t *)malloc(M2_W * M2_H * 2);
		s_over = (uint16_t *)malloc(M2_W * M2_H * 2);
		s_lines = (struct lines *)calloc(1, sizeof(*s_lines));
		if (!s_under || !s_over || !s_lines) {
			free(s_under);
			free(s_over);
			free(s_lines);
			s_under = s_over = NULL;
			s_lines = NULL;
			geo_take();
			return -1;
		}
	}
	const int pens_new = (d_dirty & (M2V_D_PENS | M2V_D_XLAT)) != 0;
	s_tiles_new = 0;
	if (d_dirty & (M2V_D_TILE | M2V_D_CHAR | M2V_D_PENS | M2V_D_XLAT)) {
		s_tile_go = 1;
		rbx_aux2_kick();
	}
	geo_take();
	const uint64_t t1 = rbx_clock_us();
	const uint32_t h1 = s_par.helped;
	if (d_npoly && !d_sorted)
		sort_polys();
	const uint64_t t3 = rbx_clock_us();
	const m2v_gpu_frame f = { d_poly, d_vert, s_order, d_npoly, d_list_no, { D->tex[0], D->tex[1] }, { d_gpu_tex[0], d_gpu_tex[1] },
		D->palram, D->colorxlat, D->lumaram, s_gamma, (d_dirty & (M2V_D_XLAT | M2V_D_LUMA)) != 0, D->crtc_x, D->crtc_y,
		s_under, s_over, s_pens, pens_new, tiles_done, s_lines->gen, m2v_parallel, &s_par.helped };
	const int slot = s_gpu(&f);
	tiles_done();   // (a renderer that gave up may not have asked)
	const uint64_t t4 = rbx_clock_us();
	if (t4 - t0 > 14000)
		rbx_log("m2v: slow: geometry %.1f (helped %u) sort %.1f draw %.1f ms (tiles %d), %u polygons", (t1 - t0) / 1e3, (unsigned)(h1 - h0), (t3 - t1) / 1e3,
			(t4 - t3) / 1e3, s_tiles_new, (unsigned)d_npoly);
	if (slot >= 0) {
		d_dirty = 0;
		d_drawn = 1;   // (sorted: the list stays for the frames without a new one)
	} else {
		d_dirty = 0xff;
		d_drawn = 0;
	}
	return slot;
}

// the render thread, before the bands
void m2v_draw_begin(void)
{
	geo_take();
	if (!s_gpu)
		d_dirty = 0;
	make_pens();
	d_new = !D->test_mode && !d_drawn && d_npoly;
	if (d_new) {
		if (!d_sorted)
			sort_polys();
		poly_lines();
	}
}

// lines y0 to y1 - 1 (any thread)
void m2v_draw_band(int y0, int y1)
{
	for (int i = y0 * M2_W; i < y1 * M2_W; i++)
		m2v_out[i] = s_pens[0];
	draw_layer(m2v_out, 3, 0, 1, y0, y1);
	draw_layer(m2v_out, 2, 0, 1, y0, y1);
	draw_layer(m2v_out, 1, 0, 0, y0, y1);
	draw_layer(m2v_out, 0, 0, 0, y0, y1);
	if (D->test_mode)
		draw_framebuffer(y0, y1);
	else
		draw_3d(y0, y1);
	for (int l = 3; l >= 0; l--)
		draw_layer(m2v_out, l, 1, 0, y0, y1);
}

// after the last band
void m2v_draw_end(void)
{
	if (d_new)
		d_drawn = 1;
	d_new = 0;
}

// ---- setup ----
void m2v_zclip(uint32_t data) { s_zclip = data & 0xff; }
uint32_t m2v_polygon_count(void)   // (the drawing side idle: the lists not run yet run here)
{
	m2v_geo_skip();
	return s_npoly;
}

int m2v_init(const uint16_t *tex_rom, uint32_t tex_words, const uint32_t *poly_rom, uint32_t poly_words)
{
	m2v_exit();
	m2v = (m2v_ram *)calloc(1, sizeof(*m2v));
	D = calloc(1, sizeof(*D));
	G = (struct geo_t *)calloc(1, sizeof(*G));
	d_poly = (poly *)malloc(MAX_POLYS * sizeof(*d_poly));
	d_vert = (vert *)malloc(2 * MAX_VERTS * sizeof(*d_vert));
	d_yr = malloc(MAX_POLYS * sizeof(*d_yr));
	m2v_out = (uint32_t *)calloc(M2_W * M2_H, sizeof(*m2v_out));
	s_dest = (uint32_t *)calloc(STRIDE * M2_H, sizeof(*s_dest));
	s_list = (geo_list *)calloc(1, sizeof(*s_list));
	d_list = (geo_list *)calloc(1, sizeof(*d_list));
	s_ran = (geo_list *)calloc(1, sizeof(*s_ran));
	for (int i = 0; i < 2; i++) {
		s_shot[i] = (shot *)calloc(1, sizeof(shot));
		if (s_shot[i])
			s_shot[i]->list = (geo_list *)calloc(1, sizeof(geo_list));
	}
	s_zclip = 0;
	s_poly = (poly *)malloc(MAX_POLYS * sizeof(*s_poly));
	s_vert = (vert *)malloc(2 * MAX_VERTS * sizeof(*s_vert));   // (a half for each of the two threads)
	s_tmp = (poly *)malloc(2 * MAX_POLYS * sizeof(*s_tmp));
	s_key = (uint32_t *)malloc(MAX_POLYS * sizeof(*s_key));
	Q = calloc(1, sizeof(*Q));
	s_order = (uint32_t *)malloc(MAX_POLYS * sizeof(*s_order));
	s_order2 = (uint32_t *)malloc(MAX_POLYS * sizeof(*s_order2));
	if (!m2v || !D || !d_poly || !d_vert || !d_yr || !G || !m2v_out || !s_dest || !s_poly || !s_vert || !s_order || !s_order2 ||
	    !s_list || !d_list || !s_ran || !s_tmp || !s_key || !Q || !s_shot[0] || !s_shot[0]->list || !s_shot[1] || !s_shot[1]->list) {
		m2v_exit();
		return -1;
	}
	s_tex_rom = tex_rom;
	s_tex_mask = tex_words - 1;
	s_poly_rom = poly_rom;
	s_poly_mask = poly_words - 1;
	for (int i = 0; i < 256; i++) {   // (MAME's: bias 64, gain 51)
		const double v = ((double)i - 64.0) * 255.0 / 191.0;
		s_gamma[i] = (uint8_t)(v > 0.0 ? v : 0.0);
	}
	m2v->crtc_x = 90;   // (MAME's renderer before the registers are written)
	m2v->crtc_y = -8;
	m2v_reset();
	return 0;
}

void m2v_exit(void)
{
	free(m2v);
	free(s_under);
	free(s_over);
	free(s_lines);
	s_under = s_over = NULL;
	s_lines = NULL;
	free(D);
	free(d_poly);
	free(d_vert);
	free(d_yr);
	free(G);
	free(s_list);
	free(d_list);
	free(s_ran);
	s_ran = NULL;
	for (int i = 0; i < 2; i++) {
		if (s_shot[i])
			free(s_shot[i]->list);
		free(s_shot[i]);
		s_shot[i] = NULL;
	}
	s_list = d_list = NULL;
	free(m2v_out);
	free(s_dest);
	free(s_poly);
	free(s_vert);
	free(s_order);
	free(s_order2);
	free(s_tmp);
	free(s_key);
	free(Q);
	s_tmp = NULL;
	s_key = NULL;
	Q = NULL;
	m2v = NULL;
	D = NULL;
	d_poly = NULL;
	d_vert = NULL;
	d_yr = NULL;
	G = NULL;
	m2v_out = s_dest = s_order = s_order2 = NULL;
	s_poly = NULL;
	s_vert = NULL;
}

void m2v_reset(void)
{
	s_npoly = 0;
	d_list_no++;
	d_npoly = 0;
	d_drawn = d_new = s_fresh = d_sorted = s_again = 0;
	s_ran_n = 0;
	s_list->full = d_list->full = 0;
	for (int i = 0; i < 2; i++)
		s_shot[i]->full = s_shot[i]->list->full = 0;
	memset(m2v_tex_dirty, 1, sizeof(m2v_tex_dirty));
	memset(m2v_char_dirty, 1, sizeof(m2v_char_dirty));
	m2v_dirty = 0xff;
}

// (the state's block: struct geo_t in the order the first states had)
typedef struct {
	uint32_t mode;
	float matrix[12], focus[2], light[3], lod;
	material t;
	uint32_t ram0[0x8000], ram1[0x8000];
	int16_t viewport[4], center[4][2];
	plane clip[4][4];
	int32_t z_adjust;
	uint32_t master_z_clip;
	uint16_t texture_ram[0x10000];
	uint8_t log_ram[0x8000];
} geo_state;

static int geo_state_io(void *ctx, int load)
{
	geo_state *o = (geo_state *)calloc(1, sizeof(*o));
	if (!o)
		return -1;
#define GEO_FIELDS(X) X(mode, mode) X(matrix, x.matrix) X(focus, x.focus) X(light, x.light) X(lod, x.lod) X(t, t) X(ram0, ram0) \
	X(ram1, ram1) X(viewport, w.viewport) X(center, w.center) X(clip, w.clip) X(z_adjust, x.z_adjust) \
	X(master_z_clip, master_z_clip) X(texture_ram, texture_ram) X(log_ram, log_ram)
#define PUT(a, b) memcpy(&o->a, &G->b, sizeof(o->a));
#define GET(a, b) memcpy(&G->b, &o->a, sizeof(o->a));
	if (!load) {
		GEO_FIELDS(PUT)
	}
	const int rc = rbx_state_io(ctx, "m2geo", o, sizeof(*o));
	if (load && !rc) {
		GEO_FIELDS(GET)
	}
#undef PUT
#undef GET
#undef GEO_FIELDS
	free(o);
	return rc;
}

int m2v_state(void *ctx, int load)
{
	int rc = rbx_state_io(ctx, "m2v", m2v, sizeof(*m2v));
	if (!load) {
		m2v_geo_skip();
		G->master_z_clip = s_zclip;
	}
	rc |= geo_state_io(ctx, load);
	if (load)
		s_zclip = G->master_z_clip;
	if (load)   // (the polygons come again with the next display list)
		m2v_reset();
	return rc;
}
