#include "sampler.h"
#include "frontend/artwork.h"
#include "frontend/gamelist.h"
#include "frontend/video.h"
#include "frontend/avsnap.h"
#include "frontend/ltheme.h"

#include <math.h>
#include <png.h>
#include <stdio.h>
#include <jpeglib.h>
#include <stdlib.h>
#include <string.h>

#include <psp2/io/stat.h>
#include <psp2/io/fcntl.h>
#include <psp2/gxm.h>
#include <psp2/kernel/cpu.h>
#include <psp2/kernel/sysmem.h>
#include <psp2/kernel/threadmgr.h>
#include <vita2d.h>

#include "frontend/menu.h"
#include "frontend/neon.h"
#include "frontend/settings.h"
#include "frontend/core_api.h"
#include "platform/log.h"
#include "frontend/threads.h"
#include "platform/perf.h"

#define SCREEN_W 960
#define SCREEN_H 544
// the render thread's ring: shown n - depth, drawing n - 1 and n, and the GPU may read up to two swaps late. With the
// frame buffer (ADR-195) the emulation is one more frame ahead of what is drawn: frame n + 1 may be rendering while
// n - depth - 1 is still read, so 8 (was 4). ADR-595: the frame buffer's queue up to 3 frames (pdepth), each one more
// frame posted but not drawn yet: 8 + 2
#define NTEX     10

#define RENDER_PRIORITY   80
#define RENDER_STACK_SIZE (256 * 1024)

static vita2d_texture *s_tex[NTEX];
// Game draw buffer size and orientation (M92 320x240, other boards rbx_core_screen). Vertical games show the buffer rotated
static int s_gw = RBX_SCREEN_W, s_gh = RBX_SCREEN_H, s_gflags;
// the part of the buffer shown (a board may narrow its screen while running: System 32's 416 / 320 modes)
static volatile int s_vw = RBX_SCREEN_W, s_vh = RBX_SCREEN_H;
// quarter turns clockwise the buffer is shown with: the game's monitor (vertical, flipped) and Display > Rotate
static int s_rot;
int rbx_input_rot;
// the part of the buffer drawn (buffer pixels, before rotation): all of it, or one monitor of a cabinet of several
// (Display > Monitor), less the sides cut (Display > Crop: the picture's sides as shown, so across the buffer for a
// picture not turned, down it for one turned a quarter). Both the game's own (cfg/<set>_view.cfg), user 12-01
static void view_rect(int *x, int *y, int *w, int *h)
{
	const int n = RBX_SCREEN_ACROSS(s_gflags);
	*x = 0;
	*y = 0;
	*w = s_vw;
	*h = s_vh;
	if (n > 1 && g_settings.screen_sel > 0 && g_settings.screen_sel <= n) {
		*w = s_vw / n;
		*x = *w * (g_settings.screen_sel - 1);
	}
	const int c = RBX_CROP_PX(g_settings.crop);
	if (c > 0 && !(s_rot & 1) && *w > 4 * c) {
		*x += c;
		*w -= 2 * c;
	} else if (c > 0 && (s_rot & 1) && *h > 4 * c) {
		*y += c;
		*h -= 2 * c;
	}
}
static int view_w(void) { int x, y, w, h; view_rect(&x, &y, &w, &h); return w; }
static int view_h(void) { int x, y, w, h; view_rect(&x, &y, &w, &h); return h; }
#define DISP_W (s_rot & 1 ? view_h() : view_w()) // visible game screen (after rotation)
#define DISP_H (s_rot & 1 ? view_w() : view_h())
// the picture's shape (width over height, after rotation): its monitors side by side, each a 4:3 CRT (Darius, The Ninja
// Warriors: three, 4:1; Warrior Blade: two, 8:3), the part drawn of it (one monitor: 4:3; the sides cut: narrower).
// Turned a quarter, the inverse
static float pic_shape(void)
{
	int x, y, w, h;
	view_rect(&x, &y, &w, &h);
	const float s = 4.0f / 3.0f * RBX_SCREEN_ACROSS(s_gflags) * ((float)w / (float)s_vw) / ((float)h / (float)s_vh);
	return (s_rot & 1) ? 1.0f / s : s;
}
static void update_rotation(void)
{
	const int vert = (s_gflags & RBX_SCREEN_VERTICAL) != 0, flip = (s_gflags & RBX_SCREEN_FLIPPED) != 0;
	// vertical 90 degrees counter-clockwise, flipped 180, both 90 clockwise
	const int base = vert ? (flip ? 1 : 3) : (flip ? 2 : 0);
	rbx_input_rot = 0;
	switch (g_settings.rotate) {
	case RBX_ROT_OFF: s_rot = flip ? 2 : 0; break; // (the monitor's quarter turn left out, its flip kept)
	case RBX_ROT_VL: s_rot = (base + 1) & 3; rbx_input_rot = 90; break;
	case RBX_ROT_VR: s_rot = (base + 3) & 3; rbx_input_rot = 270; break;
	default: s_rot = base; break;
	}
}

void rbx_video_set_screen(int w, int h, int flags)
{
	s_gw = w;
	s_gh = h;
	s_vw = w;
	s_vh = h;
	s_gflags = flags;
}

void rbx_video_set_visible(int w, int h)
{
	if (w > 0 && w <= s_gw)
		s_vw = w;
	if (h > 0 && h <= s_gh)
		s_vh = h;
}
static void free_art(void);
static int s_pic_ok; // a game picture was drawn (rbx_video_picture_rect)
static float s_pic_x, s_pic_y, s_pic_w, s_pic_h;
static int s_cur; // texture to draw this time in single-thread mode

static SceUID s_render = -1;
static volatile int s_render_running;
static uint64_t s_rendered; // frames fully drawn by the render thread (updated atomically)
static int s_render_low;    // the render thread below the emulation thread on its core (rbx_render_by_emu)

// the GPU renderer's pictures (ST-V): NULL for every other board, and then nothing below changes
static RbxVideoExtFn s_ext;
void rbx_video_set_ext(RbxVideoExtFn fn) { s_ext = fn; }
// the texture of render sequence k: the GPU renderer's picture when it is one (filtered as the options say), else the
// CPU texture as always. ef->tex NULL: the CPU texture
static vita2d_texture *frame_tex(uint64_t k, RbxVideoExtFrame *ef)
{
	ef->tex = NULL;
	if (s_ext && s_ext(k, ef) && ef->tex) {
		vita2d_texture *t = (vita2d_texture *)ef->tex;
		const SceGxmTextureFilter f = (g_settings.filter == RBX_FILTER_POINT)
			? SCE_GXM_TEXTURE_FILTER_POINT : SCE_GXM_TEXTURE_FILTER_LINEAR;
		vita2d_texture_set_filters(t, f, f);
		return t;
	}
	ef->tex = NULL;
	return s_tex[k % NTEX];
}

int rbx_video_init(void)
{
	for (int i = 0; i < NTEX; i++) {
		s_tex[i] = vita2d_create_empty_texture_format(s_gw, s_gh,
			SCE_GXM_TEXTURE_FORMAT_U5U6U5_RGB);
		if (!s_tex[i])
			return -1;
	}
	rbx_video_apply_settings();
	s_cur = 0;
	return 0;
}

// Scanlines: an 8px-wide translucent texture overlaid on the game screen.
// - CRT Soft : averages, over the span each screen line covers, a cos curve darkest at game line borders.
//              Even with one game line = 2.27 screen pixels, soft borders hide thickness differences
// - CRT Sharp: computes the position within the game line per screen line and darkens the lower half (dot filter)
// - 2/3/4px  : fixed spacing in screen pixels (independent of game lines, fully uniform)
static vita2d_texture *s_scan;
static int s_scan_w = 8, s_scan_h, s_scan_type = -1, s_scan_strength = -1, s_scan_dest_h;

// Integer: the largest whole-number scale that fits, the same across and down (as ReST-V; usually 2x, 3x for the small
// screens). A board drawing each pixel twice across (Sega System 1/2: 512 x 224; a game pixel under 0.7 of its height
// wide on the 4:3 CRT, or over 1.43 turned a quarter) takes the largest scale down and the whole number nearest to its
// pixels' shape across: 512 x 448, not 512 x 224 (v0.16.87 rounded every game's width up: 256 x 224 went 3x wide).
// A cabinet of several monitors side by side takes their shape (pic_shape): Darius / The Ninja Warriors' 864 x 224 is
// three 288 x 224 4:3 screens, square pixels near enough (par 1.04): 1x / 1x = 864 x 224 (it was 864 x 448, treated as
// one 4:3 screen: twice too tall). Warrior Blade's 640 x 240 (Darius II dual: 640 x 232) is two 320 x 240 screens, par
// 1.0 (1.03): 1x / 1x as well, the shape kept exactly; 2x down would need 2x across, past 960
static void int_scales(int *kx, int *ky)
{
	*kx = *ky = 1;
	if (DISP_W <= 0 || DISP_H <= 0)
		return;
	const int kw = SCREEN_W / DISP_W, kh = SCREEN_H / DISP_H;
	const float shape = pic_shape();
	const float par = shape * (float)DISP_H / (float)DISP_W;   // (a game pixel's width over its height on the CRT)
	if (par < 0.7f || par > 1.43f) {
		*ky = kh;
		*kx = (int)(kh * par + 0.5f);
		if (*kx > kw)
			*kx = kw;
	} else
		*kx = *ky = kw < kh ? kw : kh;
	if (*kx < 1)
		*kx = 1;
	if (*ky < 1)
		*ky = 1;
}
static int int_scale_x(void) { int kx, ky; int_scales(&kx, &ky); return kx; }
static int int_scale_y(void) { int kx, ky; int_scales(&kx, &ky); return ky; }

static int lay_active(void);
static void pic_rect(float *px, float *py, float *pw, float *ph, int lay);
// the scanlines' size: the game picture's as drawn (draw_scaled; with MAME artwork the layout's screen, user 12-02:
// lines made for another height and stretched to it beat unevenly)
static void dest_size(int *dw, int *dh)
{
	float x, y, w, h;
	pic_rect(&x, &y, &w, &h, lay_active());
	*dw = (int)(w + 0.5f);
	*dh = (int)(h + 0.5f);
	if (*dw < 1) *dw = 1;
	if (*dh < 1) *dh = 1;
}

// the grid's darkness at screen pixel i of n showing m game pixels: a narrow dark band at each game pixel's edge,
// averaged over the screen pixel (8 samples), so a scale that is not whole still gives even lines
static float grid_dark(int i, int n, int m)
{
	if ((float)n < (float)m * 1.8f)   // (under about 2x a line every pixel or so: only a beat, none that way)
		return 0.0f;
	float d = 0.0f;
	for (int k = 0; k < 8; k++) {
		const float u = ((float)i + (k + 0.5f) / 8.0f) * (float)m / (float)n;
		const float f = u - floorf(u);
		const float e = f < 0.5f ? f : 1.0f - f;   // (distance to the edge, game pixels)
		d += e < 0.12f ? 1.0f : e < 0.22f ? (0.22f - e) / 0.10f : 0.0f;
	}
	return d / 8.0f;
}

static void build_scanlines(void)
{
	int dw, dh;
	dest_size(&dw, &dh);
	// (a picture turned a quarter has vertical game lines: no lines then; the grid goes both ways, it stays)
	const int type = (s_rot & 1) && g_settings.scan_type != RBX_SCAN_GRID ? RBX_SCAN_OFF : g_settings.scan_type;
	const int strength = g_settings.scan_strength, gw = type == RBX_SCAN_GRID ? dw : 8;
	if (type == s_scan_type && strength == s_scan_strength && dh == s_scan_dest_h && gw == s_scan_w)
		return;
	if (s_scan) {
		vita2d_wait_rendering_done(); // the GPU may still be reading
		vita2d_free_texture(s_scan);
		s_scan = NULL;
	}
	s_scan_type = type;
	s_scan_strength = strength;
	s_scan_dest_h = dh;
	s_scan_w = gw;
	if (type == RBX_SCAN_OFF) // (a picture turned a quarter has vertical game lines: no overlay, see type above)
		return;

	static const float alpha[RBX_SCAN_STRENGTH_COUNT] = { 70.0f, 120.0f, 175.0f };
	const float a = alpha[strength];
	const int h = dh;
	s_scan = vita2d_create_empty_texture(gw, h);
	if (!s_scan)
		return;
	vita2d_texture_set_filters(s_scan, SCE_GXM_TEXTURE_FILTER_POINT, SCE_GXM_TEXTURE_FILTER_POINT);
	s_scan_h = h;

	uint32_t *p = (uint32_t *)vita2d_texture_get_datap(s_scan);
	const unsigned stride = vita2d_texture_get_stride(s_scan) / 4;
	const float pi2 = 6.2831853f;
	if (type == RBX_SCAN_GRID) {   // (as the CRT pictures of issue #33: a thin dark line between game lines and columns)
		float *col = (float *)malloc(sizeof(float) * (size_t)(gw > h ? gw : h));
		if (!col)
			return;
		for (int x = 0; x < gw; x++)
			col[x] = grid_dark(x, gw, DISP_W);
		for (int y = 0; y < h; y++) {
			const float row = grid_dark(y, h, DISP_H);
			for (int x = 0; x < gw; x++) {
				const float dark = 1.0f - (1.0f - row) * (1.0f - col[x] * 0.7f);   // (columns lighter, as a slot mask)
				p[y * stride + x] = RGBA8(0, 0, 0, (uint8_t)(a * dark + 0.5f));
			}
		}
		free(col);
		return;
	}
	for (int y = 0; y < h; y++) {
		float dark = 0.0f; // 0~1
		switch (type) {
		case RBX_SCAN_CRT_SOFT: {
			// Darkness at game line position u: d(u) = (cos(2πu)+1)/2 (1 at line border, 0 at center).
			// Average over [u0,u1] covered by screen line y = (F(u1)-F(u0))/(u1-u0), F(u) = u/2 + sin(2πu)/(4π)
			const float u0 = (float)y * DISP_H / h, u1 = (float)(y + 1) * DISP_H / h;
			const float F0 = u0 * 0.5f + sinf(pi2 * u0) / (2.0f * pi2);
			const float F1 = u1 * 0.5f + sinf(pi2 * u1) / (2.0f * pi2);
			dark = (F1 - F0) / (u1 - u0);
			break;
		}
		case RBX_SCAN_CRT_SHARP: {
			float pos = (y + 0.5f) * DISP_H / h;
			dark = (pos - (int)pos) >= 0.5f ? 1.0f : 0.0f;
			break;
		}
		case RBX_SCAN_PX2: dark = (y % 2) == 1; break;
		case RBX_SCAN_PX3: dark = (y % 3) == 2; break;
		case RBX_SCAN_PX4: dark = (y % 4) == 3; break;
		}
		const uint32_t c = RGBA8(0, 0, 0, (uint8_t)(a * dark + 0.5f));
		for (int x = 0; x < 8; x++)
			p[y * stride + x] = c;
	}
}

void rbx_video_apply_settings(void)
{
	update_rotation();
	SceGxmTextureFilter f = (g_settings.filter == RBX_FILTER_POINT)
		? SCE_GXM_TEXTURE_FILTER_POINT : SCE_GXM_TEXTURE_FILTER_LINEAR;
	for (int i = 0; i < NTEX; i++)
		if (s_tex[i])
			vita2d_texture_set_filters(s_tex[i], f, f);
	build_scanlines();
}

void rbx_video_fini(void)
{
	rbx_video_stop_render_thread();
	vita2d_wait_rendering_done();
	for (int i = 0; i < NTEX; i++) {
		if (s_tex[i])
			vita2d_free_texture(s_tex[i]);
		s_tex[i] = NULL;
	}
	if (s_scan)
		vita2d_free_texture(s_scan);
	s_scan = NULL;
	s_scan_type = s_scan_strength = s_scan_dest_h = -1;
	free_art();
	s_pic_ok = 0;
}

// --- Border outside the screen (Display > Border) ---
// Artwork: user-supplied full-screen background ux0:data/rebox/artwork/<game>.png (.jpg, .bmp), stretched to the screen.
// <game> = ROM set name, else the parent set name. No artwork ships with the app (copyright). Without it, solid Border Color
static vita2d_texture *s_art;

static vita2d_texture *load_art_file(const char *name)
{
	char path[160];
	snprintf(path, sizeof(path), RBX_DATA_DIR "artwork/%s.png", name);
	vita2d_texture *t = vita2d_load_PNG_file(path);
	if (!t) {
		snprintf(path, sizeof(path), RBX_DATA_DIR "artwork/%s.jpg", name);
		t = vita2d_load_JPEG_file(path);
	}
	if (!t) {
		snprintf(path, sizeof(path), RBX_DATA_DIR "artwork/%s.bmp", name);
		t = vita2d_load_BMP_file(path);
	}
	return t;
}

static uint8_t *load_png_rgba(const char *path, int *w, int *h)
{
	png_image img;
	memset(&img, 0, sizeof(img));
	img.version = PNG_IMAGE_VERSION;
	if (!png_image_begin_read_from_file(&img, path))
		return NULL;
	img.format = PNG_FORMAT_RGBA;
	uint8_t *buf = (uint8_t *)malloc(PNG_IMAGE_SIZE(img));
	if (!buf || !png_image_finish_read(&img, NULL, buf, 0, NULL)) {
		free(buf);
		png_image_free(&img);
		return NULL;
	}
	*w = (int)img.width;
	*h = (int)img.height;
	return buf;
}

static vita2d_texture *s_marquee;
void rbx_video_set_marquee(const char *game, const char *parent)
{
	if (s_marquee) {
		vita2d_wait_rendering_done();
		vita2d_free_texture(s_marquee);
	}
	s_marquee = NULL;
	const char *names[2] = { game, parent };
	for (int k = 0; k < 2 && !s_marquee; k++) {   // (the list's "marquee", else marquee/<set>.png; the set's, else its parent's)
		char path[256];
		if (names[k] && rbx_gamelist_media(names[k], 0, path, sizeof(path))) {
			s_marquee = vita2d_load_PNG_file(path);
			if (!s_marquee) {
				const size_t l = strlen(path);
				if (l > 4 && path[l - 4] == '.') {
					strcpy(path + l - 3, "jpg");
					s_marquee = vita2d_load_JPEG_file(path);
				}
			}
		}
	}
	if (s_marquee)
		vita2d_texture_set_filters(s_marquee, SCE_GXM_TEXTURE_FILTER_LINEAR, SCE_GXM_TEXTURE_FILTER_LINEAR);
}
void rbx_video_set_preview(const char *game, const char *parent) { rbx_snap_request(game, parent); }
static float s_ui_hide;
void rbx_video_set_ui_hide(float h) { s_ui_hide = h < 0.0f ? 0.0f : h > 1.0f ? 1.0f : h; }
int rbx_video_preview_shown(void) { return rbx_snap_kind() != RBX_SNAP_NONE && rbx_snap_fade() > 0.0f; }
int rbx_video_preview_is_video(void) { return rbx_snap_kind() == RBX_SNAP_VIDEO; }
// the marquee at both sides of the picture, turned along them: its top towards the picture
static void draw_marquee(void)
{
	if (!s_marquee || s_pic_x < 32)
		return;
	const float w = (float)vita2d_texture_get_width(s_marquee), h = (float)vita2d_texture_get_height(s_marquee);
	const float col = (float)s_pic_x * 0.9f, sa = col / h, sb = (float)SCREEN_H * 0.9f / w, sc = sa < sb ? sa : sb;
	const float xr = (float)(s_pic_x + s_pic_w), cl = (float)s_pic_x * 0.5f, cr = xr + ((float)SCREEN_W - xr) * 0.5f;
	vita2d_draw_texture_scale_rotate(s_marquee, cl, SCREEN_H * 0.5f, sc, sc, 1.5707963f);
	vita2d_draw_texture_scale_rotate(s_marquee, cr, SCREEN_H * 0.5f, sc, sc, -1.5707963f);
}

// MAME artwork (issue #33, artwork.h): <folder>/<set>/default.lay and its pictures, in the Artwork folders chosen in
// Settings, then the data folder's artwork/. The view fitted to the screen keeping its shape; the game picture goes
// where its screens are, the pictures over it (a bezel) or under it. A folder with the picture but no usable layout
// (an empty default.lay, bezel.png only): the picture over the whole view, the game at its own shape in the middle
typedef struct { int x0, y0, x1, y1; } ArtHole;

static struct {
	int n, auto_screen;
	vita2d_texture *tex[RBX_LAY_IMAGES];
	int over[RBX_LAY_IMAGES];
	ArtHole hole[RBX_LAY_IMAGES];
	float x[RBX_LAY_IMAGES], y[RBX_LAY_IMAGES], w[RBX_LAY_IMAGES], h[RBX_LAY_IMAGES];
	float sx, sy, sw, sh;   // the screens on the Vita screen
	float vx, vy, vw, vh;   // the view on the Vita screen (auto_screen: the game picture fitted to it)
} s_lay;

static void free_lay(void)
{
	if (s_lay.n)
		vita2d_wait_rendering_done();
	for (int i = 0; i < s_lay.n; i++)
		if (s_lay.tex[i])
			vita2d_free_texture(s_lay.tex[i]);
	memset(&s_lay, 0, sizeof(s_lay));
}

// Find a transparent opening through the center of a bezel. Leave a texel at
// each edge so skipping the opening also preserves bilinear filtering.
static ArtHole bezel_hole(const uint8_t *pixels, int w, int h)
{
	ArtHole best = { 0 };
	int left = 0, right = w, area = 0;
	const int mid = w / 2;
	for (int y = 0; y <= (h - 1) / 2; y++) {
		const int rows[] = { (h - 1) / 2 - y, h / 2 + y };
		for (int i = 0; i < 2; i++) {
			const uint8_t *p = pixels + (size_t)rows[i] * w * 4;
			if (p[mid * 4 + 3])
				return best;
			for (int x = mid - 1; x >= left; x--)
				if (p[x * 4 + 3]) {
					left = x + 1;
					break;
				}
			for (int x = mid + 1; x < right; x++)
				if (p[x * 4 + 3]) {
					right = x;
					break;
				}
		}
		const int width = right - left - 2, height = rows[1] - rows[0] - 1;
		if (width <= 0)
			break;
		if (height > 0 && width * height > area && width * height >= w * h / 8) {
			best = (ArtHole){ left + 1, rows[0] + 1, right - 1, rows[1] };
			area = width * height;
		}
	}
	return best;
}

// a picture of the layout (dir/file), scaled to w x h on the CPU (the Bezel Project's are 1920 x 1080)
static vita2d_texture *lay_texture(const char *dir, const char *file, int w, int h, ArtHole *hole)
{
	char path[320];
	snprintf(path, sizeof(path), "%s%s", dir, file);
	int pw, ph;
	uint8_t *src = load_png_rgba(path, &pw, &ph);
	if (!src)
		return NULL;
	uint8_t *px = (pw == w && ph == h) ? src : rbx_art_scale(src, pw, ph, w, h);
	vita2d_texture *t = px ? vita2d_create_empty_texture(w, h) : NULL;
	if (t) {
		uint8_t *d = (uint8_t *)vita2d_texture_get_datap(t);
		const unsigned stride = vita2d_texture_get_stride(t);
		for (int y = 0; y < h; y++)
			memcpy(d + (size_t)y * stride, px + (size_t)y * w * 4, (size_t)w * 4);
		vita2d_texture_set_filters(t, SCE_GXM_TEXTURE_FILTER_LINEAR, SCE_GXM_TEXTURE_FILTER_LINEAR);
		if (hole)
			*hole = bezel_hole(px, w, h);
	}
	if (px != src)
		free(px);
	free(src);
	return t;
}

// the layout in dir<name>/ (dir ends in "/" or ":"). 1 when loaded
static int load_lay(const char *dir, const char *name)
{
	char d[256], path[320];
	snprintf(d, sizeof(d), "%s%s/", dir, name);
	snprintf(path, sizeof(path), "%sdefault.lay", d);
	rbx_lay lay;
	int ok = 0;
	FILE *f = fopen(path, "rb");
	if (f) {
		char *xml = (char *)malloc(256 * 1024);
		if (xml) {
			const size_t n = fread(xml, 1, 256 * 1024 - 1, f);
			xml[n] = 0;
			ok = rbx_lay_parse(xml, &lay);
			free(xml);
		}
		fclose(f);
	}
	if (!ok) {   // (no layout, or an empty one: bezel.png over the whole 16:9 view)
		snprintf(path, sizeof(path), "%sbezel.png", d);
		SceIoStat st;
		if (sceIoGetstat(path, &st) < 0)
			return 0;
		memset(&lay, 0, sizeof(lay));
		lay.view.x1 = lay.screen.x1 = 16.0f;
		lay.view.y1 = lay.screen.y1 = 9.0f;
		lay.nscreen = lay.nimg = 1;
		lay.img[0].b = lay.view;
		strcpy(lay.img[0].file, "bezel.png");
		lay.img[0].over = 1;
		s_lay.auto_screen = 1;
	}
	const float vw = lay.view.x1 - lay.view.x0, vh = lay.view.y1 - lay.view.y0;
	const float k = (float)SCREEN_W / vw < (float)SCREEN_H / vh ? (float)SCREEN_W / vw : (float)SCREEN_H / vh;
	const float ox = ((float)SCREEN_W - vw * k) * 0.5f - lay.view.x0 * k, oy = ((float)SCREEN_H - vh * k) * 0.5f - lay.view.y0 * k;
	s_lay.vx = ox + lay.view.x0 * k;
	s_lay.vy = oy + lay.view.y0 * k;
	s_lay.vw = vw * k;
	s_lay.vh = vh * k;
	s_lay.sx = ox + lay.screen.x0 * k;
	s_lay.sy = oy + lay.screen.y0 * k;
	s_lay.sw = (lay.screen.x1 - lay.screen.x0) * k;
	s_lay.sh = (lay.screen.y1 - lay.screen.y0) * k;
	for (int i = 0; i < lay.nimg; i++) {
		const rbx_box *b = &lay.img[i].b;
		const float x = ox + b->x0 * k, y = oy + b->y0 * k, w = (b->x1 - b->x0) * k, h = (b->y1 - b->y0) * k;
		int tw = (int)(w + 0.5f), th = (int)(h + 0.5f);
		if (tw < 1 || th < 1)
			continue;
		if (tw > 1920) tw = 1920;   // (larger than the screen: drawn scaled)
		if (th > 1088) th = 1088;
		ArtHole *hole = lay.img[i].over ? &s_lay.hole[s_lay.n] : NULL;
		vita2d_texture *t = lay_texture(d, lay.img[i].file, tw, th, hole);
		if (!t) {
			RBX_LOG("video: artwork %s%s not loaded", d, lay.img[i].file);
			continue;
		}
		const int j = s_lay.n++;
		s_lay.tex[j] = t;
		s_lay.over[j] = lay.img[i].over;
		s_lay.x[j] = x;
		s_lay.y[j] = y;
		s_lay.w[j] = w;
		s_lay.h[j] = h;
	}
	if (!s_lay.n) {
		s_lay.auto_screen = 0;
		return 0;
	}
	RBX_LOG("video: artwork %s (%d pictures%s), screen %.0f,%.0f %.0fx%.0f", d, s_lay.n,
		s_lay.auto_screen ? ", no layout" : "", s_lay.sx, s_lay.sy, s_lay.sw, s_lay.sh);
	return 1;
}

static int find_lay(const char *name)
{
	for (int i = 0; i < rbx_folder_count(RBX_FOLDER_ARTWORK); i++)
		if (load_lay(rbx_folder(RBX_FOLDER_ARTWORK, i), name))
			return 1;
	return load_lay(RBX_DATA_DIR "artwork/", name);
}

// the layout is used: Border Graphic, not Full screen, not with the Vita turned upright (user: none then), and the
// game picture of the layout screen's shape (a vertical game left lying, Rotation Off: none)
static int lay_active(void)
{
	if (!s_lay.n || g_settings.border != RBX_BORDER_ARTWORK || g_settings.aspect == RBX_ASPECT_FULL ||
		g_settings.rotate == RBX_ROT_VL || g_settings.rotate == RBX_ROT_VR)
		return 0;
	return s_lay.auto_screen || (s_lay.sw > s_lay.sh) == (pic_shape() > 1.0f);
}

void rbx_video_set_art(const char *game, const char *parent)
{
	free_art();
	if (find_lay(game) || (parent && find_lay(parent))) {
		build_scanlines();
		return;
	}
	s_art = load_art_file(game);
	if (!s_art && parent)
		s_art = load_art_file(parent);
	if (s_art)
		vita2d_texture_set_filters(s_art, SCE_GXM_TEXTURE_FILTER_LINEAR, SCE_GXM_TEXTURE_FILTER_LINEAR);
	if (!s_art)
		RBX_LOG("video: %s artwork missing (neon corridor)", game);
	build_scanlines();   // (the scanlines' size follows the picture's: a layout moves it)
}

static void free_art(void)
{
	free_lay();
	if (s_art) {
		vita2d_wait_rendering_done();
		vita2d_free_texture(s_art);
	}
	s_art = NULL;
}

static unsigned int border_color(void)
{
	static const unsigned int c[RBX_BCOL_COUNT] = {
		RGBA8(0x14, 0x18, 0x3C, 0xFF), RGBA8(0x28, 0x28, 0x2C, 0xFF), RGBA8(0x48, 0x10, 0x14, 0xFF),
		RGBA8(0x10, 0x34, 0x1C, 0xFF), RGBA8(0x2C, 0x14, 0x48, 0xFF), RGBA8(0x5A, 0x24, 0x18, 0xFF),
		RGBA8(0x00, 0x00, 0x00, 0xFF), RGBA8(0x18, 0x18, 0x1A, 0xFF), RGBA8(0x80, 0x84, 0x8C, 0xFF),   // black, charcoal, silver
		RGBA8(0xE8, 0xE8, 0xE8, 0xFF), RGBA8(0x14, 0x30, 0x80, 0xFF), RGBA8(0x30, 0x70, 0xA8, 0xFF),   // white, blue, sky
		RGBA8(0x0C, 0x4C, 0x50, 0xFF), RGBA8(0x48, 0x48, 0x14, 0xFF), RGBA8(0x0C, 0x24, 0x10, 0xFF),   // teal, olive, forest
		RGBA8(0x40, 0x28, 0x14, 0xFF), RGBA8(0x90, 0x48, 0x10, 0xFF), RGBA8(0x8C, 0x70, 0x18, 0xFF),   // brown, orange, gold
		RGBA8(0x80, 0x10, 0x10, 0xFF), RGBA8(0x30, 0x08, 0x14, 0xFF), RGBA8(0x9C, 0x40, 0x6C, 0xFF),   // red, wine, pink
		RGBA8(0x20, 0x10, 0x58, 0xFF),                                                                  // indigo
	};
	return c[g_settings.border_color];
}

// Fill outside the game area. Full screen has no outside
// the artwork's tint: Settings Display > Artwork opacity (issue #33: Off opaque, then 90% .. 10%)
static unsigned int art_tint(void)
{
	const int k = g_settings.art_opacity >= 0 && g_settings.art_opacity <= 9 ? g_settings.art_opacity : 0;
	return RGBA8(255, 255, 255, (unsigned)(255 * (10 - k) / 10));
}
static void draw_border(void)
{
	if (g_settings.border == RBX_BORDER_BLACK || g_settings.aspect == RBX_ASPECT_FULL)
		return;
	if (g_settings.border == RBX_BORDER_ARTWORK && s_art)   // (Graphic: the game's artwork, else the moving corridor)
		vita2d_draw_texture_scale(s_art, 0, 0, (float)SCREEN_W / vita2d_texture_get_width(s_art),
			(float)SCREEN_H / vita2d_texture_get_height(s_art));
	else if (g_settings.border == RBX_BORDER_ARTWORK)
		rbx_neon_draw(s_pic_x, s_pic_w, rbx_menu_accent()); // (no artwork of its own: the moving corridor)
	else
		vita2d_draw_rectangle(0, 0, SCREEN_W, SCREEN_H, border_color());
	if (g_settings.border == RBX_BORDER_MARQUEE)   // (the marquee on the border color; Graphic and Color without it)
		draw_marquee();
}

// (ADR-181) the corridor draw_border will draw (Graphic without artwork), from the last drawing's picture columns
void rbx_video_kick_border(void)
{
	if (s_pic_ok && g_settings.border == RBX_BORDER_ARTWORK && !s_art && !lay_active() && g_settings.aspect != RBX_ASPECT_FULL)
		rbx_neon_kick(s_pic_x, s_pic_w, rbx_menu_accent());
}

// the game picture on the screen: the Screen setting's size in the middle, or the MAME artwork's screen (lay)
static void pic_rect(float *px, float *py, float *pw, float *ph, int lay)
{
	float w, h;
	switch (g_settings.aspect) {
	case RBX_ASPECT_FULL: // stretch to full screen
		w = SCREEN_W;
		h = SCREEN_H;
		break;
	case RBX_ASPECT_INT2X: // integer scale (usually 2x, 640x480)
		w = (float)DISP_W * int_scale_x();
		h = (float)DISP_H * int_scale_y();
		break;
	default: // fit height 544 and keep 4:3 (3:4 when turned a quarter) -> 725x544 / 408x544; several monitors side by
		// side keep their shape (pic_shape), narrowed to 960 across: three 4:3 -> 960x240, two -> 960x360
		h = SCREEN_H;
		w = h * pic_shape();
		if (w > SCREEN_W) {
			w = SCREEN_W;
			h = w / pic_shape();
		}
		if (g_settings.aspect == RBX_ASPECT_WIDE)   // 14:9 (as ReST-V): half of 4:3's side bars filled (none left: as is)
			w = (w + SCREEN_W) * 0.5f;
		break;
	}
	float x = (SCREEN_W - w) * 0.5f, y = (SCREEN_H - h) * 0.5f;
	if (lay && s_lay.auto_screen) {   // (a picture without layout: the game at its own shape in the view's middle)
		h = s_lay.vh;
		w = h * pic_shape();
		if (w > s_lay.vw) {
			w = s_lay.vw;
			h = w / pic_shape();
		}
		x = s_lay.vx + (s_lay.vw - w) * 0.5f;
		y = s_lay.vy + (s_lay.vh - h) * 0.5f;
	} else if (lay) {
		x = s_lay.sx;
		y = s_lay.sy;
		w = s_lay.sw;
		h = s_lay.sh;
	}
	*px = x;
	*py = y;
	*pw = w;
	*ph = h;
}

static void draw_crosshairs(void);
static void draw_layout_art(int i)
{
	vita2d_texture *tex = s_lay.tex[i];
	const int w = vita2d_texture_get_width(tex), h = vita2d_texture_get_height(tex);
	const float x = s_lay.x[i], y = s_lay.y[i], sx = s_lay.w[i] / w, sy = s_lay.h[i] / h;
	const unsigned int tint = art_tint();
	const ArtHole hole = s_lay.hole[i];
	if (!hole.x1) {
		vita2d_draw_texture_tint_scale(tex, x, y, sx, sy, tint);
		return;
	}

	vita2d_draw_texture_tint_part_scale(tex, x, y, 0, 0, w, hole.y0, sx, sy, tint);
	vita2d_draw_texture_tint_part_scale(tex, x, y + hole.y1 * sy, 0, hole.y1, w, h - hole.y1, sx, sy, tint);
	vita2d_draw_texture_tint_part_scale(tex, x, y + hole.y0 * sy, 0, hole.y0, hole.x0, hole.y1 - hole.y0, sx, sy, tint);
	vita2d_draw_texture_tint_part_scale(tex, x + hole.x1 * sx, y + hole.y0 * sy, hole.x1, hole.y0,
		w - hole.x1, hole.y1 - hole.y0, sx, sy, tint);
}

static void draw_scaled(vita2d_texture *tex)
{
	float x, y, w, h;
	const int lay = lay_active();
	pic_rect(&x, &y, &w, &h, lay);
	s_pic_x = x;
	s_pic_y = y;
	s_pic_w = w;
	s_pic_h = h;
	s_pic_ok = 1;
	if (lay) {
		for (int i = 0; i < s_lay.n; i++)
			if (!s_lay.over[i])
				draw_layout_art(i);
	} else
		draw_border();
	int vx, vy, vw, vh;   // (the part of the buffer drawn: Display > Monitor, Crop)
	view_rect(&vx, &vy, &vw, &vh);
	if (!s_rot) {
		vita2d_draw_texture_part_scale(tex, x, y, vx, vy, vw, vh, w / vw, h / vh);
	} else {
		// turned clockwise by s_rot quarters around the picture centre; turned a quarter, the buffer width is the
		// screen height
		const float rad = 1.5707963f * s_rot;
		const float sx = (s_rot & 1) ? h / vw : w / vw, sy = (s_rot & 1) ? w / vh : h / vh;
		vita2d_draw_texture_part_scale_rotate(tex, x + w * 0.5f, y + h * 0.5f, vx, vy, vw, vh, sx, sy, rad);
	}
	if (s_scan)
		vita2d_draw_texture_scale(s_scan, x, y, w / (float)s_scan_w, h / (float)s_scan_h);
	if (lay)
		for (int i = 0; i < s_lay.n; i++)
			if (s_lay.over[i])
				draw_layout_art(i);
	draw_crosshairs();
}

// ---- light gun crosshairs (ReSys12 video_gl.c, ADR-425) ----
static int s_cross_on[2];
static float s_cross_x[2], s_cross_y[2];
void rbx_video_crosshair(int player, int on, float gx, float gy)
{
	if (player < 0 || player > 1)
		return;
	s_cross_on[player] = on;
	s_cross_x[player] = gx;
	s_cross_y[player] = gy;
}
// a game screen point (0..1 of the buffer's visible part) as a fraction of the picture shown, turned by s_rot (the
// shown part: Monitor, Crop); 0 when it is outside that part
static int game_to_pic(float gx, float gy, float *ax, float *ay)
{
	int vx, vy, vw, vh;
	view_rect(&vx, &vy, &vw, &vh);
	if (vw <= 0 || vh <= 0)
		return 0;
	const float u = (gx * (float)s_vw - (float)vx) / (float)vw, v = (gy * (float)s_vh - (float)vy) / (float)vh;
	*ax = s_rot == 1 ? 1.0f - v : s_rot == 2 ? 1.0f - u : s_rot == 3 ? v : u;
	*ay = s_rot == 1 ? u : s_rot == 2 ? 1.0f - v : s_rot == 3 ? 1.0f - u : v;
	return u >= 0.0f && u <= 1.0f && v >= 0.0f && v <= 1.0f;
}
int rbx_video_screen_to_game(float sx, float sy, float *gx, float *gy)
{
	if (!s_pic_ok || s_pic_w <= 0 || s_pic_h <= 0)
		return 0;
	const float ax = (sx - s_pic_x) / s_pic_w, ay = (sy - s_pic_y) / s_pic_h;   // (fraction of the picture shown)
	float u = ax, v = ay;   // (back through the rotation: the inverse of game_to_pic)
	if (s_rot == 1) { u = ay; v = 1.0f - ax; }
	else if (s_rot == 2) { u = 1.0f - ax; v = 1.0f - ay; }
	else if (s_rot == 3) { u = 1.0f - ay; v = ax; }
	int vx, vy, vw, vh;
	view_rect(&vx, &vy, &vw, &vh);
	*gx = ((float)vx + u * (float)vw) / (float)s_vw;
	*gy = ((float)vy + v * (float)vh) / (float)s_vh;
	return ax >= 0.0f && ax <= 1.0f && ay >= 0.0f && ay <= 1.0f;
}
// a cross with a gap in the middle, black outline: P1 red, P2 blue
static void draw_crosshairs(void)
{
	for (int p = 0; p < 2; p++) {
		float ax, ay;
		if (!s_cross_on[p] || !game_to_pic(s_cross_x[p], s_cross_y[p], &ax, &ay))
			continue;
		const float cx = s_pic_x + ax * s_pic_w, cy = s_pic_y + ay * s_pic_h, r = 14.0f, g = 4.0f, t = 1.5f;
		for (int pass = 0; pass < 2; pass++) {
			const float o = pass ? 0.0f : 1.5f;   // (the outline first)
			const unsigned int col = pass ? (p ? RGBA8(77, 153, 255, 255) : RGBA8(255, 51, 51, 255)) : RGBA8(0, 0, 0, 255);
			vita2d_draw_rectangle(cx - r - o, cy - t - o, (r - g) + 2 * o, 2 * (t + o), col);
			vita2d_draw_rectangle(cx + g - o, cy - t - o, (r - g) + 2 * o, 2 * (t + o), col);
			vita2d_draw_rectangle(cx - t - o, cy - r - o, 2 * (t + o), (r - g) + 2 * o, col);
			vita2d_draw_rectangle(cx - t - o, cy + g - o, 2 * (t + o), (r - g) + 2 * o, col);
		}
	}
}

int rbx_video_picture_rect(int *x, int *y, int *w, int *h)
{
	if (!s_pic_ok)
		return 0;
	*x = (int)s_pic_x;
	*y = (int)s_pic_y;
	*w = (int)s_pic_w;
	*h = (int)s_pic_h;
	return 1;
}

void *rbx_video_target(int *pitch_bytes)
{
	*pitch_bytes = (int)vita2d_texture_get_stride(s_tex[s_cur]);
	return vita2d_texture_get_datap(s_tex[s_cur]);
}

void rbx_video_draw(void)
{
	draw_scaled(s_tex[s_cur]);
	s_cur = (s_cur + 1) % 2;
}

void rbx_video_redraw(void)
{
	draw_scaled(s_tex[(s_cur + 1) % 2]);
}

static int render_thread(SceSize args, void *argp)
{
	(void)args;
	(void)argp;
	uint64_t k = 0;
	extern SceUID g_render_tid;
	extern volatile uint32_t g_core_wait_us[3];
	g_render_tid = sceKernelGetThreadId();
	while (s_render_running) {
		vita2d_texture *tex = s_tex[k % NTEX];
		uint64_t t0 = rbx_time_us();
		// Wait for frame k recorded by main, then draw it to the texture (including wait time)
		if (!rbx_core_render_frame(vita2d_texture_get_datap(tex), (int)vita2d_texture_get_stride(tex)))
			break;
		{   // busy time: without the wait for the frame
			const uint32_t w = g_core_wait_us[1], all = (uint32_t)(rbx_time_us() - t0);
			g_core_wait_us[1] = 0;
			rbx_perf_record(RBX_PERF_RENDER, all > w ? all - w : 0);
		}
		k++;
		__atomic_store_n(&s_rendered, k, __ATOMIC_RELEASE);
	}
	return sceKernelExitDeleteThread(0);
}

// CPU3 (shared with the system, about half a core for applications: ReST-V ADR-158) helps draw the frames of boards
// that split their drawing (rbx_render_help); it polls while there is nothing to do. The lowest user priority: at the
// render thread's priority it held the system off CPU3 and the whole Vita froze (2026-10-31)
#define CPU_MASK_USER_3 0x00080000
#define HELPER_PRIORITY 191
#define SOUND_PRIORITY_BELOW 90   // (the CPU1 helper: below the sound threads' 80, threads.c)
static SceUID s_helper = -1;
static volatile int s_helper_running, s_helper_paused;
static int helper_thread(SceSize args, void *argp)
{
	(void)args;
	(void)argp;
	while (s_helper_running)
		if (s_helper_paused || !rbx_render_help())
			sceKernelDelayThread(500);
	return sceKernelExitDeleteThread(0);
}
// A second drawing helper on CPU1 when the board asks (rbx_render_help_cpu1: heavy drawing, light CPU1 jobs), below the
// sound threads and one band at a time: what they leave of CPU1 draws bands. (Above them it held the sound back: frames
// of 30 ms. Taking bands until none was left it came late on boards whose CPU1 is busy: moomesa 60 -> 45 fps.)
// RBX_DATA_DIR "help1" = on for any board, "nohelp1" = off (testing). Scramble Spirits' heavy scene: 18.2 -> 16.7 ms
static SceUID s_helper1 = -1;
static int helper1_thread(SceSize args, void *argp)
{
	(void)args;
	(void)argp;
	while (s_helper_running)   // (one band at a time: the sound threads get CPU1 between them)
		if (s_helper_paused || !rbx_render_help_one(2))
			sceKernelDelayThread(500);
	return sceKernelExitDeleteThread(0);
}

// (another thread of CPU3 does the helping: threads.c rbx_aux3)
void rbx_video_pause_helper(int paused) { s_helper_paused = paused; }

int rbx_video_start_render_thread(void)
{
	rbx_set_render_thread(0); // (clears a stop and the frame counts of the last run)
	rbx_set_render_thread(1);
	s_render_running = 1;
	// (rbx_render_by_emu: on the emulation thread's core just below it, the board's drawing thread having CPU2 to
	// itself; below, its polls for the next frame take nothing from the emulation, which leaves it the core while it
	// waits: System 12, ADR-409. Called on the emulation thread)
	const int by_emu = rbx_render_by_emu();
	s_render_low = by_emu;
	int prio = RENDER_PRIORITY;
	if (by_emu) {
		const int me = sceKernelGetThreadCurrentPriority();
		prio = me > 0 && me < 191 ? me + 1 : 191;
	}
	s_render = sceKernelCreateThread("rbx_render", render_thread, prio, RENDER_STACK_SIZE,
		0, by_emu ? SCE_KERNEL_CPU_MASK_USER_0 : SCE_KERNEL_CPU_MASK_USER_2, NULL);
	if (s_render < 0) {
		RBX_LOG("video: render thread creation failed 0x%08x", s_render);
		s_render_running = 0;
		return -1;
	}
	sceKernelStartThread(s_render, 0, NULL);
	rbx_sampler_watch(s_render);
	if (by_emu)
		RBX_LOG("video: render thread started on CPU0 below the emulation (priority %d)", prio);
	else
		RBX_LOG("video: render thread started on CPU2");
	if (!rbx_render_can_help())
		return 0;
	// (CPU3 closed (a stock system): no helper. On CPU1 below the sound threads the bands it took came late and the
	// render thread waited for them: moomesa 60 -> 45 fps; the render thread and the waiting emulation draw them)
	if (!rbx_cpu3_usable()) {
		RBX_LOG("video: drawing helper off (CPU3 closed: the bands by the render thread and the waiting emulation)");
		return 0;
	}
	{	// (testing: RBX_DATA_DIR "nohelp3" = no drawing helper on CPU3)
		SceIoStat st;
		if (sceIoGetstat(RBX_DATA_DIR "nohelp3", &st) >= 0) {
			RBX_LOG("video: drawing helper off (nohelp3)");
			return 0;
		}
	}
	s_helper_running = 1;
	{
		SceIoStat st1;
		const int on = (rbx_render_help_cpu1() || sceIoGetstat(RBX_DATA_DIR "help1", &st1) >= 0) &&
		               sceIoGetstat(RBX_DATA_DIR "nohelp1", &st1) < 0;
		if (on) {
			s_helper1 = sceKernelCreateThread("rbx_rhelp1", helper1_thread, SOUND_PRIORITY_BELOW, 256 * 1024, 0,
			                                  SCE_KERNEL_CPU_MASK_USER_1, NULL);
			if (s_helper1 >= 0) {
				sceKernelStartThread(s_helper1, 0, NULL);
				rbx_sampler_watch(s_helper1);
				RBX_LOG("video: second drawing helper on CPU1");
			}
		}
	}
	s_helper = sceKernelCreateThread("rbx_rhelp", helper_thread, HELPER_PRIORITY, 256 * 1024, 0, CPU_MASK_USER_3, NULL);
	if (s_helper >= 0) {
		sceKernelStartThread(s_helper, 0, NULL);
		rbx_sampler_watch(s_helper);
		RBX_LOG("video: drawing helper started on CPU3");
	} else {
		RBX_LOG("video: drawing helper creation failed 0x%08x", s_helper);
		s_helper_running = 0;
	}
	return 0;
}

// (ADR-446) the board changed its mind about the render thread's core while running (rbx_render_by_emu: psxdrv moves
// it off the emulation thread's core when that core cannot fit both, System 10 MEM(P3)): the thread moved as it is,
// the priority first. Called on the emulation thread each frame
void rbx_video_render_follow(void)
{
	if (s_render < 0 || !s_render_running)
		return;
	const int by_emu = rbx_render_by_emu();
	if (by_emu == s_render_low)
		return;
	int prio = RENDER_PRIORITY;
	if (by_emu) {
		const int me = sceKernelGetThreadCurrentPriority();
		prio = me > 0 && me < 191 ? me + 1 : 191;
	}
	const int rp = sceKernelChangeThreadPriority(s_render, prio);
	const int ra = sceKernelChangeThreadCpuAffinityMask(s_render, by_emu ? SCE_KERNEL_CPU_MASK_USER_0 : SCE_KERNEL_CPU_MASK_USER_2);
	s_render_low = by_emu;
	RBX_LOG("video: render thread moved to %s (priority %d; 0x%08x 0x%08x)", by_emu ? "CPU0 below the emulation" : "CPU2",
		prio, (unsigned)rp, (unsigned)ra);
}

void rbx_video_stop_render_thread(void)
{
	if (s_render < 0)
		return;
	if (s_helper >= 0) {
		s_helper_running = 0;
		sceKernelWaitThreadEnd(s_helper, NULL, NULL);
		s_helper = -1;
	}
	if (s_helper1 >= 0) {
		s_helper_running = 0;
		sceKernelWaitThreadEnd(s_helper1, NULL, NULL);
		s_helper1 = -1;
	}
	s_render_running = 0;
	rbx_core_stop();
	sceKernelWaitThreadEnd(s_render, NULL, NULL);
	s_render = -1;
	rbx_set_render_thread(0);
}

// the last frame the render thread drew, as a PPM (log builds: switchtest play check)
void rbx_video_dump_rendered(const char *path)
{
	const uint64_t n = __atomic_load_n(&s_rendered, __ATOMIC_ACQUIRE);
	if (!n)
		return;
	RbxVideoExtFrame ef;
	vita2d_texture *t = frame_tex(n - 1, &ef);
	const uint16_t *px = (const uint16_t *)vita2d_texture_get_datap(t);
	const int stride = (int)vita2d_texture_get_stride(t) / 2;
	FILE *f = fopen(path, "wb");
	if (!f)
		return;
	fprintf(f, "P6 %d %d 255 ", s_gw, s_gh);
	uint8_t *row = (uint8_t *)malloc((size_t)s_gw * 3);
	for (int y = 0; row && y < s_gh; y++) {
		for (int x = 0; x < s_gw; x++) {
			if (ef.tex) {   // (the GPU picture, 0xAABBGGRR)
				const uint32_t c = (ef.pixels && x < ef.w && y < ef.h) ? ((const uint32_t *)ef.pixels)[y * (ef.stride / 4) + x] : 0;
				row[x * 3] = (uint8_t)c;
				row[x * 3 + 1] = (uint8_t)(c >> 8);
				row[x * 3 + 2] = (uint8_t)(c >> 16);
				continue;
			}
			const uint16_t c = px[y * stride + x];
			row[x * 3] = (uint8_t)((c >> 11) << 3);
			row[x * 3 + 1] = (uint8_t)(((c >> 5) & 63) << 2);
			row[x * 3 + 2] = (uint8_t)((c & 31) << 3);
		}
		fwrite(row, 3, (size_t)s_gw, f);
	}
	free(row);
	fclose(f);
}

// Take screenshot (issue #27): the game's last frame, the part shown, turned upright as the game's monitor stood (a
// vertical game stands, as MAME's snaps; Display > Rotate left out), as a JPEG at quality 80 in RBX_DATA_DIR
// screenshot/<set>.jpg, or <set>_1.jpg, <set>_2.jpg ... when taken. 0: saved (its path in out)
int rbx_video_screenshot(const char *set, char *out, int size)
{
	vita2d_texture *t;
	RbxVideoExtFrame ef;
	ef.tex = NULL;
	const uint64_t n = __atomic_load_n(&s_rendered, __ATOMIC_ACQUIRE);
	if (s_render_running && n)
		t = frame_tex(n - 1, &ef);
	else
		t = s_tex[(s_cur + 1) % 2];   // (single thread: rbx_video_draw moved s_cur past the one drawn)
	if (!t || !set || !set[0])
		return -1;
	vita2d_wait_rendering_done();
	const uint16_t *px = (const uint16_t *)vita2d_texture_get_datap(t);
	const int stride = (int)vita2d_texture_get_stride(t) / 2, vw = s_vw, vh = s_vh;
	// (a GPU picture, RGBA8)
	const uint32_t *px32 = ef.tex ? (const uint32_t *)ef.pixels : NULL;
	const int stride32 = ef.tex ? ef.stride / 4 : 0;
	if (ef.tex && !px32)
		return -1;
	const int vert = (s_gflags & RBX_SCREEN_VERTICAL) != 0, flip = (s_gflags & RBX_SCREEN_FLIPPED) != 0;
	const int q = vert ? (flip ? 1 : 3) : (flip ? 2 : 0);   // (quarter turns clockwise, as update_rotation's base)
	const int ow = (q & 1) ? vh : vw, oh = (q & 1) ? vw : vh;
	sceIoMkdir(RBX_DATA_DIR "screenshot", 0777);
	SceIoStat st;
	for (int i = 0; i < 1000; i++) {   // (the first free name)
		if (i)
			snprintf(out, (size_t)size, RBX_DATA_DIR "screenshot/%s_%d.jpg", set, i);
		else
			snprintf(out, (size_t)size, RBX_DATA_DIR "screenshot/%s.jpg", set);
		if (sceIoGetstat(out, &st) < 0)
			break;
		if (i == 999)
			return -1;
	}
	FILE *f = fopen(out, "wb");
	if (!f)
		return -1;
	uint8_t *row = (uint8_t *)malloc((size_t)ow * 3);
	if (!row) {
		fclose(f);
		sceIoRemove(out);
		return -1;
	}
	struct jpeg_compress_struct c;
	struct jpeg_error_mgr err;
	c.err = jpeg_std_error(&err);
	jpeg_create_compress(&c);
	jpeg_stdio_dest(&c, f);
	c.image_width = (JDIMENSION)ow;
	c.image_height = (JDIMENSION)oh;
	c.input_components = 3;
	c.in_color_space = JCS_RGB;
	jpeg_set_defaults(&c);
	jpeg_set_quality(&c, 80, TRUE);
	jpeg_start_compress(&c, TRUE);
	for (int oy = 0; oy < oh; oy++) {
		for (int ox = 0; ox < ow; ox++) {
			int sx, sy;
			switch (q) {
			case 1: sx = oy; sy = vh - 1 - ox; break;
			case 2: sx = vw - 1 - ox; sy = vh - 1 - oy; break;
			case 3: sx = vw - 1 - oy; sy = ox; break;
			default: sx = ox; sy = oy; break;
			}
			if (px32) {   // (the GPU picture, 0xAABBGGRR; outside its size black)
				const uint32_t p = (sx < ef.w && sy < ef.h) ? px32[sy * stride32 + sx] : 0;
				row[ox * 3] = (uint8_t)p;
				row[ox * 3 + 1] = (uint8_t)(p >> 8);
				row[ox * 3 + 2] = (uint8_t)(p >> 16);
				continue;
			}
			const uint16_t p = px[sy * stride + sx];
			const int r = p >> 11, g = (p >> 5) & 63, b = p & 31;
			row[ox * 3] = (uint8_t)(r << 3 | r >> 2);
			row[ox * 3 + 1] = (uint8_t)(g << 2 | g >> 4);
			row[ox * 3 + 2] = (uint8_t)(b << 3 | b >> 2);
		}
		JSAMPROW rp = row;
		jpeg_write_scanlines(&c, &rp, 1);
	}
	jpeg_finish_compress(&c);
	jpeg_destroy_compress(&c);
	free(row);
	const int bad = ferror(f);
	if (fclose(f) != 0 || bad) {
		sceIoRemove(out);
		return -1;
	}
	return 0;
}

void rbx_video_reset_rendered(void)
{
	__atomic_store_n(&s_rendered, 0, __ATOMIC_RELEASE);
}

void rbx_video_wait_rendered(uint64_t frame_n)
{
	while (__atomic_load_n(&s_rendered, __ATOMIC_ACQUIRE) < frame_n && s_render_running)
		sceKernelDelayThread(100);
}

void rbx_video_draw_rendered(uint64_t frame_n)
{
	if (frame_n == 0)
		return;
	// Wait until frame N-1 (= render sequence N-1) finishes. Usually already done
	// (the render thread below this one on its core, rbx_render_by_emu: asleep, a spin would hold it off for good)
	while (__atomic_load_n(&s_rendered, __ATOMIC_ACQUIRE) < frame_n && s_render_running)
		if (s_render_low)
			sceKernelDelayThread(50);
	RbxVideoExtFrame ef;
	draw_scaled(frame_tex(frame_n - 1, &ef));
}

uint32_t rbx_video_color(int r, int g, int b)
{
	return ((uint32_t)(r >> 3) << 11) | ((uint32_t)(g >> 2) << 5) | (uint32_t)(b >> 3);
}

// --- overlay layers ---
// the small layers' pool (user 11-25: snap videos gave no frame). A texture of its own takes a memory block, and blocks
// come in big steps (CDRAM 256 KB): the list's many small layers (rows, bars, 8-pixel edges) took ~15 MB of CDRAM.
// 11-23 moved them to uncached main memory blocks instead: the video decoder then gave no frame for every video of
// High profile (found by bisecting on the device). Now they share CDRAM blocks of 4 MB, cut in order (these textures
// live for the whole run)
#define TEX_POOL (4u * 1024 * 1024)
static uint8_t *s_pool;
static uint32_t s_pool_used = TEX_POOL;
static vita2d_texture *pool_texture(int w, int h)
{
	const uint32_t stride = (uint32_t)((w + 7) & ~7) * 4, size = (stride * (uint32_t)h + 255) & ~255u;
	if (size > TEX_POOL / 8)
		return NULL;   // (a big one: a block of its own)
	if (s_pool_used + size > TEX_POOL) {   // another pool block
		const SceUID uid = sceKernelAllocMemBlock("rbx_texpool", SCE_KERNEL_MEMBLOCK_TYPE_USER_CDRAM_RW, TEX_POOL, NULL);
		void *base = NULL;
		if (uid < 0 || sceKernelGetMemBlockBase(uid, &base) < 0)
			return NULL;
		if (sceGxmMapMemory(base, TEX_POOL, SCE_GXM_MEMORY_ATTRIB_RW) < 0) {
			sceKernelFreeMemBlock(uid);
			return NULL;
		}
		s_pool = (uint8_t *)base;
		s_pool_used = 0;
	}
	vita2d_texture *t = (vita2d_texture *)calloc(1, sizeof(vita2d_texture));
	if (!t)
		return NULL;
	if (sceGxmTextureInitLinear(&t->gxm_tex, s_pool + s_pool_used, SCE_GXM_TEXTURE_FORMAT_A8B8G8R8, (unsigned)w, (unsigned)h, 0) < 0) {
		free(t);
		return NULL;
	}
	t->data_UID = t->palette_UID = t->depth_UID = -1;   // (not vita2d's blocks: never given to vita2d_free_texture)
	s_pool_used += size;
	return t;
}

ReiTex *rbx_video_tex(int w, int h)
{
	vita2d_texture *t = pool_texture(w, h);
	if (!t)
		t = vita2d_create_empty_texture(w, h);
	if (!t)
		return NULL;
	vita2d_texture_set_filters(t, SCE_GXM_TEXTURE_FILTER_POINT, SCE_GXM_TEXTURE_FILTER_POINT);
	ReiTex *r = (ReiTex *)calloc(1, sizeof(ReiTex));
	if (!r) {
		if (t->data_UID >= 0)
			vita2d_free_texture(t);   // (a pool texture's memory stays in its pool)
		return NULL;
	}
	r->tex = t;
	r->data = (uint32_t *)vita2d_texture_get_datap(t);
	r->stride = (int)vita2d_texture_get_stride(t) / 4;
	r->w = w;
	r->h = h;
	memset(r->data, 0, (size_t)r->stride * h * 4);
	return r;
}

static struct { ReiTex *t; int x, y, w, h, rot; float a; } s_layer[RBX_NLAYER] = { { .a = 1 }, { .a = 1 }, { .a = 1 }, { .a = 1 },
	{ .a = 1 }, { .a = 1 }, { .a = 1 } };

// The canvases' textures hold premultiplied colours (ui.c paints that way), drawn with blend (ONE, ONE_MINUS_SRC_ALPHA):
// vita2d's texture programs again with that blend, put in place of vita2d's while the layers are drawn. (Before, ui_commit
// divided each pixel by its alpha for vita2d's straight-alpha blend: ~38 ms for a whole canvas on the device, the menu
// stuttered)
extern SceGxmFragmentProgram *_vita2d_textureFragmentProgram, *_vita2d_textureTintFragmentProgram;
extern const SceGxmProgram texture_f_gxp_start, texture_tint_f_gxp_start, texture_v_gxp_start;
static SceGxmFragmentProgram *s_pm_tex, *s_pm_tint, *s_keep_tex, *s_keep_tint;
static int s_pm_tried;
static void premul_begin(void)
{
	if (!s_pm_tried) {
		s_pm_tried = 1;
		SceGxmShaderPatcher *sp = vita2d_get_shader_patcher();
		SceGxmShaderPatcherId id_tex, id_tint;
		const SceGxmBlendInfo b = { .colorMask = SCE_GXM_COLOR_MASK_ALL, .colorFunc = SCE_GXM_BLEND_FUNC_ADD,
			.alphaFunc = SCE_GXM_BLEND_FUNC_ADD, .colorSrc = SCE_GXM_BLEND_FACTOR_ONE,
			.colorDst = SCE_GXM_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA, .alphaSrc = SCE_GXM_BLEND_FACTOR_ONE,
			.alphaDst = SCE_GXM_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA };
		if (sceGxmShaderPatcherRegisterProgram(sp, &texture_f_gxp_start, &id_tex) < 0 ||
			sceGxmShaderPatcherRegisterProgram(sp, &texture_tint_f_gxp_start, &id_tint) < 0 ||
			sceGxmShaderPatcherCreateFragmentProgram(sp, id_tex, SCE_GXM_OUTPUT_REGISTER_FORMAT_UCHAR4,
				SCE_GXM_MULTISAMPLE_NONE, &b, &texture_v_gxp_start, &s_pm_tex) < 0 ||
			sceGxmShaderPatcherCreateFragmentProgram(sp, id_tint, SCE_GXM_OUTPUT_REGISTER_FORMAT_UCHAR4,
				SCE_GXM_MULTISAMPLE_NONE, &b, &texture_v_gxp_start, &s_pm_tint) < 0) {
			s_pm_tex = s_pm_tint = NULL;
			RBX_LOG("video: premultiplied programs failed");
		}
	}
	s_keep_tex = _vita2d_textureFragmentProgram;
	s_keep_tint = _vita2d_textureTintFragmentProgram;
	if (s_pm_tex) {
		_vita2d_textureFragmentProgram = s_pm_tex;
		_vita2d_textureTintFragmentProgram = s_pm_tint;
	}
}
static void premul_end(void)
{
	_vita2d_textureFragmentProgram = s_keep_tex;
	_vita2d_textureTintFragmentProgram = s_keep_tint;
}
int rbx_video_premul(void)
{
	if (!s_pm_tried) { // (made at the first upload: every upload depends on them)
		premul_begin();
		premul_end();
	}
	return s_pm_tex != NULL;
}

void rbx_video_layer(int slot, ReiTex *t, int x, int y, int w, int h)
{
	if (slot < 0 || slot >= RBX_NLAYER)
		return;
	s_layer[slot].t = t;
	s_layer[slot].x = x;
	s_layer[slot].y = y;
	s_layer[slot].w = w;
	s_layer[slot].h = h;
}

void rbx_video_layer_alpha(int slot, float a)
{
	if (slot >= 0 && slot < RBX_NLAYER)
		s_layer[slot].a = a;
}

void rbx_video_layer_rot(int slot, int rot)
{
	if (slot >= 0 && slot < RBX_NLAYER)
		s_layer[slot].rot = rot & 3;
}

// the game list's rows hidden by h (0..1) between screen rows y0 and y1 (the Info over them, the corridor seen through)
static float s_list_hide;
static float s_ui_fade;   // (the list's UI faded away over the background snap: 0 shown .. 1 gone)
static int s_hide_y0, s_hide_y1;
void rbx_video_list_hide(float h, int y0, int y1)
{
	s_list_hide = h < 0.0f ? 0.0f : h > 1.0f ? 1.0f : h;
	s_hide_y0 = y0;
	s_hide_y1 = y1;
}
static ReiStrip s_strip[RBX_NSTRIP];
static int s_nstrip, s_strip_y0, s_strip_y1;
void rbx_video_strips(const ReiStrip *s, int n, int y0, int y1)
{
	if (n > RBX_NSTRIP)
		n = RBX_NSTRIP;
	for (int i = 0; i < n; i++)
		s_strip[i] = s[i];
	s_nstrip = n;
	s_strip_y0 = y0;
	s_strip_y1 = y1;
}

void rbx_video_strips_keep(int save)
{
	static ReiStrip kept[RBX_NSTRIP];
	static int kn, ky0, ky1;
	if (save) {
		memcpy(kept, s_strip, sizeof(kept));
		kn = s_nstrip;
		ky0 = s_strip_y0;
		ky1 = s_strip_y1;
		s_nstrip = 0;
	} else
		rbx_video_strips(kept, kn, ky0, ky1);
}

static const ReiTex *s_list_under;
void rbx_video_list_under(const ReiTex *t) { s_list_under = t; }
static int s_list_neon;   // (the game list: the neon corridor under its see-through background, user 11-22)
void rbx_video_list_neon(int on) { s_list_neon = on; rbx_neon_rotate(on); }

// the layout theme's pictures (rbx_video_list_images)
#define LIST_IMAGES 4
static vita2d_texture *s_limg[LIST_IMAGES];
static int s_limg_r[LIST_IMAGES][4], s_limg_z[LIST_IMAGES], s_nlimg;
static float s_limg_op[LIST_IMAGES] = { 1, 1, 1, 1 }, s_limg_opn[LIST_IMAGES] = { 1, 1, 1, 1 };
static float s_list_op = 1.0f;
void rbx_video_list_opacity(float op) { s_list_op = op < 0.0f ? 0.0f : op > 1.0f ? 1.0f : op; }
void rbx_video_list_image_ops(const float *ops, int n)
{
	for (int i = 0; i < LIST_IMAGES; i++)
		s_limg_opn[i] = ops && i < n ? ops[i] : 1.0f;
}
// a picture's colours multiplied by its alpha (the layers are drawn premultiplied: premul_begin)
void rbx_video_tex_premul(void *vt)
{
	vita2d_texture *t = (vita2d_texture *)vt;
	if (!t || vita2d_texture_get_format(t) != SCE_GXM_TEXTURE_FORMAT_U8U8U8U8_ABGR)
		return;
	const unsigned w = vita2d_texture_get_width(t), h = vita2d_texture_get_height(t), st = vita2d_texture_get_stride(t) / 4;
	uint32_t *p = (uint32_t *)vita2d_texture_get_datap(t);
	for (unsigned y = 0; y < h; y++, p += st)
		for (unsigned x = 0; x < w; x++) {
			const uint32_t c = p[x], a = c >> 24;
			if (a == 255)
				continue;
			p[x] = (a << 24) | (((c >> 16 & 0xFF) * a / 255) << 16) | (((c >> 8 & 0xFF) * a / 255) << 8) | ((c & 0xFF) * a / 255);
		}
}
void rbx_video_list_images(const char *const *paths, const unsigned char *const *pngs, const int *lens, const int (*rects)[4],
	const int *zs, int n)
{
	if (s_nlimg) {
		vita2d_wait_rendering_done();   // (the GPU done with them before they go)
		for (int i = 0; i < s_nlimg; i++)
			if (s_limg[i])
				vita2d_free_texture(s_limg[i]);
		s_nlimg = 0;
	}
	for (int i = 0; i < n && s_nlimg < LIST_IMAGES; i++) {
		vita2d_texture *t = pngs && pngs[i] ? vita2d_load_PNG_buffer(pngs[i]) : vita2d_load_PNG_file(paths[i]);
		(void)lens;
		if (!t) {
			RBX_LOG("video: theme picture %s not read", paths[i]);
			continue;
		}
		vita2d_texture_set_filters(t, SCE_GXM_TEXTURE_FILTER_LINEAR, SCE_GXM_TEXTURE_FILTER_LINEAR);
		rbx_video_tex_premul(t);
		s_limg[s_nlimg] = t;
		memcpy(s_limg_r[s_nlimg], rects[i], sizeof(s_limg_r[0]));
		s_limg_z[s_nlimg] = zs ? zs[i] : -10;
		s_limg_op[s_nlimg] = s_limg_opn[i];
		s_nlimg++;
	}
}
static void draw_list_image(int i)   // (premultiplied; faded out under the Info as the rows)
{
	const float tw = (float)vita2d_texture_get_width(s_limg[i]), th = (float)vita2d_texture_get_height(s_limg[i]);
	const int a8 = (int)((1.0f - s_list_hide) * s_limg_op[i] * (1.0f - s_ui_fade) * 255.0f + 0.5f);
	if (a8 > 0)
		vita2d_draw_texture_tint_scale(s_limg[i], (float)s_limg_r[i][0], (float)s_limg_r[i][1], (float)s_limg_r[i][2] / tw,
			(float)s_limg_r[i][3] / th, RGBA8(a8, a8, a8, a8));
}

static void draw_strips(int top)
{
	// (opaque; 11-22: the snap is in a box over the rows, not behind them; faded as the Info comes)
	const int a0 = (int)((1.0f - s_list_hide) * (1.0f - s_ui_fade) * 255.0f + 0.5f);
	if (a0 <= 0)
		return;
	// (user 11-22: the rows fade out at the area's top and bottom over FADE px, as the tab row at its ends: drawn there in
	// slices of growing opacity)
	enum { FADE = 20, SLICE = 2 };
	for (int i = 0; i < s_nstrip; i++) {
		const ReiStrip *s = &s_strip[i];
		if (s->top != top)
			continue;
		const int a8 = a0 * (255 - s->dim) / 255;   // (its own opacity: the rows', the boards column's)
		if (a8 <= 0)
			continue;
		const int cy0 = s->y1 > 0 ? s->y0 : s_strip_y0, cy1 = s->y1 > 0 ? s->y1 : s_strip_y1;   // (its rows: its own, else the list's)
		int y0 = s->y > cy0 ? s->y : cy0, y1 = s->y + s->t->h < cy1 ? s->y + s->t->h : cy1;
		if (y1 <= y0)
			continue;
		for (int e = 0; e < 2; e++) {   // the faded parts: top, bottom
			const int z0 = e ? cy1 - FADE : cy0, z1 = e ? cy1 : cy0 + FADE;
			const int f0 = y0 > z0 ? y0 : z0, f1 = y1 < z1 ? y1 : z1;
			for (int y = f0; y < f1; y += SLICE) {
				const int hh = y + SLICE < f1 ? SLICE : f1 - y;
				const float d = e ? (float)(cy1 - y) / FADE : (float)(y + hh - cy0) / FADE;
				const int b8 = (int)((float)a8 * (d > 1.0f ? 1.0f : d) + 0.5f);
				if (b8 > 0)
					vita2d_draw_texture_tint_part((vita2d_texture *)s->t->tex, s->x, y, 0, y - s->y, s->t->w, hh,
						RGBA8(b8, b8, b8, b8));
			}
			if (f1 > f0) {   // (the rest of the strip: past this zone)
				if (e == 0)
					y0 = f1;
				else
					y1 = f0;
			}
		}
		if (y1 <= y0)
			continue;
		if (a8 < 255)
			vita2d_draw_texture_tint_part((vita2d_texture *)s->t->tex, s->x, y0, 0, y0 - s->y, s->t->w, y1 - y0,
				RGBA8(a8, a8, a8, a8));
		else
			vita2d_draw_texture_part((vita2d_texture *)s->t->tex, s->x, y0, 0, y0 - s->y, s->t->w, y1 - y0);
	}
}

// the game list's snap (user 11-22): no longer behind the list, drawn in a box (the focused row, or the Info's) over the
// rows, with a black border. zoom 1: it fills the box (cut at the sides or top and bottom), 0: all of it in the box at
// its own shape (centred), between: in between (the Info's growing box). w <= 0: not drawn
static struct { float x, y, w, h, a, zoom; int y0, y1; } s_snap_box;
void rbx_video_snap_box(float x, float y, float w, float h, float a, float zoom, int clip_y0, int clip_y1)
{
	s_snap_box.x = x;
	s_snap_box.y = y;
	s_snap_box.w = w;
	s_snap_box.h = h;
	s_snap_box.a = a;
	s_snap_box.zoom = zoom;
	s_snap_box.y0 = clip_y0;
	s_snap_box.y1 = clip_y1;
}
// the game list's Info (user 11-22): a full-screen texture drawn once, shown over everything between rows y0 and y1 at
// opacity a (its fade is the GPU's), the snap's box over it
static const ReiTex *s_info_tex;
static float s_info_a;
static int s_info_y0, s_info_y1;
void rbx_video_info_overlay(const ReiTex *t, int y0, int y1, float a)
{
	s_info_tex = t;
	s_info_y0 = y0;
	s_info_y1 = y1;
	s_info_a = a;
}
// the UI theme's picture objects: the box art and the marquee in boxes of their own or on the snap's corner, and the
// layers' order (z): the snap's, the screen's canvas (ui) and the rows' (list)
static struct { int on; float x, y, w, h, a; int cover, border, z, attach, anchor; float size; int dx, dy; } s_obj[2];
static int s_snap_z = 1000, s_ui_z = 0, s_list_z = 10;
static int s_snap_border = 1;
static struct { float x, y, w, h; int ok; } s_snap_at;   // (where the snap was drawn last: attached objects go there)
void rbx_video_snap_border(int on) { s_snap_border = on; }
static struct { int w, pad; uint32_t fill, edge; } s_frame;
void rbx_video_snap_frame(int w, int pad, uint32_t fill, uint32_t edge)
{
	s_frame.w = w;
	s_frame.pad = pad;
	s_frame.fill = fill;
	s_frame.edge = edge;
}
void rbx_video_layers_z(int ui_z, int list_z, int snap_z)
{
	s_ui_z = ui_z;
	s_list_z = list_z;
	s_snap_z = snap_z;
}
void rbx_video_obj(int which, int on, float x, float y, float w, float h, float a, int cover, int border, int z, int attach,
	int anchor, float size, int dx, int dy)
{
	if (which < 0 || which > 1)
		return;
	s_obj[which].on = on;
	s_obj[which].x = x;
	s_obj[which].y = y;
	s_obj[which].w = w;
	s_obj[which].h = h;
	s_obj[which].a = a;
	s_obj[which].cover = cover;
	s_obj[which].border = border;
	s_obj[which].z = z;
	s_obj[which].attach = attach;
	s_obj[which].anchor = anchor;
	s_obj[which].size = size;
	s_obj[which].dx = dx;
	s_obj[which].dy = dy;
}
// a picture in a box: all of it (contain) or filling it (cover, cut at the sides), centred; a black edge when border
static void draw_in_box(vita2d_texture *t, float bx, float by, float bw, float bh, int cover, int border, int a8)
{
	const float tw = (float)vita2d_texture_get_width(t), th = (float)vita2d_texture_get_height(t);
	const float fit = bw / tw < bh / th ? bw / tw : bh / th, fill = bw / tw > bh / th ? bw / tw : bh / th;
	const float sc = cover ? fill : fit;
	const float dw = tw * sc < bw ? tw * sc : bw, dh = th * sc < bh ? th * sc : bh;
	const float dx = bx + (bw - dw) * 0.5f, dy = by + (bh - dh) * 0.5f;
	if (border)
		vita2d_draw_rectangle(dx - 2.0f, dy - 2.0f, dw + 4.0f, dh + 4.0f, RGBA8(0, 0, 0, a8));
	vita2d_texture_set_filters(t, SCE_GXM_TEXTURE_FILTER_LINEAR, SCE_GXM_TEXTURE_FILTER_LINEAR);
	vita2d_draw_texture_tint_part_scale(t, dx, dy, (tw - dw / sc) * 0.5f, (th - dh / sc) * 0.5f, dw / sc, dh / sc, sc, sc,
		RGBA8(a8, a8, a8, a8));
}
static void draw_obj(int which)
{
	vita2d_texture *t = s_obj[which].on ? rbx_snap_extra(which ? RBX_MEDIA_MARQUEE : RBX_MEDIA_BOXART) : NULL;
	const float a = s_obj[which].a * (1.0f - s_list_hide) * (1.0f - s_ui_fade);
	if (!t || a <= 0.0f)
		return;
	const int a8 = (int)(a * 255.0f + 0.5f);
	if (s_obj[which].attach && s_snap_at.ok) {   // on the snap's corner, its own shape
		const float tw = (float)vita2d_texture_get_width(t), th = (float)vita2d_texture_get_height(t);
		const float pw = s_snap_at.w, ph = s_snap_at.h;
		float w = pw * s_obj[which].size, sc = w / tw, h = th * sc;
		if (h > ph * 0.9f) {   // (a tall box art: as high as the picture at most)
			h = ph * 0.9f;
			sc = h / th;
			w = tw * sc;
		}
		const int right = !(s_obj[which].anchor & 1), bottom = s_obj[which].anchor < 2;
		const float x = right ? s_snap_at.x + pw - w + (float)s_obj[which].dx : s_snap_at.x - (float)s_obj[which].dx;
		const float y = bottom ? s_snap_at.y + ph - h + (float)s_obj[which].dy : s_snap_at.y - (float)s_obj[which].dy;
		if (s_obj[which].border)
			vita2d_draw_rectangle(x - 2.0f, y - 2.0f, w + 4.0f, h + 4.0f, RGBA8(0, 0, 0, a8));
		vita2d_texture_set_filters(t, SCE_GXM_TEXTURE_FILTER_LINEAR, SCE_GXM_TEXTURE_FILTER_LINEAR);
		vita2d_draw_texture_tint_scale(t, x, y, sc, sc, RGBA8(a8, a8, a8, a8));
	} else if (s_obj[which].w > 2.0f && s_obj[which].h > 2.0f)
		draw_in_box(t, s_obj[which].x, s_obj[which].y, s_obj[which].w, s_obj[which].h, s_obj[which].cover, s_obj[which].border, a8);
}
static vita2d_texture *s_blank;
static char s_blank_path[200] = "?";
void rbx_video_snap_blank(const char *path)   // (the game has no snap: this picture in the snap's box; NULL none)
{
	if (!strcmp(path ? path : "", s_blank_path))
		return;
	snprintf(s_blank_path, sizeof(s_blank_path), "%s", path ? path : "");
	if (s_blank) {
		vita2d_wait_rendering_done();
		vita2d_free_texture(s_blank);
		s_blank = NULL;
	}
	if (path && path[0] && (s_blank = vita2d_load_PNG_file(path)) != NULL) {
		vita2d_texture_set_filters(s_blank, SCE_GXM_TEXTURE_FILTER_LINEAR, SCE_GXM_TEXTURE_FILTER_LINEAR);
		rbx_video_tex_premul(s_blank);
	}
}
static void draw_snap_box(vita2d_texture *snap)
{
	int blank = 0;
	if (!snap && s_blank && rbx_snap_none()) {
		snap = s_blank;
		blank = 1;
	}
	if (!snap || s_snap_box.w <= 2.0f || s_snap_box.h <= 2.0f || s_snap_box.a <= 0.0f) {
		s_snap_at.ok = 0;
		return;
	}
	const float tw = (float)vita2d_texture_get_width(snap), th = (float)vita2d_texture_get_height(snap);
	const float fit = s_snap_box.w / tw < s_snap_box.h / th ? s_snap_box.w / tw : s_snap_box.h / th;
	const float cover = s_snap_box.w / tw > s_snap_box.h / th ? s_snap_box.w / tw : s_snap_box.h / th;
	// the scale across and down: Settings > Theme > Snap display (issue #27), else the theme's (between fit and cover)
	float sc = fit + (cover - fit) * s_snap_box.zoom, scy;
	switch (g_settings.snap_fit) {
	case RBX_SNAPFIT_ORIGINAL: sc = 1.0f; break;
	case RBX_SNAPFIT_ZOOM: sc = cover; break;
	case RBX_SNAPFIT_FIT: sc = fit; break;
	}
	scy = sc;
	if (g_settings.snap_fit == RBX_SNAPFIT_STRETCH) {
		sc = s_snap_box.w / tw;
		scy = s_snap_box.h / th;
	}
	// the picture's part in the box: its size on the screen, at most the box, centred
	const float dw = tw * sc < s_snap_box.w ? tw * sc : s_snap_box.w, dh = th * scy < s_snap_box.h ? th * scy : s_snap_box.h;
	float dx = s_snap_box.x + (s_snap_box.w - dw) * 0.5f, dy = s_snap_box.y + (s_snap_box.h - dh) * 0.5f;
	float sx0 = (tw - dw / sc) * 0.5f, sy0 = (th - dh / scy) * 0.5f, sw = dw / sc, sh = dh / scy;
	const float a = s_snap_box.a * (blank ? 1.0f : rbx_snap_fade()) * (1.0f - s_ui_fade);
	const int a8 = (int)(a * 255.0f + 0.5f);
	if (s_frame.w > 0 || (s_frame.fill >> 24)) {   // the theme's frame round the box (only with a picture: none without)
		const float p = (float)s_frame.pad, fw = (float)s_frame.w;
		const float fx = s_snap_box.x - p - fw, fy = s_snap_box.y - p - fw, fwd = s_snap_box.w + 2 * (p + fw), fht = s_snap_box.h + 2 * (p + fw);
		const uint32_t am = (uint32_t)a8 * 255u;
		const uint32_t fill = (s_frame.fill & 0xFFFFFFu) | ((((s_frame.fill >> 24) * (uint32_t)a8) / 255u) << 24);
		const uint32_t edge = (s_frame.edge & 0xFFFFFFu) | ((((s_frame.edge >> 24) * (uint32_t)a8) / 255u) << 24);
		(void)am;
		if (fill >> 24)
			vita2d_draw_rectangle(fx + fw, fy + fw, fwd - 2 * fw, fht - 2 * fw, fill);
		if (fw > 0 && (edge >> 24)) {
			vita2d_draw_rectangle(fx, fy, fwd, fw, edge);
			vita2d_draw_rectangle(fx, fy + fht - fw, fwd, fw, edge);
			vita2d_draw_rectangle(fx, fy + fw, fw, fht - 2 * fw, edge);
			vita2d_draw_rectangle(fx + fwd - fw, fy + fw, fw, fht - 2 * fw, edge);
		}
	}
	// the border (2 px, black: a video or a snap only), then the picture; both cut to the rows' area
	const int got = blank ? RBX_MEDIA_SNAP : rbx_snap_got();
	if (s_snap_border && got != RBX_MEDIA_BOXART && got != RBX_MEDIA_MARQUEE) {
		float by0 = dy - 2.0f, by1 = dy + dh + 2.0f;
		if (by0 < (float)s_snap_box.y0) by0 = (float)s_snap_box.y0;
		if (by1 > (float)s_snap_box.y1) by1 = (float)s_snap_box.y1;
		if (by1 > by0)
			vita2d_draw_rectangle(dx - 2.0f, by0, dw + 4.0f, by1 - by0, RGBA8(0, 0, 0, a8));
	}
	if (dy < (float)s_snap_box.y0) {
		const float cut = (float)s_snap_box.y0 - dy;
		sy0 += cut / scy;
		sh -= cut / scy;
		dy = (float)s_snap_box.y0;
	}
	if (dy + sh * scy > (float)s_snap_box.y1)
		sh = ((float)s_snap_box.y1 - dy) / scy;
	if (sh <= 0.0f || sw <= 0.0f) {
		s_snap_at.ok = 0;
		return;
	}
	vita2d_texture_set_filters(snap, SCE_GXM_TEXTURE_FILTER_LINEAR, SCE_GXM_TEXTURE_FILTER_LINEAR);
	vita2d_draw_texture_tint_part_scale(snap, dx, dy, sx0, sy0, sw, sh, sc, scy, RGBA8(a8, a8, a8, a8));
	s_snap_at.x = dx;
	s_snap_at.y = dy;
	s_snap_at.w = sw * sc;
	s_snap_at.h = sh * scy;
	s_snap_at.ok = !blank && (got == RBX_MEDIA_VIDEO || got == RBX_MEDIA_SNAP);   // (a box art shown as the snap: nothing on it)
}
// the theme's pictures and objects with z in [z0, z1), in z order (the snap among them unless the Info has it)
// the snap as the whole screen's background (UI theme "background_snap"), and the UI faded away over it (idle)
static struct { int on, cover, z; float a; } s_bgs;
void rbx_video_bg_snap(int on, int cover, float a, int z)
{
	s_bgs.on = on;
	s_bgs.cover = cover;
	s_bgs.a = a;
	s_bgs.z = z;
}
void rbx_video_ui_fade(float f) { s_ui_fade = f < 0.0f ? 0.0f : f > 1.0f ? 1.0f : f; }
static uint32_t ui_faded(uint32_t c)   // (a straight colour's alpha times what is left of the UI)
{
	return (c & 0xFFFFFFu) | (uint32_t)((float)(c >> 24) * (1.0f - s_ui_fade) + 0.5f) << 24;
}
static void draw_bg_snap(vita2d_texture *snap)
{
	const float a = s_bgs.a * rbx_snap_fade();
	if (!snap || a <= 0.0f)
		return;
	draw_in_box(snap, 0.0f, 0.0f, (float)SCREEN_W, (float)SCREEN_H, s_bgs.cover, 0, (int)(a * 255.0f + 0.5f));
}
static void draw_zband(int z0, int z1, vita2d_texture *snap, int snap_too)
{
	int zs[LIST_IMAGES + 4], ks[LIST_IMAGES + 4], n = 0;
	if (s_bgs.on && s_list_under)
		zs[n] = s_bgs.z, ks[n++] = 300;
	for (int i = 0; i < s_nlimg && s_list_under; i++)
		zs[n] = s_limg_z[i], ks[n++] = i;
	for (int o = 0; o < 2; o++)
		if (s_obj[o].on)
			zs[n] = s_obj[o].z, ks[n++] = 100 + o;
	if (snap_too)
		zs[n] = s_snap_z, ks[n++] = 200;
	for (int a = 1; a < n; a++)   // (a few: insertion sort, stable)
		for (int b = a; b > 0 && zs[b] < zs[b - 1]; b--) {
			int t = zs[b]; zs[b] = zs[b - 1]; zs[b - 1] = t;
			t = ks[b]; ks[b] = ks[b - 1]; ks[b - 1] = t;
		}
	for (int i = 0; i < n; i++) {
		if (zs[i] < z0 || zs[i] >= z1)
			continue;
		if (ks[i] == 300)
			draw_bg_snap(snap);
		else if (s_ui_fade >= 1.0f)
			continue;   // (the UI gone: the background snap alone)
		else if (ks[i] == 200)
			draw_snap_box(snap);
		else if (ks[i] >= 100)
			draw_obj(ks[i] - 100);
		else
			draw_list_image(ks[i]);
	}
}

static struct { ReiTex *t; float x, y, r, a; } s_fx[RBX_FX_LAYERS];
static int s_fx_ttl; // frames left: the menu calling this once a frame keeps it (a closed menu leaves nothing behind)
void rbx_video_touch_fx(int slot, ReiTex *t, float x, float y, float r, float a)
{
	if (slot < 0 || slot >= RBX_FX_LAYERS)
		return;
	s_fx[slot].t = t;
	s_fx[slot].x = x;
	s_fx[slot].y = y;
	s_fx[slot].r = r;
	s_fx[slot].a = a;
	s_fx_ttl = 3;
}
// the touch effect, over everything: light added to the picture (ONE, ONE of a premultiplied texture: its corners add
// nothing). vita2d's own additive mode goes by the texture's alpha and the tint program does not follow it
static SceGxmFragmentProgram *s_add_tint;
static void draw_touch_fx(void)
{
	if (s_fx_ttl <= 0 || !--s_fx_ttl)
		return;
	static int tried;
	if (!tried) {
		tried = 1;
		SceGxmShaderPatcher *sp = vita2d_get_shader_patcher();
		SceGxmShaderPatcherId id;
		const SceGxmBlendInfo b = { .colorMask = SCE_GXM_COLOR_MASK_ALL, .colorFunc = SCE_GXM_BLEND_FUNC_ADD,
			.alphaFunc = SCE_GXM_BLEND_FUNC_ADD, .colorSrc = SCE_GXM_BLEND_FACTOR_ONE, .colorDst = SCE_GXM_BLEND_FACTOR_ONE,
			.alphaSrc = SCE_GXM_BLEND_FACTOR_ZERO, .alphaDst = SCE_GXM_BLEND_FACTOR_ONE };
		if (sceGxmShaderPatcherRegisterProgram(sp, &texture_tint_f_gxp_start, &id) < 0 ||
			sceGxmShaderPatcherCreateFragmentProgram(sp, id, SCE_GXM_OUTPUT_REGISTER_FORMAT_UCHAR4, SCE_GXM_MULTISAMPLE_NONE, &b,
				&texture_v_gxp_start, &s_add_tint) < 0) {
			s_add_tint = NULL;
			RBX_LOG("video: additive program failed");
		}
	}
	if (!s_add_tint)
		return;
	SceGxmFragmentProgram *keep = _vita2d_textureTintFragmentProgram;
	_vita2d_textureTintFragmentProgram = s_add_tint;
	for (int k = 0; k < RBX_FX_LAYERS; k++) {
		if (!s_fx[k].t || s_fx[k].a <= 0.0f)
			continue;
		vita2d_texture *tex = (vita2d_texture *)s_fx[k].t->tex;
		const float sc = 2.0f * s_fx[k].r / (float)s_fx[k].t->w;
		const int a8 = (int)(s_fx[k].a * 255.0f + 0.5f);
		vita2d_draw_texture_tint_scale(tex, s_fx[k].x - s_fx[k].r, s_fx[k].y - s_fx[k].r, sc, sc, RGBA8(a8, a8, a8, a8));
	}
	_vita2d_textureTintFragmentProgram = keep;
}

static struct { int hdr, ft; uint32_t hfill, hline, ffill, fline; } s_band = { 48, 40, 0xC80E0608u, 0, 0xC80E0608u, 0 };
void rbx_video_list_bands(int hdr, uint32_t hfill, uint32_t hline, int ft, uint32_t ffill, uint32_t fline)
{
	s_band.hdr = hdr;
	s_band.hfill = hfill;
	s_band.hline = hline;
	s_band.ft = ft;
	s_band.ffill = ffill;
	s_band.fline = fline;
}
// the UI theme's own gradient (rbx_video_list_gradient): a small picture stretched over the screen, else the palette's
static vita2d_texture *s_grad;
void rbx_video_list_gradient(const uint32_t *stops, int n, int angle, int radial)
{
	if (s_grad) {
		vita2d_wait_rendering_done();
		vita2d_free_texture(s_grad);
		s_grad = NULL;
	}
	if (n < 2 || !(s_grad = vita2d_create_empty_texture(240, 136)))
		return;
	vita2d_texture_set_filters(s_grad, SCE_GXM_TEXTURE_FILTER_LINEAR, SCE_GXM_TEXTURE_FILTER_LINEAR);
	const unsigned st = vita2d_texture_get_stride(s_grad) / 4;
	uint32_t *p = (uint32_t *)vita2d_texture_get_datap(s_grad);
	const float a = (float)angle * 3.14159265f / 180.0f, dx = sinf(a), dy = cosf(a);   // (0: top to bottom)
	// (the screen's corners on the gradient's line: 0 at the first, 1 at the last)
	float lo = 1e9f, hi = -1e9f;
	for (int k = 0; k < 4; k++) {
		const float v = ((k & 1) ? 960.0f : 0.0f) * dx + ((k & 2) ? 544.0f : 0.0f) * dy;
		lo = v < lo ? v : lo;
		hi = v > hi ? v : hi;
	}
	for (int y = 0; y < 136; y++)
		for (int x = 0; x < 240; x++) {
			const float sx = (float)x * 4.0f + 2.0f, sy = (float)y * 4.0f + 2.0f;
			float t;
			if (radial) {   // (from the middle to the corners)
				const float ux = (sx - 480.0f) / 480.0f, uy = (sy - 272.0f) / 272.0f;
				t = sqrtf(ux * ux + uy * uy) / 1.41421356f;
			} else
				t = (sx * dx + sy * dy - lo) / (hi - lo > 1.0f ? hi - lo : 1.0f);
			t = t < 0.0f ? 0.0f : t > 1.0f ? 1.0f : t;
			const float f = t * (float)(n - 1);
			int i = (int)f;
			if (i >= n - 1)
				i = n - 2;
			const float u = f - (float)i;
			const uint32_t c0 = stops[i], c1 = stops[i + 1];
			uint32_t o = 0xFF000000u;
			for (int k = 0; k < 24; k += 8) {
				const float v0 = (float)(c0 >> k & 0xFF), v1 = (float)(c1 >> k & 0xFF);
				o |= (uint32_t)(v0 + (v1 - v0) * u + 0.5f) << k;
			}
			p[y * st + x] = o;
		}
}
static void draw_under_bg(const ReiTex *under)
{
	if (s_grad)
		vita2d_draw_texture_scale(s_grad, 0, 0, 4.0f, 4.0f);
	else
		vita2d_draw_texture_part_scale((vita2d_texture *)under->tex, 0, 0, 0, 0, 1, under->h, (float)SCREEN_W, 1.0f);
}
void rbx_video_draw_layers(void)
{
	static const int order[RBX_NLAYER] = { 5, 6, 4, 0, 1, 2, 3 }; // (medal panels and touch buttons under the menu layers)
	const ReiTex *const under = s_list_under;
	if (under && s_list_neon) {   // (before the premultiplied drawing, as beside a game)
		rbx_neon_draw(NEON_LIST_Y, NEON_LIST_H, rbx_menu_accent());
		// the header and the footer set apart from the list over the corridor (user 11-22): dark glass bands with a
		// thin line of the theme's colour on their inner edge
		// (the UI theme's: rbx_video_list_bands)
		const int hb = s_band.hdr, fb = SCREEN_H - s_band.ft;
		(void)hb;
		(void)fb;   // (the bands: drawn with the layers below, over any background, user 11-29)
	}
	if (under && s_nlimg && !s_list_neon)   // (the theme's pictures over its gradient: drawn with the layers, by z)
		draw_under_bg(under);
	premul_begin();
	vita2d_texture *const snap = rbx_snap_frame();
	for (int o = 0; o < RBX_NLAYER; o++) {
		const int k = order[o];
		const int snap_free = !s_info_tex || s_info_a <= 0.0f;   // (the Info shows the snap over itself)
		if (o == 3) {
			// (a still preview under the list: its opaque background, the picture, then slot 0 with a half see-through
			// background and opaque text; the same mix as the picture at 50% over an opaque list, text kept solid)
			if (under && !s_list_neon && !s_nlimg)   // (the neon corridor alone under the list: user 11-22, the gradient gone)
				draw_under_bg(under);
			draw_zband(-100000, s_ui_z, snap, snap_free);   // (the theme's layers under the screen's canvas)
			if (under) {   // (the header and footer bands: over the neon, the gradient, the theme's pictures under them)
				const int hb = s_band.hdr, fb = SCREEN_H - s_band.ft;
				if (hb > 0) {
					vita2d_draw_rectangle(0, 0, SCREEN_W, hb, ui_faded(s_band.hfill));
					vita2d_draw_rectangle(0, hb, SCREEN_W, 2, ui_faded(s_band.hline));
				}
				if (s_band.ft > 0) {
					vita2d_draw_rectangle(0, fb, SCREEN_W, SCREEN_H - fb, ui_faded(s_band.ffill));
					vita2d_draw_rectangle(0, fb - 2, SCREEN_W, 2, ui_faded(s_band.fline));
				}
			}
		}
		if (o == 4) {
			draw_zband(s_ui_z, s_list_z, snap, snap_free);   // (between the canvas and the rows)
			draw_strips(0); // (over slot 0, under the focus outline)
			// (over the rows: the snap in its row by default. From the higher of the two: a list z under ui_z drew the
			// pictures between them twice, the second time over the menus and dialogs, user 12-02 Midnight)
			draw_zband(s_list_z > s_ui_z ? s_list_z : s_ui_z, 100000, snap, snap_free);
		}
		const ReiTex *t = s_layer[k].t;
		if (!t)
			continue;
		vita2d_texture *tex = (vita2d_texture *)t->tex;
		const float a = s_layer[k].a * (k == 1 ? 1.0f - s_list_hide : 1.0f) *   // (the focus goes with the rows)
			(s_list_under && (k == 0 || k == 1) ? 1.0f - s_ui_fade : 1.0f);   // (the list's UI faded away over the background snap)
		if (a <= 0.0f)
			continue;
		const int a8 = (int)(a * 255.0f + 0.5f);
		const unsigned int col = RGBA8(a8, a8, a8, a8); // (premultiplied: the tint scales the colour too)
		const int rot = s_layer[k].rot, w = s_layer[k].w, h = s_layer[k].h;
		if (rot) { // turned: on screen h x w after a quarter turn, from x, y
			const float ow = (float)((rot & 1) ? h : w), oh = (float)((rot & 1) ? w : h);
			vita2d_draw_texture_part_tint_scale_rotate(tex, s_layer[k].x + ow * 0.5f, s_layer[k].y + oh * 0.5f, 0, 0, w, h,
				1.0f, 1.0f, 1.5707963f * rot, col);
		} else if (k == 0 && s_list_hide > 0.0f && s_layer[k].x == 0 && s_layer[k].y == 0) {
			// (the list's canvas under the Info: its header and footer as they are, the rows between them fading out)
			const int y0 = s_hide_y0, y1 = s_hide_y1, b8 = (int)((1.0f - s_list_hide) * a * 255.0f + 0.5f);
			vita2d_draw_texture_tint_part(tex, 0, 0, 0, 0, w, y0, col);
			if (b8 > 0)
				vita2d_draw_texture_tint_part(tex, 0, y0, 0, y0, w, y1 - y0, RGBA8(b8, b8, b8, b8));
			vita2d_draw_texture_tint_part(tex, 0, y1, 0, y1, w, h - y1, col);
		} else if (a < 1.0f)
			vita2d_draw_texture_tint_part(tex, s_layer[k].x, s_layer[k].y, 0, 0, w, h, col);
		else
			vita2d_draw_texture_part(tex, s_layer[k].x, s_layer[k].y, 0, 0, w, h);
	}
	draw_strips(1);   // (the ones over everything: the list's quick index over the focus)
	if (s_info_tex && s_info_a > 0.0f) {   // the Info over the list (between the header and the footer), its snap over it
		const int a8 = (int)(s_info_a * 255.0f + 0.5f);
		vita2d_draw_texture_tint_part((vita2d_texture *)s_info_tex->tex, 0, (float)s_info_y0, 0, (float)s_info_y0,
			(float)s_info_tex->w, (float)(s_info_y1 - s_info_y0), RGBA8(a8, a8, a8, a8));
		draw_snap_box(snap);
	}
	premul_end();
	draw_touch_fx();
}

void rbx_video_present(void)
{
	vita2d_start_drawing();
	vita2d_clear_screen();
	rbx_video_draw_layers();
	vita2d_end_drawing();
	vita2d_swap_buffers();
}

void rbx_video_present_dialog(void)
{
	vita2d_start_drawing();
	vita2d_clear_screen();
	rbx_video_draw_layers();
	vita2d_end_drawing();
	vita2d_common_dialog_update();
	vita2d_swap_buffers();
}

// the ROM loading screen's picture (user 11-22: its own, app0:loading.png; the LiveArea has another)
uint8_t *rbx_video_load_png(const char *path, int *w, int *h) { return load_png_rgba(path, w, h); }
uint8_t *rbx_video_load_bg(int *w, int *h)
{
	uint8_t *p = load_png_rgba("app0:loading.png", w, h);
	return p ? p : load_png_rgba("app0:sce_sys/livearea/contents/bg.png", w, h);
}

// the start splash (user 11-22): sce_sys/pic0.png over the whole screen (scaled to cover it, centred, filtered), shown
// until the menu draws its first frame; the system shows the same picture before the app runs. The ROM loading screen
// uses the LiveArea background (rbx_video_load_bg)
void rbx_video_splash(void)
{
	vita2d_texture *t = vita2d_load_PNG_file("app0:sce_sys/pic0.png");
	if (!t)
		return;
	vita2d_texture_set_filters(t, SCE_GXM_TEXTURE_FILTER_LINEAR, SCE_GXM_TEXTURE_FILTER_LINEAR);   // (smooth when scaled)
	const float tw = (float)vita2d_texture_get_width(t), th = (float)vita2d_texture_get_height(t);
	const float sx = SCREEN_W / tw, sy = SCREEN_H / th, sc = sx > sy ? sx : sy;
	for (int i = 0; i < 2; i++) {   // (both buffers: the screen keeps it whichever one is shown)
		vita2d_start_drawing();
		vita2d_clear_screen();
		vita2d_draw_texture_scale(t, (SCREEN_W - tw * sc) * 0.5f, (SCREEN_H - th * sc) * 0.5f, sc, sc);
		vita2d_end_drawing();
		vita2d_swap_buffers();
	}
	vita2d_wait_rendering_done();
	vita2d_free_texture(t);
}
