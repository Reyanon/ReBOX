// Drawing layer for menu, notices, FPS (ported from ReST-V vita/src/frontend/ui.h). Draws the system default PGF font
// (SceLibPgf) to a CPU canvas and uploads it to a vita2d texture drawn over the game screen (rbx_video_layer, a vita2d texture overlay).
#ifndef RBX_FRONTEND_UI_H
#define RBX_FRONTEND_UI_H

#include <stdint.h>

// color: 0xAABBGGRR (same layout as vita2d RGBA8)
#define UI_RGBA(r, g, b, a) ((uint32_t)(r) | ((uint32_t)(g) << 8) | ((uint32_t)(b) << 16) | ((uint32_t)(a) << 24))

typedef struct UiCanvas UiCanvas;

void ui_init(void);
void ui_fini(void);
// the UI's letters from a TTF / OTF file (a UI theme's), its size times scale, moved down by dy px; NULL or "": the
// system's font. Letters the file lacks come from the system's. 1 when it changed (what was drawn should be drawn again)
int ui_font_set(const char *path, float scale, int dy);
void ui_font_han_cn(int on); // Han letters drawn from the system's Chinese font first (a Chinese menu language)

// canvas: w×h at screen position x,y (overlay layer slot 0..3, higher number on top)
UiCanvas *ui_canvas(int slot, int x, int y, int w, int h);
void ui_canvas_move(UiCanvas *c, int x, int y);
// drawing limited to rows [y0, y1) (rect, line, circle, text; ui_clip_y(c, 0, h) = whole canvas)
void ui_clip_y(UiCanvas *c, int y0, int y1);
void ui_clip_x(UiCanvas *c, int x0, int x1);   // the columns rects are drawn in (0, w: all)
uint32_t *ui_pixels(UiCanvas *c);              // the canvas pixels (premultiplied, w x h)
int ui_canvas_w(const UiCanvas *c);             // its width and height
int ui_canvas_h(const UiCanvas *c);
// the texture last committed (NULL before the first commit). Slot -1 canvases are shown only through it (strips)
const struct ReiTex *ui_tex(UiCanvas *c);
void ui_clear(UiCanvas *c);                    // to transparent
void ui_touch(UiCanvas *c);                    // all of it changed (pixels written straight to ui_pixels)
void ui_touch_rect(UiCanvas *c, int x, int y, int w, int h); // that area changed (the same)
void ui_clear_rect(UiCanvas *c, int x, int y, int w, int h);
void ui_fill(UiCanvas *c, int x, int y, int w, int h, uint32_t col); // set to col (no blending)
void ui_set_rect(UiCanvas *c, int x, int y, int w, int h, uint32_t col); // set to col within the clip (no blending)
void ui_commit(UiCanvas *c);                   // show drawn content (from the next display)
void ui_hide(UiCanvas *c);                     // remove from screen
// the whole canvas copied into texture t of its size (its own textures left as they are): a canvas that draws pictures
// kept elsewhere (the theme store's cards)
void ui_commit_to(UiCanvas *c, struct ReiTex *t);

// drawing (coords inside the canvas, alpha blended)
void ui_rect(UiCanvas *c, int x, int y, int w, int h, uint32_t col);
// whole canvas from an RGBA image (stretched, nearest), colours times level / 256, opaque
void ui_image(UiCanvas *c, const uint8_t *rgba, int w, int h, unsigned level);
// canvas-sized premultiplied pixels (c->w x c->h) copied in: whole canvas, or one rectangle of it
void ui_blit(UiCanvas *c, const uint32_t *px);
void ui_blit_rect(UiCanvas *c, const uint32_t *px, int x, int y, int w, int h);
// rows of opaque colours: rows[y] is the colour of canvas row y (a vertical gradient without reading memory)
void ui_fill_rows(UiCanvas *c, const uint32_t *rows, int x, int y, int w, int h);
void ui_line(UiCanvas *c, float x0, float y0, float x1, float y1, float width, uint32_t col);
void ui_circle(UiCanvas *c, float cx, float cy, float r, uint32_t col);
// text: y = baseline (same as vita2d_pgf_draw_text). Returns the drawn width
int ui_text(UiCanvas *c, int x, int y, uint32_t col, float scale, const char *s);
int ui_text_width(float scale, const char *s);
// a letter made ahead at a size (its first draw would make it from the font, ~2 ms for a Hangul or Han letter)
void ui_glyph_warm(uint32_t cp, float scale);
uint32_t ui_utf8_next(const char **ps);   // the next letter of UTF-8 text
// the text as the menus show it in the language chosen (lang.c; the text itself when there is no translation)
const char *ui_tr(const char *s);
// draw text only within horizontal [cx0, cx1) (scrolling title)
int ui_text_clip(UiCanvas *c, int x, int y, uint32_t col, float scale, const char *s, int cx0, int cx1);
// test: composite the canvas over background color bg and write a PPM
void ui_save_ppm(UiCanvas *c, const char *path, uint32_t bg);

#endif
