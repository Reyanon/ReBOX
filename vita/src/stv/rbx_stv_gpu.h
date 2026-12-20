// The ST-V GPU renderer contract: what the ST-V core and the Vita GPU renderer (vita/src/stv/, ported from
// ReST-V's GXM renderer) hand each other, and how its frames reach ReBOX's screen.
// This file is part of ReBOX. GPL-2.0-or-later.
//
// STATUS: PROPOSED. Sections 1 and 2 are for the core worker (src/core/sega/stv/) to implement; section 3 is
// implemented here (stv_video.c); section 4 is implemented in vita/src/frontend/video.c.
//
// Threads and frame flow (ReST-V's, kept):
//   emulation thread, VBlank-out   VIDSoft.Vdp2DrawScreens = gvdp2_draw_screens: decides GPU/CPU for the frame, vidsoft
//                                  in capture mode fills rstv_layer_capture / rstv_rot_capture, the VDP1 list is in
//                                  rstv_v1list; the snapshot goes to gvdp2's prep worker (CPU2, priority 65)
//   prep worker (CPU2)             layer textures, atlases, vertices; then the GPU passes (VDP1, layers, composition)
//                                  under gx_lock = rbx_gxm_lock (section 3)
//   emulation thread, VBlank-in    VIDSoft.Vdp2DrawEnd = gvdp2_draw_end: waits for the worker, submits if it did not,
//                                  then rstv_video_frame_gpu(out_tex, w, h) (GPU frame) or VIDSoftVdp2DrawEnd (CPU
//                                  frame: vidsoft's dispbuffer as before)
//   ReBOX render thread (CPU2, 80) rbx_core_render_frame(fb, pitch) for render sequence k: for a CPU frame the core
//                                  converts dispbuffer into fb (RGB565) as any board; for a GPU frame it returns at
//                                  once (fb left alone)
//   present / emulation thread     rbx_video_draw_rendered(n): video.c asks the hook (section 4) which picture render
//                                  sequence n - 1 is; a GPU frame is drawn from the renderer's output texture with the
//                                  same aspect / rotation / filter / scanline / border / bezel code, the menu and OSD
//                                  layers over it as for every board
#ifndef RBX_STV_GPU_H
#define RBX_STV_GPU_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ---------------------------------------------------------------------------------------------------------------
// 1. Per-frame data the core hands the renderer (core -> renderer). PROPOSED: the core keeps ReST-V's core-side
//    renderer interface unchanged, so gvdp2.c / v1gpu.c / nbgq.c / rbgq.c are used as they are:
//
//    - rstv_capture.h, rstv_vdp1rec.h: the same files as ReST-V src/core/ (copies in vita/src/stv/contract/),
//      in src/core/sega/stv/ under those names. VDP2 scroll layers (RstvLayerCapture x 6, Titan layer index),
//      RBG0 rotation lines (RstvRotCapture), the VDP1 command list (RstvV1Item x rstv_v1n, rstv_v1list_fmt) and the
//      flags around them (rstv_v1rec, rstv_v1unsup, rstv_v1ready, rstv_v1ready_target, rstv_vdp1_back_idx,
//      rstv_vdp1_gpu_drawn[2], rstv_vdp1_gpu_on, rstv_v1_cc_ok, rstv_v1_ccn).
//    - vidsoft.c with ReST-V's additions (capture mode, GPU compose mode):
//        int rstv_gpu_compose, rstv_capture_mode, rstv_skip_back_line, rstv_rot_why, rstv_rbg_perdot_on;
//        int vdp2width, vdp2height, vdp2_x_hires, vdp2_interlace, rstv_half_x, rstv_half_y;
//        u8 sprite_window_mask[704 * 512]; pixel_t *dispbuffer;
//        void rstv_vidsoft_vdp1_info(int *width, int *height, int *pixelsize, u8 **front_framebuffer);
//        void rstv_vidsoft_set_inputs(Vdp2 *lines, Vdp2 *regs, u8 *ram, u8 *cram, struct CellScrollData *cells);
//        void rstv_vidsoft_screens_begin(void); void rstv_vidsoft_screens_layers(void);
//        void rstv_vidsoft_draw_layer(int titan_layer); void rstv_vidsoft_draw_back_line(void);
//        void VIDSoftVdp2DrawScreens(void); void VIDSoftVdp2DrawEnd(void); void VIDSoftVdp1SwapFrameBuffer(void);
//        void VidsoftDrawSprite(Vdp2 *, u8 *spr_window_mask, u8 *vdp1_front_framebuffer, u8 *vdp2_ram, Vdp1 *,
//                               Vdp2 *vdp2_lines, u8 *color_ram);
//        VideoInterface_struct VIDSoft;   (gvdp2_init replaces Vdp2DrawScreens / Vdp2DrawEnd in it)
//    - VRAM write stamps (vdp1.c / vdp2.c ReST-V additions): u32 rstv_vdp2_serial, rstv_vdp2_page_stamp[128],
//      rstv_cram_serial, rstv_vdp1_serial, rstv_vdp1_page_stamp[128]; u8 rstv_v1_dropped_erase[2];
//      int rstv_fastboot_now; volatile int rstv_rbg_unrot_seen; rstv_prof.h (RSTV_PROF_T ...).
//    - Yabause headers gvdp2.c includes: core.h, titan/titan.h, vdp1.h, vdp2.h, vidshared.h, vidsoft.h, yui.h, stv.h.
//    The PC harness keeps rstv_gpu_compose = 0 (vidsoft draws everything), so none of this changes its hashes.
//
// 2. Frame handoff (renderer -> core -> frontend). PROPOSED core API, in src/core/sega/stv/stv_gpu.h (C, no Vita
//    types), implemented by the core worker:

// renderer -> core, at VBlank-in on the emulation thread (called by stv_video.c's rstv_video_frame_gpu): the frame
// ending now is the GPU's, picture `slot` (the renderer's output texture index, 0..RBX_STV_SLOTS-1), w x h pixels
void rbx_stv_gpu_frame(int slot, int w, int h);
// frontend -> core: what render sequence k (the render thread's frame number, as rbx_core_render_frame counts it) is:
// a GPU picture (returns its slot, *w / *h its size) or -1 (the core drew it into the CPU texture). Any thread.
// The core keeps the answer for the last 16 frames
int rbx_stv_frame_slot(uint64_t k, int *w, int *h);
// frontend -> core: the GPU renderer is there (1) or not (0: software, the PC harness). Before rbx_init's first frame;
// the core then sets rstv_gpu_compose / rstv_vdp1_gpu_on and calls VIDSoft's hooks as ReST-V does
void rbx_stv_set_gpu(int on);
// core -> renderer hooks the core calls (set by stv_video.c through rbx_stv_set_renderer; NULL members skipped):
typedef struct rbx_stv_renderer {
	void (*state_loaded)(void);   // after rbx_state_load: drop every cache keyed by VRAM stamps (v1gpu_reset, ...)
	void (*reset)(void);          // after a board reset (same as state_loaded)
} rbx_stv_renderer;
void rbx_stv_set_renderer(const rbx_stv_renderer *r);

// 3. Vita side (implemented in vita/src/stv/stv_video.c). Entry points for main.c (the lead adds the calls; all are
//    no-ops for other boards and when the GPU path is off):
#define RBX_STV_SLOTS 8   // output textures in rotation (the frame buffer's queue can hold up to ~6 frames)

// set is an ST-V one and the renderer is built with the core: rbx_stv_gpu_game_start will try the GPU path (
// the loading bar keeps room for it)
int rbx_stv_gpu_game(const char *set);
// at app start, release builds (a "-dev" version is skipped): a new version empties the shader cache
void rbx_stv_gpu_cache_version(const char *version);
// after rbx_init, under the loading screen, before the threads start: is the running game an ST-V one with the GPU path
// (renderer compiled in, libshacccg or shipped shaders present, GPU memory allocated)? Then video.c's hook is set and
// the core told (rbx_stv_set_gpu(1)). progress: the loading bar (permille), may be NULL; called on this thread for
// each step and about every 50 ms while a shader compiles (the screen keeps moving). 0 = GPU path on
int rbx_stv_gpu_game_start(const char *set, void (*progress)(int permille));
// before rbx_core_exit (threads stopped): the frame in flight finished, caches dropped, the hook removed
void rbx_stv_gpu_game_end(void);
// the renderer's output picture `slot` as a vita2d texture (NULL if none) and its CPU-readable pixels (RGBA8,
// 0xAABBGGRR, stride bytes; read after vita2d_wait_rendering_done)
struct vita2d_texture;
struct vita2d_texture *rbx_stv_slot_texture(int slot, const void **pixels, int *stride);
// what ReST-V's gvdp2.c calls at VBlank-in for a GPU frame (its video_gxm.c function): kept so gvdp2.c stays as is
struct GxTex;
void rstv_video_frame_gpu(struct GxTex *tex, int w, int h);

// 4. video.c hook (vita/src/frontend/video.h, implemented there): rbx_video_set_ext. Inert (NULL) for every other
//    board: the frame output path is exactly the old one.

#ifdef __cplusplus
}
#endif

#endif
