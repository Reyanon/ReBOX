/*  Samsung S3C2410 SoC peripherals, ported to C from MAME 0.289 src/devices/machine/s3c2410.cpp, s3c24xx.cpp and
    s3c24xx.hxx (BSD-3-Clause, copyright-holders: Tim Schuerewegen), the DEVICE_S3C2410 paths; the screen timing
    (vpos, time_until_pos, configure) from src/emu/screen.cpp (BSD-3-Clause, copyright-holders: Aaron Giles). See
    s3c2410.h.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "s3c2410.h"
#include "../rbx.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ST (s->st)
#define PS_PER_S 1000000000000LL
#define NEVER INT64_MAX

static inline uint32_t BITS(uint32_t x, int m, int n) { return (x >> n) & ((m - n + 1) >= 32 ? 0xffffffffu : ((1u << (m - n + 1)) - 1)); }
static inline uint32_t BIT(uint32_t x, int n) { return (x >> n) & 1; }
static inline uint32_t CLR_BITS(uint32_t x, int m, int n) { return x & ~(((1u << (m - n + 1)) - 1) << n); }
static inline void combine(uint32_t *r, uint32_t data, uint32_t mask) { *r = (*r & ~mask) | (data & mask); }

// a double converted to uint32 as MAME's x86-64 build does (cvttsd2si: out of range or NaN gives 0 in the low bits)
static uint32_t d2u32(double v)
{
	if (!(v > -9.2e18 && v < 9.2e18))
		return 0;
	return (uint32_t)(int64_t)v;
}

enum {
	INT_ADC = 31, INT_RTC = 30, INT_SPI1 = 29, INT_UART0 = 28, INT_IIC = 27, INT_USBH = 26, INT_USBD = 25,
	INT_UART1 = 23, INT_SPI0 = 22, INT_SDI = 21, INT_DMA3 = 20, INT_DMA2 = 19, INT_DMA1 = 18, INT_DMA0 = 17,
	INT_LCD = 16, INT_UART2 = 15, INT_TIMER4 = 14, INT_TIMER3 = 13, INT_TIMER2 = 12, INT_TIMER1 = 11, INT_TIMER0 = 10,
	INT_WDT = 9, INT_TICK = 8, INT_BATT_FLT = 7, INT_EINT8_23 = 5, INT_EINT4_7 = 4, INT_EINT0 = 0
};
enum { SUBINT_ADC = 10, SUBINT_TC = 9 };
static const uint32_t MAP_SUBINT_TO_INT[11] = {
	INT_UART0, INT_UART0, INT_UART0, INT_UART1, INT_UART1, INT_UART1, INT_UART2, INT_UART2, INT_UART2, INT_ADC, INT_ADC
};

/* ---- the clock: picoseconds from the CPU's cycles ---- */

static int64_t cpu_cycles(const s3c2410_t *s)
{
	const arm7_t *c = s->cpu;
	return c->total_cycles + (c->running ? (int64_t)(c->slice - c->icount) : 0);
}

int64_t s3c2410_now(const s3c2410_t *s)
{
	return ST.base_ps + (int64_t)(((uint64_t)(cpu_cycles(s) - ST.base_cycles) * ST.ps_q16) >> 16);
}

static void rebase(s3c2410_t *s)
{
	ST.base_ps = s3c2410_now(s);
	ST.base_cycles = cpu_cycles(s);
}

static void set_cpu_clock(s3c2410_t *s, uint32_t hz)
{
	if (!hz)
		return;
	rebase(s);
	ST.cpu_clock = hz;
	ST.ps_q16 = ((uint64_t)PS_PER_S << 16) / hz;
}

/* ---- timers ---- */

static int64_t s_run_stop;   // (the end of the CPU slice in progress, ps: a timer set earlier ends the slice)

static void t_adjust(s3c2410_t *s, int id, int64_t delay, int64_t period)
{
	if (delay == NEVER) {
		ST.t[id].when = -1;
		ST.t[id].period = 0;
		return;
	}
	if (delay < 0)
		delay = 0;
	ST.t[id].when = s3c2410_now(s) + delay;
	ST.t[id].period = period;
	if (s->cpu->running && ST.t[id].when < s_run_stop)
		arm7_end_timeslice(s->cpu);
}

static int64_t hz_ps(double hz) { return hz > 0 ? (int64_t)((double)PS_PER_S / hz) : NEVER; }

static double t_remaining_s(const s3c2410_t *s, int id)
{
	if (ST.t[id].when < 0)
		return 1e9;   // (attotime::never)
	return (double)(ST.t[id].when - s3c2410_now(s)) / (double)PS_PER_S;
}

/* ---- the screen (MAME screen_device) ---- */

static void screen_configure(s3c2410_t *s, int w, int h, int minx, int miny, int maxx, int maxy, int64_t frame_ps)
{
	ST.scr_w = w;
	ST.scr_h = h;
	ST.vis_min_x = minx;
	ST.vis_min_y = miny;
	ST.vis_max_x = maxx;
	ST.vis_max_y = maxy;
	ST.frame_ps = frame_ps > 0 ? frame_ps : PS_PER_S / 60;
	// (the next VBLANK start: the last one plus the new period; past it already: now, at the run loop's next check)
}

static int64_t scantime(const s3c2410_t *s) { return ST.frame_ps / ST.scr_h; }
static int64_t pixeltime(const s3c2410_t *s) { return ST.frame_ps / ((int64_t)ST.scr_h * ST.scr_w); }

static void screen_pos(const s3c2410_t *s, int32_t *vp, int32_t *hp)
{
	int64_t delta = s3c2410_now(s) - ST.vblank_start_ps;
	delta += pixeltime(s) / 2;
	const int64_t st = scantime(s), pt = pixeltime(s);
	const int vpos = st > 0 ? (int)(delta / st) : 0;
	*vp = (ST.vis_max_y + 1 + vpos) % ST.scr_h;
	if (hp)
		*hp = pt > 0 ? (int)((delta - (int64_t)vpos * st) / pt) : 0;
}

int s3c2410_vpos(const s3c2410_t *s)
{
	int32_t v;
	screen_pos(s, &v, NULL);
	return v;
}

static int64_t time_until_pos(const s3c2410_t *s, int vpos, int hpos)
{
	if (vpos < 0) vpos = 0;
	if (vpos > ST.scr_h - 1) vpos = ST.scr_h - 1;
	if (hpos < 0) hpos = 0;
	if (hpos > ST.scr_w - 1) hpos = ST.scr_w - 1;
	vpos += ST.scr_h - (ST.vis_max_y + 1);
	vpos %= ST.scr_h;
	int64_t target = (int64_t)vpos * scantime(s) + (int64_t)hpos * pixeltime(s);
	const int64_t cur = s3c2410_now(s) - ST.vblank_start_ps;
	if (target <= cur + pixeltime(s) / 2)
		target += ST.frame_ps;
	while (target <= cur)
		target += ST.frame_ps;
	return target - cur;
}

/* ---- interrupts ---- */

static void check_pending_irq(s3c2410_t *s)
{
	uint32_t temp;
	// normal irq
	if (ST.irq.intpnd == 0 && ST.irq.intoffset == 0) {   // ("without this touryuu crashes")
		temp = (ST.irq.srcpnd & ~ST.irq.intmsk) & ~ST.irq.intmod;
		if (temp != 0) {
			uint32_t int_type = 0;
			while ((temp & 1) == 0) {
				int_type++;
				temp >>= 1;
			}
			ST.irq.intpnd |= 1u << int_type;
			ST.irq.intoffset = int_type;
			if (!ST.line_irq) {
				ST.halted = 0;
				arm7_set_irq_line(s->cpu, ARM7_IRQ_LINE, 1);
				ST.line_irq = 1;
			}
		} else if (ST.line_irq) {
			arm7_set_irq_line(s->cpu, ARM7_IRQ_LINE, 0);
			ST.line_irq = 0;
		}
	}
	// fast irq
	temp = (ST.irq.srcpnd & ~ST.irq.intmsk) & ST.irq.intmod;
	if (temp != 0) {
		if (!ST.line_fiq) {
			ST.halted = 0;
			arm7_set_irq_line(s->cpu, ARM7_FIRQ_LINE, 1);
			ST.line_fiq = 1;
		}
	} else if (ST.line_fiq) {
		arm7_set_irq_line(s->cpu, ARM7_FIRQ_LINE, 0);
		ST.line_fiq = 0;
	}
}

static void request_irq(s3c2410_t *s, uint32_t int_type)
{
	ST.irq.srcpnd |= 1u << int_type;
	check_pending_irq(s);
}

static void check_pending_subirq(s3c2410_t *s)
{
	uint32_t temp = ST.irq.subsrcpnd & ~ST.irq.intsubmsk;
	if (temp != 0) {
		uint32_t int_type = 0;
		while ((temp & 1) == 0) {
			int_type++;
			temp >>= 1;
		}
		request_irq(s, MAP_SUBINT_TO_INT[int_type]);
	}
}

static void request_subirq(s3c2410_t *s, uint32_t int_type)
{
	ST.irq.subsrcpnd |= 1u << int_type;
	check_pending_subirq(s);
}

#define GPIO_EINTMASK (0xa4 / 4)
#define GPIO_EINTPEND (0xa8 / 4)

static void check_pending_eint(s3c2410_t *s)
{
	uint32_t temp = ST.gpio[GPIO_EINTPEND] & ~ST.gpio[GPIO_EINTMASK];
	if (temp != 0) {
		uint32_t int_type = 0;
		while ((temp & 1) == 0) {
			int_type++;
			temp >>= 1;
		}
		request_irq(s, int_type < 8 ? INT_EINT4_7 : INT_EINT8_23);
	}
}

void s3c2410_request_eint(s3c2410_t *s, uint32_t number)
{
	if (number < 4)
		request_irq(s, INT_EINT0 + number);
	else {
		ST.gpio[GPIO_EINTPEND] |= 1u << number;
		check_pending_eint(s);
	}
}

/* ---- clock & power ---- */

static uint32_t get_fclk(const s3c2410_t *s)
{
	const uint32_t mpllcon = ST.clkpow.mpllcon;
	const uint32_t mdiv = BITS(mpllcon, 19, 12), pdiv = BITS(mpllcon, 9, 4), sdiv = BITS(mpllcon, 1, 0);
	const double temp1 = 1.0 * (mdiv + 8) * (double)s->clock;
	const double temp2 = (double)((pdiv + 2) * (1u << sdiv));
	uint32_t fclk = (uint32_t)(temp1 / temp2);
	const uint32_t clkslow = ST.clkpow.clkslow;
	if (BIT(clkslow, 4) == 1) {
		const uint32_t slow_val = BITS(clkslow, 2, 0);
		if (slow_val > 0)
			fclk = fclk / (2 * slow_val);
	}
	return fclk;
}
static uint32_t get_hclk(const s3c2410_t *s) { return get_fclk(s) / (BIT(ST.clkpow.clkdivn, 1) + 1); }
static uint32_t get_pclk(const s3c2410_t *s) { return get_hclk(s) / (1u << BIT(ST.clkpow.clkdivn, 0)); }

static void clkpow_reset(s3c2410_t *s)
{
	memset(&ST.clkpow, 0, sizeof(ST.clkpow));
	ST.clkpow.locktime = 0x00ffffff;
	ST.clkpow.mpllcon = 0x0005c080;
	ST.clkpow.upllcon = 0x00028080;
	ST.clkpow.clkcon = 0x0007fff0;
	ST.clkpow.clkslow = 4;
}

static void clkpow_w(s3c2410_t *s, uint32_t offset, uint32_t data, uint32_t mask)
{
	uint32_t *r = &((uint32_t *)&ST.clkpow)[offset];
	const uint32_t old = *r;
	combine(r, data, mask);
	switch (offset) {
	case 1:   // MPLLCON
	case 4:   // CLKSLOW
		set_cpu_clock(s, get_fclk(s));
		if (s->uart_log)
			rbx_log("s3c2410: fclk %u hclk %u pclk %u", get_fclk(s), get_hclk(s), get_pclk(s));
		break;
	case 3:   // CLKCON
		if (BIT(data, 2) && !BIT(old, 2)) {   // IDLE: the CPU suspended until an interrupt
			ST.halted = 1;
			arm7_end_timeslice(s->cpu);
		}
		break;
	}
}

/* ---- LCD ---- */

static void lcd_dma_reload(s3c2410_t *s)
{
	ST.vramaddr_cur = ST.lcd.lcdsaddr1 << 1;
	ST.vramaddr_max = ((ST.lcd.lcdsaddr1 & 0xffe00000u) | ST.lcd.lcdsaddr2) << 1;
	ST.offsize = BITS(ST.lcd.lcdsaddr3, 21, 11);
	ST.pagewidth_cur = 0;
	ST.pagewidth_max = BITS(ST.lcd.lcdsaddr3, 10, 0);
	if (ST.pagewidth_max == 0 && ST.bppmode == 4)   // (STN 12 bpp packed)
		ST.pagewidth_max = (ST.hpos_max - ST.hpos_min + 1) / 16 * 12;
}

static void lcd_dma_init(s3c2410_t *s)
{
	ST.bppmode = BITS(ST.lcd.lcdcon1, 4, 1);
	lcd_dma_reload(s);
	ST.bswp = BIT(ST.lcd.lcdcon5, 1);
	ST.hwswp = BIT(ST.lcd.lcdcon5, 0);
	ST.tpal = ST.lcd.tpal;
}

static uint8_t vram_byte(const s3c2410_t *s, uint32_t a)
{
	const uint32_t o = a - s->sdram_base;
	if (o < s->sdram_size)
		return s->sdram[o];
	return s->bus_r8 ? s->bus_r8(s->user, a) : 0;
}

// MAME s3c24xx_lcd_dma_read: two halfwords (the swaps as the LCDCON5 bits give), the first in the top half
static uint32_t lcd_dma_read(s3c2410_t *s)
{
	uint8_t data[4];
	for (int i = 0; i < 2; i++) {
		const uint32_t cur = ST.vramaddr_cur;
		if (ST.hwswp == 0) {
			if (ST.bswp == 0) {
				if ((cur & 2) == 0) {
					data[i * 2 + 0] = vram_byte(s, cur + 3);
					data[i * 2 + 1] = vram_byte(s, cur + 2);
				} else {
					data[i * 2 + 0] = vram_byte(s, cur - 1);
					data[i * 2 + 1] = vram_byte(s, cur - 2);
				}
			} else {
				data[i * 2 + 0] = vram_byte(s, cur + 0);
				data[i * 2 + 1] = vram_byte(s, cur + 1);
			}
		} else {
			if (ST.bswp == 0) {
				data[i * 2 + 0] = vram_byte(s, cur + 1);
				data[i * 2 + 1] = vram_byte(s, cur + 0);
			} else {
				if ((cur & 2) == 0) {
					data[i * 2 + 0] = vram_byte(s, cur + 2);
					data[i * 2 + 1] = vram_byte(s, cur + 3);
				} else {
					data[i * 2 + 0] = vram_byte(s, cur - 2);
					data[i * 2 + 1] = vram_byte(s, cur - 1);
				}
			}
		}
		ST.vramaddr_cur += 2;
		ST.pagewidth_cur++;
		if (ST.pagewidth_cur >= ST.pagewidth_max) {
			ST.vramaddr_cur += ST.offsize << 1;
			ST.pagewidth_cur = 0;
		}
	}
	return (uint32_t)data[0] << 24 | (uint32_t)data[1] << 16 | (uint32_t)data[2] << 8 | data[3];
}

// one halfword of lcd_dma_read: the same bytes in the same order (the swaps: byte pairs from cur ^ 2 when hwswp equals
// bswp, big-endian when bswp), SDRAM read in place
static inline uint32_t lcd_dma_half(s3c2410_t *s)
{
	const uint32_t a = ST.vramaddr_cur ^ (ST.hwswp == ST.bswp ? 2u : 0u);
	const uint32_t o = a - s->sdram_base;
	uint32_t v;
	if (o + 1 < s->sdram_size)
		v = ST.bswp ? (uint32_t)s->sdram[o] << 8 | s->sdram[o + 1] : (uint32_t)s->sdram[o + 1] << 8 | s->sdram[o];
	else
		v = ST.bswp ? (uint32_t)vram_byte(s, a) << 8 | vram_byte(s, a + 1) : (uint32_t)vram_byte(s, a + 1) << 8 | vram_byte(s, a);
	ST.vramaddr_cur += 2;
	if (++ST.pagewidth_cur >= ST.pagewidth_max) {
		ST.vramaddr_cur += ST.offsize << 1;
		ST.pagewidth_cur = 0;
	}
	return v;
}

static inline void lcd_pixel(s3c2410_t *s, uint16_t v)
{
	const int x = ST.lcd_hpos - (int)ST.hpos_min, y = ST.lcd_vpos - (int)ST.vpos_min;
	if ((unsigned)x < (unsigned)s->fb_w && (unsigned)y < (unsigned)s->fb_h)
		s->fb[y * S3C2410_FB_W + x] = v;
}

static inline void lcd_advance(s3c2410_t *s, uint32_t width)
{
	ST.lcd_hpos++;
	if (ST.lcd_hpos >= (int)(ST.hpos_min + width)) {
		ST.lcd_vpos++;
		if (ST.lcd_vpos > (int)ST.vpos_max)
			ST.lcd_vpos = (int)ST.vpos_min;
		ST.lcd_hpos = (int)ST.hpos_min;
	}
}

// the TFT 16 bpp read about to write every pixel of the picture (fb_maxw x fb_maxh) in its first pass: from the first
// visible pixel, lines at least as wide as the picture, the memory before the DMA end enough for all lines
static int lcd_covers(const s3c2410_t *s)
{
	if (s->fb_w != s->fb_maxw || s->fb_h != s->fb_maxh || ST.bppmode != 0x0c)
		return 0;
	if (ST.lcd_hpos != (int)ST.hpos_min || ST.lcd_vpos != (int)ST.vpos_min)
		return 0;
	if (ST.pagewidth_max == 0 || ST.pagewidth_max < (uint32_t)s->fb_w || ST.vpos_max < ST.vpos_min)
		return 0;
	const uint64_t lines = (uint64_t)(ST.vpos_max - ST.vpos_min) + 1;
	const uint64_t need = lines * 2u * ST.pagewidth_max + (lines + 1) * 2u * ST.offsize;
	return ST.vramaddr_cur < ST.vramaddr_max && (uint64_t)(ST.vramaddr_max - ST.vramaddr_cur) >= need;
}

// fb back to the frame shown (fb_show) before a read that may leave pixels of it
static void fb_unstale(s3c2410_t *s, int covered)
{
	if (!covered)
		for (int y = 0; y < s->fb_maxh; y++)
			memcpy(s->fb + y * S3C2410_FB_W, s->fb_show + y * S3C2410_FB_W, (size_t)s->fb_maxw * 2);
	s->fb_stale = 0;
}

// MAME s3c24xx_lcd_timer_exp: the frame read from memory at the LCD timer (the first visible pixel)
static void lcd_timer_exp(s3c2410_t *s)
{
	// (the raster position: MAME m_screen->vpos() / hpos() at the timer)
	screen_pos(s, &ST.lcd_vpos, &ST.lcd_hpos);
	s->fb_w = (int)(ST.hpos_max - ST.hpos_min + 1);
	s->fb_h = (int)(ST.vpos_max - ST.vpos_min + 1);
	if (s->fb_w > S3C2410_FB_W) s->fb_w = S3C2410_FB_W;
	if (s->fb_h > S3C2410_FB_H) s->fb_h = S3C2410_FB_H;
	s->fb_565 = (int)BIT(ST.lcd.lcdcon5, 11);
	if (s->fb_w > s->fb_maxw) s->fb_maxw = s->fb_w;
	if (s->fb_h > s->fb_maxh) s->fb_maxh = s->fb_h;
	const uint32_t tpalen = BIT(ST.tpal, 24);
	if (tpalen == 0) {
		if (ST.vramaddr_cur >= ST.vramaddr_max)
			lcd_dma_reload(s);
		if (s->fb_stale)
			fb_unstale(s, lcd_covers(s));
		while (ST.vramaddr_cur < ST.vramaddr_max) {
			switch (ST.bppmode) {
			case 0x0b:   // TFT 8 bpp: palette entries (the TFT 16 bpp value of the palette word)
				for (int i = 0; i < 4; i++) {
					uint32_t data = lcd_dma_read(s);
					for (int j = 0; j < 4; j++) {
						lcd_pixel(s, (uint16_t)ST.lcdpal[(data >> 24) & 0xff]);
						data <<= 8;
						lcd_advance(s, ST.pagewidth_max << 1);
					}
				}
				break;
			case 0x0c: {   // TFT 16 bpp (lcd_dma_read's halfwords one at a time: the same pixels)
				// (the runs of 8 inside one line of memory and of the screen, on it and in the SDRAM — as many as one
				// at a time would take: the same steps — straight, a copy when the halfwords are in the host's order
				// (the Ghost games: 320 a line))
				const int x = ST.lcd_hpos - (int)ST.hpos_min, y = ST.lcd_vpos - (int)ST.vpos_min;
				const uint32_t o = ST.vramaddr_cur - s->sdram_base;
				int n = ((int)ST.pagewidth_max - 1 - (int)ST.pagewidth_cur) / 8;
				if (n > ((int)ST.pagewidth_max - 1 - x) / 8)
					n = ((int)ST.pagewidth_max - 1 - x) / 8;
				if (n > (s->fb_w - x) / 8)
					n = (s->fb_w - x) / 8;
				n *= 8;
				if (n >= 8 && x >= 0 && (unsigned)y < (unsigned)s->fb_h && o >= 2 &&
				    (uint64_t)o + 2u * (uint32_t)n <= s->sdram_size) {
					uint16_t *d = s->fb + y * S3C2410_FB_W + x;
					const uint32_t sw = ST.hwswp == ST.bswp ? 2u : 0u;
					if (!sw && !ST.bswp)
						memcpy(d, s->sdram + o, 2u * (uint32_t)n);
					else
						for (int k = 0; k < n; k++) {
							const uint8_t *b = s->sdram + ((o + 2u * (uint32_t)k) ^ sw);
							d[k] = ST.bswp ? (uint16_t)(b[0] << 8 | b[1]) : (uint16_t)(b[1] << 8 | b[0]);
						}
					ST.vramaddr_cur += 2u * (uint32_t)n;
					ST.pagewidth_cur += (uint32_t)n;
					ST.lcd_hpos += n;
					break;
				}
				for (int i = 0; i < 8; i++) {
					lcd_pixel(s, (uint16_t)lcd_dma_half(s));
					lcd_advance(s, ST.pagewidth_max);
				}
				break;
			}
			default:   // (not ported: STN, TFT 1 / 2 / 4 / 24 bpp)
				ST.vramaddr_cur = ST.vramaddr_max;
				break;
			}
			if (ST.lcd_vpos == (int)ST.vpos_min && ST.lcd_hpos == (int)ST.hpos_min)
				break;
		}
	} else {
		// TPAL: one colour (24-bit) on the whole screen, kept as its 565 value
		if (s->fb_stale)
			fb_unstale(s, s->fb_w == s->fb_maxw && s->fb_h == s->fb_maxh);
		const uint32_t c = BITS(ST.tpal, 23, 0);
		const uint16_t v = (uint16_t)(((c >> 19) & 0x1f) << 11 | ((c >> 10) & 0x3f) << 5 | ((c >> 3) & 0x1f));
		for (int y = 0; y < s->fb_h; y++)
			for (int x = 0; x < s->fb_w; x++)
				s->fb[y * S3C2410_FB_W + x] = v;
		s->fb_565 = 1;
	}
	ST.lcd_rendered = 1;
	t_adjust(s, S3C_T_LCD, time_until_pos(s, ST.lcd_vpos, ST.lcd_hpos), 0);
}

static int lcd_configure_tft(s3c2410_t *s)
{
	const uint32_t vspw = BITS(ST.lcd.lcdcon2, 5, 0), vbpd = BITS(ST.lcd.lcdcon2, 31, 24);
	const uint32_t lineval = BITS(ST.lcd.lcdcon2, 23, 14), vfpd = BITS(ST.lcd.lcdcon2, 13, 6);
	const uint32_t hspw = BITS(ST.lcd.lcdcon4, 7, 0), hbpd = BITS(ST.lcd.lcdcon3, 25, 19);
	const uint32_t hfpd = BITS(ST.lcd.lcdcon3, 7, 0), hozval = BITS(ST.lcd.lcdcon3, 18, 8);
	const uint32_t clkval = BITS(ST.lcd.lcdcon1, 17, 8);
	const uint32_t hclk = get_hclk(s);
	const double vclk = (double)(hclk / ((clkval + 1) * 2));
	const double framerate = vclk / (double)(((vspw + 1) + (vbpd + 1) + (lineval + 1) + (vfpd + 1)) *
	                                         ((hspw + 1) + (hbpd + 1) + (hozval + 1) + (hfpd + 1)));
	ST.framerate = framerate;
	const uint32_t width = (hspw + 1) + (hbpd + 1) + (hozval + 1) + (hfpd + 1);
	const uint32_t height = (vspw + 1) + (vbpd + 1) + (lineval + 1) + (vfpd + 1);
	ST.hpos_min = (hspw + 1) + (hbpd + 1);
	ST.hpos_max = ST.hpos_min + (hozval + 1) - 1;
	ST.vpos_min = (vspw + 1) + (vbpd + 1);
	ST.vpos_max = ST.vpos_min + (lineval + 1) - 1;
	// (MAME HZ_TO_ATTOSECONDS, in ps)
	const int64_t fp = framerate > 0 ? (int64_t)(1e18 / framerate) / 1000000 : 0;
	screen_configure(s, (int)width, (int)height, (int)ST.hpos_min, (int)ST.vpos_min, (int)ST.hpos_max, (int)ST.vpos_max,
	                 fp);
	return 1;
}

static int lcd_configure(s3c2410_t *s)
{
	const uint32_t bppmode = BITS(ST.lcd.lcdcon1, 4, 1);
	if ((bppmode & 8) == 0) {
		rbx_log("s3c2410: STN LCD not supported");
		return 0;
	}
	return lcd_configure_tft(s);
}

static void lcd_recalc(s3c2410_t *s)
{
	if (ST.lcd.lcdcon1 & 1) {
		if (lcd_configure(s)) {
			lcd_dma_init(s);
			t_adjust(s, S3C_T_LCD, time_until_pos(s, (int)ST.vpos_min, (int)ST.hpos_min), 0);
		}
	} else
		t_adjust(s, S3C_T_LCD, NEVER, 0);
}

uint32_t s3c2410_lcd_r(s3c2410_t *s, uint32_t offset)
{
	uint32_t data = ((uint32_t *)&ST.lcd)[offset];
	switch (offset) {
	case 0: {   // LCDCON1: the line counter
		int vpos = s3c2410_vpos(s);
		if (vpos < (int)ST.vpos_min) vpos = (int)ST.vpos_min;
		if (vpos > (int)ST.vpos_max) vpos = (int)ST.vpos_max;
		data = (data & ~0xfffc0000u) | ((ST.vpos_max - (uint32_t)vpos) << 18);
		break;
	}
	case 4: {   // LCDCON5: VSTATUS
		const int vpos = s3c2410_vpos(s);
		data &= ~0x00018000u;
		if (vpos > (int)ST.vpos_max)
			data |= 0x00018000u;
		break;
	}
	}
	return data;
}

static void lcd_w(s3c2410_t *s, uint32_t offset, uint32_t data, uint32_t mask)
{
	uint32_t *r = &((uint32_t *)&ST.lcd)[offset];
	const uint32_t old = *r;
	combine(r, data, mask);
	if (offset == 0 && ((old ^ data) & 1))
		lcd_recalc(s);
}

// MAME s3c24xx_video_update at the VBLANK start: the picture shown, the LCD DMA reloaded
static void video_update(s3c2410_t *s)
{
	if (ST.lcd.lcdcon1 & 1) {
		if (s->fb_w > 0 && s->fb_h > 0) {
			// (stale: nothing read since the last turn, fb_show is the frame already)
			if (!s->fb_stale) {
				uint16_t *t = s->fb_old[1];
				s->fb_old[1] = s->fb_old[0];
				s->fb_old[0] = s->fb_show;
				s->fb_show = s->fb;
				s->fb = t;
				s->fb_stale = 1;
			}
			s->show_w = s->fb_w;
			s->show_h = s->fb_h;
			s->show_565 = s->fb_565;
			s->show_valid = 1;
		}
		lcd_dma_init(s);
	}
}

/* ---- PWM timers ---- */

static void pwm_start(s3c2410_t *s, int timer)
{
	static const int mux_table[] = { 2, 4, 8, 16 };
	static const int prescaler_shift[] = { 0, 0, 8, 8, 8 };
	static const int mux_shift[] = { 0, 4, 8, 12, 16 };
	const uint32_t pclk = get_pclk(s);
	const uint32_t prescaler = (ST.pwm.tcfg0 >> prescaler_shift[timer]) & 0xff;
	const uint32_t mux = (ST.pwm.tcfg1 >> mux_shift[timer]) & 0x0f;
	const double freq = mux < 4 ? (double)pclk / (prescaler + 1) / mux_table[mux] : (double)pclk / (prescaler + 1) / 1;
	uint32_t cnt, cmp, auto_reload;
	switch (timer) {
	case 0: cnt = BITS(ST.pwm.tcntb0, 15, 0); cmp = BITS(ST.pwm.tcmpb0, 15, 0); auto_reload = BIT(ST.pwm.tcon, 3); break;
	case 1: cnt = BITS(ST.pwm.tcntb1, 15, 0); cmp = BITS(ST.pwm.tcmpb1, 15, 0); auto_reload = BIT(ST.pwm.tcon, 11); break;
	case 2: cnt = BITS(ST.pwm.tcntb2, 15, 0); cmp = BITS(ST.pwm.tcmpb2, 15, 0); auto_reload = BIT(ST.pwm.tcon, 15); break;
	case 3: cnt = BITS(ST.pwm.tcntb3, 15, 0); cmp = BITS(ST.pwm.tcmpb3, 15, 0); auto_reload = BIT(ST.pwm.tcon, 19); break;
	default: cnt = BITS(ST.pwm.tcntb4, 15, 0); cmp = 0; auto_reload = BIT(ST.pwm.tcon, 22); break;
	}
	const double hz = cnt < 2 ? freq : freq / cnt;
	ST.pwm_cnt[timer] = cnt;
	ST.pwm_cmp[timer] = cmp;
	ST.pwm_freq[timer] = (uint32_t)freq;
	const int64_t p = hz_ps(hz);
	if (s->uart_log)
		rbx_log("s3c2410: pwm%d hz %f auto %u", timer, hz, auto_reload);
	t_adjust(s, S3C_T_PWM0 + timer, p, auto_reload ? p : 0);
}

static uint16_t pwm_observation(const s3c2410_t *s, int ch)
{
	const double timeleft = t_remaining_s(s, S3C_T_PWM0 + ch);
	const double x1 = 1 / ((double)ST.pwm_freq[ch] / (double)(ST.pwm_cnt[ch] - ST.pwm_cmp[ch] + 1));
	const double x2 = x1 / timeleft;
	return (uint16_t)d2u32((double)ST.pwm_cmp[ch] + (double)(uint32_t)(ST.pwm_cnt[ch] - ST.pwm_cmp[ch]) / x2);
}

static void pwm_w(s3c2410_t *s, uint32_t offset, uint32_t data, uint32_t mask)
{
	uint32_t *r = &((uint32_t *)&ST.pwm)[offset];
	const uint32_t old = *r;
	combine(r, data, mask);
	if (offset == 2) {   // TCON
		static const int bits[5] = { 0, 8, 12, 16, 20 };
		for (int t = 0; t < 5; t++)
			if (BIT(data ^ old, bits[t])) {
				if (ST.pwm.tcon & (1u << bits[t]))
					pwm_start(s, t);
				else
					t_adjust(s, S3C_T_PWM0 + t, NEVER, 0);
			}
	}
}

/* ---- DMA ---- */

static uint32_t bus_r(s3c2410_t *s, uint32_t a, int dsz)
{
	const uint32_t o = a - s->sdram_base;
	if (o < s->sdram_size && o + (1u << dsz) <= s->sdram_size) {
		if (dsz == 0) return s->sdram[o];
		if (dsz == 1) { uint16_t v; memcpy(&v, s->sdram + (o & ~1u), 2); return v; }
		uint32_t v;
		memcpy(&v, s->sdram + (o & ~3u), 4);
		return v;
	}
	if (dsz == 0) return s->bus_r8 ? s->bus_r8(s->user, a) : 0;
	if (dsz == 1) return s->bus_r16 ? s->bus_r16(s->user, a & ~1u) : 0;
	return s->bus_r32 ? s->bus_r32(s->user, a & ~3u) : 0;
}

static void bus_w(s3c2410_t *s, uint32_t a, uint32_t v, int dsz)
{
	const uint32_t o = a - s->sdram_base;
	if (o < s->sdram_size && o + (1u << dsz) <= s->sdram_size) {
		arm7_code_written(s->cpu, a, 1u << dsz);   // (translated code from the page thrown away)
		if (dsz == 0) s->sdram[o] = (uint8_t)v;
		else if (dsz == 1) { const uint16_t h = (uint16_t)v; memcpy(s->sdram + (o & ~1u), &h, 2); }
		else memcpy(s->sdram + (o & ~3u), &v, 4);
		return;
	}
	if (dsz == 0) { if (s->bus_w8) s->bus_w8(s->user, a, (uint8_t)v); }
	else if (dsz == 1) { if (s->bus_w16) s->bus_w16(s->user, a & ~1u, (uint16_t)v); }
	else if (s->bus_w32) s->bus_w32(s->user, a & ~3u, v);
}

static void dma_reload(s3c2410_t *s, int ch)
{
	ST.dma[ch].dstat = CLR_BITS(ST.dma[ch].dstat, 19, 0) | BITS(ST.dma[ch].dcon, 19, 0);
	ST.dma[ch].dcsrc = CLR_BITS(ST.dma[ch].dcsrc, 30, 0) | BITS(ST.dma[ch].disrc, 30, 0);
	ST.dma[ch].dcdst = CLR_BITS(ST.dma[ch].dcdst, 30, 0) | BITS(ST.dma[ch].didst, 30, 0);
}

static void dma_trigger(s3c2410_t *s, int ch)
{
	static const uint32_t ch_int[] = { INT_DMA0, INT_DMA1, INT_DMA2, INT_DMA3 };
	uint32_t curr_tc = BITS(ST.dma[ch].dstat, 19, 0);
	const int dsz = (int)BITS(ST.dma[ch].dcon, 21, 20);
	uint32_t curr_src = BITS(ST.dma[ch].dcsrc, 30, 0);
	uint32_t curr_dst = BITS(ST.dma[ch].dcdst, 30, 0);
	const int servmode = (int)BIT(ST.dma[ch].dcon, 27), tsz = (int)BIT(ST.dma[ch].dcon, 28);
	const int inc_src = (int)BIT(ST.dma[ch].disrcc, 0), inc_dst = (int)BIT(ST.dma[ch].didstc, 0);
	while (curr_tc > 0) {
		curr_tc--;
		for (int i = 0; i < 1 << (tsz << 1); i++) {
			if (dsz <= 2)
				bus_w(s, curr_dst, bus_r(s, curr_src, dsz), dsz);
			if (inc_src == 0) curr_src += 1u << dsz;
			if (inc_dst == 0) curr_dst += 1u << dsz;
		}
		if (servmode == 0)
			break;
	}
	ST.dma[ch].dcsrc = CLR_BITS(ST.dma[ch].dcsrc, 30, 0) | curr_src;
	ST.dma[ch].dcdst = CLR_BITS(ST.dma[ch].dcdst, 30, 0) | curr_dst;
	ST.dma[ch].dstat = CLR_BITS(ST.dma[ch].dstat, 19, 0) | curr_tc;
	if (curr_tc == 0) {
		if (BIT(ST.dma[ch].dcon, 22) == 0)
			dma_reload(s, ch);
		else
			ST.dma[ch].dmasktrig &= ~(1u << 1);
		if (BIT(ST.dma[ch].dcon, 29) != 0)
			request_irq(s, ch_int[ch]);
	}
}

static void dma_request_iis(s3c2410_t *s)
{
	if (BIT(ST.dma[2].dmasktrig, 1) && BIT(ST.dma[2].dcon, 23) && BITS(ST.dma[2].dcon, 26, 24) == 0)
		dma_trigger(s, 2);
}

static void dma_request_pwm(s3c2410_t *s)
{
	for (int i = 0; i < 4; i++)
		if (i != 1 && BIT(ST.dma[i].dmasktrig, 1) && BIT(ST.dma[i].dcon, 23) && BITS(ST.dma[i].dcon, 26, 24) == 3)
			dma_trigger(s, i);
}

static void dma_w(s3c2410_t *s, int ch, uint32_t offset, uint32_t data, uint32_t mask)
{
	uint32_t *r = &((uint32_t *)&ST.dma[ch])[offset];
	const uint32_t old = *r;
	combine(r, data, mask);
	if (offset == 8 && BIT(data ^ old, 1)) {   // DMASKTRIG on / off
		if (ST.dma[ch].dmasktrig & 2) {
			dma_reload(s, ch);
			if (BIT(ST.dma[ch].dcon, 23) == 0)
				dma_trigger(s, ch);
		}
	}
}

/* ---- GPIO ---- */

static void gpio_reset(s3c2410_t *s)
{
	memset(ST.gpio, 0, sizeof(ST.gpio));
	ST.gpio[0x00 / 4] = 0x007fffff;   // gpacon
	ST.gpio[0x68 / 4] = 0xf800;       // gpgup
	ST.gpio[0x80 / 4] = 0x00010330;   // misccr
	ST.gpio[GPIO_EINTMASK] = 0x00fffff0;
	ST.gpio[0xb0 / 4] = 0x32410002;   // gstatus1
	ST.gpio[0x38 / 4] = 0xf000;       // gpdup
	ST.gpio[0xb4 / 4] = 1;            // gstatus2: power on reset
}

static uint32_t gpio_get_mask(uint32_t con, int val)
{
	uint32_t mask = 0;
	for (int i = 0; i < 16; i++)
		if (((con >> (i << 1)) & 3) == (uint32_t)val)
			mask |= 1u << i;
	return mask;
}

static uint32_t port_r(s3c2410_t *s, int port) { return s->port_r ? s->port_r(s->user, port) : 0; }

static const uint32_t s_dat_mask[8] = { 0x007fffff, 0x7ff, 0xffff, 0xffff, 0xffff, 0xff, 0xffff, 0x7ff };

static uint32_t gpio_r(s3c2410_t *s, uint32_t offset)
{
	uint32_t data = ST.gpio[offset];
	if (offset < 0x80 / 4 && (offset & 3) == 1)   // GPxDAT
		data = port_r(s, (int)(offset >> 2)) & s_dat_mask[offset >> 2];
	return data;
}

static void gpio_w(s3c2410_t *s, uint32_t offset, uint32_t data, uint32_t mask)
{
	const uint32_t old = ST.gpio[offset];
	combine(&ST.gpio[offset], data, mask);
	if (offset < 0x80 / 4 && (offset & 3) == 1) {   // GPxDAT
		const int port = (int)(offset >> 2);
		const uint32_t m = port == 0 ? (ST.gpio[0] ^ 0xffffffffu) : (gpio_get_mask(ST.gpio[offset - 1], 1) & s_dat_mask[port]);
		if (s->port_w)
			s->port_w(s->user, port, data & s_dat_mask[port], m);
		return;
	}
	switch (offset) {
	case GPIO_EINTPEND:
		ST.gpio[offset] = old & ~data;
		check_pending_eint(s);
		break;
	case GPIO_EINTMASK:
		check_pending_eint(s);
		break;
	case 0xb4 / 4:   // GSTATUS2: cleared by writing 1
		ST.gpio[offset] = (old & ~data) & 7;
		break;
	}
}

/* ---- UART ---- */

static uint32_t uart_r(s3c2410_t *s, int ch, uint32_t offset)
{
	uint32_t data = ((uint32_t *)&ST.uart[ch])[offset];
	switch (offset) {
	case 4: data = (data & ~6u) | 4 | 2; break;   // UTRSTAT: transmitter empty, transmit buffer empty
	case 9: ST.uart[ch].utrstat &= ~1u; break;      // URXH
	}
	return data;
}

static void uart_w(s3c2410_t *s, int ch, uint32_t offset, uint32_t data, uint32_t mask)
{
	combine(&((uint32_t *)&ST.uart[ch])[offset], data, mask);
	if (offset == 2)   // UFCON: the FIFO reset bits clear themselves
		ST.uart[ch].ufcon &= ~((1u << 2) | (1u << 1));
	else if (offset == 8 && s->uart_log) {   // UTXH (MAME printf: the log here, a line at a time)
		const char c = (char)(data & 0xff);
		if (c == '\n' || c == '\r' || s->uart_len[ch] >= 127) {
			if (s->uart_len[ch]) {
				s->uart_line[ch][s->uart_len[ch]] = 0;
				rbx_log("s3c2410 uart%d: %s", ch, s->uart_line[ch]);
				s->uart_len[ch] = 0;
			}
		} else
			s->uart_line[ch][s->uart_len[ch]++] = (c >= 32 && c < 127) ? c : '?';
	}
}

/* ---- watchdog ---- */

static uint16_t wdt_current_count(const s3c2410_t *s)
{
	const double timeleft = t_remaining_s(s, S3C_T_WDT);
	const double x1 = 1 / ((double)ST.wdt_freq / (double)ST.wdt_cnt);
	const double x2 = x1 / timeleft;
	return (uint16_t)d2u32((double)ST.wdt_cnt / x2);
}

static void wdt_w(s3c2410_t *s, uint32_t offset, uint32_t data, uint32_t mask)
{
	uint32_t *r = &((uint32_t *)&ST.wdt)[offset];
	const uint32_t old = *r;
	combine(r, data, mask);
	if (offset == 0 && BIT(data ^ old, 5)) {
		if (BIT(ST.wdt.wtcon, 5)) {
			const uint32_t pclk = get_pclk(s);
			const uint32_t prescaler = BITS(ST.wdt.wtcon, 15, 8);
			const uint32_t clock = 16u << BITS(ST.wdt.wtcon, 4, 3);
			const double freq = (double)pclk / (prescaler + 1) / clock;
			const double hz = freq / ST.wdt.wtcnt;
			const int64_t p = hz_ps(hz);
			t_adjust(s, S3C_T_WDT, p, p);
			ST.wdt_freq = (uint32_t)freq;
			ST.wdt_cnt = ST.wdt.wtcnt;
		} else {
			ST.wdt.wtcnt = wdt_current_count(s);
			t_adjust(s, S3C_T_WDT, NEVER, 0);
		}
	}
}

/* ---- IIC ---- */

static void sda_w(s3c2410_t *s, int v) { if (s->sda_w) s->sda_w(s->user, v); }
static void scl_w(s3c2410_t *s, int v) { if (s->scl_w) s->scl_w(s->user, v); }
static int sda_r(s3c2410_t *s) { return s->sda_r ? s->sda_r(s->user) : 1; }

static void i2c_send_start(s3c2410_t *s)
{
	sda_w(s, 1);
	scl_w(s, 1);
	sda_w(s, 0);
	scl_w(s, 0);
}

static void i2c_send_stop(s3c2410_t *s)
{
	sda_w(s, 0);
	scl_w(s, 1);
	sda_w(s, 1);
	scl_w(s, 0);
}

static uint8_t i2c_receive_byte(s3c2410_t *s, int ack)
{
	uint8_t data = 0;
	sda_w(s, 1);
	for (int i = 0; i < 8; i++) {
		scl_w(s, 1);
		data = (uint8_t)((data << 1) + (sda_r(s) ? 1 : 0));
		scl_w(s, 0);
	}
	sda_w(s, ack ? 0 : 1);
	scl_w(s, 1);
	scl_w(s, 0);
	return data;
}

static int i2c_send_byte(s3c2410_t *s, uint8_t data)
{
	for (int i = 0; i < 8; i++) {
		sda_w(s, (data & 0x80) ? 1 : 0);
		data = (uint8_t)(data << 1);
		scl_w(s, 1);
		scl_w(s, 0);
	}
	sda_w(s, 1);   // ack bit
	scl_w(s, 1);
	const int ack = sda_r(s);
	scl_w(s, 0);
	return ack;
}

static void iic_start(s3c2410_t *s)
{
	i2c_send_start(s);
	switch (BITS(ST.iic.iicstat, 7, 6)) {
	case 2: i2c_send_byte(s, (uint8_t)(ST.iic.iicds | 0x01)); break;
	case 3: i2c_send_byte(s, (uint8_t)(ST.iic.iicds & 0xfe)); break;
	}
	t_adjust(s, S3C_T_IIC, PS_PER_S / 1000000, 0);
}

static void iic_stop(s3c2410_t *s)
{
	i2c_send_stop(s);
	t_adjust(s, S3C_T_IIC, NEVER, 0);
}

static void iic_resume(s3c2410_t *s)
{
	switch (BITS(ST.iic.iicstat, 7, 6)) {
	case 2: ST.iic.iicds = i2c_receive_byte(s, (int)BIT(ST.iic.iiccon, 7)); break;
	case 3: i2c_send_byte(s, (uint8_t)(ST.iic.iicds & 0xff)); break;
	}
	t_adjust(s, S3C_T_IIC, PS_PER_S / 1000000, 0);
}

static void iic_w(s3c2410_t *s, uint32_t offset, uint32_t data, uint32_t mask)
{
	uint32_t *r = &((uint32_t *)&ST.iic)[offset];
	const uint32_t old = *r;
	combine(r, data, mask);
	switch (offset) {
	case 0:   // IICCON
		if (BIT(old, 4) && !BIT(data, 4)) {   // the pending flag cleared: go on
			if (BIT(ST.iic.iicstat, 5)) {
				if (ST.iic_count == 0)
					iic_start(s);
				else
					iic_resume(s);
			} else
				iic_stop(s);
		}
		break;
	case 1:   // IICSTAT
		ST.iic_count = 0;
		if (BIT(ST.iic.iiccon, 4) == 0) {
			if (BIT(data, 5)) {
				if (ST.iic_count == 0)
					iic_start(s);
				else
					iic_resume(s);
			} else
				iic_stop(s);
		}
		break;
	}
}

/* ---- IIS ---- */

static void iis_w(s3c2410_t *s, uint32_t offset, uint32_t data, uint32_t mask)
{
	uint32_t *r = &((uint32_t *)&ST.iis)[offset];
	const uint32_t old = *r;
	combine(r, data, mask);
	switch (offset) {
	case 0:   // IISCON
		if (BIT(data ^ old, 0)) {
			if (BIT(ST.iis.iiscon, 0)) {
				static const uint32_t codeclk_table[] = { 256, 384 };
				const int prescaler_control_a = (int)BITS(ST.iis.iispsr, 9, 5);
				const int codeclk = (int)BIT(ST.iis.iismod, 2);
				const double freq = ((double)get_pclk(s) / (prescaler_control_a + 1) / codeclk_table[codeclk]) * 2;
				const int64_t p = hz_ps(freq);
				t_adjust(s, S3C_T_IIS, p, p);
			} else
				t_adjust(s, S3C_T_IIS, NEVER, 0);
		}
		break;
	case 4:   // IISFIFO (MAME: the board's data callback, not connected here)
		if (mask & 0xffff0000u)
			ST.iis_fifo[ST.iis_fifo_index++ & 7] = (uint16_t)BITS(data, 31, 16);
		if (mask & 0x0000ffffu)
			ST.iis_fifo[ST.iis_fifo_index++ & 7] = (uint16_t)BITS(data, 15, 0);
		if (ST.iis_fifo_index >= 2)
			ST.iis_fifo_index = 0;
		break;
	}
}

/* ---- RTC ---- */

static uint32_t bcd_adjust(uint32_t v)
{
	if ((v & 0xf) >= 0xa) v = v + 0x10 - 0xa;
	if ((v & 0xf0) >= 0xa0) v = v - 0xa0 + 0x100;
	return v;
}
static uint32_t bcd_2_dec(uint32_t v) { return (v >> 4) * 10 + (v & 0xf); }
static uint32_t dec_2_bcd(uint32_t v) { return ((v / 10) << 4) | (v % 10); }
static int days_in_month(int month, int year)
{
	static const int d[12] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };
	if (month < 1 || month > 12)
		return 31;   // (MAME's table index out of range: not reached with valid months)
	if (month == 2 && ((year % 4 == 0 && year % 100 != 0) || year % 400 == 0))
		return 29;
	return d[month - 1];
}

static void rtc_update(s3c2410_t *s)
{
	ST.rtc.bcdsec = bcd_adjust(ST.rtc.bcdsec + 1);
	if (ST.rtc.bcdsec >= 0x60) {
		ST.rtc.bcdsec = 0;
		ST.rtc.bcdmin = bcd_adjust(ST.rtc.bcdmin + 1);
		if (ST.rtc.bcdmin >= 0x60) {
			ST.rtc.bcdmin = 0;
			ST.rtc.bcdhour = bcd_adjust(ST.rtc.bcdhour + 1);
			if (ST.rtc.bcdhour >= 0x24) {
				ST.rtc.bcdhour = 0;
				ST.rtc.bcddow = (ST.rtc.bcddow % 7) + 1;
				ST.rtc.bcdday = bcd_adjust(ST.rtc.bcdday + 1);
				const uint32_t mx = dec_2_bcd((uint32_t)days_in_month((int)bcd_2_dec(ST.rtc.bcdmon),
				                                                       (int)bcd_2_dec(ST.rtc.bcdyear) + 2000));
				if (ST.rtc.bcdday > mx) {
					ST.rtc.bcdday = 1;
					ST.rtc.bcdmon = bcd_adjust(ST.rtc.bcdmon + 1);
					if (ST.rtc.bcdmon >= 0x12) {
						ST.rtc.bcdmon = 1;
						ST.rtc.bcdyear = bcd_adjust(ST.rtc.bcdyear + 1);
						if (ST.rtc.bcdyear >= 0x100)
							ST.rtc.bcdyear = 0;
					}
				}
			}
		}
	}
	const uint32_t a = ST.rtc.rtcalm;
	if ((a & 0x40) && (!(a & 0x20) || ST.rtc.almyear == ST.rtc.bcdyear) && (!(a & 0x10) || ST.rtc.almmon == ST.rtc.bcdmon) &&
	    (!(a & 0x08) || ST.rtc.almday == ST.rtc.bcdday) && (!(a & 0x04) || ST.rtc.almhour == ST.rtc.bcdhour) &&
	    (!(a & 0x02) || ST.rtc.almmin == ST.rtc.bcdmin) && (!(a & 0x01) || ST.rtc.almsec == ST.rtc.bcdsec))
		request_irq(s, INT_RTC);
}

static void rtc_w(s3c2410_t *s, uint32_t offset, uint32_t data, uint32_t mask)
{
	combine(&((uint32_t *)&ST.rtc)[offset], data, mask);
	if (offset == 1) {   // TICNT
		if (BIT(ST.rtc.ticnt, 7)) {
			const double freq = 128.0 / (BITS(ST.rtc.ticnt, 6, 0) + 1);
			const int64_t p = hz_ps(freq);
			t_adjust(s, S3C_T_RTC_TICK, p, p);
		} else
			t_adjust(s, S3C_T_RTC_TICK, NEVER, 0);
	}
}

/* ---- ADC ---- */

static void adc_w(s3c2410_t *s, uint32_t offset, uint32_t data, uint32_t mask)
{
	uint32_t *r = &((uint32_t *)&ST.adc)[offset];
	const uint32_t old = *r;
	combine(r, data, mask);
	if (offset == 0 && !(old & 1) && (data & 1)) {   // start: done at once
		ST.adc.adccon &= ~1u;
		ST.adc.adccon |= 1u << 15;
		request_subirq(s, SUBINT_ADC);
	}
}

/* ---- NAND ---- */

static void nand_update_mecc_ref(uint8_t *ecc, int pos, uint8_t data)
{
	int bit[8];
	for (int i = 0; i < 8; i++)
		bit[i] = (data >> i) & 1;
	// column parity
	ecc[2] ^= (uint8_t)((bit[6] ^ bit[4] ^ bit[2] ^ bit[0]) << 2);
	ecc[2] ^= (uint8_t)((bit[7] ^ bit[5] ^ bit[3] ^ bit[1]) << 3);
	ecc[2] ^= (uint8_t)((bit[5] ^ bit[4] ^ bit[1] ^ bit[0]) << 4);
	ecc[2] ^= (uint8_t)((bit[7] ^ bit[6] ^ bit[3] ^ bit[2]) << 5);
	ecc[2] ^= (uint8_t)((bit[3] ^ bit[2] ^ bit[1] ^ bit[0]) << 6);
	ecc[2] ^= (uint8_t)((bit[7] ^ bit[6] ^ bit[5] ^ bit[4]) << 7);
	// line parity
	const uint8_t temp = (uint8_t)(bit[7] ^ bit[6] ^ bit[5] ^ bit[4] ^ bit[3] ^ bit[2] ^ bit[1] ^ bit[0]);
	if (pos & 0x001) ecc[0] ^= (uint8_t)(temp << 1); else ecc[0] ^= (uint8_t)(temp << 0);
	if (pos & 0x002) ecc[0] ^= (uint8_t)(temp << 3); else ecc[0] ^= (uint8_t)(temp << 2);
	if (pos & 0x004) ecc[0] ^= (uint8_t)(temp << 5); else ecc[0] ^= (uint8_t)(temp << 4);
	if (pos & 0x008) ecc[0] ^= (uint8_t)(temp << 7); else ecc[0] ^= (uint8_t)(temp << 6);
	if (pos & 0x010) ecc[1] ^= (uint8_t)(temp << 1); else ecc[1] ^= (uint8_t)(temp << 0);
	if (pos & 0x020) ecc[1] ^= (uint8_t)(temp << 3); else ecc[1] ^= (uint8_t)(temp << 2);
	if (pos & 0x040) ecc[1] ^= (uint8_t)(temp << 5); else ecc[1] ^= (uint8_t)(temp << 4);
	if (pos & 0x080) ecc[1] ^= (uint8_t)(temp << 7); else ecc[1] ^= (uint8_t)(temp << 6);
	if (pos & 0x100) ecc[2] ^= (uint8_t)(temp << 1); else ecc[2] ^= (uint8_t)(temp << 0);
	if (pos & 0x200) ecc[3] ^= (uint8_t)(temp << 5); else ecc[3] ^= (uint8_t)(temp << 4);
	if (pos & 0x400) ecc[3] ^= (uint8_t)(temp << 7); else ecc[3] ^= (uint8_t)(temp << 6);
}

// the same as nand_update_mecc_ref from tables: the byte's column parity bits and parity, the line parity masks of
// the position's bit groups (made once from the reference)
static uint8_t s_ecc_col[256], s_ecc_par[256], s_ecc_l0[16], s_ecc_l1[16], s_ecc_l2[2], s_ecc_l3[4];
static int s_ecc_ready;

static void ecc_tables(void)
{
	for (int d = 0; d < 256; d++) {
		uint8_t e[4] = { 0, 0, 0, 0 };
		nand_update_mecc_ref(e, 0, (uint8_t)d);
		s_ecc_par[d] = (uint8_t)(e[0] & 1);   // (pos 0: line parity bit 0 of ecc[0] = the byte's parity)
		s_ecc_col[d] = (uint8_t)(e[2] & 0xfc);
	}
	for (int p = 0; p < 16; p++) {
		uint8_t e[4] = { 0, 0, 0, 0 };
		nand_update_mecc_ref(e, p, 1);
		s_ecc_l0[p] = e[0];
		uint8_t f[4] = { 0, 0, 0, 0 };
		nand_update_mecc_ref(f, p << 4, 1);
		s_ecc_l1[p] = f[1];
	}
	for (int p = 0; p < 2; p++) {
		uint8_t e[4] = { 0, 0, 0, 0 };
		nand_update_mecc_ref(e, p << 8, 1);
		s_ecc_l2[p] = (uint8_t)(e[2] & 3);
	}
	for (int p = 0; p < 4; p++) {
		uint8_t e[4] = { 0, 0, 0, 0 };
		nand_update_mecc_ref(e, p << 9, 1);
		s_ecc_l3[p] = e[3];
	}
	s_ecc_ready = 1;
}

static inline void nand_update_mecc(uint8_t *ecc, int pos, uint8_t data)
{
	ecc[2] ^= s_ecc_col[data];
	if (s_ecc_par[data]) {
		ecc[0] ^= s_ecc_l0[pos & 15];
		ecc[1] ^= s_ecc_l1[(pos >> 4) & 15];
		ecc[2] ^= s_ecc_l2[(pos >> 8) & 1];
		ecc[3] ^= s_ecc_l3[(pos >> 9) & 3];
	}
}

void s3c2410_nand_calculate_mecc(const uint8_t *data, uint32_t size, uint8_t *mecc)
{
	mecc[0] = mecc[1] = mecc[2] = mecc[3] = 0xff;
	for (uint32_t i = 0; i < size; i++)
		nand_update_mecc(mecc, (int)i, data[i]);
}

static void nand_update_ecc(s3c2410_t *s, uint8_t data)
{
	nand_update_mecc(ST.mecc, ST.ecc_pos++, data);
	if (ST.ecc_pos == 512)
		ST.ecc_pos = 0;
}

static void nand_cmd(s3c2410_t *s, uint8_t d) { if (s->nand_command_w) s->nand_command_w(s->user, d); }
static void nand_addr(s3c2410_t *s, uint8_t d) { if (s->nand_address_w) s->nand_address_w(s->user, d); }
static uint8_t nand_data(s3c2410_t *s) { return s->nand_data_r ? s->nand_data_r(s->user) : 0; }

static uint32_t nand_r(s3c2410_t *s, uint32_t offset)
{
	uint32_t data = ((uint32_t *)&ST.nand)[offset];
	switch (offset) {
	case 3: {   // NFDATA
		const uint8_t d = nand_data(s);
		nand_update_ecc(s, d);
		data = d;
		break;
	}
	case 5:   // NFECC
		data = (uint32_t)ST.mecc[2] << 16 | (uint32_t)ST.mecc[1] << 8 | ST.mecc[0];
		break;
	}
	return data;
}

static void nand_w(s3c2410_t *s, uint32_t offset, uint32_t data, uint32_t mask)
{
	uint32_t *r = &((uint32_t *)&ST.nand)[offset];
	const uint32_t old = *r;
	combine(r, data, mask);
	switch (offset) {
	case 0:   // NFCONF: bit 12 initializes the ECC
		if (data & (1u << 12)) {
			ST.mecc[0] = ST.mecc[1] = ST.mecc[2] = 0xff;
			ST.ecc_pos = 0;
		}
		break;
	case 4:   // NFSTAT: read only bits
		ST.nand.nfstat = (ST.nand.nfstat & ~3u) | (old & 3u);
		break;
	case 1:
		ST.data_count = 0;
		nand_cmd(s, (uint8_t)data);
		break;
	case 2:
		ST.data_count = 0;
		nand_addr(s, (uint8_t)data);
		break;
	case 3:
		if (s->nand_data_w)
			s->nand_data_w(s->user, (uint8_t)data);
		nand_update_ecc(s, (uint8_t)data);
		break;
	}
}

void s3c2410_frnb_w(s3c2410_t *s, int state)
{
	if (state == 0)
		ST.nand.nfstat &= ~1u;
	else
		ST.nand.nfstat |= 1u;
}

static void nand_auto_boot(s3c2410_t *s)
{
	const int om0 = s->pin_r ? s->pin_r(s->user, S3C2410_CORE_PIN_OM0) : 0;
	const int om1 = s->pin_r ? s->pin_r(s->user, S3C2410_CORE_PIN_OM1) : 0;
	if (om0 != 0 || om1 != 0)
		return;
	const int ncon = s->pin_r ? s->pin_r(s->user, S3C2410_CORE_PIN_NCON) : 0;
	uint8_t *ptr = ST.steppingstone;
	const int page_size = 512, address_cycle = ncon == 0 ? 3 : 4;
	nand_cmd(s, 0xff);
	for (int page = 0; page < (4 * 1024) / page_size; page++) {
		nand_cmd(s, 0x00);
		nand_addr(s, 0x00);
		nand_addr(s, (uint8_t)(page >> 0));
		nand_addr(s, (uint8_t)(page >> 8));
		if (address_cycle > 3)
			nand_addr(s, (uint8_t)(page >> 16));
		for (int i = 0; i < page_size; i++)
			*ptr++ = nand_data(s);
	}
	nand_cmd(s, 0xff);
}

/* ---- the SFR map ---- */

uint32_t s3c2410_read(s3c2410_t *s, uint32_t a)
{
	const uint32_t off = (a & 0xffffff) >> 2;
	switch (a >> 24) {
	case 0x48: return off < 0x34 / 4 ? ST.memcon[off] : 0;
	case 0x49: return off < 0x5c / 4 ? ST.usbhost[off] : 0;
	case 0x4a: return off < 8 ? ((uint32_t *)&ST.irq)[off] : 0;
	case 0x4b: {
		const uint32_t ch = (a >> 6) & 3, o = (a & 0x3f) >> 2;
		return ((a & 0xffff00) == 0 && o < 9) ? ((uint32_t *)&ST.dma[ch])[o] : 0;
	}
	case 0x4c: return off < 6 ? ((uint32_t *)&ST.clkpow)[off] : 0;
	case 0x4d:
		if (off < 0x64 / 4)
			return s3c2410_lcd_r(s, off);
		if (off >= 0x400 / 4 && off < 0x800 / 4)
			return ST.lcdpal[off - 0x400 / 4];
		return 0;
	case 0x4e: return off < 6 ? nand_r(s, off) : 0;
	case 0x50: {
		const uint32_t ch = (a >> 14) & 3, o = (a & 0x3fff) >> 2;
		return (ch < 3 && o < 11) ? uart_r(s, (int)ch, o) : 0;
	}
	case 0x51: {
		if (off >= 17)
			return 0;
		uint32_t data = ((uint32_t *)&ST.pwm)[off];
		switch (off) {
		case 5: data = (data & ~0xffffu) | pwm_observation(s, 0); break;
		case 8: data = (data & ~0xffffu) | pwm_observation(s, 1); break;
		case 11: data = (data & ~0xffffu) | pwm_observation(s, 2); break;
		case 14: data = (data & ~0xffffu) | pwm_observation(s, 3); break;
		case 16: data = (data & ~0xffffu) | pwm_observation(s, 4); break;
		}
		return data;
	}
	case 0x52: return (off >= 0x140 / 4 && off < 0x270 / 4) ? ST.usbdev[off - 0x140 / 4] : 0;
	case 0x53:
		if (off >= 3)
			return 0;
		if (off == 2 && BIT(ST.wdt.wtcon, 5))
			return wdt_current_count(s);
		return ((uint32_t *)&ST.wdt)[off];
	case 0x54:
		if (off >= 4)
			return 0;
		return off == 1 ? (ST.iic.iicstat & ~0xfu) : ((uint32_t *)&ST.iic)[off];
	case 0x55: return off < 5 ? ((uint32_t *)&ST.iis)[off] : 0;
	case 0x56: return off < 0xc0 / 4 ? gpio_r(s, off) : 0;
	case 0x57: return (off >= 0x40 / 4 && off < 0x8c / 4) ? ((uint32_t *)&ST.rtc)[off - 0x40 / 4] : 0;
	case 0x58:
		if (off >= 5)
			return 0;
		if (off == 3 || off == 4)   // ADCDAT0 / 1 (the board's data: 0)
			return ((uint32_t *)&ST.adc)[off] & ~0x3ffu;
		return ((uint32_t *)&ST.adc)[off];
	case 0x59: {
		const uint32_t ch = (a >> 5) & 1, o = (a & 0x1f) >> 2;
		if ((a & 0xffffc0) != 0 || o >= 6)
			return 0;
		uint32_t data = ((uint32_t *)&ST.spi[ch])[o];
		if (o == 1)
			data |= 1;   // SPSTA: transfer ready
		return data;
	}
	case 0x5a: return off < 0x44 / 4 ? ST.sdi[off] : 0;
	}
	return 0;
}

void s3c2410_write(s3c2410_t *s, uint32_t a, uint32_t data, uint32_t mask)
{
	const uint32_t off = (a & 0xffffff) >> 2;
	switch (a >> 24) {
	case 0x48: if (off < 0x34 / 4) combine(&ST.memcon[off], data, mask); break;
	case 0x49: if (off < 0x5c / 4) combine(&ST.usbhost[off], data, mask); break;
	case 0x4a:
		if (off < 8) {
			uint32_t *r = &((uint32_t *)&ST.irq)[off];
			const uint32_t old = *r;
			combine(r, data, mask);
			switch (off) {
			case 0:   // SRCPND: the bits written as 1 cleared
				ST.irq.srcpnd = old & ~data;
				ST.irq.intoffset = 0;
				check_pending_irq(s);
				break;
			case 2: check_pending_irq(s); break;   // INTMSK
			case 4:   // INTPND
				ST.irq.intpnd = old & ~data;
				ST.irq.intoffset = 0;
				check_pending_irq(s);
				break;
			case 6:   // SUBSRCPND
				ST.irq.subsrcpnd = old & ~data;
				check_pending_subirq(s);
				break;
			case 7: check_pending_subirq(s); break;   // INTSUBMSK
			}
		}
		break;
	case 0x4b: {
		const uint32_t ch = (a >> 6) & 3, o = (a & 0x3f) >> 2;
		if ((a & 0xffff00) == 0 && o < 9)
			dma_w(s, (int)ch, o, data, mask);
		break;
	}
	case 0x4c: if (off < 6) clkpow_w(s, off, data, mask); break;
	case 0x4d:
		if (off < 0x64 / 4)
			lcd_w(s, off, data, mask);
		else if (off >= 0x400 / 4 && off < 0x800 / 4)
			combine(&ST.lcdpal[off - 0x400 / 4], data, mask);
		break;
	case 0x4e: if (off < 6) nand_w(s, off, data, mask); break;
	case 0x50: {
		const uint32_t ch = (a >> 14) & 3, o = (a & 0x3fff) >> 2;
		if (ch < 3 && o < 11)
			uart_w(s, (int)ch, o, data, mask);
		break;
	}
	case 0x51: if (off < 17) pwm_w(s, off, data, mask); break;
	case 0x52: if (off >= 0x140 / 4 && off < 0x270 / 4) combine(&ST.usbdev[off - 0x140 / 4], data, mask); break;
	case 0x53: if (off < 3) wdt_w(s, off, data, mask); break;
	case 0x54: if (off < 4) iic_w(s, off, data, mask); break;
	case 0x55: if (off < 5) iis_w(s, off, data, mask); break;
	case 0x56: if (off < 0xc0 / 4) gpio_w(s, off, data, mask); break;
	case 0x57: if (off >= 0x40 / 4 && off < 0x8c / 4) rtc_w(s, off - 0x40 / 4, data, mask); break;
	case 0x58: if (off < 5) adc_w(s, off, data, mask); break;
	case 0x59: {
		const uint32_t ch = (a >> 5) & 1, o = (a & 0x1f) >> 2;
		if ((a & 0xffffc0) == 0 && o < 6)
			combine(&((uint32_t *)&ST.spi[ch])[o], data, mask);
		break;
	}
	case 0x5a: if (off < 0x44 / 4) combine(&ST.sdi[off], data, mask); break;
	}
}

/* ---- the timers' callbacks and the run loop ---- */

static void timer_fire(s3c2410_t *s, int id)
{
	static const int ch_int[] = { INT_TIMER0, INT_TIMER1, INT_TIMER2, INT_TIMER3, INT_TIMER4 };
	switch (id) {
	case S3C_T_PWM0: case S3C_T_PWM1: case S3C_T_PWM2: case S3C_T_PWM3: case S3C_T_PWM4: {
		const int ch = id - S3C_T_PWM0;
		if (BITS(ST.pwm.tcfg1, 23, 20) == (uint32_t)(ch + 1))
			dma_request_pwm(s);
		else
			request_irq(s, (uint32_t)ch_int[ch]);
		break;
	}
	case S3C_T_WDT:
		if (BIT(ST.wdt.wtcon, 2))
			request_irq(s, INT_WDT);
		if (BIT(ST.wdt.wtcon, 0))
			rbx_log("s3c2410: watchdog reset (not emulated)");
		break;
	case S3C_T_IIC:
		ST.iic_count++;
		if (BIT(ST.iic.iiccon, 5)) {
			ST.iic.iiccon |= 1u << 4;
			request_irq(s, INT_IIC);
		}
		break;
	case S3C_T_IIS: dma_request_iis(s); break;
	case S3C_T_LCD:
		if (s->prof_lcd)
			rbx_prof_set(s->prof_lcd);
		lcd_timer_exp(s);
		if (s->prof_dev)
			rbx_prof_set(s->prof_dev);
		break;
	case S3C_T_RTC_TICK: request_irq(s, INT_TICK); break;
	case S3C_T_RTC_UPDATE: rtc_update(s); break;
	}
}

void s3c2410_run_to(s3c2410_t *s, int64_t until)
{
	rebase(s);   // (keeps the cycle product small)
	for (;;) {
		const int64_t now = s3c2410_now(s);
		// events due: the VBLANK start first (MAME's screen timers), then the device timers in time order
		const int64_t vb = ST.vblank_start_ps + ST.frame_ps;
		int64_t next = vb;
		int id = -1;
		for (int k = 0; k < S3C_T_COUNT; k++)
			if (ST.t[k].when >= 0 && ST.t[k].when < next) {
				next = ST.t[k].when;
				id = k;
			}
		if (next <= now) {
			if (id < 0) {
				ST.vblank_start_ps = vb;
				video_update(s);
			} else {
				ST.t[id].when = ST.t[id].period ? ST.t[id].when + ST.t[id].period : -1;
				timer_fire(s, id);
			}
			continue;
		}
		if (now >= until)
			break;
		const int64_t stop = next < until ? next : until;
		s_run_stop = stop;
		if (ST.halted) {
			// (the CPU suspended: the clock moved on without it)
			ST.base_ps = stop;
			ST.base_cycles = cpu_cycles(s);
		} else if (ST.spin_until > now) {
			if (s->poll_q) {   // (s3c2410_spin_poll: an interrupt the CPU takes ends it at the next step)
				const arm7_t *c = s->cpu;
				if ((c->pending_irq && !(c->cpsr & 0x80)) || (c->pending_fiq && !(c->cpsr & 0x40))) {
					const int64_t q = s->poll_q;
					const int64_t e = s->poll_from + (now - s->poll_from + q - 1) / q * q;
					if (e < ST.spin_until)
						ST.spin_until = e;
					s->poll_q = 0;
					if (ST.spin_until <= now)
						continue;
				}
			}
			ST.base_ps = ST.spin_until < stop ? ST.spin_until : stop;
			ST.base_cycles = cpu_cycles(s);
		} else {
			const int64_t d = stop - now;
			int64_t cyc = rbx_div64((d << 16) + (int64_t)ST.ps_q16 - 1, (int64_t)ST.ps_q16);
			if (cyc < 1)
				cyc = 1;
			if (cyc > 0x40000000)
				cyc = 0x40000000;
			if (s->prof_cpu)
				rbx_prof_set(s->prof_cpu);
			arm7_run(s->cpu, (int)cyc);
			if (s->prof_dev)
				rbx_prof_set(s->prof_dev);
		}
	}
	s_run_stop = 0;
}

void s3c2410_spin(s3c2410_t *s, int64_t ps)
{
	ST.spin_until = s3c2410_now(s) + ps;
	s->poll_q = 0;
	arm7_end_timeslice(s->cpu);
}

void s3c2410_spin_poll(s3c2410_t *s, int64_t q, int wait_set)
{
	// (s3c2410_lcd_r: VSTATUS set while vpos > vpos_max, until the frame's line 0)
	const int vblank = s3c2410_vpos(s) > (int)ST.vpos_max;
	if (vblank != (wait_set != 0)) {   // (the read ends the loop: one step)
		s3c2410_spin(s, q);
		return;
	}
	const int64_t d = time_until_pos(s, vblank ? 0 : (int)ST.vpos_max + 1, 0);
	const int64_t now = s3c2410_now(s);
	const int64_t n = d > q ? (d + q - 1) / q : 1;
	ST.spin_until = now + n * q;
	s->poll_from = now;
	s->poll_q = q;
	arm7_end_timeslice(s->cpu);
}

/* ---- init / reset / state ---- */

int s3c2410_init(s3c2410_t *s, arm7_t *cpu, uint32_t clock)
{
	memset(s, 0, sizeof(*s));
	s->cpu = cpu;
	s->clock = clock;
	s->fb = (uint16_t *)calloc((size_t)S3C2410_FB_W * S3C2410_FB_H, 2);
	s->fb_show = (uint16_t *)calloc((size_t)S3C2410_FB_W * S3C2410_FB_H, 2);
	s->fb_old[0] = (uint16_t *)calloc((size_t)S3C2410_FB_W * S3C2410_FB_H, 2);
	s->fb_old[1] = (uint16_t *)calloc((size_t)S3C2410_FB_W * S3C2410_FB_H, 2);
	const char *e = getenv("RBX_S3C_UART");
	s->uart_log = e && *e == '1';
	if (!s_ecc_ready)
		ecc_tables();
	return (s->fb && s->fb_show && s->fb_old[0] && s->fb_old[1]) ? 0 : -1;
}

void s3c2410_exit(s3c2410_t *s)
{
	free(s->fb);
	free(s->fb_show);
	free(s->fb_old[0]);
	free(s->fb_old[1]);
	s->fb = s->fb_show = s->fb_old[0] = s->fb_old[1] = NULL;
}

void s3c2410_reset(s3c2410_t *s, uint32_t cpu_clock)
{
	// the clock and the screen first (MAME: the machine's time goes on; here it starts again at 0)
	ST.base_ps = 0;
	ST.base_cycles = cpu_cycles(s);
	ST.cpu_clock = cpu_clock;
	ST.ps_q16 = ((uint64_t)PS_PER_S << 16) / cpu_clock;
	ST.halted = 0;
	ST.spin_until = 0;
	s->poll_q = 0;
	for (int k = 0; k < S3C_T_COUNT; k++) {
		ST.t[k].when = -1;
		ST.t[k].period = 0;
	}
	screen_configure(s, 455, 262, 0, 0, 320 - 1, 256 - 1, PS_PER_S / 60);   // (the board's screen before the LCD)
	ST.vblank_start_ps = 0;
	ST.lcd_rendered = 0;
	s->show_valid = 0;
	s->fb_w = s->fb_h = 0;
	memset(s->fb, 0, (size_t)S3C2410_FB_W * S3C2410_FB_H * 2);
	memset(s->fb_show, 0, (size_t)S3C2410_FB_W * S3C2410_FB_H * 2);
	memset(s->fb_old[0], 0, (size_t)S3C2410_FB_W * S3C2410_FB_H * 2);
	memset(s->fb_old[1], 0, (size_t)S3C2410_FB_W * S3C2410_FB_H * 2);
	s->fb_stale = s->fb_maxw = s->fb_maxh = 0;

	// (MAME s3c24xx_device_reset)
	for (int ch = 0; ch < 3; ch++) {
		memset(&ST.uart[ch], 0, sizeof(ST.uart[ch]));
		ST.uart[ch].utrstat = 6;
	}
	memset(&ST.pwm, 0, sizeof(ST.pwm));
	memset(ST.pwm_cnt, 0, sizeof(ST.pwm_cnt));
	memset(ST.pwm_cmp, 0, sizeof(ST.pwm_cmp));
	memset(ST.pwm_freq, 0, sizeof(ST.pwm_freq));
	memset(ST.dma, 0, sizeof(ST.dma));
	memset(&ST.iic, 0, sizeof(ST.iic));
	ST.iic_count = 0;
	memset(&ST.iis, 0, sizeof(ST.iis));
	ST.iis_fifo_index = 0;
	ST.iis.iiscon = 0x0100;
	memset(&ST.lcd, 0, sizeof(ST.lcd));
	ST.lcd.lcdintmsk = 3;
	ST.lcd.lpcsel = 4;
	ST.vramaddr_cur = ST.vramaddr_max = ST.offsize = ST.pagewidth_cur = ST.pagewidth_max = 0;
	ST.bppmode = ST.bswp = ST.hwswp = ST.tpal = 0;
	ST.lcd_vpos = ST.lcd_hpos = 0;
	ST.framerate = 0;
	ST.hpos_min = ST.hpos_max = ST.vpos_min = ST.vpos_max = 0;
	memset(&ST.rtc, 0, sizeof(ST.rtc));
	ST.rtc.almday = 1;
	ST.rtc.almmon = 1;
	t_adjust(s, S3C_T_RTC_UPDATE, PS_PER_S, PS_PER_S);
	memset(&ST.wdt, 0, sizeof(ST.wdt));
	ST.wdt.wtcon = 0x8021;
	ST.wdt.wtdat = 0x8000;
	ST.wdt.wtcnt = 0x8000;
	ST.wdt_freq = ST.wdt_cnt = 0;
	memset(&ST.irq, 0, sizeof(ST.irq));
	ST.line_irq = ST.line_fiq = 0;
	ST.irq.intmsk = 0xffffffffu;
	ST.irq.priority = 0x7f;
	ST.irq.intsubmsk = 0x07ff;
	gpio_reset(s);
	memset(ST.memcon, 0, sizeof(ST.memcon));
	for (int k = 1; k <= 6; k++)
		ST.memcon[k] = 0x00000700;
	ST.memcon[7] = ST.memcon[8] = 0x00018008;
	ST.memcon[9] = 0x00ac0000;
	clkpow_reset(s);
	memset(ST.usbhost, 0, sizeof(ST.usbhost));
	memset(ST.usbdev, 0, sizeof(ST.usbdev));
	memset(&ST.adc, 0, sizeof(ST.adc));
	ST.adc.adccon = 0x3fc4;
	ST.adc.adctsc = 0x58;
	ST.adc.adcdly = 0xff;
	for (int ch = 0; ch < 2; ch++) {
		memset(&ST.spi[ch], 0, sizeof(ST.spi[ch]));
		ST.spi[ch].spsta = 1;
		ST.spi[ch].sppin = 2;
	}
	memset(ST.sdi, 0, sizeof(ST.sdi));
	ST.sdi[0x24 / 4] = 0x2000;
	memset(&ST.nand, 0, sizeof(ST.nand));
	memset(ST.mecc, 0, sizeof(ST.mecc));
	ST.ecc_pos = ST.data_count = 0;
	memset(ST.steppingstone, 0, sizeof(ST.steppingstone));
	nand_auto_boot(s);
	for (int ch = 0; ch < 3; ch++)
		s->uart_len[ch] = 0;
}

int s3c2410_state(s3c2410_t *s, void *ctx, int load)
{
	(void)load;
	if (rbx_state_io(ctx, "s3c2410", &s->st, sizeof(s->st)))
		return -1;
	return 0;
}
