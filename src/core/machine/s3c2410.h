/*  Samsung S3C2410 SoC peripherals (memory / clock / power controllers, interrupt controller, DMA, LCD controller,
    NAND flash controller with the NAND auto boot into the 4 KB steppingstone, UARTs, PWM timers, watchdog, IIC, IIS,
    GPIO, RTC, ADC, SPI, SDI, USB register files), ported to C from MAME 0.289 src/devices/machine/s3c2410.cpp,
    s3c2410.h, s3c24xx.cpp, s3c24xx.h and s3c24xx.hxx (BSD-3-Clause, copyright-holders: Tim Schuerewegen), the
    DEVICE_S3C2410 paths. The CPU is the core's ARM7 in its ARM9 form (cpu/arm7, arm9 = 1, with the MMU).
    ReBOX: MAME's timers are kept as expiry times in picoseconds on a clock made from the CPU's cycles (the CPU clock
    follows MPLLCON / CLKSLOW as MAME's set_unscaled_clock); the board's loop runs the CPU up to the next expiry
    (s3c2410_run_to). The screen is MAME's raster screen as the LCD controller configures it (the frame from one
    VBLANK start to the next): at the VBLANK start the picture rendered last is shown and the LCD DMA reloaded
    (MAME s3c24xx_video_update), at the first visible line the whole frame is read from memory (MAME's LCD timer,
    TFT 8 / 16 bpp and the TPAL colour; the STN and 1 / 2 / 4 bpp TFT modes are not ported). LCDCON1 / LCDCON5
    report the raster position as MAME's screen vpos gives it. CLKCON IDLE halts the CPU until an interrupt, as
    MAME's suspend. The IIS FIFO and the DMA timers are register files (MAME's IIS writes go to a callback ghosteo
    does not connect; MAME's DMA timer does nothing).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_S3C2410_H
#define RBX_S3C2410_H

#include <stdint.h>
#include "../cpu/arm7/arm7.h"

enum { S3C2410_GPIO_PORT_A, S3C2410_GPIO_PORT_B, S3C2410_GPIO_PORT_C, S3C2410_GPIO_PORT_D, S3C2410_GPIO_PORT_E,
       S3C2410_GPIO_PORT_F, S3C2410_GPIO_PORT_G, S3C2410_GPIO_PORT_H };
enum { S3C2410_CORE_PIN_NCON, S3C2410_CORE_PIN_OM0, S3C2410_CORE_PIN_OM1 };

// the visible picture's largest size (the LCD's HOZVAL + 1, LINEVAL + 1)
#define S3C2410_FB_W 640
#define S3C2410_FB_H 480

enum { S3C_T_PWM0, S3C_T_PWM1, S3C_T_PWM2, S3C_T_PWM3, S3C_T_PWM4, S3C_T_WDT, S3C_T_IIC, S3C_T_IIS, S3C_T_LCD,
       S3C_T_RTC_TICK, S3C_T_RTC_UPDATE, S3C_T_COUNT };

typedef struct {
	int64_t when, period;   // expiry (ps), repeat period (0 = once); when < 0: off
} s3c2410_timer;

typedef struct {
	/* ---- saved (st) ---- */
	struct {
		uint32_t memcon[0x34 / 4];
		uint32_t usbhost[0x5c / 4];
		struct { uint32_t srcpnd, intmod, intmsk, priority, intpnd, intoffset, subsrcpnd, intsubmsk; } irq;
		int32_t line_irq, line_fiq;
		struct { uint32_t disrc, disrcc, didst, didstc, dcon, dstat, dcsrc, dcdst, dmasktrig; } dma[4];
		struct { uint32_t locktime, mpllcon, upllcon, clkcon, clkslow, clkdivn; } clkpow;
		struct {
			uint32_t lcdcon1, lcdcon2, lcdcon3, lcdcon4, lcdcon5, lcdsaddr1, lcdsaddr2, lcdsaddr3, redlut, greenlut,
			         bluelut, reserved[8], dithmode, tpal, lcdintpnd, lcdsrcpnd, lcdintmsk, lpcsel;
		} lcd;
		uint32_t lcdpal[0x400 / 4];
		// LCD DMA (MAME m_lcd)
		uint32_t vramaddr_cur, vramaddr_max, offsize, pagewidth_cur, pagewidth_max, bppmode, bswp, hwswp, tpal;
		uint32_t hpos_min, hpos_max, vpos_min, vpos_max;
		int32_t lcd_vpos, lcd_hpos;
		double framerate;
		struct { uint32_t nfconf, nfcmd, nfaddr, nfdata, nfstat, nfecc; } nand;
		uint8_t mecc[4];
		int32_t ecc_pos, data_count;
		struct { uint32_t ulcon, ucon, ufcon, umcon, utrstat, uerstat, ufstat, umstat, utxh, urxh, ubrdiv; } uart[3];
		struct { uint32_t tcfg0, tcfg1, tcon, tcntb0, tcmpb0, tcnto0, tcntb1, tcmpb1, tcnto1, tcntb2, tcmpb2, tcnto2,
		         tcntb3, tcmpb3, tcnto3, tcntb4, tcnto4; } pwm;
		uint32_t pwm_cnt[5], pwm_cmp[5], pwm_freq[5];
		uint32_t usbdev[0x130 / 4];
		struct { uint32_t wtcon, wtdat, wtcnt; } wdt;
		uint32_t wdt_freq, wdt_cnt;
		struct { uint32_t iiccon, iicstat, iicadd, iicds; } iic;
		int32_t iic_count;
		struct { uint32_t iiscon, iismod, iispsr, iisfcon, iisfifo; } iis;
		uint16_t iis_fifo[8];
		int32_t iis_fifo_index;
		uint32_t gpio[0xc0 / 4];
		struct { uint32_t rtccon, ticnt, reserved[2], rtcalm, almsec, almmin, almhour, almday, almmon, almyear, rtcrst,
		         bcdsec, bcdmin, bcdhour, bcdday, bcddow, bcdmon, bcdyear; } rtc;
		struct { uint32_t adccon, adctsc, adcdly, adcdat0, adcdat1; } adc;
		struct { uint32_t spcon, spsta, sppin, sppre, sptdat, sprdat; } spi[2];
		uint32_t sdi[0x44 / 4];
		uint8_t steppingstone[4096];
		s3c2410_timer t[S3C_T_COUNT];
		// the clock: now = base_ps + (CPU cycles - base_cycles) * ps_q16 >> 16
		int64_t base_ps, base_cycles;
		uint64_t ps_q16;
		uint32_t cpu_clock;
		int32_t halted;
		int64_t spin_until;   // (MAME spin_until_time: the CPU stopped until then, ps)
		// the screen (MAME screen_device as configured): total size, visible area, frame period; the VBLANK start
		int32_t scr_w, scr_h, vis_min_x, vis_max_x, vis_min_y, vis_max_y;
		int64_t frame_ps, vblank_start_ps;
		int32_t lcd_rendered;   // a picture was rendered since the last VBLANK
	} st;
	/* ---- not saved ---- */
	arm7_t *cpu;
	uint32_t clock;          // the crystal (12 MHz)
	// the picture (16-bit colour words or palette words: the TFT 16 bpp value) and its colour mode, rendered at the
	// LCD timer; shown: the frame at the VBLANK start (fb_show, fb_w x fb_h, fb_565 = LCDCON5 FRM565).
	// Four buffers in turn instead of a copy: at the VBLANK start fb becomes fb_show and the oldest becomes fb, so a
	// shown buffer is not written again before the third VBLANK after it (a renderer a frame behind may read it in
	// place). fb_stale: fb still holds an old frame, the picture is fb_show until the next LCD read (which copies it
	// back unless it covers the whole picture); fb_maxw / fb_maxh: the largest picture since the reset (zero beyond)
	uint16_t *fb, *fb_show, *fb_old[2];
	int fb_w, fb_h, fb_565, show_w, show_h, show_565, show_valid;
	int fb_stale, fb_maxw, fb_maxh;
	// the bus (physical): the LCD and DMA reads, the NAND auto boot
	uint8_t *sdram;          // the SDRAM's host memory (guest byte order) and its physical range
	uint32_t sdram_base, sdram_size;
	uint8_t (*bus_r8)(void *user, uint32_t a);
	uint16_t (*bus_r16)(void *user, uint32_t a);
	uint32_t (*bus_r32)(void *user, uint32_t a);
	void (*bus_w8)(void *user, uint32_t a, uint8_t v);
	void (*bus_w16)(void *user, uint32_t a, uint16_t v);
	void (*bus_w32)(void *user, uint32_t a, uint32_t v);
	// the board (MAME's callbacks; NULL: MAME's defaults)
	int (*pin_r)(void *user, int pin);
	uint32_t (*port_r)(void *user, int port);
	void (*port_w)(void *user, int port, uint32_t data, uint32_t mask);
	void (*scl_w)(void *user, int state);
	int (*sda_r)(void *user);
	void (*sda_w)(void *user, int state);
	void (*nand_command_w)(void *user, uint8_t data);
	void (*nand_address_w)(void *user, uint8_t data);
	uint8_t (*nand_data_r)(void *user);
	void (*nand_data_w)(void *user, uint8_t data);
	void *user;
	// (rbx_prof ids, 0 = none: the CPU's run and the device's own work, the LCD's frame read)
	uint8_t prof_cpu, prof_dev, prof_lcd;
	// (s3c2410_spin_poll: the spin's start and quantum, ps; 0: none. Not in the state: a state saved in such a spin
	// goes on as a plain spin)
	int64_t poll_from, poll_q;
	int uart_log;            // (RBX_S3C_UART=1: the UARTs' output to the log)
	char uart_line[3][128];
	int uart_len[3];
} s3c2410_t;

// clock: the crystal (MAME's device clock, 12 MHz on ghosteo). The callbacks and bus are set after this
int s3c2410_init(s3c2410_t *s, arm7_t *cpu, uint32_t clock);
void s3c2410_exit(s3c2410_t *s);
// MAME device_reset (with the NAND auto boot into the steppingstone; the CPU's clock back to cpu_clock)
void s3c2410_reset(s3c2410_t *s, uint32_t cpu_clock);
// the SFR area 0x48000000-0x5affffff (32-bit accesses; mask: the bytes written)
uint32_t s3c2410_read(s3c2410_t *s, uint32_t a);
void s3c2410_write(s3c2410_t *s, uint32_t a, uint32_t data, uint32_t mask);
// now (ps), the CPU's clock with its cycles of the slice in progress
int64_t s3c2410_now(const s3c2410_t *s);
// run the CPU (and the timers, the VBLANK / LCD events) until `until` (ps)
void s3c2410_run_to(s3c2410_t *s, int64_t until);
// MAME spin_until_time(now + ps): the CPU stops after the current instruction and runs again then
void s3c2410_spin(s3c2410_t *s, int64_t ps);
// a poll of LCDCON5's VSTATUS that loops while it is set (wait_set) or clear, spun as MAME's speedup does
// (spin_until_time of q ps at each read) but in one spin: until the first q step at or after VSTATUS changes, or the
// first q step at or after an interrupt the CPU takes comes; one step when the read ends the loop
void s3c2410_spin_poll(s3c2410_t *s, int64_t q, int wait_set);
// MAME screen vpos at now
int s3c2410_vpos(const s3c2410_t *s);
// the next VBLANK start (ps)
static inline int64_t s3c2410_next_vblank(const s3c2410_t *s) { return s->st.vblank_start_ps + s->st.frame_ps; }
// MAME s3c2410_nand_calculate_mecc
void s3c2410_nand_calculate_mecc(const uint8_t *data, uint32_t size, uint8_t *mecc);
void s3c2410_frnb_w(s3c2410_t *s, int state);
void s3c2410_request_eint(s3c2410_t *s, uint32_t number);
int s3c2410_state(s3c2410_t *s, void *ctx, int load);
// MAME s3c24xx_lcd_r (the speedup handlers read through it)
uint32_t s3c2410_lcd_r(s3c2410_t *s, uint32_t offset);

#endif
