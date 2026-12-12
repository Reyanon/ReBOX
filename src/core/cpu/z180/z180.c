/*  Zilog Z180 / Hitachi HD647180X. Ported from MAME 0.289 src/devices/cpu/z180/z180.cpp, z180.h,
    hd647180x.cpp (BSD-3-Clause, copyright-holders: Juergen Buchmueller, AJR); the opcodes in z180ops.inc.
    This file is part of ReBOX. GPL-2.0-or-later.
    Not here: the ASCI / CSI/O channels, the DMA channels (their registers are kept, nothing is moved), the
    HD647180X's timer 2 (as in MAME).
*/
#include "z180.h"

#include <stdlib.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t offs_t;

typedef union {
	struct { uint8_t l, h, h2, h3; } b;
	struct { uint16_t l, h; } w;
	uint32_t d;
} PAIR;
typedef union {
	struct { uint8_t l, h; } b;
	uint16_t w;
} PAIR16;

z180_bus z180_cb;

/* interrupt priorities */
#define Z180_INT_TRAP   0
#define Z180_INT_NMI    1
#define Z180_INT_IRQ0   2
#define Z180_INT_IRQ1   3
#define Z180_INT_IRQ2   4
#define Z180_INT_PRT0   5
#define Z180_INT_PRT1   6
#define Z180_INT_DMA0   7
#define Z180_INT_DMA1   8
#define Z180_INT_CSIO   9
#define Z180_INT_ASCI0  10
#define Z180_INT_ASCI1  11
#define Z180_INT_MAX    Z180_INT_ASCI1

enum { Z180_TABLE_op, Z180_TABLE_cb, Z180_TABLE_ed, Z180_TABLE_xy, Z180_TABLE_xycb, Z180_TABLE_ex };

static struct z180_regs {
	PAIR      m_PREPC, m_PC, m_SP, m_AF, m_BC, m_DE, m_HL, m_IX, m_IY;
	PAIR      m_AF2, m_BC2, m_DE2, m_HL2;
	uint8_t   m_R, m_R2, m_IFF1, m_IFF2, m_HALT, m_IM, m_I;
	uint8_t   m_tmdr_latch;
	uint8_t   m_read_tcr_tmdr[2];
	uint32_t  m_iol;
	PAIR16    m_tmdr[2];
	PAIR16    m_rldr[2];
	uint8_t   m_tcr;
	uint8_t   m_frc;
	uint8_t   m_frc_prescale;
	PAIR      m_dma_sar0;
	PAIR      m_dma_dar0;
	PAIR16    m_dma_bcr[2];
	PAIR      m_dma_mar1;
	PAIR      m_dma_iar1;
	uint8_t   m_dstat, m_dmode, m_dcntl, m_il, m_itc, m_rcr;
	uint8_t   m_mmu_cbr, m_mmu_bbr, m_mmu_cbar, m_omcr, m_iocr;
	offs_t    m_mmu[16];
	uint8_t   m_tmdrh[2];
	uint16_t  m_tmdr_value[2];
	uint8_t   m_nmi_state, m_nmi_pending;
	uint8_t   m_irq_state[3];
	uint8_t   m_int_pending[Z180_INT_MAX + 1];
	uint8_t   m_after_EI;
	uint32_t  m_ea;
	int32_t   m_icount;
	int32_t   m_extra_cycles;
	// HD647180X
	uint8_t   m_ccsr, m_rmcr, m_dera, m_odr[7], m_ddr[7];
	PAIR16    m_t2frc, m_t2ocr[2], m_t2icr;
	uint8_t   m_t2csr[2];
	uint8_t   m_iram[512];
	int64_t   cycles;
} Z;

#define m_PREPC Z.m_PREPC
#define m_PC Z.m_PC
#define m_SP Z.m_SP
#define m_AF Z.m_AF
#define m_BC Z.m_BC
#define m_DE Z.m_DE
#define m_HL Z.m_HL
#define m_IX Z.m_IX
#define m_IY Z.m_IY
#define m_AF2 Z.m_AF2
#define m_BC2 Z.m_BC2
#define m_DE2 Z.m_DE2
#define m_HL2 Z.m_HL2
#define m_R Z.m_R
#define m_R2 Z.m_R2
#define m_IFF1 Z.m_IFF1
#define m_IFF2 Z.m_IFF2
#define m_HALT Z.m_HALT
#define m_IM Z.m_IM
#define m_I Z.m_I
#define m_tmdr_latch Z.m_tmdr_latch
#define m_read_tcr_tmdr Z.m_read_tcr_tmdr
#define m_iol Z.m_iol
#define m_tmdr Z.m_tmdr
#define m_rldr Z.m_rldr
#define m_tcr Z.m_tcr
#define m_frc Z.m_frc
#define m_frc_prescale Z.m_frc_prescale
#define m_dma_sar0 Z.m_dma_sar0
#define m_dma_dar0 Z.m_dma_dar0
#define m_dma_bcr Z.m_dma_bcr
#define m_dma_mar1 Z.m_dma_mar1
#define m_dma_iar1 Z.m_dma_iar1
#define m_dstat Z.m_dstat
#define m_dmode Z.m_dmode
#define m_dcntl Z.m_dcntl
#define m_il Z.m_il
#define m_itc Z.m_itc
#define m_rcr Z.m_rcr
#define m_mmu_cbr Z.m_mmu_cbr
#define m_mmu_bbr Z.m_mmu_bbr
#define m_mmu_cbar Z.m_mmu_cbar
#define m_omcr Z.m_omcr
#define m_iocr Z.m_iocr
#define m_mmu Z.m_mmu
#define m_tmdrh Z.m_tmdrh
#define m_tmdr_value Z.m_tmdr_value
#define m_nmi_state Z.m_nmi_state
#define m_nmi_pending Z.m_nmi_pending
#define m_irq_state Z.m_irq_state
#define m_int_pending Z.m_int_pending
#define m_after_EI Z.m_after_EI
#define m_ea Z.m_ea
#define m_icount Z.m_icount
#define m_extra_cycles Z.m_extra_cycles

static const uint8_t *s_rom;     // the internal ROM (NULL: none)
static uint32_t s_rom_size;
static const uint8_t *m_cc[6];
static const int m_extended_io = 1;   // (HD647180X; Z80180: 0)
#define s_ram_base ((uint32_t)(Z.m_rmcr >> 4) << 16 | 0xfe00)   // the internal RAM's physical address

#define CF  0x01
#define NF  0x02
#define PF  0x04
#define VF  PF
#define XF  0x08
#define HF  0x10
#define YF  0x20
#define ZF  0x40
#define SF  0x80

#define _PPC    m_PREPC.d
#define _PCD    m_PC.d
#define _PC     m_PC.w.l
#define _SPD    m_SP.d
#define _SP     m_SP.w.l
#define _AFD    m_AF.d
#define _AF     m_AF.w.l
#define _A      m_AF.b.h
#define _F      m_AF.b.l
#define _BCD    m_BC.d
#define _BC     m_BC.w.l
#define _B      m_BC.b.h
#define _C      m_BC.b.l
#define _DED    m_DE.d
#define _DE     m_DE.w.l
#define _D      m_DE.b.h
#define _E      m_DE.b.l
#define _HLD    m_HL.d
#define _HL     m_HL.w.l
#define _H      m_HL.b.h
#define _L      m_HL.b.l
#define _IXD    m_IX.d
#define _IX     m_IX.w.l
#define _HX     m_IX.b.h
#define _LX     m_IX.b.l
#define _IYD    m_IY.d
#define _IY     m_IY.w.l
#define _HY     m_IY.b.h
#define _LY     m_IY.b.l

#define Z180_TCR_TIF1           0x80
#define Z180_TCR_TIF0           0x40
#define Z180_TCR_TIE1           0x20
#define Z180_TCR_TIE0           0x10
#define Z180_TCR_TOC1           0x08
#define Z180_TCR_TOC0           0x04
#define Z180_TCR_TDE1           0x02
#define Z180_TCR_TDE0           0x01
#define Z180_SAR0_MASK          0x0fffff
#define Z180_DAR0_MASK          0x0fffff
#define Z180_MAR1_MASK          0x0fffff
#define Z180_IAR1_MASK          0xcfffff
#define Z180_DSTAT_DE1          0x80
#define Z180_DSTAT_DE0          0x40
#define Z180_DSTAT_DWE1         0x20
#define Z180_DSTAT_DWE0         0x10
#define Z180_DSTAT_DIE1         0x08
#define Z180_DSTAT_DIE0         0x04
#define Z180_DSTAT_DME          0x01
#define Z180_DSTAT_MASK         0xfd
#define Z180_DMODE_MASK         0x3e
#define Z180_IL_IL              0xe0
#define Z180_IL_MASK            0xe0
#define Z180_ITC_TRAP           0x80
#define Z180_ITC_UFO            0x40
#define Z180_ITC_ITE2           0x04
#define Z180_ITC_ITE1           0x02
#define Z180_ITC_ITE0           0x01
#define Z180_ITC_MASK           0xc7
#define Z180_RCR_REFE           0x80
#define Z180_RCR_REFW           0x40
#define Z180_RCR_MASK           0xc3
#define Z180_OMCR_M1E           0x80
#define Z180_OMCR_M1TE          0x40
#define Z180_OMCR_IOC           0x20
#define Z180_OMCR_MASK          0xe0

#define Z180_PREFIX_op          0
#define Z180_PREFIX_cb          1
#define Z180_PREFIX_dd          2
#define Z180_PREFIX_ed          3
#define Z180_PREFIX_fd          4
#define Z180_PREFIX_xycb        5
#define Z180_PREFIX_COUNT       (Z180_PREFIX_xycb + 1)

static uint8_t SZ[256];
static uint8_t SZ_BIT[256];
static uint8_t SZP[256];
static uint8_t SZHV_inc[256];
static uint8_t SZHV_dec[256];
static uint8_t *SZHVC_add, *SZHVC_sub;   // (2 * 64 KB each, on the heap)

// ---- the buses ----
static inline uint8_t z180_rd(offs_t a)
{
	if (a < 0x4000 && s_rom)
		return a < s_rom_size ? s_rom[a] : 0xff;
	if ((a & 0xffe00) == s_ram_base && s_rom)
		return Z.m_iram[a & 0x1ff];
	return z180_cb.read ? z180_cb.read(a) : 0;
}
#define z180_read_memory z180_rd
static inline void z180_write_memory(offs_t a, uint8_t v)
{
	if (a < 0x4000 && s_rom)
		return;
	if ((a & 0xffe00) == s_ram_base && s_rom) {
		Z.m_iram[a & 0x1ff] = v;
		return;
	}
	if (z180_cb.write)
		z180_cb.write(a, v);
}
static inline uint8_t z180_io_rd(u16 p) { return z180_cb.in ? z180_cb.in(p) : 0xff; }
static inline void z180_io_wr(u16 p, uint8_t v) { if (z180_cb.out) z180_cb.out(p, v); }
static inline int memory_wait_states(void) { return (m_dcntl & 0xc0) >> 6; }
static inline int io_wait_states(void) { return (m_dcntl & 0x30) == 0 ? 0 : ((m_dcntl & 0x30) >> 4) + 1; }
static inline int is_internal_io_address(uint16_t port) { return ((port ^ m_iocr) & (m_extended_io ? 0xff80 : 0xffc0)) == 0; }
static inline uint8_t z180_irq_ack(void) { return 0xff; }
static uint8_t z180_readcontrol(offs_t port);
static void z180_writecontrol(offs_t port, uint8_t data);

#include "z180ops.inc"

// ---- the internal I/O ----
static uint8_t port_input(int p) { return z180_cb.port_in ? z180_cb.port_in(p) : 0xff; }
static void port_output(int p, uint8_t data, uint8_t ddr) { if (z180_cb.port_out) z180_cb.port_out(p, data, ddr); }

static uint8_t z180_internal_port_read(uint8_t port)
{
	uint8_t data = 0xff;
	switch (port) {
	case 0x0c:
		data = m_tmdr_value[0] & 0x00ff;
		if ((m_tcr & Z180_TCR_TDE0) == 0) {
			m_tmdr_latch |= 1;
			m_tmdrh[0] = (m_tmdr_value[0] & 0xff00) >> 8;
		}
		if (m_read_tcr_tmdr[0]) {
			m_tcr &= ~Z180_TCR_TIF0;
			m_read_tcr_tmdr[0] = 0;
		} else
			m_read_tcr_tmdr[0] = 1;
		break;
	case 0x0d:
		if (m_tmdr_latch & 1) {
			m_tmdr_latch &= ~1;
			data = m_tmdrh[0];
		} else
			data = (m_tmdr_value[0] & 0xff00) >> 8;
		if (m_read_tcr_tmdr[0]) {
			m_tcr &= ~Z180_TCR_TIF0;
			m_read_tcr_tmdr[0] = 0;
		} else
			m_read_tcr_tmdr[0] = 1;
		break;
	case 0x0e: data = m_rldr[0].b.l; break;
	case 0x0f: data = m_rldr[0].b.h; break;
	case 0x10:
		data = m_tcr;
		if (m_read_tcr_tmdr[0]) {
			m_tcr &= ~Z180_TCR_TIF0;
			m_read_tcr_tmdr[0] = 0;
		} else
			m_read_tcr_tmdr[0] = 1;
		if (m_read_tcr_tmdr[1]) {
			m_tcr &= ~Z180_TCR_TIF1;
			m_read_tcr_tmdr[1] = 0;
		} else
			m_read_tcr_tmdr[1] = 1;
		break;
	case 0x14:
		data = (uint8_t)m_tmdr_value[1];
		if ((m_tcr & Z180_TCR_TDE1) == 0) {
			m_tmdr_latch |= 2;
			m_tmdrh[1] = (m_tmdr_value[1] & 0xff00) >> 8;
		}
		if (m_read_tcr_tmdr[1]) {
			m_tcr &= ~Z180_TCR_TIF1;
			m_read_tcr_tmdr[1] = 0;
		} else
			m_read_tcr_tmdr[1] = 1;
		break;
	case 0x15:
		if (m_tmdr_latch & 2) {
			m_tmdr_latch &= ~2;
			data = m_tmdrh[1];
		} else
			data = (m_tmdr_value[1] & 0xff00) >> 8;
		if (m_read_tcr_tmdr[1]) {
			m_tcr &= ~Z180_TCR_TIF1;
			m_read_tcr_tmdr[1] = 0;
		} else
			m_read_tcr_tmdr[1] = 1;
		break;
	case 0x16: data = m_rldr[1].b.l; break;
	case 0x17: data = m_rldr[1].b.h; break;
	case 0x18: data = m_frc; break;
	case 0x19: data = 0xff; break;
	case 0x20: data = m_dma_sar0.b.l; break;
	case 0x21: data = m_dma_sar0.b.h; break;
	case 0x22: data = m_dma_sar0.b.h2 & (Z180_SAR0_MASK >> 16); break;
	case 0x23: data = m_dma_dar0.b.l; break;
	case 0x24: data = m_dma_dar0.b.h; break;
	case 0x25: data = m_dma_dar0.b.h2 & (Z180_DAR0_MASK >> 16); break;
	case 0x26: data = m_dma_bcr[0].b.l; break;
	case 0x27: data = m_dma_bcr[0].b.h; break;
	case 0x28: data = m_dma_mar1.b.l; break;
	case 0x29: data = m_dma_mar1.b.h; break;
	case 0x2a: data = m_dma_mar1.b.h2 & (Z180_MAR1_MASK >> 16); break;
	case 0x2b: data = m_dma_iar1.b.l; break;
	case 0x2c: data = m_dma_iar1.b.h; break;
	case 0x2d: data = m_dma_iar1.b.h2 & (Z180_IAR1_MASK >> 16); break;
	case 0x2e: data = m_dma_bcr[1].b.l; break;
	case 0x2f: data = m_dma_bcr[1].b.h; break;
	case 0x30: data = m_dstat | (uint8_t)~Z180_DSTAT_MASK; break;
	case 0x31: data = m_dmode | (uint8_t)~Z180_DMODE_MASK; break;
	case 0x32: data = m_dcntl; break;
	case 0x33: data = m_il & Z180_IL_MASK; break;
	case 0x34: data = m_itc | (uint8_t)~Z180_ITC_MASK; break;
	case 0x36: data = m_rcr | (uint8_t)~Z180_RCR_MASK; break;
	case 0x38: data = m_mmu_cbr; break;
	case 0x39: data = m_mmu_bbr; break;
	case 0x3a: data = m_mmu_cbar; break;
	case 0x3e: data = m_omcr | Z180_OMCR_M1TE | (uint8_t)~Z180_OMCR_MASK; break;
	case 0x3f: data = m_iocr | (uint8_t)~(m_extended_io ? 0xa0 : 0xe0); break;
	default: break;
	}
	if (!s_rom)
		return data;
	// HD647180X
	switch (port) {
	case 0x40: data = Z.m_t2frc.b.l; break;
	case 0x41: data = Z.m_t2frc.b.h; break;
	case 0x42: data = Z.m_t2ocr[0].b.l; break;
	case 0x43: data = Z.m_t2ocr[0].b.h; break;
	case 0x44: data = Z.m_t2ocr[1].b.l; break;
	case 0x45: data = Z.m_t2ocr[1].b.h; break;
	case 0x46: data = Z.m_t2icr.b.l; break;
	case 0x47: data = Z.m_t2icr.b.h; break;
	case 0x48: data = Z.m_t2csr[0]; break;
	case 0x49: data = Z.m_t2csr[1] | 0x10; break;
	case 0x50: data = Z.m_ccsr | 0x40; break;
	case 0x51: data = Z.m_rmcr | 0x0f; break;
	case 0x53: data = Z.m_dera; break;
	case 0x60: case 0x61: case 0x62: case 0x65: {
		const int i = port - 0x60;
		data = Z.m_odr[i] & Z.m_ddr[i];
		if (Z.m_ddr[i] != 0xff)
			data |= port_input(i) & ~Z.m_ddr[i];
		break;
	}
	case 0x63:   // (ODRD is write-only)
		data = Z.m_ddr[3];
		if (Z.m_ddr[3] != 0xff)
			data |= port_input(3) & ~Z.m_ddr[3];
		break;
	case 0x64:   // (the low half of ODRE is write-only)
		data = (Z.m_odr[4] | 0x0f) & Z.m_ddr[4];
		if (Z.m_ddr[4] != 0xff)
			data |= port_input(4) & ~Z.m_ddr[4];
		break;
	case 0x66:   // port G: read-only, 6 bits
		data = (port_input(6) & 0x3f) | 0xc0;
		break;
	}
	return data;
}

static void z180_internal_port_write(uint8_t port, uint8_t data)
{
	if (s_rom && port >= 0x40) {   // HD647180X
		switch (port) {
		case 0x40: Z.m_t2frc.b.l = data; break;
		case 0x41: Z.m_t2frc.b.h = data; break;
		case 0x42: Z.m_t2ocr[0].b.l = data; break;
		case 0x43: Z.m_t2ocr[0].b.h = data; break;
		case 0x44: Z.m_t2ocr[1].b.l = data; break;
		case 0x45: Z.m_t2ocr[1].b.h = data; break;
		case 0x48: Z.m_t2csr[0] = data; break;
		case 0x49: Z.m_t2csr[1] = data & 0xef; break;
		case 0x50: Z.m_ccsr = (Z.m_ccsr & 0x80) | (data & 0x3f); break;
		case 0x51:
			Z.m_rmcr = data & 0xf0;
			break;
		case 0x53: Z.m_dera = data; break;
		case 0x60: case 0x61: case 0x62: case 0x63: case 0x64: case 0x65: {
			const int i = port - 0x60;
			if ((data & Z.m_ddr[i]) != (Z.m_odr[i] & Z.m_ddr[i]))
				port_output(i, (uint8_t)(data | ~Z.m_ddr[i]), Z.m_ddr[i]);
			Z.m_odr[i] = data;
			break;
		}
		case 0x70: case 0x71: case 0x72: case 0x73: case 0x74: case 0x75: {
			const int i = port - 0x70;
			if ((data & ~Z.m_ddr[i]) != 0)
				port_output(i, (uint8_t)(Z.m_odr[i] | ~data), data);
			Z.m_ddr[i] = data;
			break;
		}
		}
		return;
	}
	switch (port) {
	case 0x0c:
		m_tmdr[0].b.l = data;
		m_tmdr_value[0] = (m_tmdr_value[0] & 0xff00) | m_tmdr[0].b.l;
		break;
	case 0x0d:
		m_tmdr[0].b.h = data;
		m_tmdr_value[0] = (m_tmdr_value[0] & 0x00ff) | (m_tmdr[0].b.h << 8);
		break;
	case 0x0e: m_rldr[0].b.l = data; break;
	case 0x0f: m_rldr[0].b.h = data; break;
	case 0x10: {
		const uint16_t old = m_tcr;
		m_tcr = (m_tcr & (Z180_TCR_TIF1 | Z180_TCR_TIF0)) | (data & ~(Z180_TCR_TIF1 | Z180_TCR_TIF0));
		if (!(old & Z180_TCR_TDE0) && (m_tcr & Z180_TCR_TDE0))
			m_tmdr_value[0] = 0;
		if (!(old & Z180_TCR_TDE1) && (m_tcr & Z180_TCR_TDE1))
			m_tmdr_value[1] = 0;
		break;
	}
	case 0x14:
		m_tmdr[1].b.l = data;
		m_tmdr_value[1] = (m_tmdr_value[1] & 0xff00) | m_tmdr[1].b.l;
		break;
	case 0x15:   // (as in MAME: the high byte not shifted)
		m_tmdr[1].b.h = data;
		m_tmdr_value[1] = (m_tmdr_value[1] & 0x00ff) | m_tmdr[1].b.h;
		break;
	case 0x16: m_rldr[1].b.l = data; break;
	case 0x17: m_rldr[1].b.h = data; break;
	case 0x20: m_dma_sar0.b.l = data; break;
	case 0x21: m_dma_sar0.b.h = data; break;
	case 0x22: m_dma_sar0.b.h2 = data & (Z180_SAR0_MASK >> 16); break;
	case 0x23: m_dma_dar0.b.l = data; break;
	case 0x24: m_dma_dar0.b.h = data; break;
	case 0x25: m_dma_dar0.b.h2 = data & (Z180_DAR0_MASK >> 16); break;
	case 0x26: m_dma_bcr[0].b.l = data; break;
	case 0x27: m_dma_bcr[0].b.h = data; break;
	case 0x28: m_dma_mar1.b.l = data; break;
	case 0x29: m_dma_mar1.b.h = data; break;
	case 0x2a: m_dma_mar1.b.h2 = data & (Z180_MAR1_MASK >> 16); break;
	case 0x2b: m_dma_iar1.b.l = data; break;
	case 0x2c: m_dma_iar1.b.h = data; break;
	case 0x2d: m_dma_iar1.b.h2 = data & (Z180_IAR1_MASK >> 16); break;
	case 0x2e: m_dma_bcr[1].b.l = data; break;
	case 0x2f: m_dma_bcr[1].b.h = data; break;
	case 0x30:   // (no transfers: DME is never set)
		m_dstat = (m_dstat & Z180_DSTAT_DME) | (data & Z180_DSTAT_MASK & ~Z180_DSTAT_DME);
		break;
	case 0x31: m_dmode = data & Z180_DMODE_MASK; break;
	case 0x32: m_dcntl = data; break;
	case 0x33: m_il = data & Z180_IL_MASK; break;
	case 0x34: m_itc = (m_itc & Z180_ITC_UFO) | (data & Z180_ITC_MASK & ~Z180_ITC_UFO); break;
	case 0x36: m_rcr = data & Z180_RCR_MASK; break;
	case 0x38: m_mmu_cbr = data; z180_mmu(); break;
	case 0x39: m_mmu_bbr = data; z180_mmu(); break;
	case 0x3a: m_mmu_cbar = data; z180_mmu(); break;
	case 0x3e: m_omcr = data & Z180_OMCR_MASK; break;
	case 0x3f: m_iocr = data & (m_extended_io ? 0xa0 : 0xe0); break;
	default: break;
	}
}

static uint8_t z180_readcontrol(offs_t port)
{
	return z180_internal_port_read((uint8_t)(port & (m_extended_io ? 0x7f : 0x3f)));
}
static void z180_writecontrol(offs_t port, uint8_t data)
{
	z180_internal_port_write((uint8_t)(port & (m_extended_io ? 0x7f : 0x3f)), data);
}

// ---- timers, interrupts ----
static void clock_timers(void)
{
	if (m_tcr & Z180_TCR_TDE0) {
		if (m_tmdr_value[0] == 0) {
			m_tmdr_value[0] = m_rldr[0].w;
			m_tcr |= Z180_TCR_TIF0;
		} else
			m_tmdr_value[0]--;
	}
	if (m_tcr & Z180_TCR_TDE1) {
		if (m_tmdr_value[1] == 0) {
			m_tmdr_value[1] = m_rldr[1].w;
			m_tcr |= Z180_TCR_TIF1;
		} else
			m_tmdr_value[1]--;
	}
	if ((m_tcr & Z180_TCR_TIE0) && (m_tcr & Z180_TCR_TIF0))
		if (m_IFF1 && !m_after_EI)
			m_int_pending[Z180_INT_PRT0] = 1;
	if ((m_tcr & Z180_TCR_TIE1) && (m_tcr & Z180_TCR_TIF1))
		if (m_IFF1 && !m_after_EI)
			m_int_pending[Z180_INT_PRT1] = 1;
}

static int check_interrupts(void)
{
	if (m_IFF1 && !m_after_EI) {
		if (m_irq_state[0] && (m_itc & Z180_ITC_ITE0) == Z180_ITC_ITE0)
			m_int_pending[Z180_INT_IRQ0] = 1;
		if (m_irq_state[1] && (m_itc & Z180_ITC_ITE1) == Z180_ITC_ITE1)
			m_int_pending[Z180_INT_IRQ1] = 1;
		if (m_irq_state[2] && (m_itc & Z180_ITC_ITE2) == Z180_ITC_ITE2)
			m_int_pending[Z180_INT_IRQ2] = 1;
	}
	for (int i = 0; i <= Z180_INT_MAX; i++)
		if (m_int_pending[i]) {
			const int cycles = take_interrupt(i);
			m_int_pending[i] = 0;
			return cycles;
		}
	return 0;
}

// FRC counts down every 10 cycles; the reload timers step on its even values
static inline void handle_io_timers(int cycles)
{
	if (cycles <= 0)
		return;
	int p = m_frc_prescale + cycles;
	if (p < 10) {
		m_frc_prescale = (uint8_t)p;
		return;
	}
	if (!(m_tcr & (Z180_TCR_TDE0 | Z180_TCR_TDE1 | Z180_TCR_TIE0 | Z180_TCR_TIE1))) {
		m_frc = (uint8_t)(m_frc - p / 10);
		m_frc_prescale = (uint8_t)(p % 10);
		return;
	}
	while (p >= 10) {
		p -= 10;
		m_frc--;
		if ((m_frc & 1) == 0)
			clock_timers();
	}
	m_frc_prescale = (uint8_t)p;
}

void z180_run(int64_t target)
{
	if (target <= Z.cycles)
		return;
	m_icount = (int32_t)(target - Z.cycles);
	const int32_t start = m_icount;
	int curcycles;
	if (m_nmi_pending) {
		LEAVE_HALT();
		m_dstat &= ~Z180_DSTAT_DME;
		m_IFF2 = m_IFF1;
		m_IFF1 = 0;
		PUSH(PC);
		_PCD = 0x0066;
		m_icount -= 11;
		m_nmi_pending = 0;
		handle_io_timers(11);
	}
	do {
		curcycles = check_interrupts();
		m_icount -= curcycles;
		handle_io_timers(curcycles);
		m_after_EI = 0;
		if (!m_HALT) {
			_PPC = _PCD;
			m_R++;
			m_extra_cycles = 0;
			curcycles = exec_op(ROP());
			curcycles += m_extra_cycles;
		} else
			curcycles = 3;
		m_icount -= curcycles;
		handle_io_timers(curcycles);
	} while (m_icount > 0);
	Z.cycles += start - m_icount;
}

int64_t z180_cycles(void) { return Z.cycles; }
uint16_t z180_pc(void) { return _PC; }
void z180_set_cycles(int64_t c) { Z.cycles = c; }

void z180_set_irq(int line, int state)
{
	if (line >= 0 && line < 3)
		m_irq_state[line] = (uint8_t)(state != 0);
}

void z180_set_nmi(int state)
{
	if (!m_nmi_state && state)
		m_nmi_pending = 1;
	m_nmi_state = (uint8_t)(state != 0);
}

// ---- setup ----
static void make_tables(void)
{
	if (SZHVC_add)
		return;
	SZHVC_add = (uint8_t *)malloc(2 * 256 * 256);
	SZHVC_sub = (uint8_t *)malloc(2 * 256 * 256);
	if (!SZHVC_add || !SZHVC_sub)
		abort();
	uint8_t *padd = &SZHVC_add[0 * 256], *padc = &SZHVC_add[256 * 256];
	uint8_t *psub = &SZHVC_sub[0 * 256], *psbc = &SZHVC_sub[256 * 256];
	for (int oldval = 0; oldval < 256; oldval++)
		for (int newval = 0; newval < 256; newval++) {
			int val = newval - oldval;
			*padd = (newval) ? ((newval & 0x80) ? SF : 0) : ZF;
			*padd |= (newval & (YF | XF));
			if ((newval & 0x0f) < (oldval & 0x0f)) *padd |= HF;
			if (newval < oldval) *padd |= CF;
			if ((val ^ oldval ^ 0x80) & (val ^ newval) & 0x80) *padd |= VF;
			padd++;
			val = newval - oldval - 1;
			*padc = (newval) ? ((newval & 0x80) ? SF : 0) : ZF;
			*padc |= (newval & (YF | XF));
			if ((newval & 0x0f) <= (oldval & 0x0f)) *padc |= HF;
			if (newval <= oldval) *padc |= CF;
			if ((val ^ oldval ^ 0x80) & (val ^ newval) & 0x80) *padc |= VF;
			padc++;
			val = oldval - newval;
			*psub = NF | ((newval) ? ((newval & 0x80) ? SF : 0) : ZF);
			*psub |= (newval & (YF | XF));
			if ((newval & 0x0f) > (oldval & 0x0f)) *psub |= HF;
			if (newval > oldval) *psub |= CF;
			if ((val ^ oldval) & (oldval ^ newval) & 0x80) *psub |= VF;
			psub++;
			val = oldval - newval - 1;
			*psbc = NF | ((newval) ? ((newval & 0x80) ? SF : 0) : ZF);
			*psbc |= (newval & (YF | XF));
			if ((newval & 0x0f) >= (oldval & 0x0f)) *psbc |= HF;
			if (newval >= oldval) *psbc |= CF;
			if ((val ^ oldval) & (oldval ^ newval) & 0x80) *psbc |= VF;
			psbc++;
		}
	for (int i = 0; i < 256; i++) {
		int p = 0;
		for (int k = 0; k < 8; k++)
			p += (i >> k) & 1;
		SZ[i] = i ? i & SF : ZF;
		SZ[i] |= (i & (YF | XF));
		SZ_BIT[i] = i ? i & SF : ZF | PF;
		SZ_BIT[i] |= (i & (YF | XF));
		SZP[i] = SZ[i] | ((p & 1) ? 0 : PF);
		SZHV_inc[i] = SZ[i];
		if (i == 0x80) SZHV_inc[i] |= VF;
		if ((i & 0x0f) == 0x00) SZHV_inc[i] |= HF;
		SZHV_dec[i] = SZ[i] | NF;
		if (i == 0x7f) SZHV_dec[i] |= VF;
		if ((i & 0x0f) == 0x0f) SZHV_dec[i] |= HF;
	}
}

void z180_init(const uint8_t *rom, uint32_t rom_size)
{
	make_tables();
	s_rom = rom;
	s_rom_size = rom_size;
	memset(&Z, 0, sizeof(Z));
	Z.m_ccsr = 0;
	z180_reset();
}

void z180_exit(void)
{
	free(SZHVC_add);
	free(SZHVC_sub);
	SZHVC_add = SZHVC_sub = NULL;
	s_rom = NULL;
}

void z180_reset(void)
{
	_PPC = 0;
	_PCD = 0;
	_SPD = 0;
	_AFD = 0;
	_BCD = 0;
	_DED = 0;
	_HLD = 0;
	_IXD = 0;
	_IYD = 0;
	m_AF2.d = 0;
	m_BC2.d = 0;
	m_DE2.d = 0;
	m_HL2.d = 0;
	m_R = 0;
	m_R2 = 0;
	m_IFF1 = 0;
	m_IFF2 = 0;
	m_HALT = 0;
	m_IM = 0;
	m_I = 0;
	m_tmdr_latch = 0;
	m_read_tcr_tmdr[0] = 0;
	m_read_tcr_tmdr[1] = 0;
	m_iol = 0;
	memset(m_mmu, 0, sizeof(m_mmu));
	m_tmdrh[0] = 0;
	m_tmdrh[1] = 0;
	m_tmdr_value[0] = 0xffff;
	m_tmdr_value[1] = 0xffff;
	m_nmi_state = 0;
	m_nmi_pending = 0;
	m_irq_state[0] = m_irq_state[1] = m_irq_state[2] = 0;
	m_after_EI = 0;
	m_ea = 0;
	m_cc[0] = cc_op; m_cc[1] = cc_cb; m_cc[2] = cc_ed; m_cc[3] = cc_xy; m_cc[4] = cc_xycb; m_cc[5] = cc_ex;
	_IX = _IY = 0xffff;
	_F = ZF;
	memset(m_int_pending, 0, sizeof(m_int_pending));
	m_frc = 0xff;
	m_frc_prescale = 0;
	m_tcr = 0x00;
	m_dma_iar1.b.h2 = 0x00;
	m_dstat = Z180_DSTAT_DWE1 | Z180_DSTAT_DWE0;
	m_dmode = 0x00;
	m_dcntl = 0xf0;
	m_il = 0x00;
	m_itc = Z180_ITC_ITE0;
	m_rcr = Z180_RCR_REFE | Z180_RCR_REFW;
	m_mmu_cbr = 0x00;
	m_mmu_bbr = 0x00;
	m_mmu_cbar = 0xf0;
	m_omcr = Z180_OMCR_M1E | Z180_OMCR_M1TE | Z180_OMCR_IOC;
	m_iocr = 0x00;
	z180_mmu();
	// HD647180X
	Z.m_t2frc.w = 0;
	Z.m_t2ocr[0].w = Z.m_t2ocr[1].w = 0xffff;
	Z.m_t2icr.w = 0;
	Z.m_t2csr[0] = Z.m_t2csr[1] = 0;
	Z.m_ccsr = (Z.m_ccsr & 0x80) | 0x2c;
	Z.m_rmcr = 0;
	Z.m_dera = 0;
	memset(Z.m_ddr, 0, sizeof(Z.m_ddr));
}

uint32_t z180_state_size(void) { return (uint32_t)sizeof(Z); }
void *z180_state_ptr(void) { return &Z; }
