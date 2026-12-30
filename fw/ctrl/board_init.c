/* SPDX-License-Identifier: GPL-3.0-or-later */
/* PanoNimbus Board Init: DDC2 UART, DDR2 Calibration, CH7301C DVI-I/VGA, WM8750BL I2S, 88E1119R MDIO */

#include "regs.h"

#define CON_RX_CAP 64u

static uint32_t g_con_tx_seq = 0u;
#ifndef TARGET_G1
static uint8_t  g_con_tx_ring[CON_TX_CAP];
#endif
static uint8_t  g_con_rx_buf[CON_RX_CAP];
static uint8_t  g_con_rx_head = 0u;
static uint8_t  g_con_rx_tail = 0u;

void delay_us(uint32_t us)
{
    uint32_t t0 = SYS_TIME_LO;
    while ((uint32_t)(SYS_TIME_LO - t0) < us) {
    }
}

void uart_putc(char c)
{
    while ((UART_STAT & UART_TX_FULL) != 0u) {
    }
    UART_DATA = (uint32_t)(uint8_t)c;
    uint32_t idx = g_con_tx_seq & (CON_TX_CAP - 1u);
#ifdef TARGET_G1
    REG8(LPDDR_CON_TX_BASE + idx) = (uint8_t)c;
#else
    g_con_tx_ring[idx] = (uint8_t)c;
#endif
    g_con_tx_seq++;
}

uint32_t console_tx_seq(void)
{
    return g_con_tx_seq;
}

uint16_t console_tx_read(uint32_t since, uint8_t *dst, uint16_t max_len, uint32_t *next_seq_out)
{
    uint32_t seq = g_con_tx_seq;
    uint32_t avail = (seq < CON_TX_CAP) ? seq : CON_TX_CAP;
    uint32_t oldest = seq - avail;
    uint32_t diff = seq - since;
    uint32_t start = (diff > avail) ? oldest : since;
    uint32_t rem = seq - start;
    uint16_t n = (rem > max_len) ? max_len : (uint16_t)rem;

    for (uint16_t i = 0u; i < n; ++i) {
        uint32_t idx = (start + i) & (CON_TX_CAP - 1u);
#ifdef TARGET_G1
        dst[i] = REG8(LPDDR_CON_TX_BASE + idx);
#else
        dst[i] = g_con_tx_ring[idx];
#endif
    }
    if (next_seq_out)
        *next_seq_out = start + n;
    return n;
}

void console_rx_push(uint8_t b)
{
    uint8_t next = (uint8_t)((g_con_rx_head + 1u) & (CON_RX_CAP - 1u));
    if (next != g_con_rx_tail) {
        g_con_rx_buf[g_con_rx_head] = b;
        g_con_rx_head = next;
    }
}

int console_rx_pop(void)
{
    if (g_con_rx_tail == g_con_rx_head)
        return -1;
    uint8_t b = g_con_rx_buf[g_con_rx_tail];
    g_con_rx_tail = (uint8_t)((g_con_rx_tail + 1u) & (CON_RX_CAP - 1u));
    return (int)b;
}

void uart_puts(const char *s)
{
    while (*s) {
        if (*s == '\n')
            uart_putc('\r');
        uart_putc(*s++);
    }
}

void uart_puthex(uint32_t v)
{
    static const char hex[16] = "0123456789ABCDEF";
    for (int i = 7; i >= 0; --i)
        uart_putc(hex[(v >> (i * 4)) & 0xFu]);
}

int uart_getc_nb(void)
{
    if ((UART_STAT & UART_RX_EMPTY) != 0u)
        return -1;
    uint32_t v = UART_DATA;
    if ((v & UART_RX_VALID) == 0u)
        return -1;
    return (int)(v & 0xFFu);
}

/* Open-drain byte I2C helpers for idt_i2c_ctrl */
static void i2c_exec(uint32_t base, uint32_t cmd)
{
    REG32(base + I2C_CMD_OFF) = cmd;
    for (uint32_t t = 0; t < 20000u; ++t) {
        if ((REG32(base + I2C_STAT_OFF) & I2C_STAT_BUSY) == 0u)
            break;
    }
}

static int i2c_write2(uint32_t base, uint8_t addr7, uint8_t b0, uint8_t b1)
{
    i2c_exec(base, I2C_CMD_START);
    i2c_exec(base, I2C_CMD_WRITE | ((uint32_t)addr7 << 1));
    uint32_t err = REG32(base + I2C_STAT_OFF) & I2C_STAT_ACKERR;
    if (!err) {
        i2c_exec(base, I2C_CMD_WRITE | b0);
        i2c_exec(base, I2C_CMD_WRITE | b1);
    }
    i2c_exec(base, I2C_CMD_STOP);
    return (err == 0u) ? 0 : -1;
}

#ifndef TARGET_G1
/* Chrontel CH7301C 1280x1024@60 (108.000 MHz, >65 MHz high-clock mode)
 * Enables BOTH TMDS DVI and Analog VGA DAC simultaneously (0x21=0x09, 0x49=0xC0). */
static void ch7301_init_addr(uint8_t addr7)
{
    i2c_write2(I2C_ENC_BASE, addr7, 0x1Cu, 0x00u); /* XCLK 1x DDR */
    i2c_write2(I2C_ENC_BASE, addr7, 0x1Du, 0x48u); /* Input clock delay */
    i2c_write2(I2C_ENC_BASE, addr7, 0x1Fu, 0x80u); /* IDF=0 (12-bit multiplexed RGB888) */
    i2c_write2(I2C_ENC_BASE, addr7, 0x21u, 0x09u); /* DAC + DVI active, positive H/V sync */
    i2c_write2(I2C_ENC_BASE, addr7, 0x33u, 0x06u); /* >65 MHz TMDS PLL charge pump */
    i2c_write2(I2C_ENC_BASE, addr7, 0x34u, 0x26u); /* >65 MHz TMDS PLL filter */
    i2c_write2(I2C_ENC_BASE, addr7, 0x36u, 0xA0u); /* >65 MHz TMDS PLL loop gain */
    i2c_write2(I2C_ENC_BASE, addr7, 0x48u, 0x18u); /* Test/bias normal */
    i2c_write2(I2C_ENC_BASE, addr7, 0x49u, 0xC0u); /* Power up DVI TMDS + RGB DACs */
}
#endif

/* Wolfson WM8750BL 48 kHz 16-bit Philips I2S slave codec init (I2C addr 0x1A) */
static void wm8750_reg(uint8_t reg7, uint16_t val9)
{
    uint8_t b0 = (uint8_t)((reg7 << 1) | ((val9 >> 8) & 1u));
    uint8_t b1 = (uint8_t)(val9 & 0xFFu);
    i2c_write2(I2C_AUD_BASE, 0x1Au, b0, b1);
}

static void wm8750_init(void)
{
    wm8750_reg(15u, 0x000u); /* Software reset */
    wm8750_reg(25u, 0x0C0u); /* VMID=50k, VREF=1 */
    wm8750_reg(26u, 0x1E0u); /* DACL/R + LOUT1/ROUT1/LOUT2/ROUT2 power up */
    wm8750_reg(7u,  0x002u); /* 16-bit Philips I2S slave */
#ifdef TARGET_G1
    wm8750_reg(8u,  0x001u); /* 12.000 MHz USB mode -> 48 kHz exact (250fs) */
#else
    wm8750_reg(8u,  0x000u); /* 12.288 MHz MCLK -> 48 kHz normal mode */
#endif
    wm8750_reg(34u, 0x100u); /* Left DAC -> Left Mixer */
    wm8750_reg(37u, 0x100u); /* Right DAC -> Right Mixer */
    wm8750_reg(2u,  0x179u); /* LOUT1 0 dB */
    wm8750_reg(3u,  0x179u); /* ROUT1 0 dB */
    wm8750_reg(40u, 0x179u); /* LOUT2 0 dB */
    wm8750_reg(41u, 0x179u); /* ROUT2 0 dB */
    wm8750_reg(5u,  0x000u); /* Unmute DAC */
}

#ifndef TARGET_G1
/* DDR2 initialization wait and rd_tap read-eye verification */
static void ddr2_calibrate(void)
{
    while ((SYS_STAT & SYS_STAT_MEM_DONE) == 0u) {
    }
    static const uint32_t pat[4] = {
        0xA55A1234u, 0x5AA5F00Du, 0xDEADBEEFu, 0xCAFEBABEu
    };
    uint32_t base = DDR2_STAGING + 0x000FF000u;
    /* Try default tap 4 first; sweep 0..7 if needed */
    uint32_t best_tap = 4u;
    for (uint32_t pass = 0; pass < 8u; ++pass) {
        uint32_t tap = (pass == 0u) ? 4u : ((pass + 4u) & 7u);
        SYS_RD_TAP = tap;
        for (uint32_t i = 0; i < 4u; ++i)
            REG32(base + (i << 2)) = pat[i];
        int ok = 1;
        for (uint32_t i = 0; i < 4u; ++i) {
            if (REG32(base + (i << 2)) != pat[i])
                ok = 0;
        }
        if (ok) {
            best_tap = tap;
            break;
        }
    }
    SYS_RD_TAP = best_tap;
    uart_puts("[DDR2] init OK tap=");
    uart_putc((char)('0' + best_tap));
    uart_puts("\n");
}
#endif

void nmb_apply_ctrl(void)
{
    uint32_t c = NMB_CTRL_VID_DYN;
    if (g_pn.pace_8mhz)      c |= NMB_CTRL_PACE_8M;
    if (g_pn.ram_1536k)      c |= NMB_CTRL_RAM_1536;
    if (g_pn.osd_visible)    c |= NMB_CTRL_OSD_EN;
    if (g_pn.drv_present[0]) c |= NMB_CTRL_DRV_A;
    if (g_pn.drv_present[1]) c |= NMB_CTRL_DRV_B;
    if (g_pn.drv_wp[0])      c |= NMB_CTRL_WP_A;
    if (g_pn.drv_wp[1])      c |= NMB_CTRL_WP_B;
    if (g_pn.fpu_en)         c |= NMB_CTRL_FPU_EN;
    if (g_pn.util_en)        c |= NMB_CTRL_UTIL_EN;
    if ((NMB_CTRL & NMB_CTRL_HOLD_RST) != 0u)
        c |= NMB_CTRL_HOLD_RST;
    NMB_CTRL = c;
}

void nmb_reset_pulse(void)
{
    /* Save NVRAM before reset and restore it after reset. */
    spi_sync_nvram_from_hw();
    NMB_CTRL |= NMB_CTRL_HOLD_RST;
    delay_us(50u);
    NMB_CTRL &= ~NMB_CTRL_HOLD_RST;
    spi_apply_nvram_to_hw();
}

void board_init_all(void)
{
#ifdef TARGET_G1
    /* Blue LED on during boot, release ISP1760 + USB2513 + KSZ8721BL resets */
    GPIO_OUT = GPIO_LED_B | GPIO_USB_RST_N | GPIO_UHUB_RST_N | GPIO_ETH_RST_N;
    UART_BAUD = 144u; /* 16.667 MHz / 145 = 114943 baud (-0.22%) */

    uart_puts("\n=== PanoNimbus G1 Control Plane (ID=0x");
    uart_puthex(SYS_ID);
    uart_puts(") ===\n");

    uart_puts("[LPDDR] boot_g1 calibrated tap=");
    uart_putc((char)('0' + (SYS_RD_TAP & 7u)));
    uart_puts("\n");

    /* Program IDT ICS307M-02LF for 108.000 MHz (1280x1024@60) & switch BUFGMUX */
    REG32(I2C_AUD_BASE + I2C_DIV_OFF) = 41u;
    IDT_WORD_REG = IDT_WORD_108M;
    for (uint32_t t = 0u; t < 50000u; ++t) {
        if ((IDT_STAT_REG & IDT_STAT_BUSY) == 0u)
            break;
    }
    delay_us(5000u);
    NMB_CTRL |= NMB_CTRL_VID_DYN;

    /* Initialize WM8750BL I2S Audio Codec (12.000 MHz USB mode -> 48 kHz) */
    wm8750_init();

    GPIO_OUT = GPIO_LED_G | GPIO_USB_RST_N | GPIO_UHUB_RST_N | GPIO_ETH_RST_N;
#else
    /* Blue LED on during boot, release USB2514 hub reset (eth_rst_n is hardwired HIGH in RTL) */
    GPIO_OUT = GPIO_LED_B | GPIO_UHUB_RST_N;

    uart_puts("\n=== PanoNimbus G2 Control Plane (ID=0x");
    uart_puthex(SYS_ID);
    uart_puts(") ===\n");

    ddr2_calibrate();

    /* Initialize CH7301C DVI0 (0x76, DVI-I + VGA) and mirrored DVI1 (0x75) at 108 MHz */
    REG32(I2C_ENC_BASE + I2C_DIV_OFF) = 4u;
    ch7301_init_addr(0x76u);
    ch7301_init_addr(0x75u);

    /* Initialize WM8750BL I2S Audio Codec */
    REG32(I2C_AUD_BASE + I2C_DIV_OFF) = 4u;
    wm8750_init();

    GPIO_OUT = GPIO_LED_G | GPIO_UHUB_RST_N;
#endif
}
