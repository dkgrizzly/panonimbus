/* SPDX-License-Identifier: GPL-3.0-or-later */
/* PanoNimbus USB 2.0 Host Driver (SMSC USB3300 ULPI + USB2514 Hub + HID Kbd/Mouse + BOT MSC + FAT32) */

#include "regs.h"

#define PID_OUT   0x1u
#define PID_ACK   0x2u
#define PID_DATA0 0x3u
#define PID_PING  0x4u
#define PID_NYET  0x6u
#define PID_IN    0x9u
#define PID_NAK   0xAu
#define PID_DATA1 0xBu
#define PID_SETUP 0xDu
#define PID_STALL 0xEu

static uint8_t  g_hub_addr  = 0u;
static uint8_t  g_msc_addr  = 0u;
static uint8_t  g_msc_ep_in = 1u;
static uint8_t  g_msc_ep_out= 2u;
static uint16_t g_msc_mps   = 512u;
static uint8_t  g_msc_dt_in = 0u;
static uint8_t  g_msc_dt_out= 0u;
static uint32_t g_msc_tag   = 1u;
static uint8_t  g_kbd_addr  = 0u;
static uint8_t  g_kbd_port  = 0u;
static uint8_t  g_kbd_ls    = 0u;
static uint8_t  g_kbd_dt    = 0u;
static uint8_t  g_prev_keys[6];
static uint32_t g_last_hid_us = 0u;

static int ulpi_wait(uint32_t tmo_us)
{
    uint32_t t0 = SYS_TIME_LO;
    while ((USB_STAT & 1u) != 0u) {
        if ((uint32_t)(SYS_TIME_LO - t0) > tmo_us)
            return -1;
    }
    return 0;
}

static int ulpi_phy_wr(uint8_t addr, uint8_t val)
{
    if (ulpi_wait(5000u) != 0) return -1;
    USB_PHY = (((uint32_t)addr & 0x3Fu) << 8) | val;
    return ulpi_wait(5000u);
}

static int ulpi_phy_rd(uint8_t addr)
{
    if (ulpi_wait(5000u) != 0) return -1;
    USB_PHY = (1u << 14) | (((uint32_t)addr & 0x3Fu) << 8);
    if (ulpi_wait(5000u) != 0) return -1;
    return (int)(USB_PHY & 0xFFu);
}

static void ulpi_wr_tx(const uint8_t *buf, uint32_t len)
{
    uint32_t words = (len + 3u) >> 2;
    for (uint32_t w = 0u; w < words; ++w) {
        uint32_t i = w << 2;
        uint32_t v = ((i + 0u < len) ? (uint32_t)buf[i + 0u] : 0u)
                   | ((i + 1u < len) ? ((uint32_t)buf[i + 1u] << 8)  : 0u)
                   | ((i + 2u < len) ? ((uint32_t)buf[i + 2u] << 16) : 0u)
                   | ((i + 3u < len) ? ((uint32_t)buf[i + 3u] << 24) : 0u);
        USB_TX_BUF(w) = v;
    }
}

static void ulpi_rd_rx(uint8_t *buf, uint32_t len)
{
    uint32_t words = (len + 3u) >> 2;
    for (uint32_t w = 0u; w < words; ++w) {
        uint32_t v = USB_RX_BUF(w);
        uint32_t i = w << 2;
        if (i + 0u < len) buf[i + 0u] = (uint8_t)(v & 0xFFu);
        if (i + 1u < len) buf[i + 1u] = (uint8_t)((v >> 8) & 0xFFu);
        if (i + 2u < len) buf[i + 2u] = (uint8_t)((v >> 16) & 0xFFu);
        if (i + 3u < len) buf[i + 3u] = (uint8_t)((v >> 24) & 0xFFu);
    }
}

static uint32_t ulpi_tx_pkt(uint8_t addr, uint8_t ep, uint8_t pid,
                            uint16_t tx_len, uint8_t data1, uint8_t has_data,
                            uint8_t send_ack, uint8_t use_split)
{
    if (ulpi_wait(5000u) != 0)
        return 0u;
    uint32_t cmd = ((uint32_t)(tx_len & 0x7Fu))
                 | (((uint32_t)(ep & 0xFu)) << 7)
                 | (((uint32_t)(addr & 0x7Fu)) << 11)
                 | (((uint32_t)(pid & 0xFu)) << 18)
                 | (data1 ? (1u << 22) : 0u)
                 | (has_data ? (1u << 23) : 0u)
                 | (send_ack ? (1u << 24) : 0u)
                 | (((uint32_t)((tx_len >> 7) & 7u)) << 25)
                 | (use_split ? (1u << 28) : 0u);
    USB_XFER = cmd;
    if (ulpi_wait(5000u) != 0)
        return 0u;
    return USB_STAT;
}

static void ulpi_set_split(uint8_t hub, uint8_t sc, uint8_t port, uint8_t ls, uint8_t et)
{
    USB_SPLIT = ((uint32_t)(hub & 0x7Fu))
              | (sc ? (1u << 7) : 0u)
              | (((uint32_t)(port & 0x7Fu)) << 8)
              | (ls ? (1u << 16) : 0u)
              | (((uint32_t)(et & 3u)) << 17);
}

static uint8_t stat_pid(uint32_t st) { return (uint8_t)((st >> 8) & 0xFu); }
static uint16_t stat_rxlen(void)     { return (uint16_t)(USB_STAT2 & 0x3FFu); }

/* Control transfer (supports both HS direct and LS/FS SPLIT via hub!) */
static int usb_ctrl(uint8_t addr, uint8_t use_split, uint8_t port, uint8_t ls,
                    uint8_t bmReq, uint8_t bReq, uint16_t wVal, uint16_t wIdx,
                    uint8_t *data, uint16_t wLen)
{
    uint8_t setup[8];
    setup[0] = bmReq; setup[1] = bReq;
    setup[2] = (uint8_t)(wVal); setup[3] = (uint8_t)(wVal >> 8);
    setup[4] = (uint8_t)(wIdx); setup[5] = (uint8_t)(wIdx >> 8);
    setup[6] = (uint8_t)(wLen); setup[7] = (uint8_t)(wLen >> 8);

    ulpi_wr_tx(setup, 8u);
    if (use_split) {
        ulpi_set_split(g_hub_addr, 0u, port, ls, 0u);
        uint32_t st = ulpi_tx_pkt(addr, 0u, PID_SETUP, 8u, 0u, 1u, 0u, 1u);
        if (stat_pid(st) != PID_ACK) return -1;
        ulpi_set_split(g_hub_addr, 1u, port, ls, 0u);
        for (int r = 0; r < 8; ++r) {
            st = ulpi_tx_pkt(addr, 0u, PID_SETUP, 0u, 0u, 0u, 0u, 1u);
            if (stat_pid(st) == PID_ACK) break;
            if (stat_pid(st) != PID_NYET) return -1;
        }
    } else {
        uint32_t st = ulpi_tx_pkt(addr, 0u, PID_SETUP, 8u, 0u, 1u, 0u, 0u);
        if (stat_pid(st) != PID_ACK) return -1;
    }

    uint16_t mps = ls ? 8u : 64u;
    uint16_t got = 0u;
    uint8_t  dt  = 1u;

    if ((bmReq & 0x80u) && wLen > 0u) {
        while (got < wLen) {
            uint32_t st;
            if (use_split) {
                ulpi_set_split(g_hub_addr, 0u, port, ls, 0u);
                st = ulpi_tx_pkt(addr, 0u, PID_IN, 0u, 0u, 0u, 0u, 1u);
                if (stat_pid(st) != PID_ACK) return -1;
                ulpi_set_split(g_hub_addr, 1u, port, ls, 0u);
                for (int r = 0; r < 8; ++r) {
                    st = ulpi_tx_pkt(addr, 0u, PID_IN, 0u, dt, 0u, 0u, 1u);
                    if (stat_pid(st) == PID_DATA0 || stat_pid(st) == PID_DATA1) break;
                    if (stat_pid(st) != PID_NYET && stat_pid(st) != PID_NAK) return -1;
                }
            } else {
                for (int r = 0; r < 8; ++r) {
                    st = ulpi_tx_pkt(addr, 0u, PID_IN, 0u, dt, 0u, 1u, 0u);
                    if (stat_pid(st) == PID_DATA0 || stat_pid(st) == PID_DATA1) break;
                    if (stat_pid(st) != PID_NAK) return -1;
                }
            }
            uint16_t n = stat_rxlen();
            if (n > (wLen - got)) n = (uint16_t)(wLen - got);
            if (n > 0u && data) ulpi_rd_rx(data + got, n);
            got = (uint16_t)(got + n);
            dt ^= 1u;
            if (n < mps) break;
        }
        /* Status OUT ZLP */
        if (use_split) {
            ulpi_set_split(g_hub_addr, 0u, port, ls, 0u);
            ulpi_tx_pkt(addr, 0u, PID_OUT, 0u, 1u, 1u, 0u, 1u);
            ulpi_set_split(g_hub_addr, 1u, port, ls, 0u);
            for (int r = 0; r < 8; ++r) {
                uint32_t st = ulpi_tx_pkt(addr, 0u, PID_OUT, 0u, 1u, 0u, 0u, 1u);
                if (stat_pid(st) == PID_ACK) break;
            }
        } else {
            ulpi_tx_pkt(addr, 0u, PID_OUT, 0u, 1u, 1u, 0u, 0u);
        }
    } else {
        /* Status IN ZLP */
        if (use_split) {
            ulpi_set_split(g_hub_addr, 0u, port, ls, 0u);
            ulpi_tx_pkt(addr, 0u, PID_IN, 0u, 0u, 0u, 0u, 1u);
            ulpi_set_split(g_hub_addr, 1u, port, ls, 0u);
            for (int r = 0; r < 8; ++r) {
                uint32_t st = ulpi_tx_pkt(addr, 0u, PID_IN, 0u, 1u, 0u, 0u, 1u);
                if (stat_pid(st) == PID_DATA1 || stat_pid(st) == PID_DATA0) break;
            }
        } else {
            for (int r = 0; r < 8; ++r) {
                uint32_t st = ulpi_tx_pkt(addr, 0u, PID_IN, 0u, 1u, 0u, 1u, 0u);
                if (stat_pid(st) == PID_DATA1 || stat_pid(st) == PID_DATA0) break;
            }
        }
    }
    return (int)got;
}

static int usb_bulk_out(const uint8_t *buf, uint32_t len)
{
    uint32_t off = 0u;
    while (off < len) {
        uint16_t chunk = (uint16_t)((len - off > g_msc_mps) ? g_msc_mps : (len - off));
        ulpi_wr_tx(buf + off, chunk);
        uint8_t ok = 0u;
        /* Retry NAK and use PING after NYET. */
        for (int r = 0; r < 64; ++r) {
            uint32_t st = ulpi_tx_pkt(g_msc_addr, g_msc_ep_out, PID_OUT, chunk, g_msc_dt_out, 1u, 0u, 0u);
            uint8_t p = stat_pid(st);
            if (p == PID_ACK) {
                ok = 1u;
                break;
            }
            if (p == PID_NYET) {
                for (int pr = 0; pr < 16; ++pr) {
                    st = ulpi_tx_pkt(g_msc_addr, g_msc_ep_out, PID_PING, 0u, 0u, 0u, 0u, 0u);
                    if (stat_pid(st) == PID_ACK) {
                        ok = 1u;
                        break;
                    }
                    if (stat_pid(st) != PID_NAK)
                        return -1;
                    delay_us(50u);
                }
                break;
            }
            if (p != PID_NAK)
                return -1;
            delay_us(50u);
        }
        if (!ok)
            return -1;
        g_msc_dt_out ^= 1u;
        off += chunk;
    }
    return 0;
}

static int usb_bulk_in(uint8_t *buf, uint32_t len)
{
    uint32_t off = 0u;
    while (off < len) {
        uint32_t st = 0u;
        for (int r = 0; r < 16; ++r) {
            st = ulpi_tx_pkt(g_msc_addr, g_msc_ep_in, PID_IN, 0u, g_msc_dt_in, 0u, 1u, 0u);
            uint8_t p = stat_pid(st);
            if (p == PID_DATA0 || p == PID_DATA1) break;
            if (p != PID_NAK) return -1;
        }
        uint16_t n = stat_rxlen();
        if (n > (len - off)) n = (uint16_t)(len - off);
        if (n > 0u) ulpi_rd_rx(buf + off, n);
        g_msc_dt_in ^= 1u;
        off += n;
        if (n < g_msc_mps) break;
    }
    return (int)off;
}

int usb_msc_read_sector(uint32_t lba, uint8_t *dst512)
{
    if (!g_pn.usb_msc_ok || !dst512)
        return -1;
    uint8_t cbw[31];
    for (int i = 0; i < 31; ++i) cbw[i] = 0u;
    cbw[0] = 'U'; cbw[1] = 'S'; cbw[2] = 'B'; cbw[3] = 'C';
    uint32_t tag = g_msc_tag++;
    cbw[4] = (uint8_t)(tag); cbw[5] = (uint8_t)(tag >> 8);
    cbw[6] = (uint8_t)(tag >> 16); cbw[7] = (uint8_t)(tag >> 24);
    cbw[8] = 0x00u; cbw[9] = 0x02u; /* 512 bytes */
    cbw[12] = 0x80u; /* Data IN */
    cbw[14] = 10u;   /* CDB len */
    cbw[15] = 0x28u; /* SCSI READ(10) */
    cbw[17] = (uint8_t)(lba >> 24);
    cbw[18] = (uint8_t)(lba >> 16);
    cbw[19] = (uint8_t)(lba >> 8);
    cbw[20] = (uint8_t)(lba);
    cbw[23] = 1u;    /* 1 sector */

    if (usb_bulk_out(cbw, 31u) != 0)
        return -1;
    if (usb_bulk_in(dst512, 512u) < 512)
        return -1;
    uint8_t csw[13];
    if (usb_bulk_in(csw, 13u) < 13)
        return -1;
    return (csw[0] == 'U' && csw[1] == 'S' && csw[2] == 'B' && csw[3] == 'S' && csw[12] == 0u) ? 0 : -1;
}

/* Compact FAT16/FAT32 root directory scanner: auto-loads first .IMG file into DDR2 Drive A! */
static uint16_t rd16(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void usb_fat_automount(void)
{
    uint8_t sec[512];
    if (usb_msc_read_sector(0u, sec) != 0)
        return;
    if (sec[510] != 0x55u || sec[511] != 0xAAu)
        return;

    uint32_t part_lba = 0u;
    /* Check if MBR partition table instead of superfloppy VBR */
    if (sec[0] != 0xEBu && sec[0] != 0xE9u) {
        uint8_t ptype = sec[446 + 4];
        if (ptype == 0x04u || ptype == 0x06u || ptype == 0x0Bu || ptype == 0x0Cu || ptype == 0x0Eu) {
            part_lba = rd32(sec + 446 + 8);
            if (usb_msc_read_sector(part_lba, sec) != 0)
                return;
        } else {
            return;
        }
    }

    uint16_t bps     = rd16(sec + 11);
    uint8_t  spc     = sec[13];
    uint16_t rsvd    = rd16(sec + 14);
    uint8_t  nfats   = sec[16];
    uint16_t root_ent= rd16(sec + 17);
    uint32_t fat_sz  = rd16(sec + 22);
    uint8_t  is_f32  = 0u;
    if (fat_sz == 0u) {
        fat_sz = rd32(sec + 36);
        is_f32 = 1u;
    }
    if (bps != 512u || spc == 0u || nfats == 0u)
        return;

    uint32_t fat_lba   = part_lba + rsvd;
    uint32_t root_secs = ((uint32_t)root_ent * 32u + 511u) >> 9;
    uint32_t data_lba  = fat_lba + (uint32_t)nfats * fat_sz + root_secs;
    uint32_t root_lba  = is_f32 ? (data_lba + (rd32(sec + 44) - 2u) * spc)
                                : (fat_lba + (uint32_t)nfats * fat_sz);

    if (usb_msc_read_sector(root_lba, sec) != 0)
        return;

    for (uint32_t e = 0u; e < 16u; ++e) {
        const uint8_t *d = sec + e * 32u;
        if (d[0] == 0x00u) break;
        if (d[0] == 0xE5u || (d[11] & 0x18u)) continue;
        if (d[8] == 'I' && d[9] == 'M' && d[10] == 'G') {
            uint32_t clus = ((uint32_t)rd16(d + 20) << 16) | rd16(d + 26);
            uint32_t fsize = rd32(d + 28);
            if (fsize < 512u || fsize > (FLOPPY_RAW_SIZE + 64u))
                continue;

            char name[13];
            int p = 0;
            for (int k = 0; k < 8 && d[k] != ' '; ++k) name[p++] = (char)d[k];
            name[p++] = '.';
            for (int k = 8; k < 11 && d[k] != ' '; ++k) name[p++] = (char)d[k];
            name[p] = '\0';

            /* Read file clusters into DDR2 staging buffer */
            uint32_t rem = fsize;
            uint32_t dst = DDR2_STAGING;
            uint32_t c   = clus;
            uint8_t  fsec[512];
            while (rem > 0u && c >= 2u && c < (is_f32 ? 0x0FFFFFF8u : 0xFFF8u)) {
                uint32_t cl_lba = data_lba + (c - 2u) * spc;
                for (uint32_t s = 0u; s < spc && rem > 0u; ++s) {
                    if (usb_msc_read_sector(cl_lba + s, fsec) != 0)
                        return;
                    uint32_t take = (rem > 512u) ? 512u : rem;
                    for (uint32_t w = 0u; w < ((take + 3u) >> 2); ++w)
                        REG32(dst + (w << 2)) = rd32(fsec + (w << 2));
                    dst += take;
                    rem -= take;
                }
                if (rem == 0u) break;
                /* Next cluster lookup */
                uint32_t fat_off = is_f32 ? (c * 4u) : (c * 2u);
                if (usb_msc_read_sector(fat_lba + (fat_off >> 9), fsec) != 0)
                    return;
                c = is_f32 ? (rd32(fsec + (fat_off & 511u)) & 0x0FFFFFFFu)
                           : (uint32_t)rd16(fsec + (fat_off & 511u));
            }
            if (rem == 0u) {
                blk_mount_floppy_from_buf(0u, (const uint8_t *)(uintptr_t)DDR2_STAGING, fsize, name);
                uart_puts("[USB] Mounted FAT image ");
                uart_puts(name);
                uart_puts(" on Drive A:\n");
                return;
            }
        }
    }
}

void usb_host_init_and_scan(void)
{
    if (USB_ID != 0x554C5049u)
        return;

    /* Reset ULPI PHY FSM, release PHY reset */
    USB_CTRL = 0u;
    delay_us(20u);
    USB_CTRL = 1u; /* phy_rst_n=1 */
    delay_us(20u);

    int vid_lo = ulpi_phy_rd(0x00u);
    if (vid_lo < 0)
        return;

    /* Enable VBUS drive & perform hardware HS chirp sequence */
    ulpi_phy_wr(0x0Au, 0x26u); /* OTG_CTRL: DrvVbus + PullDown */
    ulpi_phy_wr(0x04u, 0x50u); /* FUNC_CTRL: HS reset */
    USB_CTRL = 0x25u;          /* phy_rst_n=1, sof_en=1, start_chirp=1 */
    ulpi_wait(20000u);
    USB_CTRL = 0x15u;          /* phy_rst_n=1, sof_en=1, hs_mode=1 */
    g_pn.usb_ready = 1u;

    /* Enumerate root HS hub (USB2514) */
    uint8_t desc[36];
    if (usb_ctrl(0u, 0u, 0u, 0u, 0x80u, 0x06u, 0x0100u, 0u, desc, 18u) < 8)
        return;
    usb_ctrl(0u, 0u, 0u, 0u, 0x00u, 0x05u, 1u, 0u, 0, 0u); /* SET_ADDRESS(1) */
    g_hub_addr = 1u;
    usb_ctrl(1u, 0u, 0u, 0u, 0x00u, 0x09u, 1u, 0u, 0, 0u); /* SET_CONFIGURATION(1) */

    uint8_t hdesc[9];
    uint8_t nports = 2u;
    if (usb_ctrl(1u, 0u, 0u, 0u, 0xA0u, 0x06u, 0x2900u, 0u, hdesc, 9u) >= 3 && hdesc[2] <= 4u)
        nports = hdesc[2];

    uint8_t next_addr = 2u;
    for (uint8_t p = 1u; p <= nports; ++p) {
        /* Power & reset hub port */
        usb_ctrl(1u, 0u, 0u, 0u, 0x23u, 0x03u, 8u, p, 0, 0u); /* PORT_POWER */
        usb_ctrl(1u, 0u, 0u, 0u, 0x23u, 0x03u, 4u, p, 0, 0u); /* PORT_RESET */
        uint8_t pst[4];
        if (usb_ctrl(1u, 0u, 0u, 0u, 0xA3u, 0x00u, 0u, p, pst, 4u) < 4)
            continue;
        usb_ctrl(1u, 0u, 0u, 0u, 0x23u, 0x01u, 20u, p, 0, 0u); /* C_PORT_RESET */
        if ((pst[0] & 1u) == 0u)
            continue;

        uint8_t is_hs = (pst[1] & 0x04u) ? 1u : 0u;
        uint8_t is_ls = (pst[1] & 0x02u) ? 1u : 0u;
        uint8_t use_split = is_hs ? 0u : 1u;

        if (usb_ctrl(0u, use_split, p, is_ls, 0x80u, 0x06u, 0x0100u, 0u, desc, 18u) < 8)
            continue;
        uint8_t addr = next_addr++;
        usb_ctrl(0u, use_split, p, is_ls, 0x00u, 0x05u, addr, 0u, 0, 0u);
        usb_ctrl(addr, use_split, p, is_ls, 0x00u, 0x09u, 1u, 0u, 0, 0u);

        int clen = usb_ctrl(addr, use_split, p, is_ls, 0x80u, 0x06u, 0x0200u, 0u, desc, 34u);
        if (clen >= 18 && desc[14] == 0x08u) {
            /* Mass Storage Class (BOT) */
            g_msc_addr  = addr;
            g_msc_dt_in = 0u;
            g_msc_dt_out= 0u;
            g_pn.usb_msc_ok = 1u;
            uart_puts("[USB] HS Mass Storage ready\n");
            usb_fat_automount();
        } else if (clen >= 18 && desc[14] == 0x03u) {
            /* HID Boot Keyboard */
            g_kbd_addr = addr;
            g_kbd_port = p;
            g_kbd_ls   = is_ls;
            g_kbd_dt   = 0u;
            g_pn.usb_kbd_ok = 1u;
            uart_puts("[USB] HID Keyboard ready\n");
        }
    }
}

void usb_host_poll(void)
{
    if (!g_pn.usb_kbd_ok)
        return;
    uint32_t now = SYS_TIME_LO;
    if ((uint32_t)(now - g_last_hid_us) < 10000u)
        return;
    g_last_hid_us = now;

    /* Poll Boot Keyboard INT IN endpoint via SPLIT */
    ulpi_set_split(g_hub_addr, 0u, g_kbd_port, g_kbd_ls, 3u);
    uint32_t st = ulpi_tx_pkt(g_kbd_addr, 1u, PID_IN, 0u, 0u, 0u, 0u, 1u);
    if (stat_pid(st) != PID_ACK)
        return;
    ulpi_set_split(g_hub_addr, 1u, g_kbd_port, g_kbd_ls, 3u);
    st = ulpi_tx_pkt(g_kbd_addr, 1u, PID_IN, 0u, g_kbd_dt, 0u, 0u, 1u);
    if (stat_pid(st) != PID_DATA0 && stat_pid(st) != PID_DATA1)
        return;
    g_kbd_dt ^= 1u;

    uint8_t rep[8];
    ulpi_rd_rx(rep, 8u);
    for (int i = 2; i < 8; ++i) {
        if (rep[i] != 0u) {
            int seen = 0;
            for (int j = 0; j < 6; ++j) if (g_prev_keys[j] == rep[i]) seen = 1;
            if (!seen) {
                if (!kvm_osd_handle_hid_key(rep[i], 1u)) {
                    uint8_t xt = hid_usage_to_xt(rep[i]);
                    if (xt) NMB_KBD_PUSH = xt;
                }
            }
        }
    }
    for (int j = 0; j < 6; ++j) {
        if (g_prev_keys[j] != 0u) {
            int still = 0;
            for (int i = 2; i < 8; ++i) if (rep[i] == g_prev_keys[j]) still = 1;
            if (!still) {
                if (!kvm_osd_handle_hid_key(g_prev_keys[j], 0u)) {
                    uint8_t xt = hid_usage_to_xt(g_prev_keys[j]);
                    if (xt) NMB_KBD_PUSH = (uint32_t)(xt | 0x80u);
                }
            }
        }
        g_prev_keys[j] = rep[2 + j];
    }
}
