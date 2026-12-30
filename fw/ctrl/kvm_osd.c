/* SPDX-License-Identifier: GPL-3.0-or-later */
/* PanoNimbus DDC2 UART KVM Console & 80x32 Hardware OSD Menu */

#include "regs.h"

/* PanoMac-compatible framed binary UART KVM protocol (7 bytes: 0xA5,type,d0..d3,chk) */
#define UART_KVM_SYNC       0xA5u
#define UART_KVM_PKT_ABS    0x01u
#define UART_KVM_PKT_REL    0x02u
#define UART_KVM_PKT_KEY    0x03u
#define UART_KVM_PKT_CTRL   0x04u
#define UART_KVM_CTRL_REL   0x00u
#define UART_KVM_CTRL_PWR   0x01u
#define UART_KVM_CTRL_CMDOP 0x02u

#define KVM_HELD_MAX        12u

static uint8_t  g_uart_esc = 0u;
static uint8_t  g_kvm_buf[7];
static uint8_t  g_kvm_pos = 0u;
static uint8_t  g_kvm_held[KVM_HELD_MAX];
static uint8_t  g_kvm_held_cnt = 0u;
static uint8_t  g_kvm_abs_valid = 0u;
static int16_t  g_kvm_last_nx = 0;
static int16_t  g_kvm_last_ny = 0;

static void osd_put_cell(uint32_t row, uint32_t col, char ch, uint8_t attr)
{
    if (row >= 32u || col >= 80u)
        return;
    /* Uppercase-fold & map parens to brackets so already-flashed G1 font ROM renders cleanly */
    if (ch >= 'a' && ch <= 'z') ch = (char)(ch - 32);
    if (ch == '(') ch = '[';
    if (ch == ')') ch = ']';
    NMB_OSD_CELL(row * 80u + col) = ((uint32_t)attr << 8) | (uint8_t)ch;
}

static void osd_puts_at(uint32_t row, uint32_t col, const char *s, uint8_t attr)
{
    while (*s && col < 80u)
        osd_put_cell(row, col++, *s++, attr);
}

static void osd_puthex16(uint32_t row, uint32_t col, uint16_t v, uint8_t attr)
{
    static const char h[16] = "0123456789ABCDEF";
    for (int i = 3; i >= 0; --i)
        osd_put_cell(row, col++, h[(v >> (i * 4)) & 0xFu], attr);
}

static uint32_t osd_put_dec(uint32_t row, uint32_t col, uint8_t v, uint8_t attr)
{
    char buf[3];
    uint32_t n = 0u;
    if (v >= 100u) {
        buf[n++] = (char)('0' + (v / 100u));
        v = (uint8_t)(v % 100u);
        buf[n++] = (char)('0' + (v / 10u));
        v = (uint8_t)(v % 10u);
    } else if (v >= 10u) {
        buf[n++] = (char)('0' + (v / 10u));
        v = (uint8_t)(v % 10u);
    }
    buf[n++] = (char)('0' + v);
    for (uint32_t i = 0u; i < n && col < 80u; ++i)
        osd_put_cell(row, col++, buf[i], attr);
    return col;
}

void uart_put_ip(const uint8_t ip[4])
{
    for (int i = 0; i < 4; ++i) {
        uint8_t v = ip[i];
        if (v >= 100u) {
            uart_putc((char)('0' + (v / 100u)));
            v = (uint8_t)(v % 100u);
            uart_putc((char)('0' + (v / 10u)));
            v = (uint8_t)(v % 10u);
        } else if (v >= 10u) {
            uart_putc((char)('0' + (v / 10u)));
            v = (uint8_t)(v % 10u);
        }
        uart_putc((char)('0' + v));
        if (i < 3)
            uart_putc('.');
    }
}

void kvm_osd_init(void)
{
#ifdef TARGET_G1
    const uint32_t cells = 80u * 25u;
#else
    const uint32_t cells = 80u * 32u;
#endif
    for (uint32_t c = 0u; c < cells; ++c)
        NMB_OSD_CELL(c) = 0x0020u; /* Transparent */
}

void kvm_osd_redraw(void)
{
    /* Clear OSD window area (rows 4..18, cols 10..69) */
    const uint8_t bg  = 0x1Fu; /* White on Blue */
    const uint8_t hdr = 0x4Fu; /* White on Red/Yellow banner */
    const uint8_t hi  = 0x1Eu; /* Yellow on Blue */

    for (uint32_t r = 4u; r <= 20u; ++r) {
        for (uint32_t c = 10u; c < 70u; ++c)
            osd_put_cell(r, c, ' ', (r == 4u) ? hdr : bg);
    }

    osd_puts_at(4u, 12u, "PanoNimbus PC-186 Control OSD (1280x1024 DVI-I/VGA)", hdr);

    osd_puts_at(6u, 12u, "Board : ", bg);
#ifdef TARGET_G1
    osd_puts_at(6u, 20u, "Panologic G1 (XC3S1600E)", hi);
#else
    osd_puts_at(6u, 20u, (SYS_ID == SYS_ID_G2C) ? "Panologic G2 Rev C (LX100)" : "Panologic G2 Rev B (LX150)", hi);
#endif

    osd_puts_at(7u, 12u, "BIOS  : ", bg);
    osd_puts_at(7u, 20u, g_pn.bios_names[g_pn.bios_slot][0] ? g_pn.bios_names[g_pn.bios_slot] : "v1.32f", hi);

    osd_puts_at(8u, 12u, "Speed : ", bg);
#ifdef TARGET_G1
    osd_puts_at(8u, 20u, g_pn.pace_8mhz ? "8.000 MHz (Stock)" : "16.667 MHz [Turbo]", hi);
#else
    osd_puts_at(8u, 20u, g_pn.pace_8mhz ? "8.000 MHz (Stock)" : "25.000 MHz [Turbo]", hi);
#endif

    osd_puts_at(9u, 12u, "RAM   : ", bg);
    osd_puts_at(9u, 20u, g_pn.ram_1536k ? "1536 KB" : "1024 KB", hi);

    osd_puts_at(10u, 12u, "Drv A : ", bg);
    osd_puts_at(10u, 20u, g_pn.drv_present[0] ? (g_pn.drv_a_name[0] ? g_pn.drv_a_name : "Mounted (DDR2)") : "(Empty)", hi);

    osd_puts_at(11u, 12u, "RAMDsk: ", bg);
#ifdef TARGET_G1
    osd_puts_at(11u, 20u, g_pn.ramdisk_mode ? "24 MB (1x24M SASI)" : "24 MB (2x12M SASI)", hi);
#else
    osd_puts_at(11u, 20u, g_pn.ramdisk_mode ? "64 MB (1x64M SASI)" : "64 MB (2x32M SASI)", hi);
#endif

    osd_puts_at(12u, 12u, "8087  : ", bg);
    osd_puts_at(12u, 20u, g_pn.fpu_en ? "ON " : "OFF", hi);
    osd_puts_at(12u, 28u, "IBM Util: ", bg);
    osd_puts_at(12u, 38u, g_pn.util_en ? "ON (PN20162)" : "OFF", hi);

    osd_puts_at(13u, 12u, "USB   : ", bg);
    osd_puts_at(13u, 20u, g_pn.usb_ready ? (g_pn.usb_msc_ok ? "HS Hub + MSC" : "HS Hub Ready") : "No Device", hi);

    osd_puts_at(14u, 12u, "Net   : ", bg);
    if (!g_pn.eth_link) {
        osd_puts_at(14u, 20u, "Link Wait...", hi);
    } else if (g_pn.ip[0] == 0u) {
        osd_puts_at(14u, 20u, "DHCP...", hi);
    } else {
        uint32_t col = 20u;
        for (int i = 0; i < 4; ++i) {
            col = osd_put_dec(14u, col, g_pn.ip[i], hi);
            if (i < 3)
                osd_put_cell(14u, col++, '.', hi);
        }
        osd_puts_at(14u, col, " [TFTP/HTTP/SIOB]", hi);
    }

    uint32_t csip = NMB_DBG_CSIP;
    osd_puts_at(15u, 12u, "CS:IP : ", bg);
    osd_puthex16(15u, 20u, (uint16_t)(csip >> 16), hi);
    osd_put_cell(15u, 24u, ':', hi);
    osd_puthex16(15u, 25u, (uint16_t)(csip & 0xFFFFu), hi);

    osd_puts_at(17u, 12u, "OSD Keys [F12/ESC Close - TILDE on UART]:", bg);
    osd_puts_at(18u, 12u, "  M:OSD   1/2/3:BIOS   T:8MHz/Turbo   D:RAMDisk", hi);
    osd_puts_at(19u, 12u, "  F:8087  U:IBM Util   S:Save NVRAM   R:Reset", hi);
}

static uint8_t ascii_to_xt(uint8_t c, uint8_t *need_shift)
{
    static const uint8_t alpha[26] = {
        0x1E,0x30,0x2E,0x20,0x12,0x21,0x22,0x23,0x17,0x24,0x25,0x26,0x32,
        0x31,0x18,0x19,0x10,0x13,0x1F,0x14,0x16,0x2F,0x11,0x2D,0x15,0x2C
    };
    *need_shift = 0u;
    if (c == '\r' || c == '\n') return 0x1Cu;
    if (c == '\t') return 0x0Fu;
    if (c == 0x1Bu) return 0x01u;
    if (c == ' ')   return 0x39u;
    if (c == 0x08u || c == 0x7Fu) return 0x0Eu;
    if (c >= 'A' && c <= 'Z') { *need_shift = 1u; return alpha[c - 'A']; }
    if (c >= 'a' && c <= 'z') return alpha[c - 'a'];
    if (c >= '1' && c <= '9') return (uint8_t)(0x02u + (c - '1'));
    if (c == '0') return 0x0Bu;
    switch (c) {
        case '.':  return 0x34u;
        case ',':  return 0x33u;
        case '/':  return 0x35u;
        case '\\': return 0x2Bu;
        case '-':  return 0x0Cu;
        case '=':  return 0x0Du;
        case ';':  return 0x27u;
        case '\'': return 0x28u;
        case '[':  return 0x1Au;
        case ']':  return 0x1Bu;
        case '`':  return 0x29u;
        case ':':  *need_shift = 1u; return 0x27u;
        case '*':  *need_shift = 1u; return 0x09u;
        case '?':  *need_shift = 1u; return 0x35u;
        case '+':  *need_shift = 1u; return 0x0Du;
        case '_':  *need_shift = 1u; return 0x0Cu;
        case '"':  *need_shift = 1u; return 0x28u;
        case '<':  *need_shift = 1u; return 0x33u;
        case '>':  *need_shift = 1u; return 0x34u;
        case '!':  *need_shift = 1u; return 0x02u;
        case '@':  *need_shift = 1u; return 0x03u;
        case '#':  *need_shift = 1u; return 0x04u;
        case '$':  *need_shift = 1u; return 0x05u;
        case '%':  *need_shift = 1u; return 0x06u;
        case '^':  *need_shift = 1u; return 0x07u;
        case '&':  *need_shift = 1u; return 0x08u;
        case '(':  *need_shift = 1u; return 0x0Au;
        case ')':  *need_shift = 1u; return 0x0Bu;
        case '{':  *need_shift = 1u; return 0x1Au;
        case '}':  *need_shift = 1u; return 0x1Bu;
        case '|':  *need_shift = 1u; return 0x2Bu;
        case '~':  *need_shift = 1u; return 0x29u;
        default:   return 0u;
    }
}

static void kvm_inject_xt(uint8_t xt, uint8_t need_shift)
{
    if (!xt)
        return;
    if (need_shift)
        NMB_KBD_PUSH = 0x2Au;
    NMB_KBD_PUSH = xt;
    NMB_KBD_PUSH = (uint32_t)(xt | 0x80u);
    if (need_shift)
        NMB_KBD_PUSH = 0xAAu;
}

/* Shared USB HID Usage -> RM Nimbus XT Set-1 Scancode lookup */
uint8_t hid_usage_to_xt(uint8_t usage)
{
    static const uint8_t lut_main[58] = {
        0,0,0,0,
        0x1E,0x30,0x2E,0x20,0x12,0x21,0x22,0x23,0x17,0x24,0x25,0x26,0x32,0x31, /* A-N */
        0x18,0x19,0x10,0x13,0x1F,0x14,0x16,0x2F,0x11,0x2D,0x15,0x2C,           /* O-Z */
        0x02,0x03,0x04,0x05,0x06,0x07,0x08,0x09,0x0A,0x0B,                     /* 1-0 */
        0x1C,0x01,0x0E,0x0F,0x39,0x0C,0x0D,0x1A,0x1B,0x2B,                     /* Enter..BS */
        0x2B,0x27,0x28,0x29,0x33,0x34,0x35,0x3A                                /* ;'..Caps */
    };
    if (usage < 58u)
        return lut_main[usage];
    if (usage >= 0x3Au && usage <= 0x43u)
        return (uint8_t)(0x3Bu + (usage - 0x3Au)); /* F1-F10 */
    switch (usage) {
        case 0x49u: return 0x52u; /* Insert */
        case 0x4Au: return 0x47u; /* Home */
        case 0x4Bu: return 0x49u; /* PageUp */
        case 0x4Cu: return 0x53u; /* Delete */
        case 0x4Du: return 0x4Fu; /* End */
        case 0x4Eu: return 0x51u; /* PageDown */
        case 0x4Fu: return 0x4Du; /* ArrowRight */
        case 0x50u: return 0x4Bu; /* ArrowLeft */
        case 0x51u: return 0x50u; /* ArrowDown */
        case 0x52u: return 0x48u; /* ArrowUp */
        case 0x53u: return 0x45u; /* NumLock */
        case 0x54u: return 0x35u; /* NumpadDivide */
        case 0x55u: return 0x37u; /* NumpadMultiply */
        case 0x56u: return 0x4Au; /* NumpadSubtract */
        case 0x57u: return 0x4Eu; /* NumpadAdd */
        case 0x58u: return 0x1Cu; /* NumpadEnter */
        case 0x59u: return 0x4Fu; /* Numpad1 */
        case 0x5Au: return 0x50u; /* Numpad2 */
        case 0x5Bu: return 0x51u; /* Numpad3 */
        case 0x5Cu: return 0x4Bu; /* Numpad4 */
        case 0x5Du: return 0x4Cu; /* Numpad5 */
        case 0x5Eu: return 0x4Du; /* Numpad6 */
        case 0x5Fu: return 0x47u; /* Numpad7 */
        case 0x60u: return 0x48u; /* Numpad8 */
        case 0x61u: return 0x49u; /* Numpad9 */
        case 0x62u: return 0x52u; /* Numpad0 */
        case 0x63u: return 0x53u; /* NumpadDecimal */
        case 0xE0u:
        case 0xE4u: return 0x1Du; /* LCtrl / RCtrl */
        case 0xE1u: return 0x2Au; /* LShift */
        case 0xE5u: return 0x36u; /* RShift */
        case 0xE2u:
        case 0xE6u:
        case 0xE3u:
        case 0xE7u: return 0x38u; /* Alt / Meta */
        default:    return 0u;
    }
}

static void kvm_held_add(uint8_t xt)
{
    for (uint8_t i = 0u; i < g_kvm_held_cnt; ++i) {
        if (g_kvm_held[i] == xt)
            return;
    }
    if (g_kvm_held_cnt < KVM_HELD_MAX)
        g_kvm_held[g_kvm_held_cnt++] = xt;
}

static void kvm_held_remove(uint8_t xt)
{
    for (uint8_t i = 0u; i < g_kvm_held_cnt; ++i) {
        if (g_kvm_held[i] == xt) {
            for (uint8_t j = i; (uint8_t)(j + 1u) < g_kvm_held_cnt; ++j)
                g_kvm_held[j] = g_kvm_held[j + 1u];
            --g_kvm_held_cnt;
            return;
        }
    }
}

static void kvm_emit_mouse(int8_t dx, int8_t dy, uint8_t btn)
{
    NMB_MOUSE_INJ = (((uint32_t)(btn & 7u)) << 16)
                  | (((uint32_t)(uint8_t)dy) << 8)
                  | (uint32_t)(uint8_t)dx;
}

static void kvm_release_all(void)
{
    for (uint8_t i = 0u; i < g_kvm_held_cnt; ++i)
        NMB_KBD_PUSH = (uint32_t)(g_kvm_held[i] | 0x80u);
    g_kvm_held_cnt = 0u;
    g_kvm_abs_valid = 0u;
    NMB_MOUSE_INJ = 0u;
}

static void kvm_osd_exec_cmd(uint8_t c);

uint8_t kvm_osd_handle_hid_key(uint8_t usage, uint8_t down)
{
    if (usage == 0x45u) { /* F12 always toggles OSD */
        if (down)
            kvm_osd_exec_cmd('m');
        return 1u;
    }
    if (!g_pn.osd_visible)
        return 0u;
    if (down) {
        switch (usage) {
            case 0x29u: /* Escape */
            case 0x10u: kvm_osd_exec_cmd('m'); break; /* M */
            case 0x1Eu:
            case 0x59u: kvm_osd_exec_cmd('1'); break; /* 1 / KP1 */
            case 0x1Fu:
            case 0x5Au: kvm_osd_exec_cmd('2'); break; /* 2 / KP2 */
            case 0x20u:
            case 0x5Bu: kvm_osd_exec_cmd('3'); break; /* 3 / KP3 */
            case 0x17u: kvm_osd_exec_cmd('t'); break; /* T */
            case 0x07u: kvm_osd_exec_cmd('d'); break; /* D */
            case 0x09u: kvm_osd_exec_cmd('f'); break; /* F */
            case 0x18u: kvm_osd_exec_cmd('u'); break; /* U */
            case 0x16u: kvm_osd_exec_cmd('s'); break; /* S */
            case 0x15u: kvm_osd_exec_cmd('r'); break; /* R */
            case 0x38u: kvm_osd_exec_cmd('?'); break; /* / or ? */
            default:    break;
        }
    }
    /* Consume all keys while OSD is open so menu presses never leak to Nimbus */
    return 1u;
}

static void kvm_dispatch_packet(const uint8_t pkt[7])
{
    uint8_t type = pkt[1];
    uint8_t d0   = pkt[2];
    uint8_t d1   = pkt[3];
    uint8_t d2   = pkt[4];
    uint8_t d3   = pkt[5];

    if (type == UART_KVM_PKT_ABS) {
        uint16_t x   = (uint16_t)(((uint16_t)d0 << 8) | d1);
        uint16_t y   = (uint16_t)(((uint16_t)(d2 & 0x7Fu) << 8) | d3);
        uint8_t  btn = (uint8_t)((d2 >> 7) & 1u);
        int16_t  nx  = (int16_t)(x >> 1);
        int16_t  ny  = (int16_t)((y >= 12u ? (uint16_t)(y - 12u) : 0u) >> 2);
        if (nx > 639) nx = 639;
        if (ny > 249) ny = 249;
        if (!g_kvm_abs_valid) {
            g_kvm_last_nx = nx;
            g_kvm_last_ny = ny;
            g_kvm_abs_valid = 1u;
            kvm_emit_mouse(0, 0, btn);
            return;
        }
        int32_t dx = (int32_t)nx - (int32_t)g_kvm_last_nx;
        int32_t dy = (int32_t)ny - (int32_t)g_kvm_last_ny;
        g_kvm_last_nx = nx;
        g_kvm_last_ny = ny;
        if (dx == 0 && dy == 0) {
            kvm_emit_mouse(0, 0, btn);
            return;
        }
        while (dx != 0 || dy != 0) {
            int8_t cx = (dx > 127) ? 127 : (dx < -127) ? -127 : (int8_t)dx;
            int8_t cy = (dy > 127) ? 127 : (dy < -127) ? -127 : (int8_t)dy;
            kvm_emit_mouse(cx, cy, btn);
            dx -= cx;
            dy -= cy;
        }
        return;
    }

    if (type == UART_KVM_PKT_REL) {
        kvm_emit_mouse((int8_t)d0, (int8_t)d1, (uint8_t)(d2 & 7u));
        return;
    }

    if (type == UART_KVM_PKT_KEY) {
        uint8_t usage = d0;
        uint8_t down  = (uint8_t)(d1 & 1u);
        if (kvm_osd_handle_hid_key(usage, down))
            return;
        uint8_t xt = hid_usage_to_xt(usage);
        if (!xt)
            return;
        if (down) {
            kvm_held_add(xt);
            NMB_KBD_PUSH = xt;
        } else {
            kvm_held_remove(xt);
            NMB_KBD_PUSH = (uint32_t)(xt | 0x80u);
        }
        return;
    }

    if (type == UART_KVM_PKT_CTRL) {
        if (d0 == UART_KVM_CTRL_REL) {
            kvm_release_all();
        } else if (d0 == UART_KVM_CTRL_PWR) {
            nmb_reset_pulse();
            uart_puts("[KVM] Reset\n");
        }
    }
}

static void kvm_osd_exec_cmd(uint8_t c)
{
    if (c == 'm') {
        g_pn.osd_visible ^= 1u;
        if (g_pn.osd_visible) {
            kvm_release_all();
            /* Draw the first frame before enabling OSD output. */
            kvm_osd_redraw();
        }
        nmb_apply_ctrl();
        uart_puts(g_pn.osd_visible ? "[OSD] ON\n" : "[OSD] OFF\n");
    } else if (c == '1' || c == '2' || c == '3') {
        uint8_t slot = (uint8_t)(c - '1');
        if (spi_load_bios_slot(slot) == 0) {
            nmb_reset_pulse();
            kvm_osd_redraw();
        }
    } else if (c == 't') {
        g_pn.pace_8mhz ^= 1u;
        nmb_apply_ctrl();
        kvm_osd_redraw();
        uart_puts(g_pn.pace_8mhz ? "[CPU] 8MHz\n" : "[CPU] Turbo\n");
    } else if (c == 'd') {
        blk_ramdisk_set_mode(g_pn.ramdisk_mode ^ 1u);
        kvm_osd_redraw();
#ifdef TARGET_G1
        uart_puts(g_pn.ramdisk_mode ? "[DSK] 1x24M\n" : "[DSK] 2x12M\n");
#else
        uart_puts(g_pn.ramdisk_mode ? "[DSK] 1x64M\n" : "[DSK] 2x32M\n");
#endif
    } else if (c == 'f') {
        g_pn.fpu_en ^= 1u;
        nmb_apply_ctrl();
        kvm_osd_redraw();
        uart_puts(g_pn.fpu_en ? "[FPU] ON\n" : "[FPU] OFF\n");
    } else if (c == 'u') {
        g_pn.util_en ^= 1u;
        nmb_apply_ctrl();
        kvm_osd_redraw();
        uart_puts(g_pn.util_en ? "[UTIL] ON\n" : "[UTIL] OFF\n");
    } else if (c == 's') {
        spi_save_nvram_and_cfg();
    } else if (c == 'r') {
        nmb_reset_pulse();
        uart_puts("[CPU] Reset\n");
    } else if (c == '~') {
        kvm_inject_xt(0x29u, 1u);
    } else if (c == '?') {
        uart_puts("[STAT] CS:IP=0x");
        uart_puthex(NMB_DBG_CSIP);
        uart_puts(" IP=");
        uart_put_ip(g_pn.ip);
        uart_puts(" DRV_A=");
        uart_putc(g_pn.drv_present[0] ? '1' : '0');
        uart_puts(" BIOS=");
        uart_putc((char)('0' + g_pn.bios_slot));
        uart_puts("\n");
    }
}

static void kvm_handle_ascii(uint8_t c)
{
    if (!g_uart_esc) {
        if (c == '~') {
            g_uart_esc = 1u;
            return;
        }
        /* Direct KVM keyboard injection to Nimbus SIO Ch A */
        uint8_t need_shift = 0u;
        uint8_t xt = ascii_to_xt(c, &need_shift);
        kvm_inject_xt(xt, need_shift);
        return;
    }

    g_uart_esc = 0u;
    kvm_osd_exec_cmd(c);
}

void kvm_osd_poll(void)
{
    for (uint8_t n = 0u; n < 64u; ++n) {
        int ch = uart_getc_nb();
        if (ch < 0)
            break;
        uint8_t b = (uint8_t)ch;

        if (g_kvm_pos == 0u) {
            if (b == UART_KVM_SYNC) {
                g_kvm_buf[0] = b;
                g_kvm_pos = 1u;
            } else {
                kvm_handle_ascii(b);
            }
            continue;
        }

        g_kvm_buf[g_kvm_pos++] = b;
        if (g_kvm_pos < 7u)
            continue;

        uint8_t chk = (uint8_t)(g_kvm_buf[1] ^ g_kvm_buf[2] ^
                                g_kvm_buf[3] ^ g_kvm_buf[4] ^ g_kvm_buf[5]);
        if (chk == g_kvm_buf[6] &&
            g_kvm_buf[1] >= UART_KVM_PKT_ABS &&
            g_kvm_buf[1] <= UART_KVM_PKT_CTRL) {
            g_kvm_pos = 0u;
            kvm_dispatch_packet(g_kvm_buf);
            continue;
        }

        /* Bad checksum or unknown type: resync to the next 0xA5 in buffered bytes */
        uint8_t shift = 7u;
        for (uint8_t i = 1u; i < 7u; ++i) {
            if (g_kvm_buf[i] == UART_KVM_SYNC) {
                shift = i;
                break;
            }
        }
        if (shift < 7u) {
            uint8_t rem = (uint8_t)(7u - shift);
            for (uint8_t i = 0u; i < rem; ++i)
                g_kvm_buf[i] = g_kvm_buf[i + shift];
            g_kvm_pos = rem;
        } else {
            g_kvm_pos = 0u;
        }
    }

    for (uint8_t n = 0u; n < 64u; ++n) {
        int ch = console_rx_pop();
        if (ch < 0)
            break;
        kvm_handle_ascii((uint8_t)ch);
    }
}
