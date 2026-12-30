// SPDX-License-Identifier: GPL-3.0-or-later
// PanoNimbus M10 — Full G1 Option A Verilator SoC Testbench
// Exercises the complete G1 boot chain end-to-end:
//   1. boot_g1 (728 B in 8 KB boot_sram) calibrates 32 MB LPDDR, verifies & loads PNFW
//      (ctrl_fw_g1.bin) from SPI 0x0C0000 -> LPDDR 0x8019_0000, runs fence.i & jumps XIP
//   2. ctrl_fw_g1 executes from LPDDR via 4 KB icache_g1 (BL=4 CWF wrap):
//      - Releases ISP1760/USB2513/KSZ8721BL resets (GPIO bits 4/5/6)
//      - Programs IDT ICS307M-02LF word 0x31170A (108.000 MHz exact) & sets pix_clk_sel_ext=1
//      - Configures WM8750BL I2C (verifies R8=0x001 USB 12 MHz mode)
//      - Probes ISP1760BE 16-bit parallel bus (verifies Chip ID 0x00011760)
//      - Loads Nimbus BIOS ROM from SPI 0x0E0000 -> LPDDR 0x8018_0000
//   3. Nimbus PC-186 executes self-test ROM directly from LPDDR BIOS via 4 KB L1 cache:
//      - PN 20162 Utility Board probe + 0-slip NMI trap + 16-bit word-OUT split
//      - Intel 8087 FPU (cw=0x03FF L1 coherent, sqrt(144)=12, pi+1, BCD, FPTAN, FPATAN)
//      - 24 MB SASI RAMDisk (2x12 MB LUN 0/1: last=24575, W+R LBA 24000, LUN 2 CHECK COND)
//   4. KSZ8721BL 10/100 MII Ethernet: ARP + ICMP + HTTP GET /status ("PanoNimbus-G1", 24 MB)

#include "Vpanonimbus_g1_sim_top.h"
#include "verilated.h"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <fstream>
#include <string>
#include <vector>

static constexpr uint32_t FLASH_SIZE = 4u * 1024u * 1024u;
static std::vector<uint8_t>  g_flash;
static std::vector<uint32_t> g_lpddr;

static void wr_le16(uint8_t* p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
static void wr_le32(uint8_t* p, uint32_t v) { p[0]=v; p[1]=v>>8; p[2]=v>>16; p[3]=v>>24; }
static void wr_be16(uint8_t* p, uint16_t v) { p[0] = v >> 8; p[1] = v & 0xFF; }
static void wr_be32(uint8_t* p, uint32_t v) { p[0]=v>>24; p[1]=v>>16; p[2]=v>>8; p[3]=v; }
static uint16_t rd_be16(const uint8_t* p) { return (p[0] << 8) | p[1]; }
static uint32_t rd_be32(const uint8_t* p) { return (p[0]<<24)|(p[1]<<16)|(p[2]<<8)|p[3]; }

static uint32_t fnv1a_32(const uint8_t* p, size_t n) {
    uint32_t h = 0x811C9DC5u;
    for (size_t i = 0; i < n; ++i) h = (h ^ p[i]) * 0x01000193u;
    return h;
}

static uint32_t eth_crc32(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b)
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
    }
    return ~crc;
}

static uint16_t ip_csum(const uint8_t* p, size_t len, uint32_t seed = 0) {
    uint32_t s = seed;
    for (size_t i = 0; i + 1 < len; i += 2) s += (p[i] << 8) | p[i + 1];
    if (len & 1) s += (p[len - 1] << 8);
    while (s >> 16) s = (s & 0xFFFFu) + (s >> 16);
    return static_cast<uint16_t>(~s);
}

static const uint8_t HOST_MAC[6] = {0x02, 0x11, 0x22, 0x33, 0x44, 0x55};
static const uint8_t DUT_MAC[6]  = {0x02, 0x50, 0x4E, 0x01, 0x01, 0x01};
static const uint8_t HOST_IP[4]  = {192, 0, 2, 10};
static const uint8_t DUT_IP[4]   = {192, 0, 2, 186};

struct Asm16 {
    std::vector<uint8_t>& buf;
    size_t pos;
    void b(uint8_t x) { buf[pos++] = x; }
    void w(uint16_t x) { b(x & 0xFF); b(x >> 8); }
    void bytes(std::initializer_list<uint8_t> il) { for (uint8_t x : il) b(x); }
    void mov_ax_imm(uint16_t v) { b(0xB8); w(v); }
    void mov_cx_imm(uint16_t v) { b(0xB9); w(v); }
    void mov_dx_imm(uint16_t v) { b(0xBA); w(v); }
    void out_dx_al() { b(0xEE); }
    void out_dx_ax() { b(0xEF); }
    void in_al_dx()  { b(0xEC); }
    void out_imm_ax(uint8_t p) { b(0xE7); b(p); }
    void in_ax_imm(uint8_t p)  { b(0xE5); b(p); }
    void in_al_imm(uint8_t p)  { b(0xE4); b(p); }
    void mov_mem16_ax(uint16_t off) { b(0xA3); w(off); }
    void mov_ax_mem16(uint16_t off) { b(0xA1); w(off); }
    void mov_mem16_imm(uint16_t off, uint16_t v) { bytes({0xC7, 0x06}); w(off); w(v); }
    void sasi_wait_req() {
        mov_dx_imm(0x0410);
        size_t lp = pos;
        in_al_dx();
        bytes({0xA8, 0x80});
        b(0x74); b(uint8_t(lp - (pos + 1)));
    }
    void sasi_cmd(const std::vector<uint8_t>& cdb) {
        // Select target ID 0 before asserting SEL.
        mov_dx_imm(0x0418);
        bytes({0xB0, 0x01});
        out_dx_al();
        mov_dx_imm(0x0410);
        bytes({0xB0, 0x02});
        out_dx_al();
        for (uint8_t x : cdb) {
            bytes({0x50});
            mov_dx_imm(0x0410);
            size_t lp = pos;
            in_al_dx();
            bytes({0xA8, 0x80});
            b(0x74); b(uint8_t(lp - (pos + 1)));
            bytes({0x58});
            mov_dx_imm(0x0418);
            bytes({0xB0, x});
            out_dx_al();
        }
    }
    void sasi_finish_status(uint16_t dst_off) {
        sasi_wait_req();
        mov_dx_imm(0x0418);
        in_al_dx();
        b(0xA2); w(dst_off);
        sasi_wait_req();
        mov_dx_imm(0x0418);
        in_al_dx();
    }
};

// Build 64 KB RM Nimbus self-test ROM (24 MB 2x12 MB SASI, LBA 24000 = 0x5DC0)
static std::vector<uint8_t> build_g1_test_rom() {
    std::vector<uint8_t> rom(65536, 0x90);
    std::memset(&rom[0x1000], 0, 0x40);
    wr_le32(&rom[0x1000], 144u);
    rom[0x1004] = 0x56; rom[0x1005] = 0x34; rom[0x1006] = 0x12;
    wr_le16(&rom[0x1010], 1u);

    // NMI Handler at F000:0800
    Asm16 nmi{rom, 0x0800};
    nmi.bytes({0x53, 0x52, 0x1E, 0x50});
    nmi.bytes({0x33, 0xDB, 0x8E, 0xDB});
    nmi.in_ax_imm(0x30);
    nmi.bytes({0xFF, 0x06}); nmi.w(0x0550);
    nmi.bytes({0x83, 0x3E}); nmi.w(0x0550); nmi.b(1);
    size_t jne_p = nmi.pos; nmi.bytes({0x75, 0x00});
    nmi.mov_mem16_ax(0x0544);
    nmi.bytes({0x89, 0xE3, 0x36, 0xC6, 0x07, 0xA5});
    size_t jmp_p = nmi.pos; nmi.bytes({0xEB, 0x00});
    rom[jne_p + 1] = uint8_t(nmi.pos - (jne_p + 2));
    nmi.mov_mem16_ax(0x0548);
    nmi.in_ax_imm(0x34); nmi.mov_mem16_ax(0x054A);
    nmi.in_ax_imm(0x38); nmi.mov_mem16_ax(0x054C);
    nmi.in_ax_imm(0x3C); nmi.mov_mem16_ax(0x054E);
    rom[jmp_p + 1] = uint8_t(nmi.pos - (jmp_p + 2));
    nmi.mov_ax_imm(0x2000); nmi.out_imm_ax(0x30);
    nmi.bytes({0x58, 0x1F, 0x5A, 0x5B, 0xCF});

    Asm16 m{rom, 0x0000};
    m.b(0xFA);
    m.bytes({0x33, 0xC0, 0x8E, 0xD0, 0xBC, 0x00, 0x70, 0x8E, 0xD8});
    m.bytes({0xB8, 0x00, 0xF0, 0x8E, 0xC0});
    m.mov_dx_imm(0xFFA0); m.mov_ax_imm(0xF038); m.out_dx_ax();
    m.mov_dx_imm(0xFFFE); m.mov_ax_imm(0x20FF); m.out_dx_ax();
    m.bytes({0xB0, 0x07, 0xE6, 0x80});
    m.mov_mem16_imm(0x0500, 0); m.mov_mem16_imm(0x0550, 0);

    // PN 20162 Utility Board
    m.mov_mem16_imm(0x0008, 0x0800); m.mov_mem16_imm(0x000A, 0xF000);
    m.mov_ax_imm(0x2000); m.out_imm_ax(0x30);
    m.in_ax_imm(0x30); m.bytes({0x25, 0x00, 0x08}); m.mov_mem16_ax(0x0540);
    m.mov_ax_imm(0x2800); m.out_imm_ax(0x30);
    m.in_ax_imm(0x30); m.bytes({0x25, 0x00, 0x08}); m.mov_mem16_ax(0x0542);
    m.mov_ax_imm(0x5A00); m.in_al_imm(0x60); m.mov_mem16_ax(0x0546);
    m.mov_ax_imm(0x2800); m.out_imm_ax(0x30);
    m.mov_dx_imm(0x03D4); m.mov_ax_imm(0x050E); m.out_dx_ax();

    // Intel 8087 FPU
    m.bytes({0xDB, 0xE3});
    m.mov_mem16_imm(0x0502, 0x0000);
    m.mov_ax_mem16(0x0502);
    m.b(0x9B);
    m.bytes({0xD9, 0x3E}); m.w(0x0502);
    m.bytes({0x0B, 0x06}); m.w(0x0502);
    m.mov_mem16_ax(0x0502);
    m.bytes({0xD9, 0xEB, 0xD9, 0xE8, 0xDE, 0xC1, 0xDD, 0x1E}); m.w(0x0508);
    m.bytes({0x26, 0xDB, 0x06}); m.w(0x1000);
    m.bytes({0xD9, 0xFA, 0xDB, 0x1E}); m.w(0x0504);
    m.bytes({0x26, 0xDF, 0x26}); m.w(0x1004);
    m.bytes({0x26, 0xDE, 0x06}); m.w(0x1010);
    m.bytes({0xDF, 0x36}); m.w(0x0510);
    m.bytes({0xD9, 0xEE, 0xD9, 0xF2, 0xDD, 0x1E}); m.w(0x0528);
    m.bytes({0xDD, 0x1E}); m.w(0x0520);
    m.bytes({0xD9, 0xE8, 0xD9, 0xE8, 0xD9, 0xF3, 0xDD, 0x1E}); m.w(0x0530);

    // 24 MB SASI RAMDisk (2x12 MB LUN 0/1, last_lba=24575, W+R LBA 24000=0x5DC0)
    m.sasi_cmd({0x25, 0x00, 0,0,0,0, 0,0,0,0});
    m.sasi_wait_req(); m.mov_dx_imm(0x0418);
    for (int i = 0; i < 4; ++i) { m.in_al_dx(); m.b(0xA2); m.w(0x0554 + i); }
    for (int i = 0; i < 4; ++i) m.in_al_dx();
    m.sasi_finish_status(0x0552);

    m.sasi_cmd({0x25, 0x20, 0,0,0,0, 0,0,0,0});
    m.sasi_wait_req(); m.mov_dx_imm(0x0418);
    for (int i = 0; i < 4; ++i) { m.in_al_dx(); m.b(0xA2); m.w(0x055A + i); }
    for (int i = 0; i < 4; ++i) m.in_al_dx();
    m.sasi_finish_status(0x0558);

    m.sasi_cmd({0x00, 0x40, 0,0,0,0});
    m.sasi_finish_status(0x055E);

    m.sasi_cmd({0x2A, 0x00, 0x00,0x00,0x5D,0xC0, 0x00, 0x00,0x01, 0x00});
    m.sasi_wait_req(); m.mov_dx_imm(0x0418);
    m.bytes({0xB0, 0x44}); m.out_dx_al(); m.bytes({0xB0, 0x33}); m.out_dx_al();
    m.bytes({0xB0, 0x22}); m.out_dx_al(); m.bytes({0xB0, 0x11}); m.out_dx_al();
    m.mov_cx_imm(508);
    size_t l0w = m.pos; m.bytes({0xB0, 0xA0}); m.out_dx_al(); m.bytes({0xE2}); m.b(uint8_t(l0w - (m.pos + 1)));
    m.sasi_finish_status(0x0560);

    m.sasi_cmd({0x28, 0x00, 0x00,0x00,0x5D,0xC0, 0x00, 0x00,0x01, 0x00});
    m.sasi_wait_req(); m.mov_dx_imm(0x0418);
    for (int i = 0; i < 4; ++i) { m.in_al_dx(); m.b(0xA2); m.w(0x0564 + i); }
    m.mov_cx_imm(508);
    size_t l0r = m.pos; m.in_al_dx(); m.bytes({0xE2}); m.b(uint8_t(l0r - (m.pos + 1)));
    m.sasi_finish_status(0x0560);

    m.sasi_cmd({0x2A, 0x20, 0x00,0x00,0x5D,0xC0, 0x00, 0x00,0x01, 0x00});
    m.sasi_wait_req(); m.mov_dx_imm(0x0418);
    m.bytes({0xB0, 0x88}); m.out_dx_al(); m.bytes({0xB0, 0x77}); m.out_dx_al();
    m.bytes({0xB0, 0x66}); m.out_dx_al(); m.bytes({0xB0, 0x55}); m.out_dx_al();
    m.mov_cx_imm(508);
    size_t l1w = m.pos; m.bytes({0xB0, 0x5B}); m.out_dx_al(); m.bytes({0xE2}); m.b(uint8_t(l1w - (m.pos + 1)));
    m.sasi_finish_status(0x0568);

    m.sasi_cmd({0x28, 0x20, 0x00,0x00,0x5D,0xC0, 0x00, 0x00,0x01, 0x00});
    m.sasi_wait_req(); m.mov_dx_imm(0x0418);
    for (int i = 0; i < 4; ++i) { m.in_al_dx(); m.b(0xA2); m.w(0x056C + i); }
    m.mov_cx_imm(508);
    size_t l1r = m.pos; m.in_al_dx(); m.bytes({0xE2}); m.b(uint8_t(l1r - (m.pos + 1)));
    m.sasi_finish_status(0x0568);

    m.mov_mem16_imm(0x0500, 0xCAFE);
    m.b(0xF4);

    Asm16 rst{rom, 0xFFE0};
    rst.mov_dx_imm(0xFFA0); rst.mov_ax_imm(0xF038); rst.out_dx_ax();
    rst.bytes({0xEA, 0x00, 0x00, 0x00, 0xF0});
    rom[0xFFF0] = 0xEA; rom[0xFFF1] = 0xE0; rom[0xFFF2] = 0xFF; rom[0xFFF3] = 0x00; rom[0xFFF4] = 0xF0;
    return rom;
}

struct SpiFlashSim {
    int prev_clk = 0, prev_cs = 1, bit_cnt = 0, byte_cnt = 0;
    uint8_t cmd = 0, rx = 0, tx = 0xFF;
    uint32_t addr = 0;
    uint8_t step(int cs_n, int sck, int mosi) {
        if (cs_n) { prev_cs = 1; prev_clk = sck; bit_cnt = byte_cnt = 0; tx = 0xFF; return 1; }
        if (prev_cs == 1) { prev_cs = 0; bit_cnt = byte_cnt = 0; rx = 0; tx = 0xFF; }
        if (sck && !prev_clk) {
            rx = uint8_t((rx << 1) | (mosi ? 1 : 0));
            if (++bit_cnt == 8) {
                bit_cnt = 0;
                if (byte_cnt == 0) { cmd = rx; if (cmd == 0x05) tx = 0; }
                else if (cmd == 0x03) {
                    if (byte_cnt == 1) addr = uint32_t(rx) << 16;
                    else if (byte_cnt == 2) addr |= uint32_t(rx) << 8;
                    else if (byte_cnt == 3) { addr |= rx; tx = g_flash[addr & (FLASH_SIZE - 1)]; }
                    else { addr = (addr + 1) & (FLASH_SIZE - 1); tx = g_flash[addr]; }
                }
                ++byte_cnt;
            }
        }
        prev_clk = sck;
        return (tx >> (7 - bit_cnt)) & 1u;
    }
};

struct IdtCap {
    int prev_clk = 0, prev_stb = 0, bits = 0;
    uint32_t shift = 0, last_word = 0;
    int strobes = 0;
    void step(int sclk, int data, int strobe) {
        if (sclk && !prev_clk) {
            shift = ((shift << 1) | (data ? 1u : 0u)) & 0xFFFFFFu;
            ++bits;
        }
        if (strobe && !prev_stb) {
            last_word = shift;
            ++strobes;
            bits = 0;
        }
        prev_clk = sclk; prev_stb = strobe;
    }
};

struct I2cCap {
    int prev_scl = 1, prev_sda = 1, bit = 0, byte_i = 0;
    uint8_t cur = 0, b0 = 0;
    bool in_tx = false, ack_bit = false;
    bool saw_wm_r8_usb = false;
    int step(int scl, int sda) {
        int sda_out = 1;
        if (prev_scl && scl && prev_sda && !sda) { in_tx = true; bit = 0; byte_i = 0; cur = 0; ack_bit = false; }
        else if (prev_scl && scl && !prev_sda && sda) { in_tx = false; ack_bit = false; }
        else if (in_tx && !prev_scl && scl) {
            if (!ack_bit) {
                cur = uint8_t((cur << 1) | (sda ? 1 : 0));
                if (++bit == 8) {
                    if (byte_i == 1) b0 = cur;
                    if (byte_i == 2 && ((b0 >> 1) == 8u) && (cur == 0x01u))
                        saw_wm_r8_usb = true;
                    ++byte_i;
                }
            }
        } else if (in_tx && prev_scl && !scl) {
            if (bit == 8 && !ack_bit) { ack_bit = true; bit = 0; sda_out = 0; }
            else if (ack_bit) { ack_bit = false; cur = 0; }
        }
        if (ack_bit) sda_out = 0;
        prev_scl = scl; prev_sda = sda;
        return sda_out;
    }
};

struct Isp1760Sim {
    uint32_t regs[256] = {};
    uint32_t id_reads = 0;
    Isp1760Sim() { regs[0x0304 >> 2] = 0x00011760u; }
    uint16_t read16(uint32_t a17_1) {
        uint32_t byte_a = a17_1 << 1;
        uint32_t idx = (byte_a >> 2) & 0xFFu;
        if (byte_a == 0x0304u || byte_a == 0x0306u) ++id_reads;
        uint32_t v = (byte_a < 0x400u) ? regs[idx] : 0u;
        return (byte_a & 2u) ? uint16_t(v >> 16) : uint16_t(v & 0xFFFFu);
    }
    void write16(uint32_t a17_1, uint16_t val) {
        uint32_t byte_a = a17_1 << 1;
        if (byte_a >= 0x400u || byte_a == 0x0304u || byte_a == 0x0306u) return;
        uint32_t idx = (byte_a >> 2) & 0xFFu;
        if (byte_a & 2u) regs[idx] = (regs[idx] & 0x0000FFFFu) | (uint32_t(val) << 16);
        else             regs[idx] = (regs[idx] & 0xFFFF0000u) | val;
    }
};

struct MiiTxFeed {
    std::deque<uint8_t> nibs;
    void push_frame(const std::vector<uint8_t>& frame) {
        std::vector<uint8_t> f = frame;
        if (f.size() < 60) f.resize(60, 0);
        uint32_t crc = eth_crc32(f.data(), f.size());
        f.push_back(crc); f.push_back(crc >> 8); f.push_back(crc >> 16); f.push_back(crc >> 24);
        for (int i = 0; i < 7; ++i) { nibs.push_back(0x15); nibs.push_back(0x15); }
        nibs.push_back(0x15); nibs.push_back(0x1D);
        for (uint8_t b : f) { nibs.push_back(0x10 | (b & 0x0F)); nibs.push_back(0x10 | (b >> 4)); }
        for (int i = 0; i < 32; ++i) nibs.push_back(0x00);
    }
};

struct MiiRxCapture {
    bool in_frame = false, sfd = false, hi = false;
    uint8_t cur_b = 0;
    std::vector<uint8_t> cur;
    std::deque<std::vector<uint8_t>> frames;
    uint32_t bad_crc = 0;
    void sample(int txen, uint8_t txd) {
        if (txen) {
            if (!in_frame) { in_frame = true; sfd = false; hi = false; cur.clear(); }
            uint8_t n = txd & 0x0F;
            if (!sfd) { if (n == 0xD) sfd = true; }
            else if (!hi) { cur_b = n; hi = true; }
            else { cur_b |= (n << 4); cur.push_back(cur_b); hi = false; }
        } else if (in_frame) {
            in_frame = false;
            if (cur.size() >= 64) {
                uint32_t calc = eth_crc32(cur.data(), cur.size() - 4);
                uint32_t got = cur[cur.size()-4] | (cur[cur.size()-3]<<8) | (cur[cur.size()-2]<<16) | (cur[cur.size()-1]<<24);
                if (calc != got) ++bad_crc;
                else { cur.resize(cur.size() - 4); frames.push_back(cur); }
            }
        }
    }
};

static std::vector<uint8_t> build_arp_req() {
    std::vector<uint8_t> f(42, 0);
    std::memset(f.data(), 0xFF, 6); std::memcpy(f.data() + 6, HOST_MAC, 6);
    wr_be16(f.data() + 12, 0x0806); wr_be16(f.data() + 14, 1); wr_be16(f.data() + 16, 0x0800);
    f[18] = 6; f[19] = 4; wr_be16(f.data() + 20, 1);
    std::memcpy(f.data() + 22, HOST_MAC, 6); std::memcpy(f.data() + 28, HOST_IP, 4);
    std::memcpy(f.data() + 38, DUT_IP, 4);
    return f;
}

static std::vector<uint8_t> build_ipv4(uint8_t proto, const std::vector<uint8_t>& pay) {
    std::vector<uint8_t> f(34 + pay.size(), 0);
    std::memcpy(f.data(), DUT_MAC, 6); std::memcpy(f.data() + 6, HOST_MAC, 6);
    wr_be16(f.data() + 12, 0x0800);
    uint8_t* ip = f.data() + 14;
    ip[0] = 0x45; wr_be16(ip + 2, uint16_t(20 + pay.size()));
    ip[8] = 64; ip[9] = proto;
    std::memcpy(ip + 12, HOST_IP, 4); std::memcpy(ip + 16, DUT_IP, 4);
    wr_be16(ip + 10, ip_csum(ip, 20));
    std::memcpy(f.data() + 34, pay.data(), pay.size());
    return f;
}

static std::vector<uint8_t> build_icmp_echo() {
    std::vector<uint8_t> ic = {8,0,0,0, 0x12,0x34, 0,1, 'G','1','O','K'};
    wr_be16(ic.data() + 2, ip_csum(ic.data(), ic.size()));
    return build_ipv4(1, ic);
}

static std::vector<uint8_t> build_tcp_pkt(uint16_t sport, uint16_t dport, uint32_t seq, uint32_t ack, uint8_t flags, const std::string& body) {
    std::vector<uint8_t> seg(20 + body.size(), 0);
    wr_be16(seg.data() + 0, sport); wr_be16(seg.data() + 2, dport);
    wr_be32(seg.data() + 4, seq); wr_be32(seg.data() + 8, ack);
    seg[12] = 0x50; seg[13] = flags; wr_be16(seg.data() + 14, 1460);
    if (!body.empty()) std::memcpy(seg.data() + 20, body.data(), body.size());
    uint8_t ph[12]; std::memcpy(ph, HOST_IP, 4); std::memcpy(ph + 4, DUT_IP, 4);
    ph[8] = 0; ph[9] = 6; wr_be16(ph + 10, uint16_t(seg.size()));
    uint32_t seed = 0; for (int i = 0; i < 12; i += 2) seed += (ph[i] << 8) | ph[i + 1];
    wr_be16(seg.data() + 16, ip_csum(seg.data(), seg.size(), seed));
    return build_ipv4(6, seg);
}

static uint8_t lp_rd_u8(uint32_t off) {
    return uint8_t((g_lpddr[off >> 2] >> ((off & 3) * 8)) & 0xFF);
}
static uint16_t lp_rd_u16(uint32_t off) {
    return uint16_t(lp_rd_u8(off)) | (uint16_t(lp_rd_u8(off + 1)) << 8);
}
static uint32_t lp_rd_u32(uint32_t off) {
    return uint32_t(lp_rd_u16(off)) | (uint32_t(lp_rd_u16(off + 2)) << 16);
}
static double lp_rd_f64(uint32_t off) {
    uint64_t u = uint64_t(lp_rd_u32(off)) | (uint64_t(lp_rd_u32(off + 4)) << 32);
    double d; std::memcpy(&d, &u, sizeof(d)); return d;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    g_flash.assign(FLASH_SIZE, 0xFF);
    // Load build/ctrl_fw_g1.bin into PNFW @ 0x0C0000
    std::ifstream ifs("build/ctrl_fw_g1.bin", std::ios::binary);
    if (!ifs) { std::fprintf(stderr, "FAIL: cannot open build/ctrl_fw_g1.bin\n"); return 1; }
    std::vector<uint8_t> fw((std::istreambuf_iterator<char>(ifs)), {});
    wr_le32(g_flash.data() + 0x0C0000u, 0x504E4657u); // "PNFW"
    wr_le32(g_flash.data() + 0x0C0004u, uint32_t(fw.size()));
    wr_le32(g_flash.data() + 0x0C0008u, fnv1a_32(fw.data(), fw.size()));
    wr_le32(g_flash.data() + 0x0C000Cu, 0u);
    std::memcpy(g_flash.data() + 0x0C0010u, fw.data(), fw.size());

    // PNRM @ 0x0E0000 with G1 self-test BIOS ROM
    auto test_rom = build_g1_test_rom();
    uint32_t pack_base = 0x0E0000u;
    std::memset(g_flash.data() + pack_base, 0, 16 + 4 * 24);
    wr_le32(g_flash.data() + pack_base, 0x504E524Du);
    g_flash[pack_base + 4] = 1;
    g_flash[pack_base + 5] = 0;
    std::strncpy(reinterpret_cast<char*>(g_flash.data() + pack_base + 16), "g1test", 7);
    wr_le32(g_flash.data() + pack_base + 16 + 8, 0x1000u);
    wr_le32(g_flash.data() + pack_base + 16 + 12, 65536u);
    std::memcpy(g_flash.data() + pack_base + 0x1000u, test_rom.data(), 65536u);

    g_lpddr.assign(8u * 1024u * 1024u, 0u); // 32 MB LPDDR

    auto* dut = new Vpanonimbus_g1_sim_top;
    dut->clk_25 = 0; dut->pix_clk = 0; dut->audio_mclk = 0; dut->rst_n = 0;
    dut->button = 0; dut->uart_rxd = 1; dut->spi_miso = 1;
    dut->sim_aud_scl_i = 1; dut->sim_aud_sda_i = 1;
    dut->usb_irq = 1; dut->sim_usb_d_i = 0;
    dut->uhub_hs_ind = 0; dut->sim_uhub_scl_i = 1; dut->sim_uhub_sda_i = 1;
    dut->eth_rxd = 0; dut->eth_rxdv = 0; dut->eth_rxc = 0; dut->eth_txc = 0;
    dut->mem_init_done = 1; dut->mem_rdata = 0; dut->mem_rvalid = 0; dut->mem_ready = 1;

    for (int i = 0; i < 16; ++i) {
        dut->clk_25 = 0; dut->eval();
        dut->clk_25 = 1; dut->eval();
    }
    dut->rst_n = 1;

    SpiFlashSim spi;
    IdtCap idt;
    I2cCap i2c;
    Isp1760Sim isp;
    MiiTxFeed mii_tx;
    MiiRxCapture mii_rx;

    std::deque<uint32_t> rd_q;
    int rd_delay = 0;
    int prev_usb_rd = 1, prev_usb_wr = 1;
    int net_stage = 0;
    bool nimbus_done = false;
    bool arp_ok = false, icmp_ok = false, http_ok = false, http_sent = false;
    bool saw_idt_108 = false, saw_pix_sel = false;

    const uint64_t MAX_CYC = 22000000ULL;
    for (uint64_t cyc = 0; cyc < MAX_CYC; ++cyc) {
        // Drive LPDDR read stream (BL=4 CWF wrapping order matching lpddr_ctrl.v)
        if (rd_delay > 0) {
            dut->mem_rvalid = 0;
            --rd_delay;
        } else if (!rd_q.empty()) {
            dut->mem_rvalid = 1;
            dut->mem_rdata = rd_q.front();
            rd_q.pop_front();
        } else {
            dut->mem_rvalid = 0;
        }
        dut->mem_ready = (rd_delay == 0 && rd_q.empty()) ? 1 : 0;

        // Drive MII RX nibbles on eth_rxc (toggle every clk_25)
        if (!mii_tx.nibs.empty()) {
            uint8_t n = mii_tx.nibs.front(); mii_tx.nibs.pop_front();
            dut->eth_rxdv = (n >> 4) & 1; dut->eth_rxd = n & 0x0F;
        } else {
            dut->eth_rxdv = 0; dut->eth_rxd = 0;
        }

        dut->clk_25 = 0; dut->eth_rxc = 0; dut->eth_txc = 0;
        dut->eval();
        dut->clk_25 = 1; dut->eth_rxc = 1; dut->eth_txc = 1;
        dut->eval();

        // Sample SPI, IDT ICS307M, WM8750 I2C, ISP1760, MII TX
        dut->spi_miso = spi.step(dut->spi_cs_n, dut->spi_clk, dut->spi_mosi);
        idt.step(dut->idt_sclk, dut->idt_data, dut->idt_strobe);
        if (idt.strobes > 0 && idt.last_word == 0x31170Au) saw_idt_108 = true;
        if (dut->pix_clk_sel_ext) saw_pix_sel = true;
        dut->sim_aud_sda_i = i2c.step(dut->sim_aud_scl_oe_n ? 1 : 0, dut->sim_aud_sda_oe_n ? 1 : 0);

        if (!dut->usb_cs_n) {
            if (!dut->usb_rd_n && prev_usb_rd) dut->sim_usb_d_i = isp.read16(dut->usb_a);
            if (!dut->usb_wr_n && prev_usb_wr && dut->sim_usb_d_oe) isp.write16(dut->usb_a, dut->sim_usb_d_o);
        }
        prev_usb_rd = dut->usb_rd_n; prev_usb_wr = dut->usb_wr_n;

        mii_rx.sample(dut->eth_txen, dut->eth_txd);

        // Process LPDDR request
        if (dut->mem_req && dut->mem_ready) {
            uint32_t a = dut->mem_addr;
            if (dut->mem_we) {
                if (a < g_lpddr.size()) {
                    uint32_t c = g_lpddr[a];
                    uint32_t v = dut->mem_wdata;
                    uint8_t s = dut->mem_wstrb;
                    for (int b = 0; b < 4; ++b)
                        if (s & (1 << b)) c = (c & ~(0xFFu << (b * 8))) | (v & (0xFFu << (b * 8)));
                    g_lpddr[a] = c;
                }
            } else {
                rd_delay = 1;
                if (dut->mem_burst) {
                    uint32_t base = a & ~3u;
                    uint32_t off  = a & 3u;
                    for (int b = 0; b < 4; ++b) {
                        uint32_t wa = base | ((off + b) & 3u);
                        rd_q.push_back((wa < g_lpddr.size()) ? g_lpddr[wa] : 0u);
                    }
                } else {
                    rd_q.push_back((a < g_lpddr.size()) ? g_lpddr[a] : 0u);
                }
            }
        }

        if (!nimbus_done && (cyc & 0x3FFF) == 0 && lp_rd_u16(0x0500) == 0xCAFE) {
            nimbus_done = true;
            std::printf("INFO: G1 Nimbus self-test ROM completed at cycle %llu\n", (unsigned long long)cyc);
        }
        if (nimbus_done && mii_tx.nibs.empty()) {
            if (net_stage == 0) {
                mii_tx.push_frame(build_arp_req());
                net_stage = 1;
            } else if (net_stage == 1 && arp_ok) {
                mii_tx.push_frame(build_icmp_echo());
                net_stage = 2;
            } else if (net_stage == 2 && icmp_ok) {
                mii_tx.push_frame(build_tcp_pkt(50000, 80, 1000, 0, 0x02, "")); // SYN
                net_stage = 3;
            }
        }

        while (!mii_rx.frames.empty()) {
            auto f = mii_rx.frames.front(); mii_rx.frames.pop_front();
            uint16_t et = rd_be16(f.data() + 12);
            if (et == 0x0806 && rd_be16(f.data() + 20) == 2 && std::memcmp(f.data() + 22, DUT_MAC, 6) == 0) {
                arp_ok = true;
            } else if (et == 0x0800 && f[23] == 1 && f[34] == 0) {
                icmp_ok = true;
            } else if (et == 0x0800 && f[23] == 6) {
                const uint8_t* tcp = f.data() + 34;
                uint32_t dseq = rd_be32(tcp + 4), dack = rd_be32(tcp + 8);
                uint8_t flags = tcp[13];
                if ((flags & 0x12) == 0x12 && !http_sent) {
                    http_sent = true;
                    mii_tx.push_frame(build_tcp_pkt(50000, 80, dack, dseq + 1, 0x18, "GET /status HTTP/1.0\r\n\r\n"));
                } else if (f.size() > 54) {
                    std::string body(reinterpret_cast<const char*>(f.data() + 54), f.size() - 54);
                    if (body.find("PanoNimbus-G1") != std::string::npos && body.find("\"ramdisk_mb\":24") != std::string::npos)
                        http_ok = true;
                }
            }
        }

        if (nimbus_done && arp_ok && icmp_ok && http_ok)
            break;

        if (cyc > 0 && (cyc % 5000000ULL) == 0) {
            std::printf("INFO: cyc=%llu CS:IP=%04X:%04X nmb=%d idt=%d isp_rd=%u mbr0=%04X mbr1=%04X\n",
                        (unsigned long long)cyc, dut->dbg_nimbus_cs, dut->dbg_nimbus_ip,
                        int(nimbus_done), int(saw_idt_108), isp.id_reads,
                        lp_rd_u16(0x00800000u + 510u), lp_rd_u16(0x01400000u + 510u));
        }
    }

    int errs = 0;
    auto chk = [&](bool c, const char* msg) {
        if (!c) { std::fprintf(stderr, "FAIL: %s\n", msg); ++errs; }
    };

    chk(saw_idt_108, "IDT ICS307M programmed with 0x31170A (108.000 MHz)");
    chk(saw_pix_sel, "pix_clk_sel_ext asserted after IDT lock");
    chk(i2c.saw_wm_r8_usb, "WM8750BL R8 programmed to 0x001 (12 MHz USB mode)");
    chk(isp.id_reads >= 2, "ISP1760BE Chip ID register 0x0304 read via 16-bit parallel bridge");
    chk(dut->usb_rst_n && dut->uhub_rst_n && dut->eth_rst_n, "G1 GPIO reset lines released (bits 4/5/6)");
    chk(lp_rd_u32(0x00180000u + 0xFFF0u) != 0u, "Nimbus BIOS ROM loaded into LPDDR 0x8018_0000");
    chk(nimbus_done, "G1 Nimbus self-test ROM reached 0xCAFE (via LPDDR BIOS + 4 KB L1)");

    // Utility Board
    chk(lp_rd_u16(0x0540) == 0x0000 && lp_rd_u16(0x0542) == 0x0800, "PN 20162 bit-11 toggle");
    chk(lp_rd_u16(0x0550) == 2 && lp_rd_u16(0x0546) == 0x5AA5, "PN 20162 0-slip NMI trap AX=0x5AA5");
    chk((lp_rd_u16(0x0548) & 0x07FF) == 0x03D4 && (lp_rd_u16(0x054C) & 0x07FF) == 0x03D5, "PN 20162 word-OUT split");

    // 8087 FPU
    chk(lp_rd_u16(0x0502) == 0x03FF, "8087 SETPC3 cw=0x03FF (L1 coherent)");
    chk(lp_rd_u32(0x0504) == 12u, "8087 sqrt(144)=12");
    chk(std::fabs(lp_rd_f64(0x0508) - 4.141592653589793) < 1e-12, "8087 pi+1");
    chk(lp_rd_u32(0x0510) == 0x00123457u, "8087 BCD 123457");
    chk(std::fabs(lp_rd_f64(0x0520)) < 1e-12 && std::fabs(lp_rd_f64(0x0528) - 1.0) < 1e-12, "8087 FPTAN(0)");
    chk(std::fabs(lp_rd_f64(0x0530) - 0.7853981633974483) < 1e-12, "8087 FPATAN(1,1)");

    // 24 MB SASI RAMDisk (2x12 MB)
    uint32_t l0_last = (uint32_t(lp_rd_u8(0x0554))<<24)|(uint32_t(lp_rd_u8(0x0555))<<16)|(uint32_t(lp_rd_u8(0x0556))<<8)|lp_rd_u8(0x0557);
    uint32_t l1_last = (uint32_t(lp_rd_u8(0x055A))<<24)|(uint32_t(lp_rd_u8(0x055B))<<16)|(uint32_t(lp_rd_u8(0x055C))<<8)|lp_rd_u8(0x055D);
    chk(lp_rd_u8(0x0552) == 0 && l0_last == 24575u, "SASI LUN0 cap == 24576 (12 MB)");
    chk(lp_rd_u8(0x0558) == 0 && l1_last == 24575u, "SASI LUN1 cap == 24576 (12 MB)");
    chk(lp_rd_u8(0x055E) == 0x02, "SASI LUN2 CHECK CONDITION 0x02");
    chk(lp_rd_u8(0x0560) == 0 && lp_rd_u32(0x0564) == 0x11223344u, "SASI LUN0 W+R LBA 24000");
    chk(lp_rd_u8(0x0568) == 0 && lp_rd_u32(0x056C) == 0x55667788u, "SASI LUN1 W+R LBA 24000");
    chk(lp_rd_u16(0x00800000u + 510u) == 0xAA55u, "RAMDisk LUN0 MBR 0xAA55");
    chk(lp_rd_u16(0x01400000u + 510u) == 0xAA55u, "RAMDisk LUN1 MBR 0xAA55");

    // Ethernet MII
    chk(arp_ok && icmp_ok && http_ok && mii_rx.bad_crc == 0, "100M MII Ethernet ARP/ICMP/HTTP GET /status");

    std::printf("G1-SOC: idt=0x%06X(%d) wm_r8=%d isp_rd=%u arp=%d icmp=%d http=%d bad_crc=%u l0=%u l1=%u\n",
                idt.last_word, int(saw_idt_108), int(i2c.saw_wm_r8_usb), isp.id_reads,
                int(arp_ok), int(icmp_ok), int(http_ok), mii_rx.bad_crc, l0_last, l1_last);

    delete dut;
    if (errs == 0) {
        std::printf("PASS: tb_panonimbus_g1_soc (Option A boot_g1 -> LPDDR XIP -> IDT 108M -> ISP1760 -> 8087 -> PN20162 -> 24MB SASI -> MII)\n");
        return 0;
    }
    std::fprintf(stderr, "FAIL: tb_panonimbus_g1_soc (%d errors)\n", errs);
    return 1;
}
