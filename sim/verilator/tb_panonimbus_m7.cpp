// SPDX-License-Identifier: GPL-3.0-or-later
// PanoNimbus M7 Full-SoC Verilator Testbench
// Boots a tiny 100% first-party 80186 test ROM on panonimbus_m4_sim_top
// (Hazard3 @ 50 MHz with 128 KB/64 KB TCM + RM Nimbus PC-186 @ 25 MHz + 128 MB DDR2)
// and verifies END-TO-END:
//   1. Hazard3 boots from TCM, initializes DDR2, 64 MB SASI RAMDisk (2x32 MB), 8087, & PN 20162
//   2. 64 MB SASI RAMDisk: INQUIRY, READ CAPACITY(10), WRITE(10)+READ(10) on LUN 0 (LBA 65000)
//      and LUN 1 (LBA 65000), plus CHECK CONDITION on LUN 2
//   3. Intel 8087 FPU + nimbus_mmu_mem L1 cache coherence:
//      - SETPC3 8087 probe (FNINIT; MOV [mem], 0; FWAIT; FNSTCW [mem]; OR AX, [mem] -> 0x03FF)
//      - FLDPI + FLD1 -> FSTP m64fp
//      - FILD 144 -> FSQRT -> FISTP m32i (== 12)
//      - BCD round-trip: FBLD 123456 -> FILD 1 -> FADD -> FBSTP (== 123457)
//      - Transcendentals: FLD 0.0 -> FPTAN (1.0, 0.0), FLD 1.0 -> FLD 1.0 -> FPATAN (pi/4)
//   4. IBM Mode Utility Board (PN 20162):
//      - CLOCK.SYS bit-11 toggle probe + PCF8573 I2C status read (0x00)
//      - SETPC3 0-slip NMI trap on IN AL, 0x60 (returns emulated 0xA5 in AL, preserves AH)
//      - Trapped 16-bit word OUT 0x3D4, 0x050E (captures both Slot 0=0x3D4 & Slot 1=0x3D5!)

#include "Vpanonimbus_m4_sim_top.h"
#include "verilated.h"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

static constexpr uint32_t FLASH_SIZE = 16u * 1024u * 1024u;
static std::vector<uint8_t>  g_flash;
static std::vector<uint32_t> g_ddr2;

static void wr_le16(uint8_t* p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
static void wr_le32(uint8_t* p, uint32_t v) { p[0]=v; p[1]=v>>8; p[2]=v>>16; p[3]=v>>24; }
static uint16_t rd_le16(const uint8_t* p) { return uint16_t(p[0]) | (uint16_t(p[1]) << 8); }
static uint32_t rd_le32(const uint8_t* p) { return uint32_t(p[0]) | (uint32_t(p[1])<<8) | (uint32_t(p[2])<<16) | (uint32_t(p[3])<<24); }

// Tiny x86-16 code emitter (100% first-party test ROM)
struct Asm16 {
    std::vector<uint8_t>& buf;
    size_t pos;
    void b(uint8_t x) { buf[pos++] = x; }
    void w(uint16_t x) { b(x & 0xFF); b(x >> 8); }
    void d(uint32_t x) { w(x & 0xFFFF); w(x >> 16); }
    void bytes(std::initializer_list<uint8_t> il) { for (uint8_t x : il) b(x); }
    void mov_ax_imm(uint16_t v) { b(0xB8); w(v); }
    void mov_bx_imm(uint16_t v) { b(0xBB); w(v); }
    void mov_cx_imm(uint16_t v) { b(0xB9); w(v); }
    void mov_dx_imm(uint16_t v) { b(0xBA); w(v); }
    void mov_si_imm(uint16_t v) { b(0xBE); w(v); }
    void mov_di_imm(uint16_t v) { b(0xBF); w(v); }
    void out_dx_al() { b(0xEE); }
    void out_dx_ax() { b(0xEF); }
    void in_al_dx()  { b(0xEC); }
    void in_ax_dx()  { b(0xED); }
    void out_imm_ax(uint8_t p) { b(0xE7); b(p); }
    void in_ax_imm(uint8_t p)  { b(0xE5); b(p); }
    void in_al_imm(uint8_t p)  { b(0xE4); b(p); }
    void mov_mem16_ax(uint16_t off) { b(0xA3); w(off); }
    void mov_ax_mem16(uint16_t off) { b(0xA1); w(off); }
    void mov_mem16_imm(uint16_t off, uint16_t v) { bytes({0xC7, 0x06}); w(off); w(v); }
    // Wait until SASI $0410 has REQ (0x80) set
    void sasi_wait_req() {
        mov_dx_imm(0x0410);
        size_t lp = pos;
        in_al_dx();
        bytes({0xA8, 0x80}); // test al, 0x80
        b(0x74); b(uint8_t(lp - (pos + 1))); // jz lp
    }
    // Send 10-byte CDB (or 6-byte if len==6)
    void sasi_cmd(const std::vector<uint8_t>& cdb) {
        // Select target ID 0 before asserting SEL.
        mov_dx_imm(0x0418);
        bytes({0xB0, 0x01});
        out_dx_al();
        mov_dx_imm(0x0410);
        bytes({0xB0, 0x02}); // SEL
        out_dx_al();
        mov_dx_imm(0x0418);
        for (uint8_t x : cdb) {
            // wait REQ
            bytes({0x50}); // push ax
            mov_dx_imm(0x0410);
            size_t lp = pos;
            in_al_dx();
            bytes({0xA8, 0x80});
            b(0x74); b(uint8_t(lp - (pos + 1)));
            bytes({0x58}); // pop ax
            mov_dx_imm(0x0418);
            bytes({0xB0, x});
            out_dx_al();
        }
    }
    // Read status + message bytes, store status to [dst_off]
    void sasi_finish_status(uint16_t dst_off) {
        sasi_wait_req();
        mov_dx_imm(0x0418);
        in_al_dx();
        b(0xA2); w(dst_off); // mov [dst_off], al (status)
        sasi_wait_req();
        mov_dx_imm(0x0418);
        in_al_dx(); // message byte
    }
};

// Build 64 KB RM Nimbus test ROM mapped at 0xF0000..0xFFFFF (reset vector F000:FFF0)
static std::vector<uint8_t> build_m7_test_rom() {
    std::vector<uint8_t> rom(65536, 0x90);

    // Results area in DS=0x0000 at 0x0500..0x06FF:
    //   0x0500: test_done magic (0xCAFE)
    //   0x0502: 8087 CW from SETPC3 probe (expect 0x03FF)
    //   0x0504: 8087 int32 sqrt(144) (expect 12)
    //   0x0508: 8087 m64fp (pi + 1.0)
    //   0x0510: 8087 BCD result (expect 0x00000000000000123457)
    //   0x0520: 8087 FPTAN(0) y (expect 0.0) & x (expect 1.0) at 0x0528
    //   0x0530: 8087 FPATAN(1,1) (expect pi/4)
    //   0x0540: Util bit11 clear/set probe (expect 0x0000, 0x0800)
    //   0x0544: NMI trap1 slot0 ($30) from IN AL, 0x60 (expect addr=0x060, is_wr=0, bhe_n=1)
    //   0x0546: NMI trap1 returned AX (expect 0x5AA5 -> AH preserved 0x5A, AL=0xA5)
    //   0x0548: NMI trap2 slot0 ($30) from OUT 0x3D4, 0x050E (expect addr=0x3D4, has_second=1)
    //   0x054A: NMI trap2 slot0 data ($34) (expect 0x050E)
    //   0x054C: NMI trap2 slot1 ($38) (expect addr=0x3D5)
    //   0x054E: NMI trap2 slot1 data ($3C) (expect 0x050E)
    //   0x0550: NMI count (expect 2)
    //   0x0552: SASI LUN0 READ CAP status, LUN0 cap (4B @ 0x0554)
    //   0x0558: SASI LUN1 READ CAP status, LUN1 cap (4B @ 0x055A)
    //   0x055E: SASI LUN2 TEST UNIT READY status (expect 0x02)
    //   0x0560: SASI LUN0 W+R status byte (0), LUN0 readback first 4B @ 0x0564 (expect 0x11223344)
    //   0x0568: SASI LUN1 W+R status byte (0), LUN1 readback first 4B @ 0x056C (expect 0x55667788)
    //
    // Constants in ROM at F000:1000:
    //   0x1000: int32 144
    //   0x1004: BCD 123456 (10 bytes)
    //   0x1010: int16 1
    //   0x1014: m64fp 0.0
    //   0x101C: m64fp 1.0
    //   0x1024: m64fp 0.5
    std::memset(&rom[0x1000], 0, 0x40);
    wr_le32(&rom[0x1000], 144u);
    rom[0x1004] = 0x56; rom[0x1005] = 0x34; rom[0x1006] = 0x12; // BCD 123456
    wr_le16(&rom[0x1010], 1u);
    wr_le32(&rom[0x1014], 0u); wr_le32(&rom[0x1018], 0u); // 0.0
    wr_le32(&rom[0x101C], 0u); wr_le32(&rom[0x1020], 0x3FF00000u); // 1.0
    // Also place a clean 512-byte pattern? We'll just loop in 80186 code!

    // NMI Handler at F000:0800
    Asm16 nmi{rom, 0x0800};
    nmi.bytes({0x53, 0x52, 0x1E}); // push bx, dx, ds
    nmi.bytes({0x33, 0xDB, 0x8E, 0xDB}); // xor bx, bx; mov ds, bx
    // Read $0030 -> ax
    nmi.in_ax_imm(0x30);
    // Increment NMI count [0x0550]
    nmi.bytes({0xFF, 0x06}); nmi.w(0x0550);
    nmi.bytes({0x83, 0x3E}); nmi.w(0x0550); nmi.b(1);
    nmi.bytes({0x75, 0x0C}); // jne .second
    // First NMI (IN AL, 0x60)
    nmi.mov_mem16_ax(0x0544);
    nmi.bytes({0xB0, 0xA5}); // mov al, 0xA5 (return emulated byte, preserve AH!)
    // Save ax on stack? Actually just leave AL=0xA5 in AX!
    nmi.bytes({0xEB, 0x1A}); // jmp .done
    // .second: (OUT 0x3D4, 0x050E)
    nmi.mov_mem16_ax(0x0548);
    nmi.in_ax_imm(0x34); nmi.mov_mem16_ax(0x054A);
    nmi.in_ax_imm(0x38); nmi.mov_mem16_ax(0x054C);
    nmi.in_ax_imm(0x3C); nmi.mov_mem16_ax(0x054E);
    // .done: clear trap & restore
    nmi.bytes({0x50}); // push ax (preserve AL=0xA5 on first trap)
    nmi.mov_ax_imm(0x2000); nmi.out_imm_ax(0x30);
    nmi.bytes({0x58}); // pop ax
    nmi.bytes({0x1F, 0x5A, 0x5B, 0xCF}); // pop ds, dx, bx; iret

    // Wait! For trap 1 we want AH preserved (0x5A) and AL=0xA5 -> let's push ax before in_ax_imm(0x30)!
    nmi.pos = 0x0800;
    nmi.bytes({0x53, 0x52, 0x1E}); // push bx, dx, ds
    nmi.bytes({0x50});             // push ax (saves original AX = 0x5Axx!)
    nmi.bytes({0x33, 0xDB, 0x8E, 0xDB}); // ds = 0
    nmi.in_ax_imm(0x30);
    nmi.bytes({0xFF, 0x06}); nmi.w(0x0550);
    nmi.bytes({0x83, 0x3E}); nmi.w(0x0550); nmi.b(1);
    size_t jne_p = nmi.pos; nmi.bytes({0x75, 0x00});
    // First trap: store slot0, patch saved AL on stack to 0xA5
    nmi.mov_mem16_ax(0x0544);
    nmi.bytes({0x89, 0xE3}); // mov bx, sp
    nmi.bytes({0x36, 0xC6, 0x07, 0xA5}); // mov byte ptr ss:[bx], 0xA5
    size_t jmp_p = nmi.pos; nmi.bytes({0xEB, 0x00});
    // Second trap:
    rom[jne_p + 1] = uint8_t(nmi.pos - (jne_p + 2));
    nmi.mov_mem16_ax(0x0548);
    nmi.in_ax_imm(0x34); nmi.mov_mem16_ax(0x054A);
    nmi.in_ax_imm(0x38); nmi.mov_mem16_ax(0x054C);
    nmi.in_ax_imm(0x3C); nmi.mov_mem16_ax(0x054E);
    // Done:
    rom[jmp_p + 1] = uint8_t(nmi.pos - (jmp_p + 2));
    nmi.mov_ax_imm(0x2000); nmi.out_imm_ax(0x30);
    nmi.bytes({0x58, 0x1F, 0x5A, 0x5B, 0xCF}); // pop ax, ds, dx, bx; iret

    // Main entry at F000:0000
    Asm16 m{rom, 0x0000};
    m.b(0xFA); // cli
    // Setup SS=0, SP=0x7000, DS=0, ES=0xF000
    m.bytes({0x33, 0xC0, 0x8E, 0xD0, 0xBC, 0x00, 0x70}); // xor ax,ax; mov ss,ax; mov sp,7000
    m.bytes({0x8E, 0xD8}); // mov ds, ax
    m.bytes({0xB8, 0x00, 0xF0, 0x8E, 0xC0}); // mov es, 0xF000
    // Enable PCB UMCS (map full 64 KB ROM at F0000..FFFFF) and RELREG (ET=0)
    m.mov_dx_imm(0xFFA0); m.mov_ax_imm(0xF038); m.out_dx_ax();
    m.mov_dx_imm(0xFFFE); m.mov_ax_imm(0x20FF); m.out_dx_ax(); // ET=0 at 0xFFFE
    // Enable RAM banking default (0x07 at $0080)
    m.bytes({0xB0, 0x07, 0xE6, 0x80});
    // Zero results 0x0500..0x05FF (preserve ES=0xF000!)
    m.bytes({0x33, 0xC0});
    m.mov_mem16_imm(0x0500, 0); m.mov_mem16_imm(0x0550, 0);

    // --- TEST A: IBM Mode Utility Board (PN 20162) ---
    // Install INT 2 vector -> F000:0800
    m.mov_mem16_imm(0x0008, 0x0800);
    m.mov_mem16_imm(0x000A, 0xF000);
    // Bit 11 toggle probe
    m.mov_ax_imm(0x2000); m.out_imm_ax(0x30);
    m.in_ax_imm(0x30); m.bytes({0x25, 0x00, 0x08}); m.mov_mem16_ax(0x0540);
    m.mov_ax_imm(0x2800); m.out_imm_ax(0x30);
    m.in_ax_imm(0x30); m.bytes({0x25, 0x00, 0x08}); m.mov_mem16_ax(0x0542);
    // Trap 1: IN AL, 0x60 with AH = 0x5A (0-slip NMI must fire before mov [0x0546], ax!)
    m.mov_ax_imm(0x5A00);
    m.in_al_imm(0x60);
    m.mov_mem16_ax(0x0546);
    // Trap 2: 16-bit word OUT 0x3D4, 0x050E
    m.mov_ax_imm(0x2800); m.out_imm_ax(0x30);
    m.mov_dx_imm(0x03D4); m.mov_ax_imm(0x050E); m.out_dx_ax();

    // --- TEST B: Intel 8087 FPU + L1 Cache Coherence ---
    // 1. Exact SETPC3 probe: FNINIT; MOV [0x0502], 0; FWAIT; FNSTCW [0x0502]; OR AX, [0x0502]
    m.bytes({0xDB, 0xE3});                   // fninit
    m.mov_mem16_imm(0x0502, 0x0000);         // primes L1 cache line with 0x0000!
    m.mov_ax_mem16(0x0502);                  // force read into L1 cache!
    m.b(0x9B);                               // fwait
    m.bytes({0xD9, 0x3E}); m.w(0x0502);      // fnstcw [0x0502] (writes DDR2 + invalidates L1!)
    m.bytes({0x0B, 0x06}); m.w(0x0502);      // or ax, [0x0502] (must read 0x03FF, NOT stale 0!)
    m.mov_mem16_ax(0x0502);

    // 2. FLDPI; FLD1; FADD; FSTP qword [0x0508]
    m.bytes({0xD9, 0xEB});                   // fldpi
    m.bytes({0xD9, 0xE8});                   // fld1
    m.bytes({0xDE, 0xC1});                   // faddp st(1), st(0)
    m.bytes({0xDD, 0x1E}); m.w(0x0508);      // fstp qword [0x0508]

    // 3. FILD dword es:[0x1000] (144); FSQRT; FISTP dword [0x0504]
    m.bytes({0x26, 0xDB, 0x06}); m.w(0x1000);// fild dword es:[0x1000]
    m.bytes({0xD9, 0xFA});                   // fsqrt
    m.bytes({0xDB, 0x1E}); m.w(0x0504);      // fistp dword [0x0504]

    // 4. BCD round-trip: FBLD tbyte es:[0x1004] (123456); FIADD word es:[0x1010] (1); FBSTP tbyte [0x0510]
    m.bytes({0x26, 0xDF, 0x26}); m.w(0x1004);// fbld es:[0x1004]
    m.bytes({0x26, 0xDE, 0x06}); m.w(0x1010);// fiadd word es:[0x1010]
    m.bytes({0xDF, 0x36}); m.w(0x0510);      // fbstp [0x0510]

    // 5. FPTAN(0.0): FLDZ; FPTAN; FSTP qword [0x0528] (1.0); FSTP qword [0x0520] (0.0)
    m.bytes({0xD9, 0xEE});                   // fldz
    m.bytes({0xD9, 0xF2});                   // fptan -> st(1)=0.0, st(0)=1.0
    m.bytes({0xDD, 0x1E}); m.w(0x0528);      // fstp qword [0x0528] = 1.0
    m.bytes({0xDD, 0x1E}); m.w(0x0520);      // fstp qword [0x0520] = 0.0

    // 6. FPATAN(1.0, 1.0): FLD1; FLD1; FPATAN; FSTP qword [0x0530] (pi/4)
    m.bytes({0xD9, 0xE8, 0xD9, 0xE8});       // fld1; fld1
    m.bytes({0xD9, 0xF3});                   // fpatan
    m.bytes({0xDD, 0x1E}); m.w(0x0530);      // fstp qword [0x0530]

    // --- TEST C: 64 MB SASI RAMDisk (2x32 MB LUN 0 & LUN 1 + invalid LUN 2) ---
    // LUN 0 READ CAPACITY(10)
    m.sasi_cmd({0x25, 0x00, 0,0,0,0, 0,0,0,0});
    m.sasi_wait_req();
    m.mov_dx_imm(0x0418);
    for (int i = 0; i < 4; ++i) { m.in_al_dx(); m.b(0xA2); m.w(0x0554 + i); }
    for (int i = 0; i < 4; ++i) m.in_al_dx();
    m.sasi_finish_status(0x0552);

    // LUN 1 READ CAPACITY(10) (cdb[1] = 0x20)
    m.sasi_cmd({0x25, 0x20, 0,0,0,0, 0,0,0,0});
    m.sasi_wait_req();
    m.mov_dx_imm(0x0418);
    for (int i = 0; i < 4; ++i) { m.in_al_dx(); m.b(0xA2); m.w(0x055A + i); }
    for (int i = 0; i < 4; ++i) m.in_al_dx();
    m.sasi_finish_status(0x0558);

    // LUN 2 TEST UNIT READY (cdb[1] = 0x40 -> expect CHECK CONDITION 0x02)
    m.sasi_cmd({0x00, 0x40, 0,0,0,0});
    m.sasi_finish_status(0x055E);

    // LUN 0 WRITE(10) LBA 65000 (0x0000FDE8), count=1
    m.sasi_cmd({0x2A, 0x00, 0x00,0x00,0xFD,0xE8, 0x00, 0x00,0x01, 0x00});
    m.sasi_wait_req();
    m.mov_dx_imm(0x0418);
    m.mov_cx_imm(512);
    m.bytes({0xB0, 0x44}); m.out_dx_al(); m.bytes({0xB0, 0x33}); m.out_dx_al();
    m.bytes({0xB0, 0x22}); m.out_dx_al(); m.bytes({0xB0, 0x11}); m.out_dx_al();
    m.mov_cx_imm(508);
    size_t l0w = m.pos;
    m.bytes({0xB0, 0xA0}); m.out_dx_al();
    m.bytes({0xE2}); m.b(uint8_t(l0w - (m.pos + 1)));
    m.sasi_finish_status(0x0560);

    // LUN 0 READ(10) LBA 65000, count=1
    m.sasi_cmd({0x28, 0x00, 0x00,0x00,0xFD,0xE8, 0x00, 0x00,0x01, 0x00});
    m.sasi_wait_req();
    m.mov_dx_imm(0x0418);
    for (int i = 0; i < 4; ++i) { m.in_al_dx(); m.b(0xA2); m.w(0x0564 + i); }
    m.mov_cx_imm(508);
    size_t l0r = m.pos;
    m.in_al_dx();
    m.bytes({0xE2}); m.b(uint8_t(l0r - (m.pos + 1)));
    m.sasi_finish_status(0x0560);

    // LUN 1 WRITE(10) LBA 65000 (near 64 MB boundary!), count=1
    m.sasi_cmd({0x2A, 0x20, 0x00,0x00,0xFD,0xE8, 0x00, 0x00,0x01, 0x00});
    m.sasi_wait_req();
    m.mov_dx_imm(0x0418);
    m.bytes({0xB0, 0x88}); m.out_dx_al(); m.bytes({0xB0, 0x77}); m.out_dx_al();
    m.bytes({0xB0, 0x66}); m.out_dx_al(); m.bytes({0xB0, 0x55}); m.out_dx_al();
    m.mov_cx_imm(508);
    size_t l1w = m.pos;
    m.bytes({0xB0, 0x5B}); m.out_dx_al();
    m.bytes({0xE2}); m.b(uint8_t(l1w - (m.pos + 1)));
    m.sasi_finish_status(0x0568);

    // LUN 1 READ(10) LBA 65000, count=1
    m.sasi_cmd({0x28, 0x20, 0x00,0x00,0xFD,0xE8, 0x00, 0x00,0x01, 0x00});
    m.sasi_wait_req();
    m.mov_dx_imm(0x0418);
    for (int i = 0; i < 4; ++i) { m.in_al_dx(); m.b(0xA2); m.w(0x056C + i); }
    m.mov_cx_imm(508);
    size_t l1r = m.pos;
    m.in_al_dx();
    m.bytes({0xE2}); m.b(uint8_t(l1r - (m.pos + 1)));
    m.sasi_finish_status(0x0568);

    // Mark DONE!
    m.mov_mem16_imm(0x0500, 0xCAFE);
    m.b(0xF4); // hlt

    // UMCS reset stub at F000:FFE0 (within default top-1KB reset window 0xFFC00..0xFFFFF)
    Asm16 rst{rom, 0xFFE0};
    rst.mov_dx_imm(0xFFA0);
    rst.mov_ax_imm(0xF038);
    rst.out_dx_ax();
    rst.bytes({0xEA, 0x00, 0x00, 0x00, 0xF0}); // jmp far F000:0000

    // Reset vector at F000:FFF0 -> jmp far F000:FFE0
    rom[0xFFF0] = 0xEA; rom[0xFFF1] = 0xE0; rom[0xFFF2] = 0xFF;
    rom[0xFFF3] = 0x00; rom[0xFFF4] = 0xF0;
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

static uint8_t ddr_rd_u8(uint32_t off) {
    uint32_t w = g_ddr2[off >> 2];
    return uint8_t((w >> ((off & 3) * 8)) & 0xFF);
}
static uint16_t ddr_rd_u16(uint32_t off) {
    return uint16_t(ddr_rd_u8(off)) | (uint16_t(ddr_rd_u8(off + 1)) << 8);
}
static uint32_t ddr_rd_u32(uint32_t off) {
    return uint32_t(ddr_rd_u16(off)) | (uint32_t(ddr_rd_u16(off + 2)) << 16);
}
static double ddr_rd_f64(uint32_t off) {
    uint64_t u = uint64_t(ddr_rd_u32(off)) | (uint64_t(ddr_rd_u32(off + 4)) << 32);
    double d; std::memcpy(&d, &u, sizeof(d)); return d;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    g_flash.assign(FLASH_SIZE, 0xFF);
    const uint8_t test_mac[6] = {0x02, 0x50, 0x4E, 0x12, 0x34, 0x56};
    std::memcpy(g_flash.data() + 0x8C0000u, test_mac, 6);

    auto test_rom = build_m7_test_rom();
    uint32_t pack_base = 0x900000u;
    std::memset(g_flash.data() + pack_base, 0, 16 + 4 * 24);
    wr_le32(g_flash.data() + pack_base, 0x504E524Du);
    g_flash[pack_base + 4] = 1;
    g_flash[pack_base + 5] = 0;
    std::strncpy(reinterpret_cast<char*>(g_flash.data() + pack_base + 16), "m7test", 7);
    wr_le32(g_flash.data() + pack_base + 16 + 8, 0x1000u);
    wr_le32(g_flash.data() + pack_base + 16 + 12, 65536u);
    std::memcpy(g_flash.data() + pack_base + 0x1000u, test_rom.data(), 65536u);

    g_ddr2.assign(32u * 1024u * 1024u, 0u); // Full 128 MB DDR2

    auto* dut = new Vpanonimbus_m4_sim_top;
    dut->clk_50 = 0; dut->clk_25 = 0; dut->pix_clk = 0; dut->audio_mclk = 0; dut->ulpi_clk = 0;
    dut->rst_n = 0; dut->uart_rxd = 1; dut->spi_miso = 1;
    dut->sim_aud_scl_i = 1; dut->sim_aud_sda_i = 1;
    dut->sim_enc_scl_i = 1; dut->sim_enc_sda_i = 1;
    dut->eth_rxc = 0; dut->eth_rxdv = 0; dut->eth_rxd = 0; dut->eth_txc = 0;
    dut->mem_init_done = 1; dut->mem_rdata = 0; dut->mem_rvalid = 0; dut->mem_ready = 1;

    for (int i = 0; i < 16; ++i) {
        dut->clk_50 = 0; dut->clk_25 = (i & 1); dut->ulpi_clk = 0; dut->eval();
        dut->clk_50 = 1; dut->ulpi_clk = 1; dut->eval();
    }
    dut->rst_n = 1;

    SpiFlashSim spi;
    bool ddr_rd_pend = false; uint32_t ddr_rd_addr = 0; int ddr_rd_beats = 0;
    uint64_t eth_rst_dropped = 0;
    bool done = false;

    const uint64_t MAX_CYC = 12000000ULL;
    for (uint64_t cyc = 0; cyc < MAX_CYC; ++cyc) {
        if (ddr_rd_pend) {
            dut->mem_rvalid = 1;
            dut->mem_rdata = (ddr_rd_addr < g_ddr2.size()) ? g_ddr2[ddr_rd_addr] : 0u;
            ++ddr_rd_addr;
            if (--ddr_rd_beats <= 0) ddr_rd_pend = false;
        } else {
            dut->mem_rvalid = 0;
        }
        dut->clk_50 = 0; dut->clk_25 = (cyc & 1); dut->ulpi_clk = 0;
        if ((cyc & 3) == 0) dut->pix_clk = !dut->pix_clk;
        dut->eval();
        dut->clk_50 = 1; dut->ulpi_clk = 1;
        dut->eval();

        dut->spi_miso = spi.step(dut->spi_cs_n, dut->spi_clk, dut->spi_mosi);
        if (dut->eth_rst_n == 0) ++eth_rst_dropped;

        if (dut->mem_req && dut->mem_ready) {
            uint32_t a = dut->mem_addr;
            if (dut->mem_we) {
                auto wm = [&](uint32_t ad, uint32_t v, uint8_t s) {
                    if (ad >= g_ddr2.size()) return;
                    uint32_t c = g_ddr2[ad];
                    for (int b = 0; b < 4; ++b)
                        if (s & (1 << b)) c = (c & ~(0xFFu << (b * 8))) | (v & (0xFFu << (b * 8)));
                    g_ddr2[ad] = c;
                };
                wm(a, dut->mem_wdata, dut->mem_wstrb);
                if (dut->mem_burst) {
                    wm(a+1, dut->mem_wdata1, dut->mem_wstrb1);
                    wm(a+2, dut->mem_wdata2, dut->mem_wstrb2);
                    wm(a+3, dut->mem_wdata3, dut->mem_wstrb3);
                }
            } else {
                ddr_rd_pend = true; ddr_rd_addr = a; ddr_rd_beats = dut->mem_burst ? 4 : 1;
            }
        }
        if ((cyc & 0x3FFF) == 0 && ddr_rd_u16(0x0500) == 0xCAFE) {
            done = true;
            std::printf("INFO: M7 test ROM completed at cycle %llu\n", (unsigned long long)cyc);
            break;
        }
        if (cyc > 0 && (cyc % 4000000ULL) == 0) {
            std::printf("INFO: cyc=%llu CS:IP=%04X:%04X halt=%d mbr0=%04X mbr1=%04X\n",
                        (unsigned long long)cyc, dut->dbg_nimbus_cs, dut->dbg_nimbus_ip,
                        int(dut->dbg_nimbus_halt),
                        ddr_rd_u16(0x02000000u + 510u), ddr_rd_u16(0x04000000u + 510u));
        }
    }

    int errs = 0;
    auto chk = [&](bool cond, const char* msg) {
        if (!cond) { std::fprintf(stderr, "FAIL: %s\n", msg); ++errs; }
    };

    chk(done, "M7 test ROM reached 0xCAFE done marker");
    chk(eth_rst_dropped == 0, "eth_rst_n held HIGH throughout");

    // 1. Utility Board (PN 20162)
    uint16_t ub0 = ddr_rd_u16(0x0540), ub1 = ddr_rd_u16(0x0542);
    uint16_t nmi_cnt = ddr_rd_u16(0x0550);
    uint16_t t1_s0 = ddr_rd_u16(0x0544), t1_ax = ddr_rd_u16(0x0546);
    uint16_t t2_s0 = ddr_rd_u16(0x0548), t2_d0 = ddr_rd_u16(0x054A);
    uint16_t t2_s1 = ddr_rd_u16(0x054C), t2_d1 = ddr_rd_u16(0x054E);
    std::printf("UTIL: probe=(%04X,%04X) nmi_cnt=%u t1=(s0=%04X ax=%04X) t2=(s0=%04X d0=%04X s1=%04X d1=%04X)\n",
                ub0, ub1, nmi_cnt, t1_s0, t1_ax, t2_s0, t2_d0, t2_s1, t2_d1);
    chk(ub0 == 0x0000 && ub1 == 0x0800, "PN 20162 bit-11 toggle probe");
    chk(nmi_cnt == 2, "PN 20162 fired exactly 2 NMIs");
    chk((t1_s0 & 0x07FF) == 0x0060 && (t1_s0 & 0x4000) == 0 && (t1_s0 & 0x2000) != 0, "PN 20162 trap1 IN 0x60 slot0");
    chk(t1_ax == 0x5AA5, "PN 20162 0-slip NMI returned emulated AL=0xA5 with AH=0x5A preserved");
    chk((t2_s0 & 0x07FF) == 0x03D4 && (t2_s0 & 0x1000) != 0 && t2_d0 == 0x050E, "PN 20162 trap2 word OUT 0x3D4 slot0");
    chk((t2_s1 & 0x07FF) == 0x03D5 && t2_d1 == 0x050E, "PN 20162 trap2 word OUT 0x3D5 slot1");

    // 2. Intel 8087 FPU + L1 cache coherence
    uint16_t cw = ddr_rd_u16(0x0502);
    uint32_t sq = ddr_rd_u32(0x0504);
    double pi_p1 = ddr_rd_f64(0x0508);
    uint32_t bcd_lo = ddr_rd_u32(0x0510);
    double tan_y = ddr_rd_f64(0x0520), tan_x = ddr_rd_f64(0x0528);
    double atan_pi4 = ddr_rd_f64(0x0530);
    std::printf("8087: cw=%04X sqrt(144)=%u pi+1=%.12f bcd_lo=%08X fptan=(%.6f,%.6f) fpatan=%.12f\n",
                cw, sq, pi_p1, bcd_lo, tan_y, tan_x, atan_pi4);
    chk(cw == 0x03FF, "8087 SETPC3 FNINIT/FNSTCW probe returned 0x03FF (L1 cache coherent!)");
    chk(sq == 12u, "8087 FSQRT(144) == 12");
    chk(std::fabs(pi_p1 - 4.141592653589793) < 1e-12, "8087 FLDPI+FLD1 == 4.141592653589793");
    chk(bcd_lo == 0x00123457u, "8087 FBLD(123456)+1 -> FBSTP == 123457");
    chk(std::fabs(tan_y) < 1e-12 && std::fabs(tan_x - 1.0) < 1e-12, "8087 FPTAN(0) == (0.0, 1.0)");
    chk(std::fabs(atan_pi4 - 0.7853981633974483) < 1e-12, "8087 FPATAN(1,1) == pi/4");

    // 3. 64 MB SASI RAMDisk (2x32 MB LUN 0 & LUN 1 + invalid LUN 2)
    uint8_t l0_cap_st = ddr_rd_u8(0x0552), l1_cap_st = ddr_rd_u8(0x0558), l2_tur_st = ddr_rd_u8(0x055E);
    uint32_t l0_last = (uint32_t(ddr_rd_u8(0x0554))<<24)|(uint32_t(ddr_rd_u8(0x0555))<<16)|(uint32_t(ddr_rd_u8(0x0556))<<8)|ddr_rd_u8(0x0557);
    uint32_t l1_last = (uint32_t(ddr_rd_u8(0x055A))<<24)|(uint32_t(ddr_rd_u8(0x055B))<<16)|(uint32_t(ddr_rd_u8(0x055C))<<8)|ddr_rd_u8(0x055D);
    uint8_t l0_io_st = ddr_rd_u8(0x0560), l1_io_st = ddr_rd_u8(0x0568);
    uint32_t l0_rb = ddr_rd_u32(0x0564), l1_rb = ddr_rd_u32(0x056C);
    std::printf("SASI: LUN0=(st=%02X last=%u io=%02X rb=%08X) LUN1=(st=%02X last=%u io=%02X rb=%08X) LUN2_st=%02X\n",
                l0_cap_st, l0_last, l0_io_st, l0_rb, l1_cap_st, l1_last, l1_io_st, l1_rb, l2_tur_st);
    chk(l0_cap_st == 0x00 && l0_last == 65534u, "SASI LUN 0 capacity == 65535 sectors (32 MB)");
    chk(l1_cap_st == 0x00 && l1_last == 65534u, "SASI LUN 1 capacity == 65535 sectors (32 MB)");
    chk(l2_tur_st == 0x02, "SASI LUN 2 returns CHECK CONDITION (0x02)");
    chk(l0_io_st == 0x00 && l0_rb == 0x11223344u, "SASI LUN 0 W+R LBA 65000 round-trip");
    chk(l1_io_st == 0x00 && l1_rb == 0x55667788u, "SASI LUN 1 W+R LBA 65000 round-trip");

    // Check FAT16 MBR signature (0xAA55) pre-initialized at DDR2 0x8200_0000 and 0x8400_0000
    chk(ddr_rd_u16(0x02000000u + 510u) == 0xAA55u, "RAMDisk LUN 0 MBR 0xAA55 signature");
    chk(ddr_rd_u16(0x04000000u + 510u) == 0xAA55u, "RAMDisk LUN 1 MBR 0xAA55 signature");

    delete dut;
    if (errs == 0) {
        std::printf("PASS: tb_panonimbus_m7 (128KB TCM + 64MB RAMDisk + 8087 FPU + PN 20162 Utility Board)\n");
        return 0;
    }
    std::fprintf(stderr, "FAIL: tb_panonimbus_m7 (%d errors)\n", errs);
    return 1;
}
