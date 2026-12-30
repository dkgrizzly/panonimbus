/* SPDX-License-Identifier: GPL-3.0-or-later */
/* PanoNimbus Hazard3 Control Plane Main Entry */

#include "regs.h"

pn_state_t g_pn;

int main(void)
{
    g_pn.bios_slot   = 0u;
    g_pn.bios_count  = 0u;
    g_pn.pace_8mhz   = 0u;
    g_pn.ram_1536k   = 0u;
    g_pn.osd_visible = 0u;
    g_pn.drv_present[0] = 0u;
    g_pn.drv_present[1] = 0u;
    g_pn.sasi_sectors   = 0u;
    g_pn.ramdisk_mode   = 0u; /* Default 2x32 MB FAT16 LUNs for MS-DOS 3.10C */
    g_pn.fpu_en         = 1u; /* Intel 8087 FPU enabled by default */
    g_pn.util_en        = 1u; /* IBM Mode Utility Board (PN 20162) enabled */
    g_pn.fpu_ops        = 0u;

    /* 1. Initialize DDR2, CH7301C 1280x1024 DVI-I/VGA, WM8750BL I2S, UART */
    board_init_all();

    /* 2. Load Factory MAC, persistent PNCF NVRAM/config, and selected PNRM BIOS */
    spi_load_factory_mac(g_pn.mac);
    spi_load_nvram_and_cfg();
    spi_load_bios_slot(g_pn.bios_slot);

    /* 3. Initialize 8087 FPU, 64 MB SASI RAMDisk, Ethernet MAC, OSD, and USB 2.0 Host */
    fpu8087_init();
    blk_init();
    net_init();
    kvm_osd_init();
    usb_host_init_and_scan();
    kvm_osd_redraw();

    /* 4. Apply configuration and release RM Nimbus PC-186 80186 CPU from reset! */
    nmb_apply_ctrl();
    NMB_CTRL &= ~NMB_CTRL_HOLD_RST;
    spi_apply_nvram_to_hw();
    uart_puts("[BOOT] RM Nimbus PC-186 released from reset!\n");

    uint32_t last_nv_us = SYS_TIME_LO;
    for (;;) {
        fpu8087_poll();
        blk_poll();
        usb_host_poll();
        kvm_osd_poll();
        net_poll();

        /* Periodic persistence of dirty ER59256 NVRAM back to SPI flash PNCF sector */
        if ((NMB_STAT & NMB_STAT_NV_DIRTY) != 0u) {
            uint32_t now = SYS_TIME_LO;
            if ((uint32_t)(now - last_nv_us) > 500000u) {
                spi_save_nvram_and_cfg();
                last_nv_us = now;
            }
        }
    }
    return 0;
}
