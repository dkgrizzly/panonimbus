/* SPDX-License-Identifier: GPL-3.0-or-later */
/* PanoNimbus Hardware Register & Memory Map Definitions (Hazard3 RV32IMC @ 50 MHz) */

#ifndef PANONIMBUS_REGS_H
#define PANONIMBUS_REGS_H

#include <stdint.h>
#include <stddef.h>

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))
#define REG8(addr)  (*(volatile uint8_t  *)(uintptr_t)(addr))

/* System Timer & IRQ Controller (0x1000_0000) */
#define SYS_BASE          0x10000000u
#define SYS_ID            REG32(SYS_BASE + 0x00u)
#define SYS_STAT          REG32(SYS_BASE + 0x04u)
#define SYS_TIME_LO       REG32(SYS_BASE + 0x10u)
#define SYS_TIME_HI       REG32(SYS_BASE + 0x14u)
#define SYS_RD_TAP        REG32(SYS_BASE + 0x28u)

#define SYS_ID_G1         0x504E0101u
#define SYS_ID_G2B        0x504E0201u
#define SYS_ID_G2C        0x504E0202u
#define SYS_STAT_MEM_DONE (1u << 1)

/* GPIO + DDC2 KVM/Debug UART (0x1000_1000) */
#define GPIO_BASE         0x10001000u
#define GPIO_OUT          REG32(GPIO_BASE + 0x00u)
#define GPIO_IN           REG32(GPIO_BASE + 0x04u)
#define UART_DATA         REG32(GPIO_BASE + 0x10u)
#define UART_STAT         REG32(GPIO_BASE + 0x14u)
#define UART_BAUD         REG32(GPIO_BASE + 0x18u)

#define GPIO_LED_R        (1u << 0)
#define GPIO_LED_G        (1u << 1)
#define GPIO_LED_B        (1u << 2)
#ifdef TARGET_G1
#define GPIO_USB_RST_N    (1u << 4)
#define GPIO_UHUB_RST_N   (1u << 5)
#define GPIO_ETH_RST_N    (1u << 6)
#else
#define GPIO_UHUB_RST_N   (1u << 4)
#endif
#define UART_TX_FULL      (1u << 0)
#define UART_RX_EMPTY     (1u << 2)
#define UART_RX_VALID     (1u << 8)

/* SPI Flash Master (0x1000_2000) */
#define SPI_BASE          0x10002000u
#define SPI_CTRL          REG32(SPI_BASE + 0x00u)
#define SPI_STAT          REG32(SPI_BASE + 0x04u)
#define SPI_TX            REG32(SPI_BASE + 0x08u)
#define SPI_RX            REG32(SPI_BASE + 0x0Cu)

/* Dual I2C Masters: WM8750BL Audio (0x1000_3000) & CH7301C Video (0x1000_4000) */
#define I2C_AUD_BASE      0x10003000u
#define I2C_ENC_BASE      0x10004000u
#define IDT_WORD_REG      REG32(I2C_AUD_BASE + 0x00u)
#define IDT_STAT_REG      REG32(I2C_AUD_BASE + 0x04u)
#define IDT_STAT_BUSY     (1u << 0)
#define IDT_WORD_108M     0x31170Au /* 24.000 MHz -> 108.000 MHz exact (OD=2, VDW=46, RDW=10) */
#define I2C_DIV_OFF       0x10u
#define I2C_CMD_OFF       0x14u
#define I2C_STAT_OFF      0x18u

#define I2C_CMD_START     (1u << 8)
#define I2C_CMD_STOP      (2u << 8)
#define I2C_CMD_WRITE     (3u << 8)
#define I2C_CMD_READ      (4u << 8)
#define I2C_STAT_BUSY     (1u << 8)
#define I2C_STAT_ACKERR   (1u << 9)

/* Marvell 88E1119R Ethernet MAC (0x1000_5000) */
#define ETH_BASE          0x10005000u
#define ETH_CTRL          REG32(ETH_BASE + 0x000u)
#define ETH_STATUS        REG32(ETH_BASE + 0x004u)
#define ETH_RX_LEN        REG32(ETH_BASE + 0x008u)
#define ETH_RX_POP        REG32(ETH_BASE + 0x00Cu)
#define ETH_TX_PUSH       REG32(ETH_BASE + 0x010u)
#define ETH_MDIO_CMD      REG32(ETH_BASE + 0x014u)
#define ETH_MDIO_DATA     REG32(ETH_BASE + 0x018u)
#define ETH_BUF_BASE      (ETH_BASE + 0x800u)

#define ETH_CTRL_RX_EN    (1u << 0)
#define ETH_CTRL_TX_EN    (1u << 1)
#define ETH_CTRL_GMII     (1u << 4)
#define ETH_CTRL_RST      (1u << 31)
#define ETH_STAT_RX_AVAIL (1u << 0)
#define ETH_STAT_TX_READY (1u << 1)
#define ETH_STAT_MDIO_BSY (1u << 2)
#define ETH_STAT_PHY_LINK (1u << 3)
#define ETH_MDIO_READ     (1u << 10)

/* RM Nimbus AHB-Lite Control Bridge (0x1000_6000) */
#define NMB_BASE          0x10006000u
#define NMB_CTRL          REG32(NMB_BASE + 0x00u)
#define NMB_STAT          REG32(NMB_BASE + 0x04u)
#define NMB_FDC_INFO      REG32(NMB_BASE + 0x08u)
#define NMB_FDC_ACK       REG32(NMB_BASE + 0x0Cu)
#define NMB_SASI_CDB0     REG32(NMB_BASE + 0x10u)
#define NMB_SASI_CDB1     REG32(NMB_BASE + 0x14u)
#define NMB_SASI_CDB2     REG32(NMB_BASE + 0x18u)
#define NMB_SASI_RESP     REG32(NMB_BASE + 0x1Cu)
#define NMB_KBD_PUSH      REG32(NMB_BASE + 0x20u)
#define NMB_MOUSE_INJ     REG32(NMB_BASE + 0x24u)
#define NMB_JS_INJ        REG32(NMB_BASE + 0x28u)
#define NMB_CHB_DATA      REG32(NMB_BASE + 0x2Cu)
#define NMB_NV_CLR_DIRTY  REG32(NMB_BASE + 0x30u)
#define NMB_DBG_CSIP      REG32(NMB_BASE + 0x34u)
#define NMB_DBG_SYS       REG32(NMB_BASE + 0x38u)
#define NMB_NVRAM(i)      REG32(NMB_BASE + 0x40u + ((uint32_t)(i) << 2))
#define NMB_FDC_BUF_BASE  (NMB_BASE + 0x400u)
#define NMB_SASI_BUF_BASE (NMB_BASE + 0x800u)

#define NMB_CTRL_HOLD_RST (1u << 0)
#define NMB_CTRL_PACE_8M  (1u << 1)
#define NMB_CTRL_RAM_1536 (1u << 2)
#define NMB_CTRL_OSD_EN   (1u << 3)
#define NMB_CTRL_DRV_A    (1u << 4)
#define NMB_CTRL_DRV_B    (1u << 5)
#define NMB_CTRL_WP_A     (1u << 6)
#define NMB_CTRL_WP_B     (1u << 7)
#define NMB_CTRL_VID_DYN  (1u << 8)
#define NMB_CTRL_FPU_EN   (1u << 9)
#define NMB_CTRL_UTIL_EN  (1u << 10)

#define NMB_STAT_FDC_REQ  (1u << 0)
#define NMB_STAT_FDC_WR   (1u << 1)
#define NMB_STAT_FDC_DRV  (1u << 2)
#define NMB_STAT_FDC_SIDE (1u << 3)
#define NMB_STAT_SASI_CDB (1u << 4)
#define NMB_STAT_SASI_DAT (1u << 5)
#define NMB_STAT_NV_DIRTY (1u << 6)
#define NMB_STAT_KBD_FULL (1u << 7)
#define NMB_STAT_CHB_FULL (1u << 8)
#define NMB_STAT_CHB_EMP  (1u << 9)
#define NMB_STAT_HALT     (1u << 10)
#define NMB_STAT_FRAME    (1u << 11)
#define NMB_STAT_FPU_REQ  (1u << 12)

/* M7 8087 FPU Coprocessor Bridge, L1 Cache Invalidate, & Utility Board RTC */
#define NMB_FPU_CMD       REG32(NMB_BASE + 0x80u)
#define NMB_FPU_EA        REG32(NMB_BASE + 0x84u)
#define NMB_FPU_CSIP      REG32(NMB_BASE + 0x88u)
#define NMB_FPU_ACK       REG32(NMB_BASE + 0x8Cu)
#define NMB_MMU_INV       REG32(NMB_BASE + 0x90u)
#define NMB_RTC_TIME      REG32(NMB_BASE + 0x94u)
#define NMB_RTC_DATE      REG32(NMB_BASE + 0x98u)

/* 80x32 Hardware OSD BRAM (0x1000_8000) & 64 KB BIOS ROM BRAM (0x1001_0000) */
#define NMB_OSD_BASE      0x10008000u
#define NMB_OSD_CELL(c)   REG32(NMB_OSD_BASE + ((uint32_t)(c) << 2))
#define NMB_ROM_BASE      0x10010000u
#define NMB_ROM_WORD(w)   REG32(NMB_ROM_BASE + ((uint32_t)(w) << 2))

/* ULPI USB 2.0 Host Controller (0x2000_0000) */
#define USB_BASE          0x20000000u
#define USB_ID            REG32(USB_BASE + 0x000u)
#define USB_CTRL          REG32(USB_BASE + 0x004u)
#define USB_STAT          REG32(USB_BASE + 0x008u)
#define USB_PHY           REG32(USB_BASE + 0x00Cu)
#define USB_XFER          REG32(USB_BASE + 0x010u)
#define USB_SPLIT         REG32(USB_BASE + 0x014u)
#define USB_STAT2         REG32(USB_BASE + 0x018u)
#define USB_DMA_ADDR      REG32(USB_BASE + 0x020u)
#define USB_DMA_CTRL      REG32(USB_BASE + 0x024u)
#define USB_TX_BUF(w)     REG32(USB_BASE + 0x400u + ((uint32_t)(w) << 2))
#define USB_RX_BUF(w)     REG32(USB_BASE + 0x800u + ((uint32_t)(w) << 2))

/* External RAM Memory Map (0x8000_0000): 32 MB LPDDR (G1) / 128 MB DDR2 (G2) */
#define DDR2_BASE         0x80000000u
#define DDR2_NIMBUS_RAM   0x80000000u /* 1.5 MB: Nimbus PC-186 Main RAM */
#ifdef TARGET_G1
#define NMB_BIOS_DDR      0x80180000u /* 64 KB: Active Nimbus BIOS ROM (LPDDR XIP via L1) */
#define DDR2_FLOPPY_A     0x80200000u /* 1.0 MB: Drive A: raw 720 KB image */
#define DDR2_FLOPPY_B     0x80300000u /* 1.0 MB: Drive B: raw 720 KB image */
#define DDR2_STAGING      0x80400000u /* 4.0 MB: USB/TFTP/HTTP staging */
#define DDR2_STAGING_MAX  (4u * 1024u * 1024u)
#define DDR2_RAMDISK      0x80800000u /* 24  MB: SASI RAMDisk (0x8080_0000..0x81FF_FFFF) */
#define LPDDR_CON_TX_BASE 0x801FE000u /* 4 KB: HTTP console TX ring (between PNFW and cal scratch) */
#define CON_TX_CAP        4096u
#define DDR2_SASI_HD      DDR2_RAMDISK
#define RAMDISK_BYTES     (24u * 1024u * 1024u)
#define RAMDISK_SECTORS   (RAMDISK_BYTES >> 9) /* 49152 sectors */
#define RAMDISK_LUN_BYTES (12u * 1024u * 1024u)
#define RAMDISK_LUN32_SEC 24576u /* 12 MB per LUN (2x12 MB default) */
#else
#define DDR2_FLOPPY_A     0x80200000u /* 1.0 MB: Drive A: raw 720 KB image */
#define DDR2_FLOPPY_B     0x80300000u /* 1.0 MB: Drive B: raw 720 KB image */
#define DDR2_STAGING      0x80400000u /* 16  MB: USB/TFTP/HTTP staging & DDR2 test */
#define DDR2_STAGING_MAX  (16u * 1024u * 1024u)
#define DDR2_RAMDISK      0x82000000u /* 64  MB: SASI RAMDisk (0x8200_0000..0x85FF_FFFF) */
#define CON_TX_CAP        2048u
#define DDR2_SASI_HD      DDR2_RAMDISK
#define RAMDISK_BYTES     (64u * 1024u * 1024u)
#define RAMDISK_SECTORS   (RAMDISK_BYTES >> 9) /* 131072 sectors */
#define RAMDISK_LUN_BYTES (32u * 1024u * 1024u)
#define RAMDISK_LUN32_SEC 65535u /* Max 16-bit sector count for MS-DOS 3.10C FAT16 */
#endif

/* SPI Flash Partition Magic Constants (NO floppies stored in SPI!) */
#define PNRM_MAGIC        0x504E524Du /* "PNRM" BIOS Pack */
#define PNCF_MAGIC        0x504E4346u /* "PNCF" Persistent ER59256 NVRAM + Config */

#define FLOPPY_RAW_SIZE   737280u
#define FLOPPY_PCM_HDR    13u

/* Shared runtime state */
typedef struct {
    uint8_t  bios_slot;       /* 0=v1.32f, 1=v1.31a, 2=v1.40d */
    uint8_t  bios_count;
    char     bios_names[4][8];
    uint8_t  pace_8mhz;
    uint8_t  ram_1536k;
    uint8_t  osd_visible;
    uint8_t  drv_present[2];  /* Drive A / Drive B loaded in DDR2 */
    uint8_t  drv_wp[2];
    uint32_t sasi_sectors;    /* Total SASI RAMDisk sectors (131072 = 64 MB) */
    uint8_t  ramdisk_mode;    /* 0 = 2x32 MB LUN0/LUN1 (DOS 3.10C), 1 = 1x64 MB LUN0 */
    uint8_t  fpu_en;          /* 1 = Intel 8087 FPU enabled */
    uint8_t  util_en;         /* 1 = IBM Mode Utility Board (PN 20162) enabled */
    uint32_t fpu_ops;         /* Telemetry counter of executed 8087 instructions */
    uint8_t  usb_ready;
    uint8_t  usb_msc_ok;
    uint8_t  usb_kbd_ok;
    uint8_t  mac[6];
    uint8_t  ip[4];
    uint8_t  eth_link;
    char     drv_a_name[24];
    char     status_msg[48];
} pn_state_t;

extern pn_state_t g_pn;

/* Module APIs */
void     delay_us(uint32_t us);
void     uart_putc(char c);
void     uart_puts(const char *s);
void     uart_puthex(uint32_t v);
void     uart_put_ip(const uint8_t ip[4]);
int      uart_getc_nb(void);
uint32_t console_tx_seq(void);
uint16_t console_tx_read(uint32_t since, uint8_t *dst, uint16_t max_len, uint32_t *next_seq_out);
void     console_rx_push(uint8_t b);
int      console_rx_pop(void);
void     board_init_all(void);
void     nmb_apply_ctrl(void);
void     nmb_reset_pulse(void);

void     spi_flash_read(uint32_t addr, uint8_t *dst, uint32_t len);
void     spi_flash_erase_sector(uint32_t addr);
void     spi_flash_write_page(uint32_t addr, const uint8_t *src, uint32_t len);
void     spi_load_factory_mac(uint8_t mac_out[6]);
int      spi_load_bios_slot(uint8_t slot);
void     spi_load_nvram_and_cfg(void);
void     spi_save_nvram_and_cfg(void);
void     spi_reset_nvram_defaults(void);
void     spi_apply_nvram_to_hw(void);
void     spi_sync_nvram_from_hw(void);

void     blk_init(void);
void     blk_ramdisk_format_all(void);
void     blk_ramdisk_set_mode(uint8_t mode_1x64);
int      blk_mount_floppy_from_buf(uint8_t drv, const uint8_t *src, uint32_t len, const char *name);
int      blk_mount_sasi_from_ddr2(uint32_t byte_len);
void     blk_poll(void);

void     fpu8087_init(void);
void     fpu8087_poll(void);

void     usb_host_init_and_scan(void);
void     usb_host_poll(void);
int      usb_msc_read_sector(uint32_t lba, uint8_t *dst512);

uint8_t  hid_usage_to_xt(uint8_t usage);
uint8_t  kvm_osd_handle_hid_key(uint8_t usage, uint8_t down);
void     kvm_osd_init(void);
void     kvm_osd_redraw(void);
void     kvm_osd_poll(void);

void     net_init(void);
void     net_poll(void);

#endif
