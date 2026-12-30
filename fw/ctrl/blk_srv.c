/* SPDX-License-Identifier: GPL-3.0-or-later */
/* PanoNimbus Block Server: WD2793 Floppy (DDR2 PCM/Raw) & 64 MB DDR2 SASI RAMDisk
 * Supports:
 *   - Mode 0 (default): 2 x 32 MB LUNs (LUN 0 @ +0x0000_0000, LUN 1 @ +0x0200_0000,
 *     65535 sectors each for MS-DOS 3.10C FAT16 compatibility)
 *   - Mode 1:           1 x 64 MB LUN 0 (131072 sectors for MS-DOS 3.31+ / raw SASI) */

#include "regs.h"

/* Store Xebec 0x0E/0x0F diagnostic buffer in unused tail of Drive A slot. */
#define SASI_DIAG_BUF_DDR (DDR2_FLOPPY_A + 0x000FE000u)

static uint32_t sasi_cur_base;
static uint32_t sasi_cur_lba;
static uint32_t sasi_lun_secs;
static uint32_t sasi_rem_blks;
static uint8_t  sasi_is_write;
static uint8_t  sasi_data_mode;
static uint8_t  sasi_sense_key;
static uint32_t sasi_custom_lun0_secs;

static uint8_t ddr2_read_byte(uint32_t addr)
{
    uint32_t w = REG32(addr & ~3u);
    return (uint8_t)((w >> ((addr & 3u) << 3)) & 0xFFu);
}

static void zero_ddr2_bytes(uint32_t addr, uint32_t bytes)
{
    uint32_t words = bytes >> 2;
    for (uint32_t w = 0u; w < words; ++w)
        REG32(addr + (w << 2)) = 0u;
}

static void write_ddr2_sector(uint32_t base, uint32_t lba, const uint8_t sec[512])
{
    uint32_t addr = base + (lba << 9);
    for (uint32_t w = 0u; w < 128u; ++w) {
        uint32_t b = w << 2;
        uint32_t v = (uint32_t)sec[b + 0u]
                   | ((uint32_t)sec[b + 1u] << 8)
                   | ((uint32_t)sec[b + 2u] << 16)
                   | ((uint32_t)sec[b + 3u] << 24);
        REG32(addr + b) = v;
    }
}

static void put_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

static void put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

/* Fast (<10 ms) FAT16 MBR + BPB + zeroed FAT/root initialization for one SASI LUN */
static void blk_ramdisk_init_fat16(uint8_t lun)
{
    uint32_t base = DDR2_RAMDISK + ((lun != 0u) ? RAMDISK_LUN_BYTES : 0u);
    uint32_t total_secs = (g_pn.ramdisk_mode != 0u) ? RAMDISK_SECTORS : RAMDISK_LUN32_SEC;
    uint32_t part_secs = total_secs - 1u; /* Partition starts at LBA 1 */
    uint8_t  sec[512];

    for (uint32_t i = 0u; i < 512u; ++i)
        sec[i] = 0u;

    /* MBR Partition Entry 0 at 0x1BE */
    uint8_t *pe = sec + 0x1BEu;
    pe[0] = 0x80u;                  /* Bootable/Active */
    pe[1] = 0u; pe[2] = 2u; pe[3] = 0u; /* CHS start */
    pe[4] = (part_secs > 65535u) ? 0x06u : 0x04u; /* FAT16 (>32M / <=32M) */
    pe[5] = 3u; pe[6] = 17u; pe[7] = 0xFEu;       /* CHS end (approx) */
    put_le32(pe + 8u, 1u);          /* LBA start = 1 */
    put_le32(pe + 12u, part_secs);  /* Partition sector count */
    sec[510] = 0x55u;
    sec[511] = 0xAAu;
    write_ddr2_sector(base, 0u, sec);

    /* FAT16 Volume Boot Record (BPB) at LBA 1 */
    for (uint32_t i = 0u; i < 512u; ++i)
        sec[i] = 0u;
    sec[0] = 0xEBu; sec[1] = 0x3Cu; sec[2] = 0x90u;
    static const uint8_t oem[8] = {'P','A','N','O','N','M','B','S'};
    for (uint32_t i = 0u; i < 8u; ++i) sec[3u + i] = oem[i];

    uint8_t  spc = 64u;             /* 64 sectors/cluster = 32 KB clusters */
    uint16_t spf = (part_secs > 65535u) ? 16u : 8u; /* Sectors per FAT */
    put_le16(sec + 11u, 512u);      /* Bytes per sector */
    sec[13] = spc;                  /* Sectors per cluster */
    put_le16(sec + 14u, 1u);        /* Reserved sectors */
    sec[16] = 2u;                   /* Number of FATs */
    put_le16(sec + 17u, 512u);      /* Root dir entries (32 sectors) */
    if (part_secs <= 65535u) {
        put_le16(sec + 19u, (uint16_t)part_secs);
    } else {
        put_le16(sec + 19u, 0u);
        put_le32(sec + 32u, part_secs);
    }
    sec[21] = 0xF8u;                /* Fixed disk media descriptor */
    put_le16(sec + 22u, spf);       /* Sectors per FAT */
    put_le16(sec + 24u, 17u);       /* Sectors per track */
    put_le16(sec + 26u, 4u);        /* Heads */
    put_le32(sec + 28u, 1u);        /* Hidden sectors */
    sec[510] = 0x55u;
    sec[511] = 0xAAu;
    write_ddr2_sector(base, 1u, sec);

    /* Zero FAT1, FAT2, and Root Directory (32 sectors) only (~48-64 sectors) */
    uint32_t meta_secs = (uint32_t)spf * 2u + 32u;
    zero_ddr2_bytes(base + (2u << 9), meta_secs << 9);

    /* Initialize first 4 bytes of FAT1 and FAT2 with media descriptor (F8 FF FF FF) */
    uint32_t fat1 = base + (2u << 9);
    uint32_t fat2 = base + ((2u + spf) << 9);
    REG32(fat1) = 0xFFFFFFF8u;
    REG32(fat2) = 0xFFFFFFF8u;
}

void blk_ramdisk_format_all(void)
{
    sasi_custom_lun0_secs = 0u;
    if (g_pn.ramdisk_mode != 0u) {
        blk_ramdisk_init_fat16(0u);
    } else {
        blk_ramdisk_init_fat16(0u);
        blk_ramdisk_init_fat16(1u);
    }
    g_pn.sasi_sectors = RAMDISK_SECTORS;
}

void blk_ramdisk_set_mode(uint8_t mode_1x64)
{
    g_pn.ramdisk_mode = mode_1x64 ? 1u : 0u;
    blk_ramdisk_format_all();
}

void blk_init(void)
{
    sasi_cur_base         = DDR2_RAMDISK;
    sasi_cur_lba          = 0u;
    sasi_lun_secs         = RAMDISK_LUN32_SEC;
    sasi_rem_blks         = 0u;
    sasi_is_write         = 0u;
    sasi_data_mode        = 0u;
    sasi_sense_key        = 0u;
    sasi_custom_lun0_secs = 0u;
    zero_ddr2_bytes(SASI_DIAG_BUF_DDR, 512u);
    blk_ramdisk_format_all();
}

int blk_mount_floppy_from_buf(uint8_t drv, const uint8_t *src, uint32_t len, const char *name)
{
    if (drv > 1u || !src || len < 512u)
        return -1;

    uint32_t off = 0u;
    /* Strip 13-byte RM Nimbus PCM\0 header if present */
    if (len >= (FLOPPY_RAW_SIZE + FLOPPY_PCM_HDR) &&
        src[0] == 'P' && src[1] == 'C' && src[2] == 'M' && src[3] == 0u) {
        off = FLOPPY_PCM_HDR;
        len -= FLOPPY_PCM_HDR;
    }
    if (len > FLOPPY_RAW_SIZE)
        len = FLOPPY_RAW_SIZE;

    uint32_t dst_base = (drv == 0u) ? DDR2_FLOPPY_A : DDR2_FLOPPY_B;
    uint32_t words = (len + 3u) >> 2;
    for (uint32_t w = 0u; w < words; ++w) {
        uint32_t i = off + (w << 2);
        uint32_t v = (uint32_t)src[i]
                   | ((uint32_t)src[i + 1u] << 8)
                   | ((uint32_t)src[i + 2u] << 16)
                   | ((uint32_t)src[i + 3u] << 24);
        REG32(dst_base + (w << 2)) = v;
    }
    /* Zero pad remainder to full 720 KB */
    for (uint32_t w = words; w < (FLOPPY_RAW_SIZE >> 2); ++w)
        REG32(dst_base + (w << 2)) = 0u;

    g_pn.drv_present[drv] = 1u;
    g_pn.drv_wp[drv]      = 0u;
    if (drv == 0u && name) {
        uint32_t k = 0u;
        for (; name[k] && k < 23u; ++k) g_pn.drv_a_name[k] = name[k];
        g_pn.drv_a_name[k] = '\0';
    }
    nmb_apply_ctrl();
    return 0;
}

int blk_mount_sasi_from_ddr2(uint32_t byte_len)
{
    uint32_t secs = byte_len >> 9;
    if (secs == 0u)
        return -1;
    if (secs > RAMDISK_SECTORS)
        secs = RAMDISK_SECTORS;
    sasi_custom_lun0_secs = secs;
    g_pn.sasi_sectors     = secs;
    return 0;
}

static void serve_fdc(uint32_t st)
{
    uint32_t info = NMB_FDC_INFO;
    uint8_t  trk  = (uint8_t)((info >> 8) & 0xFFu);
    uint8_t  sec  = (uint8_t)(info & 0xFFu);
    uint8_t  drv  = (st & NMB_STAT_FDC_DRV)  ? 1u : 0u;
    uint8_t  side = (st & NMB_STAT_FDC_SIDE) ? 1u : 0u;
    uint8_t  wr   = (st & NMB_STAT_FDC_WR)   ? 1u : 0u;

    if (!g_pn.drv_present[drv] || trk >= 80u || sec < 1u || sec > 9u) {
        NMB_FDC_ACK = 3u; /* done + err */
        return;
    }

    uint32_t lba  = ((uint32_t)trk * 2u + side) * 9u + (uint32_t)(sec - 1u);
    uint32_t base = ((drv == 0u) ? DDR2_FLOPPY_A : DDR2_FLOPPY_B) + (lba << 9);

    if (!wr) {
        for (uint32_t w = 0u; w < 128u; ++w) {
            uint32_t v = REG32(base + (w << 2));
            uint32_t b = w << 2;
            REG8(NMB_FDC_BUF_BASE + b + 0u) = (uint8_t)(v & 0xFFu);
            REG8(NMB_FDC_BUF_BASE + b + 1u) = (uint8_t)((v >> 8) & 0xFFu);
            REG8(NMB_FDC_BUF_BASE + b + 2u) = (uint8_t)((v >> 16) & 0xFFu);
            REG8(NMB_FDC_BUF_BASE + b + 3u) = (uint8_t)((v >> 24) & 0xFFu);
        }
    } else {
        for (uint32_t w = 0u; w < 128u; ++w) {
            uint32_t b = w << 2;
            uint32_t v = (uint32_t)REG8(NMB_FDC_BUF_BASE + b + 0u)
                       | ((uint32_t)REG8(NMB_FDC_BUF_BASE + b + 1u) << 8)
                       | ((uint32_t)REG8(NMB_FDC_BUF_BASE + b + 2u) << 16)
                       | ((uint32_t)REG8(NMB_FDC_BUF_BASE + b + 3u) << 24);
            REG32(base + (w << 2)) = v;
        }
    }
    NMB_FDC_ACK = 1u; /* done, no err */
}

static void sasi_send_resp(uint8_t phase, uint16_t len, uint8_t status, uint8_t more)
{
    NMB_SASI_RESP = ((uint32_t)(phase & 7u))
                  | (((uint32_t)(len & 0x3FFu)) << 3)
                  | (((uint32_t)status) << 13)
                  | (((uint32_t)(more & 1u)) << 21);
}

static void sasi_load_sector_to_buf(uint32_t base_addr, uint32_t lba)
{
    uint32_t base = base_addr + (lba << 9);
    for (uint32_t w = 0u; w < 128u; ++w) {
        uint32_t v = REG32(base + (w << 2));
        uint32_t b = w << 2;
        REG8(NMB_SASI_BUF_BASE + b + 0u) = (uint8_t)(v & 0xFFu);
        REG8(NMB_SASI_BUF_BASE + b + 1u) = (uint8_t)((v >> 8) & 0xFFu);
        REG8(NMB_SASI_BUF_BASE + b + 2u) = (uint8_t)((v >> 16) & 0xFFu);
        REG8(NMB_SASI_BUF_BASE + b + 3u) = (uint8_t)((v >> 24) & 0xFFu);
    }
}

static void sasi_store_buf_to_sector(uint32_t base_addr, uint32_t lba)
{
    uint32_t base = base_addr + (lba << 9);
    for (uint32_t w = 0u; w < 128u; ++w) {
        uint32_t b = w << 2;
        uint32_t v = (uint32_t)REG8(NMB_SASI_BUF_BASE + b + 0u)
                   | ((uint32_t)REG8(NMB_SASI_BUF_BASE + b + 1u) << 8)
                   | ((uint32_t)REG8(NMB_SASI_BUF_BASE + b + 2u) << 16)
                   | ((uint32_t)REG8(NMB_SASI_BUF_BASE + b + 3u) << 24);
        REG32(base + (w << 2)) = v;
    }
}

static int sasi_resolve_lun(uint8_t lun, uint32_t *base_out, uint32_t *secs_out)
{
    if (g_pn.sasi_sectors == 0u)
        return -1;
    if (sasi_custom_lun0_secs != 0u) {
        if (lun != 0u)
            return -2;
        *base_out = DDR2_RAMDISK;
        *secs_out = sasi_custom_lun0_secs;
        return 0;
    }
    if (g_pn.ramdisk_mode != 0u) {
        /* 1 x 64 MB LUN 0 */
        if (lun != 0u)
            return -2;
        *base_out = DDR2_RAMDISK;
        *secs_out = RAMDISK_SECTORS;
        return 0;
    }
    /* 2 x 32 MB LUN 0 & LUN 1 (MS-DOS 3.10C FAT16 compatible) */
    if (lun > 1u)
        return -2;
    *base_out = DDR2_RAMDISK + ((lun != 0u) ? RAMDISK_LUN_BYTES : 0u);
    *secs_out = RAMDISK_LUN32_SEC;
    return 0;
}

/* Return DATA_OUT parameter length for RM BIOS 0xA109 init commands. */
static uint16_t sasi_bios_init_param_len(uint32_t lun_base, uint8_t op, uint16_t fallback)
{
    uint8_t b0    = ddr2_read_byte(lun_base + 0x00u);
    uint8_t ctype = ddr2_read_byte(lun_base + 0x1Eu);
    uint8_t plen  = ddr2_read_byte(lun_base + 0x20u);
    uint8_t cop   = ddr2_read_byte(lun_base + 0x21u);
    if (((b0 & 0xFDu) == 0xE9u) && plen >= 1u && plen <= 0x15u) {
        if (ctype == 0x02u && cop == op && plen >= 2u)
            return (uint16_t)(plen - 1u);
        if (ctype != 0x02u && op == 0x0Cu)
            return (uint16_t)plen;
    }
    return fallback;
}

static void serve_sasi_cdb(void)
{
    sasi_data_mode = 0u;
    uint32_t w0 = NMB_SASI_CDB0;
    uint32_t w1 = NMB_SASI_CDB1;
    uint32_t w2 = NMB_SASI_CDB2;
    uint8_t cdb[10];
    cdb[0] = (uint8_t)(w0);       cdb[1] = (uint8_t)(w0 >> 8);
    cdb[2] = (uint8_t)(w0 >> 16); cdb[3] = (uint8_t)(w0 >> 24);
    cdb[4] = (uint8_t)(w1);       cdb[5] = (uint8_t)(w1 >> 8);
    cdb[6] = (uint8_t)(w1 >> 16); cdb[7] = (uint8_t)(w1 >> 24);
    cdb[8] = (uint8_t)(w2);       cdb[9] = (uint8_t)(w2 >> 8);

    uint8_t op  = cdb[0];
    uint8_t lun = (uint8_t)((cdb[1] >> 5) & 0x07u);

    /* REQUEST SENSE runs even after an invalid-LUN error. */
    if (op == 0x03u) {
        if (cdb[4] > 4u) {
            uint16_t len = (cdb[4] > 18u) ? 18u : (uint16_t)cdb[4];
            for (uint16_t i = 0u; i < len; ++i)
                REG8(NMB_SASI_BUF_BASE + i) = 0u;
            REG8(NMB_SASI_BUF_BASE + 0u) = 0x70u;
            REG8(NMB_SASI_BUF_BASE + 2u) = (uint8_t)(sasi_sense_key & 0x0Fu);
            if (len > 7u)
                REG8(NMB_SASI_BUF_BASE + 7u) = 10u;
            sasi_sense_key = 0u;
            sasi_send_resp(2u, len, 0x00u, 0u);
        } else {
            REG8(NMB_SASI_BUF_BASE + 0u) = sasi_sense_key;
            REG8(NMB_SASI_BUF_BASE + 1u) = (uint8_t)(lun << 5);
            REG8(NMB_SASI_BUF_BASE + 2u) = 0u;
            REG8(NMB_SASI_BUF_BASE + 3u) = 0u;
            sasi_sense_key = 0u;
            sasi_send_resp(2u, 4u, 0x00u, 0u);
        }
        return;
    }

    uint32_t lun_base = DDR2_RAMDISK;
    uint32_t lun_secs = 0u;
    int lun_rc = sasi_resolve_lun(lun, &lun_base, &lun_secs);
    if (lun_rc < 0) {
        sasi_sense_key = (lun_rc == -1) ? 0x02u : 0x05u; /* Not Ready / Invalid LUN */
        sasi_send_resp(4u, 0u, 0x02u, 0u);
        return;
    }

    if (op == 0x00u || op == 0x01u || op == 0x0Bu ||
        op == 0x05u || op == 0x06u || op == 0x07u ||
        op == 0x2Fu || op == 0xE0u || op == 0xE3u || op == 0xE4u) {
        /* Accept no-data commands and return GOOD status. */
        sasi_sense_key = 0u;
        sasi_send_resp(4u, 0u, 0x00u, 0u);
    } else if (op == 0x04u) {
        /* FORMAT UNIT: format RAMDisk only when no custom image is mounted. */
        if (sasi_custom_lun0_secs == 0u)
            blk_ramdisk_init_fat16(lun);
        sasi_sense_key = 0u;
        if ((cdb[1] & 0x10u) != 0u) {
            sasi_is_write  = 1u;
            sasi_data_mode = 1u;
            sasi_rem_blks  = 0u;
            sasi_send_resp(3u, 4u, 0x00u, 0u);
        } else {
            sasi_send_resp(4u, 0u, 0x00u, 0u);
        }
    } else if (op == 0x0Cu) {
        /* Xebec Initialize Drive Characteristics: accept and discard parameters. */
        uint16_t dlen = sasi_bios_init_param_len(lun_base, op, 8u);
        sasi_is_write  = 1u;
        sasi_data_mode = 1u;
        sasi_rem_blks  = 0u;
        sasi_sense_key = 0u;
        sasi_send_resp(3u, dlen, 0x00u, 0u);
    } else if (op == 0x0Eu) {
        /* Xebec S1410 READ SECTOR BUFFER diagnostic loopback. */
        sasi_load_sector_to_buf(SASI_DIAG_BUF_DDR, 0u);
        sasi_sense_key = 0u;
        sasi_send_resp(2u, 512u, 0x00u, 0u);
    } else if (op == 0x0Fu) {
        /* Xebec S1410 WRITE SECTOR BUFFER diagnostic loopback. */
        sasi_is_write  = 1u;
        sasi_data_mode = 2u;
        sasi_rem_blks  = 0u;
        sasi_sense_key = 0u;
        sasi_send_resp(3u, 512u, 0x00u, 0u);
    } else if (op == 0x15u) {
        /* MODE SELECT(6): accept and discard parameter list if length is non-zero. */
        uint16_t dlen = (cdb[4] > 0u) ? (uint16_t)cdb[4] : sasi_bios_init_param_len(lun_base, op, 0u);
        sasi_sense_key = 0u;
        if (dlen > 0u) {
            sasi_is_write  = 1u;
            sasi_data_mode = 1u;
            sasi_rem_blks  = 0u;
            sasi_send_resp(3u, dlen, 0x00u, 0u);
        } else {
            sasi_send_resp(4u, 0u, 0x00u, 0u);
        }
    } else if (op == 0x08u || op == 0x28u) {
        /* READ(6) / READ(10) */
        uint32_t lba = (op == 0x08u)
            ? (((uint32_t)(cdb[1] & 0x1Fu) << 16) | ((uint32_t)cdb[2] << 8) | cdb[3])
            : (((uint32_t)cdb[2] << 24) | ((uint32_t)cdb[3] << 16) | ((uint32_t)cdb[4] << 8) | cdb[5]);
        uint32_t cnt = (op == 0x08u)
            ? (cdb[4] ? (uint32_t)cdb[4] : 256u)
            : (((uint32_t)cdb[7] << 8) | cdb[8]);
        if (cnt == 0u || lba >= lun_secs || cnt > (lun_secs - lba)) {
            sasi_sense_key = 0x21u;
            sasi_send_resp(4u, 0u, 0x02u, 0u);
            return;
        }
        sasi_cur_base = lun_base;
        sasi_lun_secs = lun_secs;
        sasi_cur_lba  = lba;
        sasi_rem_blks = cnt;
        sasi_is_write = 0u;
        sasi_load_sector_to_buf(sasi_cur_base, sasi_cur_lba);
        sasi_cur_lba++;
        sasi_rem_blks--;
        sasi_send_resp(2u, 512u, 0x00u, (sasi_rem_blks > 0u) ? 1u : 0u);
    } else if (op == 0x0Au || op == 0x2Au) {
        /* WRITE(6) / WRITE(10) */
        uint32_t lba = (op == 0x0Au)
            ? (((uint32_t)(cdb[1] & 0x1Fu) << 16) | ((uint32_t)cdb[2] << 8) | cdb[3])
            : (((uint32_t)cdb[2] << 24) | ((uint32_t)cdb[3] << 16) | ((uint32_t)cdb[4] << 8) | cdb[5]);
        uint32_t cnt = (op == 0x0Au)
            ? (cdb[4] ? (uint32_t)cdb[4] : 256u)
            : (((uint32_t)cdb[7] << 8) | cdb[8]);
        if (cnt == 0u || lba >= lun_secs || cnt > (lun_secs - lba)) {
            sasi_sense_key = 0x21u;
            sasi_send_resp(4u, 0u, 0x02u, 0u);
            return;
        }
        sasi_cur_base = lun_base;
        sasi_lun_secs = lun_secs;
        sasi_cur_lba  = lba;
        sasi_rem_blks = cnt;
        sasi_is_write = 1u;
        sasi_send_resp(3u, 512u, 0x00u, 1u);
    } else if (op == 0x12u) {
        /* INQUIRY (up to 36 bytes). */
        static const uint8_t inq[36] = {
            0x00, 0x00, 0x01, 0x01, 31, 0, 0, 0,
            'P','a','n','o','N','i','m','b',
            'S','A','S','I',' ','R','A','M','D','i','s','k',' ','6','4','M',
            '0','2','0','0'
        };
        uint16_t len = (cdb[4] < 36u) ? (uint16_t)cdb[4] : 36u;
        if (len == 0u) {
            sasi_send_resp(4u, 0u, 0x00u, 0u);
        } else {
            for (uint16_t i = 0u; i < len; ++i)
                REG8(NMB_SASI_BUF_BASE + i) = inq[i];
            sasi_send_resp(2u, len, 0x00u, 0u);
        }
    } else if (op == 0x1Au) {
        /* MODE SENSE(6) with 8-byte block descriptor. */
        uint8_t ms[12];
        ms[0]  = 11u;
        ms[1]  = 0u;
        ms[2]  = 0u;
        ms[3]  = 8u;
        ms[4]  = 0u;
        ms[5]  = (uint8_t)(lun_secs >> 16);
        ms[6]  = (uint8_t)(lun_secs >> 8);
        ms[7]  = (uint8_t)(lun_secs);
        ms[8]  = 0u;
        ms[9]  = 0x00u;
        ms[10] = 0x02u;
        ms[11] = 0x00u;
        uint16_t len = (cdb[4] < 12u) ? (uint16_t)cdb[4] : 12u;
        if (len == 0u) {
            sasi_send_resp(4u, 0u, 0x00u, 0u);
        } else {
            for (uint16_t i = 0u; i < len; ++i)
                REG8(NMB_SASI_BUF_BASE + i) = ms[i];
            sasi_send_resp(2u, len, 0x00u, 0u);
        }
    } else if (op == 0x25u) {
        /* READ CAPACITY(10) */
        uint32_t last = lun_secs - 1u;
        REG8(NMB_SASI_BUF_BASE + 0u) = (uint8_t)(last >> 24);
        REG8(NMB_SASI_BUF_BASE + 1u) = (uint8_t)(last >> 16);
        REG8(NMB_SASI_BUF_BASE + 2u) = (uint8_t)(last >> 8);
        REG8(NMB_SASI_BUF_BASE + 3u) = (uint8_t)(last);
        REG8(NMB_SASI_BUF_BASE + 4u) = 0x00u;
        REG8(NMB_SASI_BUF_BASE + 5u) = 0x00u;
        REG8(NMB_SASI_BUF_BASE + 6u) = 0x02u;
        REG8(NMB_SASI_BUF_BASE + 7u) = 0x00u;
        sasi_send_resp(2u, 8u, 0x00u, 0u);
    } else if (op == 0x37u) {
        /* READ DEFECT DATA(10): return empty 4-byte defect header. */
        uint16_t alloc_len = (uint16_t)(((uint16_t)cdb[7] << 8) | cdb[8]);
        REG8(NMB_SASI_BUF_BASE + 0u) = 0x00u;
        REG8(NMB_SASI_BUF_BASE + 1u) = (uint8_t)(cdb[2] & 0x1Fu);
        REG8(NMB_SASI_BUF_BASE + 2u) = 0x00u;
        REG8(NMB_SASI_BUF_BASE + 3u) = 0x00u;
        sasi_sense_key = 0u;
        if (alloc_len == 0u)
            sasi_send_resp(4u, 0u, 0x00u, 0u);
        else
            sasi_send_resp(2u, (alloc_len < 4u) ? alloc_len : 4u, 0x00u, 0u);
    } else {
        /* Handle RM BIOS 0xA109 drive-parameter DATA_OUT opcodes. */
        uint16_t dlen = sasi_bios_init_param_len(lun_base, op, (op == 0x10u) ? 8u : 0u);
        if (dlen > 0u) {
            sasi_is_write  = 1u;
            sasi_data_mode = 1u;
            sasi_rem_blks  = 0u;
            sasi_sense_key = 0u;
            sasi_send_resp(3u, dlen, 0x00u, 0u);
        } else {
            sasi_send_resp(4u, 0u, 0x00u, 0u);
        }
    }
}

static void serve_sasi_data(void)
{
    if (sasi_data_mode == 1u) {
        /* Discard DATA_OUT parameter bytes and return GOOD status. */
        sasi_data_mode = 0u;
        sasi_send_resp(4u, 0u, 0x00u, 0u);
        return;
    }
    if (sasi_data_mode == 2u) {
        /* Store Xebec 0x0F diagnostic sector buffer. */
        sasi_store_buf_to_sector(SASI_DIAG_BUF_DDR, 0u);
        sasi_data_mode = 0u;
        sasi_send_resp(4u, 0u, 0x00u, 0u);
        return;
    }
    if (sasi_is_write) {
        sasi_store_buf_to_sector(sasi_cur_base, sasi_cur_lba);
        sasi_cur_lba++;
        if (sasi_rem_blks > 0u)
            sasi_rem_blks--;
        if (sasi_rem_blks > 0u)
            sasi_send_resp(3u, 512u, 0x00u, 1u);
        else
            sasi_send_resp(4u, 0u, 0x00u, 0u);
    } else {
        if (sasi_rem_blks > 0u) {
            sasi_load_sector_to_buf(sasi_cur_base, sasi_cur_lba);
            sasi_cur_lba++;
            sasi_rem_blks--;
            sasi_send_resp(2u, 512u, 0x00u, (sasi_rem_blks > 0u) ? 1u : 0u);
        } else {
            sasi_send_resp(4u, 0u, 0x00u, 0u);
        }
    }
}

void blk_poll(void)
{
    uint32_t st = NMB_STAT;
    if (st & NMB_STAT_FDC_REQ)
        serve_fdc(st);
    if (st & NMB_STAT_SASI_CDB)
        serve_sasi_cdb();
    else if (st & NMB_STAT_SASI_DAT)
        serve_sasi_data();
}
