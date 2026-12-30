/* SPDX-License-Identifier: GPL-3.0-or-later */
/* PanoNimbus M5 Ethernet Networking (Marvell 88E1119R GMII/MII + MDIO)
 * Implements:
 *   - ARP + ICMP Echo (ping)
 *   - TFTP Server (UDP 69): push drvA.img / drvB.img / sasi.img / bios.rom directly into DDR2/BRAM
 *   - HTTP Server (TCP 80): GET /status (JSON) and PUT /drvA|/drvB|/sasi|/bios image upload
 *   - Z80-SIO Ch B Serial-over-UDP / RM-Net Bridge (UDP 6186) & Remote KVM/Control (UDP 6187) */

#include "regs.h"

#define ETH_TYPE_ARP   0x0806u
#define ETH_TYPE_IPV4  0x0800u
#define IP_PROTO_ICMP  1u
#define IP_PROTO_TCP   6u
#define IP_PROTO_UDP   17u

#define PORT_TFTP      69u
#define PORT_HTTP      80u
#define PORT_SIO_B     6186u
#define PORT_KVM_UDP   6187u
#define PORT_DHCP_S    67u
#define PORT_DHCP_C    68u

#define DHCP_XID       0x504E4D31u /* "PNM1" */
#define DHCP_COOKIE    0x63825363u

#define TFTP_OP_WRQ    2u
#define TFTP_OP_DATA   3u
#define TFTP_OP_ACK    4u
#define TFTP_OP_ERR    5u

enum {
    NET_READY = 0,
    NET_WAIT_LINK = 1,
    NET_LINK_SETTLE = 2,
    NET_DHCP_DISC = 3,
    NET_DHCP_REQ = 4
};

static uint8_t  g_rx_buf[1536];
static uint8_t  g_tx_buf[1536];

/* PHY Link & DHCP State */
static uint8_t  g_phy_found = 0u;
static uint8_t  g_phy_addr  = 1u;
static uint8_t  g_net_state = NET_READY;
static uint8_t  g_dhcp_offer_ip[4];
static uint8_t  g_dhcp_srv[4];
static uint32_t g_net_t_poll  = 0u;
static uint32_t g_net_t_state = 0u;
static uint32_t g_net_t_tx    = 0u;

/* TFTP Upload Session State */
enum { TFTP_TGT_NONE = 0, TFTP_TGT_DRVA = 1, TFTP_TGT_DRVB = 2, TFTP_TGT_SASI = 3, TFTP_TGT_BIOS = 4 };
static uint8_t  g_tftp_tgt       = TFTP_TGT_NONE;
static uint16_t g_tftp_blk       = 0u;
static uint32_t g_tftp_bytes     = 0u;
static uint16_t g_tftp_peer_port = 0u;
static char     g_tftp_name[24];

/* Z80-SIO Ch B UDP Peer State */
static uint8_t  g_siob_peer_valid = 0u;
static uint8_t  g_siob_peer_mac[6];
static uint8_t  g_siob_peer_ip[4];
static uint16_t g_siob_peer_port = 0u;

/* Lightweight 4-Slot TCP HTTP Server State */
#define TCP_SLOTS       4u
#define HTTP_REQ_NONE   0u
#define HTTP_REQ_PUT    1u
#define HTTP_REQ_UART   2u
#define HTTP_SEG_MAX    1200u
#define HTTP_UART_MAX   256u
#define HTTP_UART_CHUNK 1024u

typedef struct {
    uint8_t  peer_mac[6];
    uint8_t  peer_ip[4];
    uint8_t  state;    /* 0=FREE, 1=ESTABLISHED */
    uint8_t  req_kind; /* HTTP_REQ_* */
    uint8_t  put_tgt;
    uint8_t  pad;
    uint16_t peer_port;
    uint16_t pad2;
    uint32_t seq;
    uint32_t ack;
    uint32_t body_len;
    uint32_t body_got;
    uint32_t last_us;
} tcp_conn_t;

static tcp_conn_t g_tcp_conns[TCP_SLOTS];
static uint32_t   g_tcp_isn = 0x18600100u;

static uint16_t rd_be16(const uint8_t *p) { return (uint16_t)(((uint16_t)p[0] << 8) | p[1]); }
static uint32_t rd_be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}
static void wr_be16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static void wr_be32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);  p[3] = (uint8_t)v;
}

static void mem_cp(uint8_t *dst, const uint8_t *src, uint32_t n)
{
    for (uint32_t i = 0u; i < n; ++i) dst[i] = src[i];
}

static int str_starts(const uint8_t *s, uint32_t n, const char *pfx)
{
    for (uint32_t i = 0u; pfx[i]; ++i) {
        if (i >= n) return 0;
        uint8_t a = s[i];
        uint8_t b = (uint8_t)pfx[i];
        if (a >= 'A' && a <= 'Z') a = (uint8_t)(a + 32u);
        if (b >= 'A' && b <= 'Z') b = (uint8_t)(b + 32u);
        if (a != b) return 0;
    }
    return 1;
}

static uint32_t fmt_u32(char *dst, uint32_t v)
{
    char tmp[10];
    uint32_t n = 0u;
    if (v == 0u) {
        dst[0] = '0';
        return 1u;
    }
    while (v > 0u) {
        tmp[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    }
    for (uint32_t i = 0u; i < n; ++i)
        dst[i] = tmp[n - 1u - i];
    return n;
}

static uint32_t app_str(uint8_t *dst, uint32_t pos, const char *s)
{
    while (*s)
        dst[pos++] = (uint8_t)(*s++);
    return pos;
}

static void uart_put_u32(uint32_t v)
{
    char buf[11];
    uint32_t n = fmt_u32(buf, v);
    buf[n] = '\0';
    uart_puts(buf);
}

static uint32_t parse_u32(const uint8_t *s, uint32_t n)
{
    uint32_t v = 0u;
    for (uint32_t i = 0u; i < n; ++i) {
        if (s[i] < '0' || s[i] > '9')
            break;
        v = v * 10u + (uint32_t)(s[i] - '0');
    }
    return v;
}

static int find_hdr_end(const uint8_t *pay, uint16_t plen)
{
    for (uint16_t i = 0u; i + 3u < plen; ++i) {
        if (pay[i] == '\r' && pay[i + 1u] == '\n' &&
            pay[i + 2u] == '\r' && pay[i + 3u] == '\n')
            return (int)(i + 4u);
    }
    return -1;
}

static uint32_t parse_content_length(const uint8_t *hdr, uint32_t hlen)
{
    for (uint32_t i = 0u; i + 15u < hlen; ++i) {
        if ((i == 0u || hdr[i - 1u] == '\n') &&
            str_starts(hdr + i, hlen - i, "content-length:")) {
            uint32_t j = i + 15u;
            while (j < hlen && (hdr[j] == ' ' || hdr[j] == '\t'))
                ++j;
            return parse_u32(hdr + j, hlen - j);
        }
    }
    return 0u;
}

static uint16_t ip_csum(const uint8_t *p, uint32_t len, uint32_t seed)
{
    uint32_t sum = seed;
    for (uint32_t i = 0u; i + 1u < len; i += 2u)
        sum += ((uint32_t)p[i] << 8) | p[i + 1u];
    if (len & 1u)
        sum += ((uint32_t)p[len - 1u] << 8);
    while (sum >> 16)
        sum = (sum & 0xFFFFu) + (sum >> 16);
    return (uint16_t)(~sum);
}

static int eth_rx(uint8_t *buf, uint16_t max_len)
{
    if ((ETH_STATUS & ETH_STAT_RX_AVAIL) == 0u)
        return 0;
    uint16_t flen = (uint16_t)(ETH_RX_LEN & 0x7FFu);
    if (flen == 0u) {
        ETH_RX_POP = 1u;
        return 0;
    }
    uint16_t take = (flen > max_len) ? max_len : flen;
    uint16_t words = (uint16_t)((take + 3u) >> 2);
    for (uint16_t w = 0u; w < words; ++w) {
        uint32_t v = REG32(ETH_BUF_BASE + ((uint32_t)w << 2));
        uint16_t b = (uint16_t)(w << 2);
        if (b + 0u < take) buf[b + 0u] = (uint8_t)(v);
        if (b + 1u < take) buf[b + 1u] = (uint8_t)(v >> 8);
        if (b + 2u < take) buf[b + 2u] = (uint8_t)(v >> 16);
        if (b + 3u < take) buf[b + 3u] = (uint8_t)(v >> 24);
    }
    ETH_RX_POP = 1u;
    return (int)take;
}

static void eth_tx(const uint8_t *buf, uint16_t len)
{
    if (len < 60u) {
        for (uint16_t i = len; i < 60u; ++i) g_tx_buf[i] = 0u;
        len = 60u;
    }
    if (len > 1514u)
        len = 1514u;
    uint32_t t0 = SYS_TIME_LO;
    while ((ETH_STATUS & ETH_STAT_TX_READY) == 0u) {
        if ((uint32_t)(SYS_TIME_LO - t0) > 100000u)
            return;
    }
    uint16_t words = (uint16_t)((len + 3u) >> 2);
    for (uint16_t w = 0u; w < words; ++w) {
        uint16_t b = (uint16_t)(w << 2);
        uint32_t v = ((b + 0u < len) ? (uint32_t)buf[b + 0u] : 0u)
                   | ((b + 1u < len) ? ((uint32_t)buf[b + 1u] << 8)  : 0u)
                   | ((b + 2u < len) ? ((uint32_t)buf[b + 2u] << 16) : 0u)
                   | ((b + 3u < len) ? ((uint32_t)buf[b + 3u] << 24) : 0u);
        REG32(ETH_BUF_BASE + ((uint32_t)w << 2)) = v;
    }
    ETH_TX_PUSH = len;
}

static void send_ipv4_hdr(const uint8_t dst_mac[6], const uint8_t dst_ip[4],
                          uint8_t proto, uint16_t payload_len)
{
    mem_cp(g_tx_buf + 0u, dst_mac, 6u);
    mem_cp(g_tx_buf + 6u, g_pn.mac, 6u);
    wr_be16(g_tx_buf + 12u, ETH_TYPE_IPV4);

    uint8_t *ip = g_tx_buf + 14u;
    ip[0] = 0x45u; ip[1] = 0u;
    wr_be16(ip + 2u, (uint16_t)(20u + payload_len));
    wr_be16(ip + 4u, 0x1860u);
    wr_be16(ip + 6u, 0x4000u);
    ip[8] = 64u; ip[9] = proto;
    ip[10] = 0u; ip[11] = 0u;
    mem_cp(ip + 12u, g_pn.ip, 4u);
    mem_cp(ip + 16u, dst_ip, 4u);
    wr_be16(ip + 10u, ip_csum(ip, 20u, 0u));
}

static void send_udp(const uint8_t dst_mac[6], const uint8_t dst_ip[4],
                     uint16_t src_port, uint16_t dst_port,
                     const uint8_t *data, uint16_t len)
{
    if (len > 1472u) len = 1472u;
    send_ipv4_hdr(dst_mac, dst_ip, IP_PROTO_UDP, (uint16_t)(8u + len));
    uint8_t *udp = g_tx_buf + 34u;
    wr_be16(udp + 0u, src_port);
    wr_be16(udp + 2u, dst_port);
    wr_be16(udp + 4u, (uint16_t)(8u + len));
    wr_be16(udp + 6u, 0u); /* Optional IPv4 UDP checksum = 0 */
    if (data && len > 0u)
        mem_cp(udp + 8u, data, len);
    eth_tx(g_tx_buf, (uint16_t)(42u + len));
}

static void send_tcp_hdr_inplace(const uint8_t dst_mac[6], const uint8_t dst_ip[4],
                                 uint16_t src_port, uint16_t dst_port,
                                 uint32_t seq, uint32_t ack, uint8_t flags,
                                 uint16_t len)
{
    uint16_t tlen = (uint16_t)(20u + len);
    send_ipv4_hdr(dst_mac, dst_ip, IP_PROTO_TCP, tlen);
    uint8_t *tcp = g_tx_buf + 34u;
    wr_be16(tcp + 0u, src_port);
    wr_be16(tcp + 2u, dst_port);
    wr_be32(tcp + 4u, seq);
    wr_be32(tcp + 8u, ack);
    tcp[12] = 0x50u; /* Data offset = 5 (20 B) */
    tcp[13] = flags;
    wr_be16(tcp + 14u, 4096u);
    wr_be16(tcp + 16u, 0u);
    wr_be16(tcp + 18u, 0u);

    /* TCP pseudo-header + segment checksum */
    uint32_t psum = ((uint32_t)g_pn.ip[0] << 8) | g_pn.ip[1];
    psum += ((uint32_t)g_pn.ip[2] << 8) | g_pn.ip[3];
    psum += ((uint32_t)dst_ip[0] << 8) | dst_ip[1];
    psum += ((uint32_t)dst_ip[2] << 8) | dst_ip[3];
    psum += (uint32_t)IP_PROTO_TCP + (uint32_t)tlen;
    wr_be16(tcp + 16u, ip_csum(tcp, tlen, psum));
    eth_tx(g_tx_buf, (uint16_t)(34u + tlen));
}

static void send_tcp(const uint8_t dst_mac[6], const uint8_t dst_ip[4],
                     uint16_t src_port, uint16_t dst_port,
                     uint32_t seq, uint32_t ack, uint8_t flags,
                     const uint8_t *data, uint16_t len)
{
    if (len > 1400u) len = 1400u;
    if (data && len > 0u)
        mem_cp(g_tx_buf + 54u, data, len);
    send_tcp_hdr_inplace(dst_mac, dst_ip, src_port, dst_port, seq, ack, flags, len);
}

static void send_http_resp(tcp_conn_t *c, const uint8_t *hdr, uint32_t hdr_len,
                           const uint8_t *body, uint32_t body_len)
{
    uint32_t total = hdr_len + body_len;
    uint32_t pos = 0u;
    while (pos < total) {
        uint32_t rem = total - pos;
        uint16_t chunk = (rem > HTTP_SEG_MAX) ? HTTP_SEG_MAX : (uint16_t)rem;
        uint8_t *out = g_tx_buf + 54u;
        for (uint16_t i = 0u; i < chunk; ++i) {
            uint32_t idx = pos + i;
            out[i] = (idx < hdr_len) ? hdr[idx] : body[idx - hdr_len];
        }
        uint8_t last = ((pos + chunk) >= total) ? 1u : 0u;
        send_tcp_hdr_inplace(c->peer_mac, c->peer_ip, PORT_HTTP, c->peer_port,
                             c->seq, c->ack, last ? 0x19u : 0x18u, chunk);
        c->seq += chunk;
        pos += chunk;
        if (!last)
            delay_us(200u);
    }
    if (total == 0u)
        send_tcp_hdr_inplace(c->peer_mac, c->peer_ip, PORT_HTTP, c->peer_port,
                             c->seq, c->ack, 0x11u, 0u);
    c->seq += 1u;
    c->state = 0u;
    c->req_kind = HTTP_REQ_NONE;
    c->put_tgt = 0u;
}

static const char g_console_html[] =
    "<!DOCTYPE html><html lang=\"en\"><head><meta charset=\"utf-8\">"
    "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
    "<title>PanoNimbus Console</title>"
    "<link rel=\"stylesheet\" href=\"https://cdn.jsdelivr.net/npm/@xterm/xterm@5.5.0/css/xterm.css\">"
    "<style>"
    "*{box-sizing:border-box}"
    "body{margin:0;background:#0d1017;color:#e6edf3;font:13px ui-monospace,Menlo,monospace;display:flex;flex-direction:column;height:100vh}"
    ".bar{display:flex;flex-wrap:wrap;align-items:center;gap:6px;padding:8px 10px;background:#161b22;border-bottom:1px solid #30363d}"
    ".pill{padding:2px 8px;border:1px solid #30363d;border-radius:10px;font-size:11px;color:#8b949e}"
    ".pill.ok{border-color:#238636;color:#3fb950}"
    "button{background:#0d1017;color:#e6edf3;border:1px solid #30363d;border-radius:4px;padding:3px 8px;font:12px inherit;cursor:pointer}"
    "button:hover{border-color:#58a6ff}"
    "label{display:inline-flex;align-items:center;gap:4px;font-size:12px;user-select:none}"
    "#wrap{flex:1;min-height:0;padding:6px;display:flex;flex-direction:column}"
    "#term{flex:1;min-height:0}"
    "#fb{display:none;flex:1;flex-direction:column;gap:6px}"
    "#fblog{flex:1;margin:0;padding:8px;overflow:auto;background:#090c10;border:1px solid #30363d;white-space:pre-wrap;word-break:break-all}"
    "#fbrow{display:flex;gap:6px}#fbin{flex:1;background:#090c10;color:#e6edf3;border:1px solid #30363d;padding:4px 8px;font:inherit}"
    "</style></head><body>"
    "<div class=\"bar\"><strong>PanoNimbus Console</strong>"
    "<span id=\"st\" class=\"pill\">connecting</span>"
    "<button onclick=\"tx('~?')\">Status ~?</button>"
    "<button onclick=\"tx('~m')\">OSD ~m</button>"
    "<button onclick=\"tx('~t')\">Speed ~t</button>"
    "<button onclick=\"tx('~d')\">RAMDisk ~d</button>"
    "<button onclick=\"tx('~s')\">Save ~s</button>"
    "<button onclick=\"tx('~r')\">Reset ~r</button>"
    "<label><input id=\"echo\" type=\"checkbox\">Local Echo</label>"
    "<button onclick=\"clr()\">Clear</button></div>"
    "<div id=\"wrap\"><div id=\"term\"></div>"
    "<div id=\"fb\"><pre id=\"fblog\"></pre>"
    "<div id=\"fbrow\"><input id=\"fbin\" placeholder=\"UART cmd (e.g. ~?)\" autocomplete=\"off\">"
    "<button onclick=\"fbsend()\">Send</button></div></div></div>"
    "<script src=\"https://cdn.jsdelivr.net/npm/@xterm/xterm@5.5.0/lib/xterm.js\"></script>"
    "<script>"
    "let seq=0,q=[],busy=false,term=null,pt=null;"
    "const st=document.getElementById('st'),ec=document.getElementById('echo'),"
    "fb=document.getElementById('fb'),fl=document.getElementById('fblog'),fi=document.getElementById('fbin');"
    "function wr(s){if(term)term.write(s);else{fl.textContent+=s;if(fl.textContent.length>65536)fl.textContent=fl.textContent.slice(-65536);fl.scrollTop=fl.scrollHeight;}}"
    "function clr(){if(term)term.clear();else fl.textContent='';}"
    "function tx(s){if(!s)return;if(ec.checked)wr(s);q.push(s);pump();}"
    "async function pump(){if(busy||!q.length)return;busy=true;"
    "try{while(q.length){const s=q.shift();await fetch('/uart',{method:'POST',headers:{'Content-Type':'text/plain'},body:s});}"
    "poll(true);}catch(e){}finally{busy=false;}}"
    "async function poll(once){if(pt){clearTimeout(pt);pt=null;}"
    "try{const r=await fetch('/uart?since='+seq,{cache:'no-store'});"
    "if(r.ok){const ns=r.headers.get('X-Seq');if(ns!==null)seq=parseInt(ns,10)||seq;"
    "const t=await r.text();if(t)wr(t);}}catch(e){}"
    "if(!once||!pt)pt=setTimeout(()=>poll(false),200);}"
    "function fbsend(){tx(fi.value);fi.value='';fi.focus();}"
    "fi.addEventListener('keydown',e=>{if(e.key==='Enter'){e.preventDefault();fbsend();}});"
    "if(window.Terminal){term=new Terminal({cursorBlink:true,convertEol:false,fontFamily:'ui-monospace,Menlo,monospace',fontSize:13,theme:{background:'#090c10',foreground:'#c9d1d9'}});"
    "term.open(document.getElementById('term'));term.onData(tx);term.focus();}"
    "else{document.getElementById('term').style.display='none';fb.style.display='flex';}"
    "fetch('/status',{cache:'no-store'}).then(r=>r.json()).then(d=>{st.textContent=d.product+' '+d.video+' '+d.ramdisk_mb+'MB';st.className='pill ok';}).catch(()=>{});"
    "poll(false);"
    "</script></body></html>\n";

static void commit_uploaded_image(uint8_t tgt, uint32_t byte_len)
{
    if (byte_len == 0u)
        return;
    if (tgt == TFTP_TGT_DRVA || tgt == TFTP_TGT_DRVB) {
        const char *nm = g_tftp_name[0] ? g_tftp_name : "NET.IMG";
        blk_mount_floppy_from_buf((tgt == TFTP_TGT_DRVA) ? 0u : 1u,
                                  (const uint8_t *)(uintptr_t)DDR2_STAGING,
                                  byte_len, nm);
        uart_puts((tgt == TFTP_TGT_DRVA) ? "[NET] Mounted drvA (" : "[NET] Mounted drvB (");
        uart_puts(nm);
        uart_puts(", ");
        uart_put_u32(byte_len);
        uart_puts(" B)\n");
    } else if (tgt == TFTP_TGT_SASI) {
        blk_mount_sasi_from_ddr2(byte_len);
        uart_puts("[NET] Mounted SASI HD (");
        uart_put_u32(byte_len);
        uart_puts(" B)\n");
    } else if (tgt == TFTP_TGT_BIOS && byte_len <= 65536u) {
        NMB_CTRL |= NMB_CTRL_HOLD_RST;
        uint32_t words = (byte_len + 3u) >> 2;
        for (uint32_t w = 0u; w < words; ++w) {
#ifdef TARGET_G1
            REG32(NMB_BIOS_DDR + (w << 2)) = REG32(DDR2_STAGING + (w << 2));
#else
            NMB_ROM_WORD(w) = REG32(DDR2_STAGING + (w << 2));
#endif
        }
        nmb_reset_pulse();
        uart_puts("[NET] Loaded custom BIOS via Ethernet\n");
    }
    kvm_osd_redraw();
}

static void store_upload_bytes(uint8_t tgt, uint32_t off, const uint8_t *data, uint32_t len)
{
    uint32_t base = (tgt == TFTP_TGT_SASI) ? DDR2_RAMDISK : DDR2_STAGING;
    uint32_t max_len = (tgt == TFTP_TGT_SASI) ? RAMDISK_BYTES : DDR2_STAGING_MAX;
    for (uint32_t i = 0u; i < len && (off + i) < max_len; ++i) {
        uint32_t a = base + off + i;
        uint32_t w = REG32(a & ~3u);
        uint32_t sh = (a & 3u) << 3;
        w = (w & ~(0xFFu << sh)) | ((uint32_t)data[i] << sh);
        REG32(a & ~3u) = w;
    }
}

static void handle_tftp(const uint8_t src_mac[6], const uint8_t src_ip[4],
                        uint16_t src_port, const uint8_t *pay, uint16_t plen)
{
    if (plen < 4u) return;
    uint16_t op = rd_be16(pay);
    uint8_t ack[4];
    wr_be16(ack + 0u, TFTP_OP_ACK);

    if (op == TFTP_OP_WRQ) {
        const uint8_t *fn = pay + 2u;
        uint16_t fn_len = (uint16_t)(plen - 2u);
        uint16_t fn_nul = 0u;
        while (fn_nul < fn_len && fn[fn_nul] != 0u)
            ++fn_nul;
        /* Strip leading slashes for target matching */
        while (fn_nul > 0u && *fn == '/') {
            ++fn;
            --fn_nul;
        }
        /* Save basename (up to 23 chars) for OSD & logs */
        uint16_t bstart = 0u;
        for (uint16_t i = 0u; i < fn_nul; ++i) {
            if (fn[i] == '/')
                bstart = (uint16_t)(i + 1u);
        }
        uint16_t k = 0u;
        for (uint16_t i = bstart; i < fn_nul && k < 23u; ++i)
            g_tftp_name[k++] = (char)fn[i];
        g_tftp_name[k] = '\0';

        if (str_starts(fn, fn_nul, "drva") || str_starts(fn, fn_nul, "floppya"))
            g_tftp_tgt = TFTP_TGT_DRVA;
        else if (str_starts(fn, fn_nul, "drvb") || str_starts(fn, fn_nul, "floppyb"))
            g_tftp_tgt = TFTP_TGT_DRVB;
        else if (str_starts(fn, fn_nul, "sasi") || str_starts(fn, fn_nul, "hd"))
            g_tftp_tgt = TFTP_TGT_SASI;
        else if (str_starts(fn, fn_nul, "bios"))
            g_tftp_tgt = TFTP_TGT_BIOS;
        else
            g_tftp_tgt = TFTP_TGT_DRVA;

        g_tftp_blk       = 0u;
        g_tftp_bytes     = 0u;
        g_tftp_peer_port = src_port;
        uart_puts("[NET] TFTP WRQ ");
        uart_puts(g_tftp_name[0] ? g_tftp_name : "NET.IMG");
        uart_puts("\n");
        wr_be16(ack + 2u, 0u);
        send_udp(src_mac, src_ip, PORT_TFTP, src_port, ack, 4u);
    } else if (op == TFTP_OP_DATA && g_tftp_tgt != TFTP_TGT_NONE && src_port == g_tftp_peer_port) {
        uint16_t blk = rd_be16(pay + 2u);
        uint16_t dlen = (uint16_t)(plen - 4u);
        if (blk == (uint16_t)(g_tftp_blk + 1u)) {
            store_upload_bytes(g_tftp_tgt, g_tftp_bytes, pay + 4u, dlen);
            g_tftp_bytes += dlen;
            g_tftp_blk = blk;
        }
        wr_be16(ack + 2u, blk);
        send_udp(src_mac, src_ip, PORT_TFTP, src_port, ack, 4u);
        if (blk == g_tftp_blk && dlen < 512u) {
            uint8_t tgt = g_tftp_tgt;
            uint32_t tot = g_tftp_bytes;
            g_tftp_tgt = TFTP_TGT_NONE;
            commit_uploaded_image(tgt, tot);
        }
    }
}

static void handle_udp(const uint8_t src_mac[6], const uint8_t src_ip[4],
                       const uint8_t *udp, uint16_t ulen)
{
    if (ulen < 8u) return;
    uint16_t sport = rd_be16(udp + 0u);
    uint16_t dport = rd_be16(udp + 2u);
    uint16_t len   = rd_be16(udp + 4u);
    if (len < 8u || len > ulen) return;
    const uint8_t *pay = udp + 8u;
    uint16_t plen = (uint16_t)(len - 8u);

    if (dport == PORT_TFTP) {
        handle_tftp(src_mac, src_ip, sport, pay, plen);
    } else if (dport == PORT_SIO_B) {
        /* Z80-SIO Channel B Serial-over-UDP / RM-Net Bridge */
        mem_cp(g_siob_peer_mac, src_mac, 6u);
        mem_cp(g_siob_peer_ip,  src_ip,  4u);
        g_siob_peer_port  = sport;
        g_siob_peer_valid = 1u;
        for (uint16_t i = 0u; i < plen; ++i) {
            if ((NMB_STAT & NMB_STAT_CHB_FULL) == 0u)
                NMB_CHB_DATA = pay[i];
        }
        /* Echo confirmation or forward pending TX immediately */
        send_udp(src_mac, src_ip, PORT_SIO_B, sport, pay, plen);
    } else if (dport == PORT_KVM_UDP) {
        if (str_starts(pay, plen, "OSD")) {
            g_pn.osd_visible ^= 1u;
            /* Draw the first frame before enabling OSD output. */
            if (g_pn.osd_visible)
                kvm_osd_redraw();
            nmb_apply_ctrl();
        } else if (str_starts(pay, plen, "RST")) {
            nmb_reset_pulse();
        }
        static const uint8_t ok_msg[2] = {'O', 'K'};
        send_udp(src_mac, src_ip, PORT_KVM_UDP, sport, ok_msg, 2u);
    }
}

static int ip_eq(const uint8_t a[4], const uint8_t b[4])
{
    return a[0] == b[0] && a[1] == b[1] && a[2] == b[2] && a[3] == b[3];
}

static tcp_conn_t *tcp_find_conn(const uint8_t ip[4], uint16_t port)
{
    for (uint32_t i = 0u; i < TCP_SLOTS; ++i) {
        if (g_tcp_conns[i].state != 0u &&
            g_tcp_conns[i].peer_port == port &&
            ip_eq(g_tcp_conns[i].peer_ip, ip))
            return &g_tcp_conns[i];
    }
    return 0;
}

static tcp_conn_t *tcp_alloc_conn(const uint8_t ip[4], uint16_t port, uint32_t now)
{
    tcp_conn_t *c = tcp_find_conn(ip, port);
    if (c)
        return c;
    for (uint32_t i = 0u; i < TCP_SLOTS; ++i) {
        if (g_tcp_conns[i].state == 0u)
            return &g_tcp_conns[i];
    }
    for (uint32_t i = 0u; i < TCP_SLOTS; ++i) {
        uint32_t ttl = (g_tcp_conns[i].req_kind == HTTP_REQ_PUT) ? 30000000u : 5000000u;
        if ((uint32_t)(now - g_tcp_conns[i].last_us) >= ttl)
            return &g_tcp_conns[i];
    }
    uint32_t oldest = 0u;
    uint32_t max_age = 0u;
    for (uint32_t i = 0u; i < TCP_SLOTS; ++i) {
        uint32_t age = (uint32_t)(now - g_tcp_conns[i].last_us);
        if (age >= max_age) {
            max_age = age;
            oldest = i;
        }
    }
    return &g_tcp_conns[oldest];
}

static void http_send_uart_chunk(tcp_conn_t *c, uint32_t since)
{
    /* Read body directly into g_tx_buf[54 + 200..] to avoid stack bloat on G1 */
    uint8_t *out = g_tx_buf + 54u;
    uint32_t next_seq = since;
    uint16_t n = console_tx_read(since, out + 200u, HTTP_UART_CHUNK, &next_seq);

    uint32_t hlen = 0u;
    hlen = app_str(out, hlen,
                   "HTTP/1.1 200 OK\r\n"
                   "Content-Type: text/plain; charset=utf-8\r\n"
                   "Cache-Control: no-store\r\n"
                   "Connection: close\r\n"
                   "X-Seq: ");
    hlen += fmt_u32((char *)(out + hlen), next_seq);
    hlen = app_str(out, hlen, "\r\nContent-Length: ");
    hlen += fmt_u32((char *)(out + hlen), n);
    hlen = app_str(out, hlen, "\r\n\r\n");

    for (uint16_t i = 0u; i < n; ++i)
        out[hlen + i] = out[200u + i];

    uint16_t tot = (uint16_t)(hlen + n);
    send_tcp_hdr_inplace(c->peer_mac, c->peer_ip, PORT_HTTP, c->peer_port,
                         c->seq, c->ack, 0x19u, tot);
    c->seq += tot + 1u;
    c->state = 0u;
    c->req_kind = HTTP_REQ_NONE;
}

static void http_send_status(tcp_conn_t *c)
{
    static const char hdr_p1[] =
        "HTTP/1.0 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\n\r\n"
#ifdef TARGET_G1
        "{\"product\":\"PanoNimbus-G1\",\"video\":\"1280x1024\",\"ramdisk_mb\":24,\"ramdisk_mode\":\"";
#else
        "{\"product\":\"PanoNimbus\",\"video\":\"1280x1024\",\"ramdisk_mb\":64,\"ramdisk_mode\":\"";
#endif
    uint8_t *out = g_tx_buf + 54u;
    uint32_t rlen = 0u;
    rlen = app_str(out, rlen, hdr_p1);
#ifdef TARGET_G1
    rlen = app_str(out, rlen, g_pn.ramdisk_mode ? "1x24M" : "2x12M");
#else
    rlen = app_str(out, rlen, g_pn.ramdisk_mode ? "1x64M" : "2x32M");
#endif
    rlen = app_str(out, rlen, "\",\"fpu_8087\":");
    out[rlen++] = g_pn.fpu_en ? '1' : '0';
    rlen = app_str(out, rlen, ",\"ibm_util\":");
    out[rlen++] = g_pn.util_en ? '1' : '0';
    rlen = app_str(out, rlen, ",\"status\":\"ok\"}\n");
    send_tcp_hdr_inplace(c->peer_mac, c->peer_ip, PORT_HTTP, c->peer_port,
                         c->seq, c->ack, 0x19u, (uint16_t)rlen);
    c->seq += rlen + 1u;
    c->state = 0u;
    c->req_kind = HTTP_REQ_NONE;
}

static void http_send_204(tcp_conn_t *c)
{
    static const char r[] =
        "HTTP/1.1 204 No Content\r\nCache-Control: no-store\r\n"
        "Connection: close\r\nContent-Length: 0\r\n\r\n";
    uint16_t len = (uint16_t)(sizeof(r) - 1u);
    send_tcp(c->peer_mac, c->peer_ip, PORT_HTTP, c->peer_port,
             c->seq, c->ack, 0x19u, (const uint8_t *)r, len);
    c->seq += len + 1u;
    c->state = 0u;
    c->req_kind = HTTP_REQ_NONE;
}

static void http_send_404(tcp_conn_t *c)
{
    static const char r[] =
        "HTTP/1.1 404 Not Found\r\nContent-Type: text/plain\r\n"
        "Connection: close\r\nContent-Length: 10\r\n\r\nNot Found\n";
    uint16_t len = (uint16_t)(sizeof(r) - 1u);
    send_tcp(c->peer_mac, c->peer_ip, PORT_HTTP, c->peer_port,
             c->seq, c->ack, 0x19u, (const uint8_t *)r, len);
    c->seq += len + 1u;
    c->state = 0u;
    c->req_kind = HTTP_REQ_NONE;
}

static void http_consume_uart_body(tcp_conn_t *c, const uint8_t *data, uint32_t len)
{
    for (uint32_t i = 0u; i < len && c->body_got < c->body_len; ++i) {
        if (c->body_got < HTTP_UART_MAX)
            console_rx_push(data[i]);
        c->body_got++;
    }
    if (c->body_got >= c->body_len)
        http_send_204(c);
    else
        send_tcp_hdr_inplace(c->peer_mac, c->peer_ip, PORT_HTTP, c->peer_port,
                             c->seq, c->ack, 0x10u, 0u);
}

static void handle_tcp(const uint8_t src_mac[6], const uint8_t src_ip[4],
                       const uint8_t *tcp, uint16_t tlen)
{
    if (tlen < 20u) return;
    uint16_t sport = rd_be16(tcp + 0u);
    uint16_t dport = rd_be16(tcp + 2u);
    if (dport != PORT_HTTP) return;

    uint32_t seq   = rd_be32(tcp + 4u);
    uint8_t  doff  = (uint8_t)((tcp[12] >> 4) * 4u);
    uint8_t  flags = tcp[13];
    if (doff < 20u || doff > tlen) return;
    const uint8_t *pay = tcp + doff;
    uint16_t plen = (uint16_t)(tlen - doff);
    uint32_t now = SYS_TIME_LO;

    if (flags & 0x04u) { /* RST */
        tcp_conn_t *c = tcp_find_conn(src_ip, sport);
        if (c) {
            c->state = 0u;
            c->req_kind = HTTP_REQ_NONE;
            c->put_tgt = 0u;
        }
        return;
    }
    if (flags & 0x02u) { /* SYN */
        tcp_conn_t *c = tcp_alloc_conn(src_ip, sport, now);
        mem_cp(c->peer_mac, src_mac, 6u);
        mem_cp(c->peer_ip,  src_ip,  4u);
        c->peer_port = sport;
        c->seq       = g_tcp_isn;
        g_tcp_isn   += 0x10000u;
        c->ack       = seq + 1u;
        c->state     = 1u;
        c->req_kind  = HTTP_REQ_NONE;
        c->put_tgt   = 0u;
        c->body_len  = 0u;
        c->body_got  = 0u;
        c->last_us   = now;
        send_tcp_hdr_inplace(c->peer_mac, c->peer_ip, PORT_HTTP, c->peer_port,
                             c->seq, c->ack, 0x12u, 0u); /* SYN+ACK */
        c->seq += 1u;
        return;
    }

    tcp_conn_t *c = tcp_find_conn(src_ip, sport);
    if (!c)
        return;
    c->last_us = now;

    if (plen > 0u) {
        if (seq != c->ack) {
            /* Duplicate or out-of-order segment: re-ACK expected sequence */
            send_tcp_hdr_inplace(c->peer_mac, c->peer_ip, PORT_HTTP, c->peer_port,
                                 c->seq, c->ack, 0x10u, 0u);
            return;
        }
        c->ack = seq + plen;
        if (c->req_kind == HTTP_REQ_PUT) {
            store_upload_bytes(c->put_tgt, c->body_got, pay, plen);
            c->body_got += plen;
            send_tcp_hdr_inplace(c->peer_mac, c->peer_ip, PORT_HTTP, c->peer_port,
                                 c->seq, c->ack, 0x10u, 0u);
        } else if (c->req_kind == HTTP_REQ_UART) {
            http_consume_uart_body(c, pay, plen);
        } else if (str_starts(pay, plen, "GET ")) {
            const uint8_t *p = pay + 4u;
            uint32_t rem = (uint32_t)(plen - 4u);
            if (rem >= 2u && p[0] == '/' && (p[1] == ' ' || p[1] == '?')) {
                char hdr[160];
                uint32_t blen = (uint32_t)(sizeof(g_console_html) - 1u);
                uint32_t hlen = app_str((uint8_t *)hdr, 0u,
                                        "HTTP/1.1 200 OK\r\n"
                                        "Content-Type: text/html; charset=utf-8\r\n"
                                        "Cache-Control: no-store\r\n"
                                        "Connection: close\r\n"
                                        "Content-Length: ");
                hlen += fmt_u32(hdr + hlen, blen);
                hlen = app_str((uint8_t *)hdr, hlen, "\r\n\r\n");
                send_http_resp(c, (const uint8_t *)hdr, hlen,
                               (const uint8_t *)g_console_html, blen);
            } else if (rem >= 12u && str_starts(p, rem, "/index.html") &&
                       (p[11] == ' ' || p[11] == '?')) {
                char hdr[160];
                uint32_t blen = (uint32_t)(sizeof(g_console_html) - 1u);
                uint32_t hlen = app_str((uint8_t *)hdr, 0u,
                                        "HTTP/1.1 200 OK\r\n"
                                        "Content-Type: text/html; charset=utf-8\r\n"
                                        "Cache-Control: no-store\r\n"
                                        "Connection: close\r\n"
                                        "Content-Length: ");
                hlen += fmt_u32(hdr + hlen, blen);
                hlen = app_str((uint8_t *)hdr, hlen, "\r\n\r\n");
                send_http_resp(c, (const uint8_t *)hdr, hlen,
                               (const uint8_t *)g_console_html, blen);
            } else if (str_starts(p, rem, "/status")) {
                http_send_status(c);
            } else if (rem >= 6u && str_starts(p, rem, "/uart") &&
                       (p[5] == ' ' || p[5] == '?')) {
                uint32_t since = 0u;
                if (p[5] == '?') {
                    for (uint32_t i = 6u; i + 6u <= rem && p[i] != ' '; ++i) {
                        if (str_starts(p + i, rem - i, "since=")) {
                            since = parse_u32(p + i + 6u, rem - (i + 6u));
                            break;
                        }
                    }
                }
                http_send_uart_chunk(c, since);
            } else if (str_starts(p, rem, "/favicon.ico")) {
                http_send_204(c);
            } else {
                http_send_404(c);
            }
        } else if (str_starts(pay, plen, "POST /uart") &&
                   plen > 10u && (pay[10] == ' ' || pay[10] == '?')) {
            int h_end = find_hdr_end(pay, plen);
            if (h_end < 0) {
                http_send_204(c);
            } else {
                uint32_t cl = parse_content_length(pay, (uint32_t)h_end);
                if (cl > HTTP_UART_MAX)
                    cl = HTTP_UART_MAX;
                c->req_kind = HTTP_REQ_UART;
                c->body_len = cl;
                c->body_got = 0u;
                uint32_t avail = (uint32_t)(plen - (uint16_t)h_end);
                http_consume_uart_body(c, pay + h_end, avail);
            }
        } else if (str_starts(pay, plen, "PUT /")) {
            g_tftp_name[0] = '\0';
            c->req_kind = HTTP_REQ_PUT;
            c->put_tgt  = str_starts(pay + 5u, plen - 5u, "drvb") ? TFTP_TGT_DRVB :
                          str_starts(pay + 5u, plen - 5u, "sasi") ? TFTP_TGT_SASI :
                          str_starts(pay + 5u, plen - 5u, "bios") ? TFTP_TGT_BIOS : TFTP_TGT_DRVA;
            c->body_got = 0u;
            int h_end = find_hdr_end(pay, plen);
            if (h_end >= 0 && (uint16_t)h_end < plen) {
                uint32_t blen = (uint32_t)(plen - (uint16_t)h_end);
                store_upload_bytes(c->put_tgt, 0u, pay + h_end, blen);
                c->body_got = blen;
            }
            send_tcp_hdr_inplace(c->peer_mac, c->peer_ip, PORT_HTTP, c->peer_port,
                                 c->seq, c->ack, 0x10u, 0u);
        } else {
            http_send_404(c);
        }
    }
    if (c->state != 0u && (flags & 0x01u)) { /* FIN */
        c->ack += 1u;
        if (c->req_kind == HTTP_REQ_PUT) {
            uint8_t tgt = c->put_tgt;
            uint32_t got = c->body_got;
            c->req_kind = HTTP_REQ_NONE;
            c->put_tgt = 0u;
            commit_uploaded_image(tgt, got);
            static const char ok[] = "HTTP/1.0 200 OK\r\n\r\nOK\n";
            uint16_t olen = (uint16_t)(sizeof(ok) - 1u);
            send_tcp(c->peer_mac, c->peer_ip, PORT_HTTP, c->peer_port,
                     c->seq, c->ack, 0x19u, (const uint8_t *)ok, olen);
            c->seq += olen + 1u;
        } else if (c->req_kind == HTTP_REQ_UART) {
            http_send_204(c);
        } else {
            send_tcp_hdr_inplace(c->peer_mac, c->peer_ip, PORT_HTTP, c->peer_port,
                                 c->seq, c->ack, 0x11u, 0u);
            c->seq += 1u;
        }
        c->state = 0u;
    }
}

static void mem_zero(uint8_t *dst, uint32_t n)
{
    for (uint32_t i = 0u; i < n; ++i) dst[i] = 0u;
}

static int mdio_wait(void)
{
    uint32_t t0 = SYS_TIME_LO;
    while ((ETH_STATUS & ETH_STAT_MDIO_BSY) != 0u) {
        if ((uint32_t)(SYS_TIME_LO - t0) > 5000u)
            return -1;
    }
    return 0;
}

static uint16_t mdio_read(uint8_t phy, uint8_t reg)
{
    if (mdio_wait() != 0)
        return 0xFFFFu;
    ETH_MDIO_CMD = (((uint32_t)phy & 0x1Fu) << 5) | (reg & 0x1Fu) | ETH_MDIO_READ;
    if (mdio_wait() != 0)
        return 0xFFFFu;
    return (uint16_t)(ETH_MDIO_DATA & 0xFFFFu);
}

static void mdio_write(uint8_t phy, uint8_t reg, uint16_t val)
{
    if (mdio_wait() != 0)
        return;
    ETH_MDIO_CMD = ((uint32_t)val << 16) | (((uint32_t)phy & 0x1Fu) << 5) | (reg & 0x1Fu);
    (void)mdio_wait();
}

static void eth_sync_speed(void)
{
#ifndef TARGET_G1
    if (!g_phy_found)
        return;
    if (mdio_read(g_phy_addr, 2u) == 0x0141u) {
        uint16_t ssr = mdio_read(g_phy_addr, 17u);
        uint32_t ctrl = ETH_CTRL;
        if (((ssr >> 14) & 3u) == 2u)
            ctrl |= ETH_CTRL_GMII;
        else
            ctrl &= ~ETH_CTRL_GMII;
        ETH_CTRL = ctrl;
    }
#endif
}

static int phy_link_up(void)
{
    if (!g_phy_found)
        return 1;
    (void)mdio_read(g_phy_addr, 1u);
    uint16_t bmsr = mdio_read(g_phy_addr, 1u);
    int up = (bmsr != 0xFFFFu && bmsr != 0x0000u && (bmsr & (1u << 2)) != 0u);
    if (up)
        eth_sync_speed();
    return up;
}

static void send_grat_arp(void)
{
    static const uint8_t bcast[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    mem_cp(g_tx_buf + 0u, bcast, 6u);
    mem_cp(g_tx_buf + 6u, g_pn.mac, 6u);
    wr_be16(g_tx_buf + 12u, ETH_TYPE_ARP);
    uint8_t *rep = g_tx_buf + 14u;
    wr_be16(rep + 0u, 1u);
    wr_be16(rep + 2u, ETH_TYPE_IPV4);
    rep[4] = 6u; rep[5] = 4u;
    wr_be16(rep + 6u, 1u);
    mem_cp(rep + 8u,  g_pn.mac, 6u);
    mem_cp(rep + 14u, g_pn.ip,  4u);
    mem_cp(rep + 18u, bcast,    6u);
    mem_cp(rep + 24u, g_pn.ip,  4u);
    eth_tx(g_tx_buf, 42u);
}

static void send_dhcp(uint8_t msg_type)
{
    static const uint8_t bcast[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    static const uint8_t zero_ip[4] = { 0u, 0u, 0u, 0u };
    static const uint8_t bcast_ip[4] = { 255u, 255u, 255u, 255u };
    static const char host[] = "panonimbus";

    uint8_t *d = g_tx_buf + 42u;
    mem_zero(d, 300u);
    d[0] = 1u; d[1] = 1u; d[2] = 6u; d[3] = 0u;
    wr_be32(d + 4u, DHCP_XID);
    wr_be16(d + 10u, 0x8000u); /* Broadcast flag */
    mem_cp(d + 28u, g_pn.mac, 6u);
    wr_be32(d + 236u, DHCP_COOKIE);

    uint16_t o = 240u;
    d[o++] = 53u; d[o++] = 1u; d[o++] = msg_type;
    if (msg_type == 3u) {
        d[o++] = 50u; d[o++] = 4u; mem_cp(d + o, g_dhcp_offer_ip, 4u); o = (uint16_t)(o + 4u);
        d[o++] = 54u; d[o++] = 4u; mem_cp(d + o, g_dhcp_srv, 4u);      o = (uint16_t)(o + 4u);
    }
    d[o++] = 12u; d[o++] = 10u;
    mem_cp(d + o, (const uint8_t *)host, 10u); o = (uint16_t)(o + 10u);
    d[o++] = 55u; d[o++] = 2u; d[o++] = 1u; d[o++] = 3u;
    d[o++] = 255u;
    if (o < 300u)
        o = 300u;

    /* Build Ethernet + IPv4 + UDP header with src_ip = 0.0.0.0 */
    mem_cp(g_tx_buf + 0u, bcast, 6u);
    mem_cp(g_tx_buf + 6u, g_pn.mac, 6u);
    wr_be16(g_tx_buf + 12u, ETH_TYPE_IPV4);
    uint8_t *ip = g_tx_buf + 14u;
    ip[0] = 0x45u; ip[1] = 0u;
    wr_be16(ip + 2u, (uint16_t)(28u + o));
    wr_be16(ip + 4u, 0x1860u);
    wr_be16(ip + 6u, 0x4000u);
    ip[8] = 64u; ip[9] = IP_PROTO_UDP;
    ip[10] = 0u; ip[11] = 0u;
    mem_cp(ip + 12u, zero_ip, 4u);
    mem_cp(ip + 16u, bcast_ip, 4u);
    wr_be16(ip + 10u, ip_csum(ip, 20u, 0u));

    uint8_t *udp = g_tx_buf + 34u;
    wr_be16(udp + 0u, PORT_DHCP_C);
    wr_be16(udp + 2u, PORT_DHCP_S);
    wr_be16(udp + 4u, (uint16_t)(8u + o));
    wr_be16(udp + 6u, 0u);
    eth_tx(g_tx_buf, (uint16_t)(42u + o));
}

static void handle_dhcp(const uint8_t src_ip[4], const uint8_t *pay, uint16_t plen)
{
    if (plen < 244u || pay[0] != 2u || rd_be32(pay + 4u) != DHCP_XID ||
        rd_be32(pay + 236u) != DHCP_COOKIE)
        return;

    uint8_t msg_type = 0u;
    uint8_t srv_id[4] = { 0u, 0u, 0u, 0u };
    uint8_t has_srv = 0u;
    uint16_t o = 240u;
    while (o < plen) {
        uint8_t opt = pay[o++];
        if (opt == 255u) break;
        if (opt == 0u) continue;
        if (o >= plen) break;
        uint8_t olen = pay[o++];
        if ((uint16_t)(o + olen) > plen) break;
        if (opt == 53u && olen >= 1u) {
            msg_type = pay[o];
        } else if (opt == 54u && olen >= 4u) {
            mem_cp(srv_id, pay + o, 4u);
            has_srv = 1u;
        }
        o = (uint16_t)(o + olen);
    }

    const uint8_t *yiaddr = pay + 16u;
    if (yiaddr[0] == 0u && yiaddr[1] == 0u && yiaddr[2] == 0u && yiaddr[3] == 0u)
        return;

    if (msg_type == 2u && g_net_state == NET_DHCP_DISC) {
        mem_cp(g_dhcp_offer_ip, yiaddr, 4u);
        mem_cp(g_dhcp_srv, has_srv ? srv_id : src_ip, 4u);
        g_net_state = NET_DHCP_REQ;
        g_net_t_tx  = SYS_TIME_LO;
        send_dhcp(3u);
    } else if (msg_type == 5u && (g_net_state == NET_DHCP_REQ || g_net_state == NET_DHCP_DISC)) {
        mem_cp(g_pn.ip, yiaddr, 4u);
        g_net_state = NET_READY;
        send_grat_arp();
        uart_puts("[NET] DHCP IP ");
        uart_put_ip(g_pn.ip);
        uart_puts(" (TFTP:69 HTTP:80 SIOB:6186)\n");
        kvm_osd_redraw();
    }
}

void net_init(void)
{
    /* Reset MAC rings safely without ever dropping eth_rst_n! */
    ETH_CTRL = ETH_CTRL_RST;
    for (volatile int i = 0; i < 32; ++i) {
    }
    ETH_CTRL = ETH_CTRL_RX_EN | ETH_CTRL_TX_EN;

    /* Scan MDIO addresses 1..31 then 0 for a real Ethernet PHY */
    g_phy_found = 0u;
    for (uint8_t a = 1u; a <= 32u; ++a) {
        uint8_t p = (uint8_t)(a & 31u);
        uint16_t id = mdio_read(p, 2u);
        if (id != 0xFFFFu && id != 0x0000u) {
            g_phy_addr  = p;
            g_phy_found = 1u;
            uint16_t bmcr = mdio_read(p, 0u);
            if (bmcr != 0xFFFFu && (bmcr & 0x0C00u) != 0u)
                mdio_write(p, 0u, (uint16_t)((bmcr & ~0x0C00u) | 0x1200u));
            mem_zero(g_pn.ip, 4u);
            g_pn.eth_link = 0u;
            g_net_state   = NET_WAIT_LINK;
            g_net_t_poll  = SYS_TIME_LO;
            uart_puts("[NET] PHY addr=");
            uart_puthex(p);
            uart_puts(" ID=0x");
            uart_puthex(id);
            uart_puts(", waiting for link\n");
            return;
        }
    }

    /* No MDIO PHY (Verilator simulation): RFC 5737 TEST-NET-1 static IP 192.0.2.186 */
    g_pn.ip[0] = 192u; g_pn.ip[1] = 0u; g_pn.ip[2] = 2u; g_pn.ip[3] = 186u;
    g_pn.eth_link = 1u;
    g_net_state   = NET_READY;
    uart_puts("[NET] Ethernet ready (IP 192.0.2.186, TFTP:69 HTTP:80 SIOB:6186)\n");
}

void net_poll(void)
{
    uint32_t now = SYS_TIME_LO;

    /* Non-blocking MDIO link-up & DHCP state machine (real hardware only) */
    if (g_phy_found) {
        if (g_net_state == NET_WAIT_LINK) {
            if ((uint32_t)(now - g_net_t_poll) >= 250000u) {
                g_net_t_poll = now;
                if (phy_link_up()) {
                    g_pn.eth_link = 1u;
                    g_net_state   = NET_LINK_SETTLE;
                    g_net_t_state = now;
                    uart_puts("[NET] Link UP, settling...\n");
                    kvm_osd_redraw();
                }
            }
        } else if (g_net_state == NET_LINK_SETTLE) {
            if ((uint32_t)(now - g_net_t_state) >= 500000u) {
                g_net_state   = NET_DHCP_DISC;
                g_net_t_state = now;
                g_net_t_tx    = now;
                g_net_t_poll  = now;
                send_dhcp(1u);
            }
        } else {
            /* Periodic link-drop detection while leasing or active */
            if ((uint32_t)(now - g_net_t_poll) >= 1000000u) {
                g_net_t_poll = now;
                if (!phy_link_up()) {
                    mem_zero(g_pn.ip, 4u);
                    g_pn.eth_link = 0u;
                    g_net_state   = NET_WAIT_LINK;
                    uart_puts("[NET] Link DOWN\n");
                    kvm_osd_redraw();
                    return;
                }
            }
            if (g_net_state == NET_DHCP_DISC || g_net_state == NET_DHCP_REQ) {
                if ((uint32_t)(now - g_net_t_state) >= 20000000u) {
                    g_pn.ip[0] = 169u; g_pn.ip[1] = 254u;
                    g_pn.ip[2] = g_pn.mac[4]; g_pn.ip[3] = g_pn.mac[5];
                    g_net_state = NET_READY;
                    send_grat_arp();
                    uart_puts("[NET] DHCP timeout, APIPA ");
                    uart_put_ip(g_pn.ip);
                    uart_puts("\n");
                    kvm_osd_redraw();
                } else if ((uint32_t)(now - g_net_t_tx) >= 2000000u) {
                    g_net_t_tx = now;
                    send_dhcp((g_net_state == NET_DHCP_REQ) ? 3u : 1u);
                }
            }
        }
    }

    /* Forward any Nimbus Z80-SIO Ch B TX bytes out over UDP port 6186 */
    if (g_siob_peer_valid && (NMB_STAT & NMB_STAT_CHB_EMP) == 0u) {
        uint8_t sbuf[32];
        uint16_t n = 0u;
        while (n < 32u && (NMB_STAT & NMB_STAT_CHB_EMP) == 0u) {
            uint32_t v = NMB_CHB_DATA;
            if ((v & 0x100u) == 0u) break;
            sbuf[n++] = (uint8_t)(v & 0xFFu);
        }
        if (n > 0u)
            send_udp(g_siob_peer_mac, g_siob_peer_ip, PORT_SIO_B, g_siob_peer_port, sbuf, n);
    }

    int len = eth_rx(g_rx_buf, sizeof(g_rx_buf));
    if (len < 42)
        return;

    uint16_t etype = rd_be16(g_rx_buf + 12u);
    if (etype == ETH_TYPE_ARP) {
        if (g_pn.ip[0] == 0u)
            return;
        const uint8_t *arp = g_rx_buf + 14u;
        if (rd_be16(arp + 6u) == 1u &&
            arp[24] == g_pn.ip[0] && arp[25] == g_pn.ip[1] &&
            arp[26] == g_pn.ip[2] && arp[27] == g_pn.ip[3]) {
            /* Reply to ARP request */
            mem_cp(g_tx_buf + 0u, arp + 8u, 6u);
            mem_cp(g_tx_buf + 6u, g_pn.mac, 6u);
            wr_be16(g_tx_buf + 12u, ETH_TYPE_ARP);
            uint8_t *rep = g_tx_buf + 14u;
            wr_be16(rep + 0u, 1u); wr_be16(rep + 2u, ETH_TYPE_IPV4);
            rep[4] = 6u; rep[5] = 4u; wr_be16(rep + 6u, 2u); /* Reply */
            mem_cp(rep + 8u,  g_pn.mac, 6u);
            mem_cp(rep + 14u, g_pn.ip,  4u);
            mem_cp(rep + 18u, arp + 8u, 6u);
            mem_cp(rep + 24u, arp + 14u, 4u);
            eth_tx(g_tx_buf, 42u);
        }
        return;
    }

    if (etype != ETH_TYPE_IPV4)
        return;
    const uint8_t *ip = g_rx_buf + 14u;
    if ((ip[0] >> 4) != 4u) return;
    uint16_t ihl = (uint16_t)((ip[0] & 0x0Fu) * 4u);
    uint16_t tot = rd_be16(ip + 2u);
    if (ihl < 20u || tot < ihl || (int)(14u + tot) > len) return;

    const uint8_t *src_mac = g_rx_buf + 6u;
    const uint8_t *src_ip  = ip + 12u;
    const uint8_t *pay     = ip + ihl;
    uint16_t plen = (uint16_t)(tot - ihl);

    /* Accept DHCP OFFER/ACK on UDP port 68 before checking destination IP */
    if (ip[9] == IP_PROTO_UDP && plen >= 8u && rd_be16(pay + 2u) == PORT_DHCP_C) {
        uint16_t ulen = rd_be16(pay + 4u);
        if (ulen >= 8u && ulen <= plen)
            handle_dhcp(src_ip, pay + 8u, (uint16_t)(ulen - 8u));
        return;
    }

    if (g_pn.ip[0] == 0u ||
        ip[16] != g_pn.ip[0] || ip[17] != g_pn.ip[1] ||
        ip[18] != g_pn.ip[2] || ip[19] != g_pn.ip[3])
        return;

    if (ip[9] == IP_PROTO_ICMP && plen >= 8u && pay[0] == 8u) {
        /* ICMP Echo Reply */
        send_ipv4_hdr(src_mac, src_ip, IP_PROTO_ICMP, plen);
        uint8_t *icmp = g_tx_buf + 34u;
        mem_cp(icmp, pay, plen);
        icmp[0] = 0u; /* Echo Reply */
        icmp[2] = 0u; icmp[3] = 0u;
        wr_be16(icmp + 2u, ip_csum(icmp, plen, 0u));
        eth_tx(g_tx_buf, (uint16_t)(34u + plen));
    } else if (ip[9] == IP_PROTO_UDP) {
        handle_udp(src_mac, src_ip, pay, plen);
    } else if (ip[9] == IP_PROTO_TCP) {
        handle_tcp(src_mac, src_ip, pay, plen);
    }
}
