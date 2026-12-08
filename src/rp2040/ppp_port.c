/*
  ppp_port.c

  PPP server on port 0 of the core (e.g. the Amiga serial port).

  rx: port bytes are handed to lwIP via pppos_input_tcpip(), which takes the
      lwIP core lock. This is the only legal way to feed PPPoS from a task
      other than the tcpip thread.
  tx: lwIP calls ppp_out() with the core lock held. That must never wait for
      the core, since sys_port_write() blocks as long as the core does not
      read. So ppp_out() only queues and a separate task writes to the port.
*/

#include "ppp_port.h"

#include <string.h>

#include <FreeRTOS.h>
#include <task.h>
#include <stream_buffer.h>

#include "lwip/tcpip.h"
#include "lwip/prot/tcp.h"
#include "lwip/dns.h"
#include "lwip/etharp.h"
#include "lwip/prot/iana.h"
#include "lwip/ip4_frag.h"
#include "lwip/inet_chksum.h"
#include "netif/ethernet.h"
#include "netif/ppp/pppos.h"

#include "../sysctrl.h"
#include "../inifile.h"
#include "../debug.h"

#if !LWIP_TCPIP_CORE_LOCKING
#error ppp_port needs LWIP_TCPIP_CORE_LOCKING
#endif

#if defined(PICO_RP2350) && PICO_RP2350
#define TX_SIZE   8192    // 0.7 s of data at 115200 Bd
#else
#define TX_SIZE   4096    // RP2040 (Pico W) has little ram left
#endif

static struct netif ppp_netif;
static ppp_pcb *ppp;
static volatile bool ended;

// written by ppp_out() only (serialized by the core lock), read by tx_thread() only
static StreamBufferHandle_t tx_stream;
static unsigned tx_drops;              // frames refused since the session started

// called by lwIP with the core lock held, never block here (not even for a debugf)
static u32_t ppp_out(ppp_pcb *pcb, const void *data, u32_t len, void *ctx) {
  (void)pcb; (void)ctx;

  if(xStreamBufferSpacesAvailable(tx_stream) < len) {
    tx_drops++;
    return 0;   // lwIP reports ERR_IF: tcp keeps the segment queued, other packets are lost
  }
  return xStreamBufferSend(tx_stream, data, len, 0);
}

static void tx_thread(void *arg) {
  (void)arg;
  static uint8_t buf[128];

  for(;;) {
    size_t n = xStreamBufferReceive(tx_stream, buf, sizeof(buf), portMAX_DELAY);
    sys_port_write(0, buf, n);          // may wait for the core
  }
}

/* ---- LAN side: the peer is meant to look like a host of the local network ----
   If [ppp] peer is an unused address of the network the Companion is connected to
   (wifi or usb ethernet), the Companion forwards between the two and answers ARP
   requests for the peer's address (proxy ARP). The router then needs no route to
   the peer and does the NAT to the internet like for any other host. All of this
   runs with the lwIP core lock held. */

static ip4_addr_t peer_ip;
static bool peer_up;

static bool peer_on_link(struct netif *n) {
  return !ip4_addr_isany_val(*netif_ip4_addr(n)) &&
    ip4_addr_netcmp(&peer_ip, netif_ip4_addr(n), netif_ip4_netmask(n));
}

// ip4_route_src() hook (lwipopts.h): the peer is always reached via ppp, even if it is in a lan subnet
struct netif *ppp_port_route(const ip4_addr_t *dest) {
  return (peer_up && ip4_addr_cmp(dest, &peer_ip)) ? &ppp_netif : NULL;
}

// TCP segments passing through are adapted to the slow ppp link (the options must lie completely
// in the first pbuf, every change updates the TCP checksum incrementally, RFC 1624):
// - SYN: lower the announced MSS to what fits into the ppp mtu, remove the window scale option
//   (in both directions of a connection, so that both ends agree that nothing is scaled)
// - everything from the peer: limit the window it advertises. Otherwise a download server fills
//   the window of the peer (typically far more than the tx ring holds), the ring overflows, the
//   server sees losses, backs off and recovers slowly, in the end the line is used worse than
//   with a small window.
#ifndef PPP_WND_SEGS
#define PPP_WND_SEGS 4      // segments the peer may have in flight
#endif

static void tcp_patch(u8_t *tcp, u16_t pos, u8_t val) {   // pos: offset in the tcp header
  u32_t old = tcp[pos], c;
  u16_t sum = (tcp[16] << 8) | tcp[17];
  if(old == val) return;
  c = (u16_t)~sum + (u16_t)~((pos & 1) ? old : old << 8) + ((pos & 1) ? val : val << 8);
  c = (c & 0xffff) + (c >> 16);
  c = (c & 0xffff) + (c >> 16);
  sum = (u16_t)~c;
  tcp[16] = sum >> 8; tcp[17] = sum & 0xff;
  tcp[pos] = val;
}

static void tcp_fixup(struct pbuf *p, u16_t hl, u16_t len, bool from_peer) {
  u8_t *ip = (u8_t *)p->payload, *tcp = ip + hl;
  u16_t thl, i, mss, max, wnd, wmax;

  if(ppp_netif.mtu <= IP_HLEN + TCP_HLEN) return;
  max = ppp_netif.mtu - IP_HLEN - TCP_HLEN;
  if(IPH_PROTO((struct ip_hdr *)ip) != IP_PROTO_TCP || (lwip_ntohs(IPH_OFFSET((struct ip_hdr *)ip)) & IP_OFFMASK)) return;
  if(len < hl + TCP_HLEN || p->len < hl + TCP_HLEN) return;

  u8_t flags = TCPH_FLAGS((struct tcp_hdr *)tcp);
  if(from_peer && !(flags & TCP_RST)) {
    wnd = (tcp[14] << 8) | tcp[15];
    wmax = PPP_WND_SEGS * max;
    if(wnd > wmax) { tcp_patch(tcp, 14, wmax >> 8); tcp_patch(tcp, 15, wmax & 0xff); }
  }

  if(!(flags & TCP_SYN)) return;
  thl = TCPH_HDRLEN_BYTES((struct tcp_hdr *)tcp);
  if(thl <= TCP_HLEN || hl + thl > len || hl + thl > p->len) return;

  for(i = TCP_HLEN; i < thl; ) {
    u8_t kind = tcp[i];
    if(kind == 0) break;                             // end of options
    if(kind == 1) { i++; continue; }                 // nop
    if(i + 1 >= thl || tcp[i + 1] < 2 || i + tcp[i + 1] > thl) break;
    if(kind == 2 && tcp[i + 1] == 4) {               // MSS
      mss = (tcp[i + 2] << 8) | tcp[i + 3];
      if(mss > max) { tcp_patch(tcp, i + 2, max >> 8); tcp_patch(tcp, i + 3, max & 0xff); }
    } else if(kind == 3 && tcp[i + 1] == 3) {        // window scale -> 3 x nop
      tcp_patch(tcp, i, 1); tcp_patch(tcp, i + 1, 1); tcp_patch(tcp, i + 2, 1);
    }
    i += tcp[i + 1];
  }
}

// ip4_input() hook (lwipopts.h) replacing ip4_forward(): lwIP 2.2.1 clears the IP and TCP
// checksums of forwarded packets and never recomputes them. Here only TTL and the IP header
// checksum change, the payload (TCP, UDP, ICMP) is passed on untouched, there is no NAT.
// Returns 1 if the packet was consumed, 0 to let lwIP handle it as usual.
int ppp_port_ip4_input(struct pbuf *p, struct netif *inp) {
  struct ip_hdr *ip = (struct ip_hdr *)p->payload;
  struct netif *out, *n;
  const ip4_addr_t *hop;
  ip4_addr_t dst;
  u16_t hl, len;

  if(!peer_up || p->len < IP_HLEN || IPH_V(ip) != 4) return 0;
  hl = IPH_HL_BYTES(ip);
  len = lwip_ntohs(IPH_LEN(ip));
  if(hl < IP_HLEN || p->len < hl || p->tot_len < len || len < hl || IPH_TTL(ip) <= 1) return 0;

  ip4_addr_copy(dst, ip->dest);
  if(ip4_addr_isany_val(dst) || ip4_addr_ismulticast(&dst) || ip4_addr_isbroadcast(&dst, inp)) return 0;
  NETIF_FOREACH(n)                                   // addressed to the companion itself
    if(ip4_addr_cmp(&dst, netif_ip4_addr(n))) return 0;

  if(inp == &ppp_netif) {                            // peer -> lan or internet
    if(!ip4_addr_cmp(&ip->src, &peer_ip)) return 0;  // only its own address
    out = ip4_route(&dst);
    if(!out || out == &ppp_netif) return 0;
    hop = ip4_addr_netcmp(&dst, netif_ip4_addr(out), netif_ip4_netmask(out)) ? &dst : netif_ip4_gw(out);
    if(ip4_addr_isany(hop)) hop = &dst;
  } else if(ip4_addr_cmp(&dst, &peer_ip)) {          // lan -> peer
    out = &ppp_netif;
    hop = &peer_ip;
  } else return 0;

  // only lan -> peer can be too big (the ppp mtu is small), dropped silently if it must not be fragmented
  if(len > out->mtu && (lwip_ntohs(IPH_OFFSET(ip)) & IP_DF)) return 0;
  if(p->tot_len > len) pbuf_realloc(p, len);         // strip ethernet padding

  tcp_fixup(p, hl, len, inp == &ppp_netif);
  IPH_TTL_SET(ip, IPH_TTL(ip) - 1);
  IPH_CHKSUM_SET(ip, 0);
  IPH_CHKSUM_SET(ip, inet_chksum(ip, hl));

  if(len > out->mtu) ip4_frag(p, out, hop);
  else if(out == &ppp_netif) out->output(out, p, hop);
  else {                                             // ppp buffers have no room for the ethernet header
    struct pbuf *q = pbuf_alloc(PBUF_LINK, p->tot_len, PBUF_RAM);
    if(q) {
      if(pbuf_copy(q, p) == ERR_OK) out->output(out, q, hop);
      pbuf_free(q);
    }
  }
  pbuf_free(p);
  return 1;
}

// ARP reply (or gratuitous request) in the name of the peer
static void arp_send(struct netif *n, u16_t op, const struct eth_addr *eth_dst,
		     const struct eth_addr *hw_dst, const ip4_addr_t *ip_dst) {
  struct pbuf *p = pbuf_alloc(PBUF_LINK, SIZEOF_ETH_HDR + SIZEOF_ETHARP_HDR, PBUF_RAM);
  if(!p) return;

  struct eth_hdr *eth = (struct eth_hdr *)p->payload;
  struct etharp_hdr *arp = (struct etharp_hdr *)((u8_t *)p->payload + SIZEOF_ETH_HDR);

  memcpy(&eth->dest, eth_dst, ETH_HWADDR_LEN);
  memcpy(&eth->src, n->hwaddr, ETH_HWADDR_LEN);
  eth->type = PP_HTONS(ETHTYPE_ARP);

  arp->hwtype   = PP_HTONS(LWIP_IANA_HWTYPE_ETHERNET);
  arp->proto    = PP_HTONS(ETHTYPE_IP);
  arp->hwlen    = ETH_HWADDR_LEN;
  arp->protolen = sizeof(ip4_addr_t);
  arp->opcode   = PP_HTONS(op);
  memcpy(&arp->shwaddr, n->hwaddr, ETH_HWADDR_LEN);
  memcpy(&arp->sipaddr, &peer_ip, sizeof(ip4_addr_t));
  memcpy(&arp->dhwaddr, hw_dst, ETH_HWADDR_LEN);
  memcpy(&arp->dipaddr, ip_dst, sizeof(ip4_addr_t));

  n->linkoutput(n, p);
  pbuf_free(p);
}

// ethernet_input() hook (lwipopts.h): answer ARP requests for the peer, the packet itself goes on as usual
struct netif *ppp_port_arp(struct pbuf *p, struct netif *inp, u16_t type) {
  if(peer_up && type == ETHTYPE_ARP && p->len >= SIZEOF_ETH_HDR + SIZEOF_ETHARP_HDR) {
    struct etharp_hdr *arp = (struct etharp_hdr *)((u8_t *)p->payload + SIZEOF_ETH_HDR);
    ip4_addr_t dip, sip;
    memcpy(&dip, &arp->dipaddr, sizeof(dip));
    memcpy(&sip, &arp->sipaddr, sizeof(sip));

    if(arp->opcode == PP_HTONS(ARP_REQUEST) && ip4_addr_cmp(&dip, &peer_ip) && peer_on_link(inp))
      arp_send(inp, ARP_REPLY, &arp->shwaddr, &arp->shwaddr, &sip);
  }
  return inp;
}

// called by lwIP with the core lock held
static void ppp_status(ppp_pcb *pcb, int err, void *ctx) {
  (void)pcb; (void)ctx;

  peer_up = (err == PPPERR_NONE);
  if(!peer_up) {
    debugf("PPP: down, error %d, %u frame(s) refused", err, tx_drops);
    ended = true;
    return;
  }

  debugf("PPP: up, peer %s", ip4addr_ntoa(&peer_ip));
  if(netif_default && (netif_default->flags & NETIF_FLAG_ETHARP) && peer_on_link(netif_default)) {
    // tell the network that the peer's address is now behind us
    arp_send(netif_default, ARP_REQUEST, &ethbroadcast, &ethzero, &peer_ip);
    debugf("PPP: peer is reachable from the local network");
  }
}

bool ppp_port_listen(bool silent) {
  static StaticStreamBuffer_t stream;
  static uint8_t tx_buf[TX_SIZE + 1];

  if(!mcu_hw_ppp_ready()) return false;

  if(!tx_stream) {
    tx_stream = xStreamBufferCreateStatic(sizeof(tx_buf), 1, tx_buf, &stream);
    if(xTaskCreate(tx_thread, "ppp_tx", 512, NULL, configMAX_PRIORITIES-10, NULL) != pdPASS) {
      tx_stream = NULL;
      return false;
    }
  }

  // addresses of both ends of the link, [PPP] in config.ini can override them
  ip4_addr_t ours, his;
  ip4_addr_set_u32(&ours, lwip_htonl(inifile_config_get_ip("ppp", "ip",   0xc0a8fd01)));  // 192.168.253.1
  ip4_addr_set_u32(&his,  lwip_htonl(inifile_config_get_ip("ppp", "peer", 0xc0a8fd02)));  // 192.168.253.2

  err_t err = ERR_MEM;
  LOCK_TCPIP_CORE();

  if(!ppp) ppp = pppos_create(&ppp_netif, ppp_out, ppp_status, NULL);
  if(ppp) {
    ppp_set_silent(ppp, silent);
    ppp_set_ipcp_ouraddr(ppp, &ours);
    ppp_set_ipcp_hisaddr(ppp, &his);
    ppp_set_ipcp_dnsaddr(ppp, 0, ip_2_ip4(dns_getserver(0)));

    err = ppp_listen(ppp);
    if(err == ERR_OK) {
      peer_ip = his;
      tx_drops = 0;
      ended = false;
    }
  }

  UNLOCK_TCPIP_CORE();
  return err == ERR_OK;
}

void ppp_port_close(void) {
  LOCK_TCPIP_CORE();
  ppp_close(ppp, 0);
  UNLOCK_TCPIP_CORE();
}

bool ppp_port_ended(void) {
  return ended;
}

void ppp_port_input(const unsigned char *data, int len) {
  pppos_input_tcpip(ppp, data, len);
}
