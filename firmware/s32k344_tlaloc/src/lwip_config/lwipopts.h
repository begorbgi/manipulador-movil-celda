#ifndef LWIPOPTS_H
#define LWIPOPTS_H
/* Tlaloc, bare metal, initial IPv4 ping test */
#define NO_SYS 1
#define SYS_LIGHTWEIGHT_PROT 0
#define LWIP_IPV4 1
#define LWIP_IPV6 0
#define LWIP_ETHERNET 1
#define LWIP_ARP 1
#define LWIP_ICMP 1
#define LWIP_DHCP 0
#define LWIP_AUTOIP 0
#define LWIP_IGMP 0
#define LWIP_DNS 0
#define LWIP_TCP 1
#define LWIP_UDP 0
#define LWIP_RAW 0
#define LWIP_NETCONN 0
#define LWIP_SOCKET 0
#define LWIP_STATS 1
#define LWIP_NETIF_HOSTNAME 0
#define LWIP_CALLBACK_API 1
#define LWIP_ALTCP 1
#define LWIP_ALTCP_TLS 0
#define TCP_MSS 536
#define TCP_WND (4 * TCP_MSS)
#define TCP_SND_BUF (4 * TCP_MSS)
#define MEMP_NUM_TCP_PCB 3
#define MEMP_NUM_TCP_SEG 16
#define MQTT_OUTPUT_RINGBUF_SIZE 512
#define MQTT_VAR_HEADER_BUFFER_LEN 256
#define LWIP_NETIF_LINK_CALLBACK 1
#define MEM_ALIGNMENT 4
#define MEM_SIZE 24576
#define PBUF_POOL_SIZE 12
#define PBUF_POOL_BUFSIZE 1536
#define MEMP_NUM_PBUF 12
#define ETH_PAD_SIZE 0
#define CHECKSUM_GEN_IP 1
#define CHECKSUM_GEN_ICMP 1
#define CHECKSUM_CHECK_IP 1
#define CHECKSUM_CHECK_ICMP 1
#define LWIP_SINGLE_NETIF 1
#define MEMP_NUM_SYS_TIMEOUT 32
#endif
