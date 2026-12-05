#ifndef _LWIPOPTS_H
#define _LWIPOPTS_H

// lwIP の設定（pico-examples の lwipopts_examples_common.h をもとに、Wi-Fi 接続・DHCP・UDP・ping だけ）
// pico_cyw43_arch_lwip_poll: lwIP は core1 の cyw43_arch_poll() の中だけで動く

#define NO_SYS                      1
#define LWIP_SOCKET                 0
#define LWIP_NETCONN                0
#define MEM_LIBC_MALLOC             1   // poll 版のみ可
#define MEM_ALIGNMENT               4
#define MEM_SIZE                    4000
#define MEMP_NUM_ARP_QUEUE          10
#define ARP_QUEUEING                1   // ARP で相手の MAC を調べている間のパケットを全部持つ（0 だと最後の 1 つだけ → つないだ直後の返事が抜けた, 091113）
#define PBUF_POOL_SIZE              24
#define LWIP_ARP                    1
#define LWIP_ETHERNET               1
#define LWIP_ICMP                   1   // ping で確認できるように
#define LWIP_RAW                    1
#define LWIP_IPV4                   1
#define LWIP_TCP                    0
#define LWIP_UDP                    1
#define LWIP_DHCP                   1
#define LWIP_DNS                    0
#define LWIP_NETIF_STATUS_CALLBACK  1
#define LWIP_NETIF_LINK_CALLBACK    1
#define LWIP_NETIF_HOSTNAME         1
#define LWIP_NETIF_TX_SINGLE_PBUF   1
#define LWIP_CHKSUM_ALGORITHM       3
#define DHCP_DOES_ARP_CHECK         0
#define LWIP_DHCP_DOES_ACD_CHECK    0
#define MEM_STATS                   0
#define SYS_STATS                   0
#define MEMP_STATS                  0
#define LINK_STATS                  0

#endif
