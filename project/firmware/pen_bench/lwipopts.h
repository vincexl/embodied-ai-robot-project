// lwipopts.h for pen_bench: the main firmware's settings plus mDNS, so the
// page is also reachable as http://pen-bench.local (Claude-written).
#ifndef PEN_BENCH_LWIPOPTS_H
#define PEN_BENCH_LWIPOPTS_H

#include "../pico_fusion_lidar/lwipopts.h"

#define LWIP_MDNS_RESPONDER            1
#define LWIP_IGMP                      1
#define LWIP_NUM_NETIF_CLIENT_DATA     1
#define MDNS_RESP_USENETIF_EXTCALLBACK 1
#define LWIP_NETIF_EXT_STATUS_CALLBACK 1
#define MEMP_NUM_SYS_TIMEOUT           (LWIP_NUM_SYS_TIMEOUT_INTERNAL + 3)
#define MEMP_NUM_TCP_PCB               12

#endif
