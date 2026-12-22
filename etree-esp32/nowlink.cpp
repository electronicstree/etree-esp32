// ============================================================================
//  etree-esp32 - ESP-NOW link (GPL-2.0-or-later, see main.cpp)
//
//  Same packets as QEMU's "-nic socket,mcast=230.0.0.1:<port>,localaddr=127.0.0.1", which the
//  older ESP32 and ESP32-C3 engines use: one Ethernet frame = one UDP multicast packet, on this PC only.
//  Why not QEMU's: the Wi-Fi device's receive queue holds 20 frames. When repeated frames filled it,
//  the board heard nothing more (no ACK, no broadcasts) until the restart; most likely QEMU's network
//  queue stops there and is never started again. Here the engine reads the socket itself in every
//  time slice, like the Bluetooth link (bt.cpp), and a full queue only loses frames.
// ============================================================================
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include "nowlink.h"

#pragma comment(lib, "ws2_32.lib")

static SOCKET      g_sock = INVALID_SOCKET;
static sockaddr_in g_group;

bool nowlinkOpen(int port, void (*log)(const char* fmt, ...))
{
    WSADATA w;
    if (WSAStartup(MAKEWORD(2, 2), &w) != 0) { log("ESP-NOW link: WSAStartup failed"); return false; }
    SOCKET s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s == INVALID_SOCKET) { log("ESP-NOW link: no socket (%d)", WSAGetLastError()); return false; }
    BOOL yes = TRUE;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, (const char*)&yes, sizeof(yes));
    in_addr lo;
    inet_pton(AF_INET, "127.0.0.1", &lo);                // not INADDR_ANY: no question from the Windows firewall
    sockaddr_in local = {};
    local.sin_family = AF_INET;
    local.sin_port = htons((u_short)port);
    local.sin_addr = lo;
    ip_mreq mreq = {};
    inet_pton(AF_INET, "230.0.0.1", &mreq.imr_multiaddr);
    mreq.imr_interface = lo;
    DWORD loop = 1;
    u_long nb = 1;
    if (bind(s, (sockaddr*)&local, sizeof(local)) != 0
        || setsockopt(s, IPPROTO_IP, IP_ADD_MEMBERSHIP, (const char*)&mreq, sizeof(mreq)) != 0
        || setsockopt(s, IPPROTO_IP, IP_MULTICAST_IF, (const char*)&lo, sizeof(lo)) != 0
        || setsockopt(s, IPPROTO_IP, IP_MULTICAST_LOOP, (const char*)&loop, sizeof(loop)) != 0
        || ioctlsocket(s, FIONBIO, &nb) != 0)
    {
        log("ESP-NOW link: port %d not usable (%d) - no link to other parts", port, WSAGetLastError());
        closesocket(s);
        return false;
    }
    g_group = {};
    g_group.sin_family = AF_INET;
    g_group.sin_port = htons((u_short)port);
    g_group.sin_addr = mreq.imr_multiaddr;
    g_sock = s;
    log("ESP-NOW link: UDP 230.0.0.1:%d on 127.0.0.1 (ESPNOWPORT)", port);
    return true;
}

void nowlinkSend(const uint8_t* frame, size_t len)
{
    if (g_sock != INVALID_SOCKET) sendto(g_sock, (const char*)frame, (int)len, 0, (const sockaddr*)&g_group, sizeof(g_group));
}

size_t nowlinkReceive(uint8_t* frame, size_t size)
{
    if (g_sock == INVALID_SOCKET) return 0;
    for (int i = 0; i < 100; i++)
    {
        int r = recv(g_sock, (char*)frame, (int)size, 0);
        if (r > 0) return (size_t)r;
        if (r == 0) continue;                            // empty packet
        if (WSAGetLastError() == WSAEWOULDBLOCK) return 0;   // else: a broken packet (too long ...): the next one
    }
    return 0;
}
