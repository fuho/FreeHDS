// One loopback SCPI connection. Keep socket types out of the firmware sources.
#include "sim_net.h"
#include <stdio.h>
#include <string.h>

#ifdef _WIN32
#include <winsock2.h>
typedef SOCKET sock_t;
static bool started;
static bool nonblocking(sock_t s) {
    u_long on = 1;
    return ioctlsocket(s, FIONBIO, &on) == 0;
}
static bool retry(void) { return WSAGetLastError() == WSAEWOULDBLOCK; }
#else
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <sys/socket.h>
#include <unistd.h>
typedef int sock_t;
#define INVALID_SOCKET (-1)
#define closesocket close
static bool nonblocking(sock_t s) { return fcntl(s, F_SETFL, O_NONBLOCK) == 0; }
static bool retry(void) { return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR; }
#endif

static sock_t listener = INVALID_SOCKET, client = INVALID_SOCKET;
static char line[512], reply[65536];
static size_t used, sent, pending;

static void disconnect_client(void) {
    if (client != INVALID_SOCKET) closesocket(client);
    client = INVALID_SOCKET;
    used = sent = pending = 0;
}

void sim_net_close(void) {
    disconnect_client();
    if (listener != INVALID_SOCKET) closesocket(listener);
    listener = INVALID_SOCKET;
#ifdef _WIN32
    if (started) WSACleanup();
    started = false;
#endif
}

bool sim_net_open(uint16_t port) {
#ifdef _WIN32
    WSADATA data;
    if (WSAStartup(MAKEWORD(2, 2), &data)) return false;
    started = true;
#else
    signal(SIGPIPE, SIG_IGN);
#endif
    listener = socket(AF_INET, SOCK_STREAM, 0);
    if (listener == INVALID_SOCKET) goto fail;
#ifndef _WIN32
    int one = 1;
    setsockopt(listener, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
#endif
    struct sockaddr_in addr = {0};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (!nonblocking(listener) || bind(listener, (struct sockaddr *)&addr, sizeof addr) ||
        listen(listener, 1)) goto fail;
#ifdef _WIN32
    int len = sizeof addr;
#else
    socklen_t len = sizeof addr;
#endif
    if (getsockname(listener, (struct sockaddr *)&addr, &len)) goto fail;
    printf("sim: SCPI listening on 127.0.0.1:%u\n", (unsigned)ntohs(addr.sin_port));
    fflush(stdout);
    return true;
fail:
    sim_net_close();
    return false;
}

void sim_net_poll(size_t (*execute)(const char *, char *, size_t)) {
    if (listener == INVALID_SOCKET) return;
    if (client == INVALID_SOCKET) {
        client = accept(listener, NULL, NULL);
        if (client == INVALID_SOCKET) return;
        if (!nonblocking(client)) {
            disconnect_client();
            return;
        }
    }
    // Consume a bounded amount per frame. Finish a partial send before taking another line.
    if (!pending) {
        if (!memchr(line, '\r', used) && !memchr(line, '\n', used)) {
            int n = (int)recv(client, line + used, (int)(sizeof line - 1 - used), 0);
            if (n > 0) used += (size_t)n;
            else if (!n || !retry()) {
                disconnect_client();
                return;
            }
        }
        size_t end = 0;
        while (end < used && line[end] != '\n' && line[end] != '\r') end++;
        if (end == used) {
            if (used == sizeof line - 1) disconnect_client();
            return;
        }
        line[end] = 0;
        if (end) pending = execute(line, reply, sizeof reply);
        used -= end + 1;
        memmove(line, line + end + 1, used);
    }
    if (pending) {
        int n = (int)send(client, reply + sent, (int)pending, 0);
        if (n > 0) {
            sent += (size_t)n;
            pending -= (size_t)n;
            if (!pending) sent = 0;
        } else if (!n || !retry()) disconnect_client();
    }
}
