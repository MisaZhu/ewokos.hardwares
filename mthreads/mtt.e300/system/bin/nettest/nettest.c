#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <netinet/in.h>
#include <arpa/inet.h>

static uint64_t now_ms(void) {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (uint64_t)tv.tv_sec * 1000u + (uint64_t)tv.tv_usec / 1000u;
}

static int parse_addr(const char* ip, struct sockaddr_in* a) {
    memset(a, 0, sizeof(*a));
    a->sin_family = AF_INET;
    return inet_pton(AF_INET, ip, &a->sin_addr) > 0 ? 0 : -1;
}

static void set_timeout(int fd, int sec, int usec) {
    struct timeval tv = { sec, usec };
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
}

static int udp_tx(const char* ip, int port, int secs, int size) {
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0)
        return -1;
    struct sockaddr_in a;
    if (parse_addr(ip, &a) != 0) {
        close(fd);
        return -1;
    }
    a.sin_port = htons((uint16_t)port);
    set_timeout(fd, 1, 0);
    uint8_t* buf = malloc((size_t)size);
    if (buf == NULL) {
        close(fd);
        return -1;
    }
    memset(buf, 0x5a, (size_t)size);
    uint64_t t0 = now_ms();
    uint64_t end = t0 + (uint64_t)secs * 1000u;
    uint64_t bytes = 0, pkts = 0, errs = 0;
    while (now_ms() < end) {
        ssize_t n = sendto(fd, buf, (size_t)size, 0,
                (struct sockaddr*)&a, sizeof(a));
        if (n > 0) {
            bytes += (uint64_t)n;
            pkts++;
        } else {
            errs++;
        }
    }
    uint64_t ms = now_ms() - t0;
    if (ms == 0)
        ms = 1;
    printf("NETTEST udp-tx bytes=%llu pkts=%llu errs=%llu ms=%llu kbps=%llu\n",
            (unsigned long long)bytes, (unsigned long long)pkts,
            (unsigned long long)errs, (unsigned long long)ms,
            (unsigned long long)(bytes * 8u / ms));
    free(buf);
    close(fd);
    return 0;
}

static int udp_rx(int port, int secs) {
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0)
        return -1;
    struct sockaddr_in a;
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_addr.s_un.s_addr = htonl(INADDR_ANY);
    a.sin_port = htons((uint16_t)port);
    if (bind(fd, (struct sockaddr*)&a, sizeof(a)) != 0) {
        printf("NETTEST bind failed\n");
        close(fd);
        return -1;
    }
    set_timeout(fd, 1, 0);
    uint8_t buf[2048];
    uint64_t t0 = 0, end = 0;
    uint64_t bytes = 0, pkts = 0, timeouts = 0, bad = 0;
    while (1) {
        ssize_t n = recvfrom(fd, buf, sizeof(buf), 0, NULL, NULL);
        uint64_t now = now_ms();
        if (n > 0) {
            if (t0 == 0) {
                t0 = now;
                end = t0 + (uint64_t)secs * 1000u;
            }
            for (ssize_t i = 0; i < n; i++) {
                if (buf[i] != 0x5a) { bad++; break; }
            }
            bytes += (uint64_t)n;
            pkts++;
        } else {
            timeouts++;
            if (t0 == 0 && timeouts >= 10)
                break;
        }
        if (t0 != 0 && now >= end)
            break;
    }
    if (t0 == 0)
        t0 = now_ms();
    uint64_t ms = now_ms() - t0;
    if (ms == 0)
        ms = 1;
    printf("NETTEST udp-rx bytes=%llu pkts=%llu bad=%llu timeouts=%llu ms=%llu kbps=%llu\n",
            (unsigned long long)bytes, (unsigned long long)pkts,
            (unsigned long long)bad, (unsigned long long)timeouts,
            (unsigned long long)ms,
            (unsigned long long)(bytes * 8u / ms));
    close(fd);
    return 0;
}

static int tcp_tx(const char* ip, int port, int secs, int size) {
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0)
        return -1;
    struct sockaddr_in a;
    if (parse_addr(ip, &a) != 0) {
        close(fd);
        return -1;
    }
    a.sin_port = htons((uint16_t)port);
    if (connect(fd, (struct sockaddr*)&a, sizeof(a)) != 0) {
        printf("NETTEST connect failed\n");
        close(fd);
        return -1;
    }
    set_timeout(fd, 1, 0);
    uint8_t* buf = malloc((size_t)size);
    if (buf == NULL) {
        close(fd);
        return -1;
    }
    memset(buf, 0x5a, (size_t)size);
    uint64_t t0 = now_ms();
    uint64_t end = t0 + (uint64_t)secs * 1000u;
    uint64_t bytes = 0, errs = 0;
    while (now_ms() < end) {
        ssize_t n = send(fd, buf, (size_t)size, 0);
        if (n > 0)
            bytes += (uint64_t)n;
        else
            errs++;
    }
    uint64_t ms = now_ms() - t0;
    if (ms == 0)
        ms = 1;
    printf("NETTEST tcp-tx bytes=%llu errs=%llu ms=%llu kbps=%llu\n",
            (unsigned long long)bytes, (unsigned long long)errs,
            (unsigned long long)ms,
            (unsigned long long)(bytes * 8u / ms));
    free(buf);
    close(fd);
    return 0;
}

static int tcp_rx(int port, int secs) {
    int lfd = socket(AF_INET, SOCK_STREAM, 0);
    if (lfd < 0)
        return -1;
    int one = 1;
    setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in a;
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_addr.s_un.s_addr = htonl(INADDR_ANY);
    a.sin_port = htons((uint16_t)port);
    if (bind(lfd, (struct sockaddr*)&a, sizeof(a)) != 0 || listen(lfd, 1) != 0) {
        printf("NETTEST listen failed\n");
        close(lfd);
        return -1;
    }
    int fd = accept(lfd, NULL, NULL);
    if (fd < 0) {
        close(lfd);
        return -1;
    }
    static uint8_t buf[4096];
    uint64_t t0 = now_ms();
    uint64_t bytes = 0, bad = 0;
    int idle = 0;
    while (1) {
        ssize_t n = recv(fd, buf, sizeof(buf), 0);
        if (n <= 0) {
            if (++idle > 1)
                break;
            continue;
        }
        idle = 0;
        for (ssize_t i = 0; i < n; i++) {
            if (buf[i] != 0x5a) { bad++; break; }
        }
        bytes += (uint64_t)n;
        if (now_ms() - t0 >= (uint64_t)secs * 1000u)
            break;
    }
    uint64_t ms = now_ms() - t0;
    if (ms == 0)
        ms = 1;
    printf("NETTEST tcp-rx bytes=%llu bad=%llu ms=%llu kbps=%llu\n",
            (unsigned long long)bytes, (unsigned long long)bad,
            (unsigned long long)ms,
            (unsigned long long)(bytes * 8u / ms));
    close(fd);
    close(lfd);
    return 0;
}

int main(int argc, char** argv) {
    if (argc >= 2 && strcmp(argv[1], "udp-tx") == 0 && argc >= 5)
        return udp_tx(argv[2], atoi(argv[3]), atoi(argv[4]),
                argc >= 6 ? atoi(argv[5]) : 1400);
    if (argc >= 2 && strcmp(argv[1], "udp-rx") == 0 && argc >= 4)
        return udp_rx(atoi(argv[2]), atoi(argv[3]));
    if (argc >= 2 && strcmp(argv[1], "tcp-tx") == 0 && argc >= 5)
        return tcp_tx(argv[2], atoi(argv[3]), atoi(argv[4]),
                argc >= 6 ? atoi(argv[5]) : 1400);
    if (argc >= 2 && strcmp(argv[1], "tcp-rx") == 0 && argc >= 4)
        return tcp_rx(atoi(argv[2]), atoi(argv[3]));
    printf("usage: nettest udp-tx <ip> <port> <secs> [size]\n"
           "       nettest udp-rx <port> <secs>\n"
           "       nettest tcp-tx <ip> <port> <secs> [size]\n"
           "       nettest tcp-rx <port> <secs>\n");
    return -1;
}
