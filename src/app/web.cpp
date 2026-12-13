// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
#include "web.hpp"

#include <arpa/inet.h>
#include <errno.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <cctype>
#include <csignal>
#include <cstdio>
#include <cstring>

#include "control_api.hpp"
#include "status_json.hpp"

namespace ms2mm::app {

namespace {

volatile std::sig_atomic_t g_stop = 0;

void on_signal(int) { g_stop = 1; }

constexpr std::size_t kRequestMax = 8192;
constexpr std::size_t kJsonMax = 16384;

bool send_all(int fd, const char* data, std::size_t len) {
    while (len > 0) {
        const ssize_t n = ::send(fd, data, len, 0);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return false;
        }
        data += n;
        len -= static_cast<std::size_t>(n);
    }
    return true;
}

void respond(int fd, int code, const char* reason, const char* type, const char* body,
             std::size_t len) {
    char head[256];
    const int n = std::snprintf(head, sizeof head,
                                "HTTP/1.0 %d %s\r\n"
                                "Content-Type: %s\r\n"
                                "Content-Length: %zu\r\n"
                                "Cache-Control: no-store\r\n"
                                "X-Content-Type-Options: nosniff\r\n"
                                "Connection: close\r\n\r\n",
                                code, reason, type, len);
    if (n > 0 && send_all(fd, head, static_cast<std::size_t>(n))) {
        send_all(fd, body, len);
    }
}

void respond_text(int fd, int code, const char* reason, const char* body) {
    respond(fd, code, reason, "text/plain; charset=utf-8", body, std::strlen(body));
}

int hex(char c) {
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    return -1;
}

// Decodes %XX and '+' in place.
void url_decode(char* s) {
    char* out = s;
    for (char* p = s; *p != '\0'; ++p) {
        if (*p == '+') {
            *out++ = ' ';
        } else if (*p == '%' && hex(p[1]) >= 0 && hex(p[2]) >= 0) {
            *out++ = static_cast<char>(hex(p[1]) * 16 + hex(p[2]));
            p += 2;
        } else {
            *out++ = *p;
        }
    }
    *out = '\0';
}

// Finds key=value in a query string (modified in place); nullptr if absent.
const char* query_get(char* query, const char* key, char* scratch, std::size_t scratch_size) {
    if (query == nullptr) {
        return nullptr;
    }
    const std::size_t klen = std::strlen(key);
    for (char* p = query; *p != '\0';) {
        char* amp = std::strchr(p, '&');
        const std::size_t len = amp != nullptr ? static_cast<std::size_t>(amp - p) : std::strlen(p);
        if (len > klen && std::strncmp(p, key, klen) == 0 && p[klen] == '=') {
            const std::size_t vlen = len - klen - 1;
            if (vlen + 1 > scratch_size) {
                return nullptr;
            }
            std::memcpy(scratch, p + klen + 1, vlen);
            scratch[vlen] = '\0';
            url_decode(scratch);
            return scratch;
        }
        if (amp == nullptr) {
            break;
        }
        p = amp + 1;
    }
    return nullptr;
}

bool has_header(const char* request, const char* name, const char* value) {
    // Case-insensitive name match at the start of a line.
    const std::size_t nlen = std::strlen(name);
    for (const char* p = std::strstr(request, "\r\n"); p != nullptr; p = std::strstr(p + 2, "\r\n")) {
        const char* line = p + 2;
        bool same = true;
        for (std::size_t i = 0; i < nlen; ++i) {
            if (line[i] == '\0' ||
                std::tolower(static_cast<unsigned char>(line[i])) !=
                    std::tolower(static_cast<unsigned char>(name[i]))) {
                same = false;
                break;
            }
        }
        if (same && line[nlen] == ':') {
            const char* v = line + nlen + 1;
            while (*v == ' ') {
                ++v;
            }
            return std::strncmp(v, value, std::strlen(value)) == 0;
        }
    }
    return false;
}

void handle(World& w, int fd) {
    char req[kRequestMax];
    std::size_t len = 0;
    // Read until the end of the headers (we never need a body).
    while (len + 1 < sizeof req) {
        const ssize_t n = ::recv(fd, req + len, sizeof req - 1 - len, 0);
        if (n <= 0) {
            if (n < 0 && errno == EINTR) {
                continue;
            }
            break;
        }
        len += static_cast<std::size_t>(n);
        req[len] = '\0';
        if (std::strstr(req, "\r\n\r\n") != nullptr) {
            break;
        }
    }
    req[len] = '\0';
    if (std::strstr(req, "\r\n\r\n") == nullptr) {
        respond_text(fd, 400, "Bad Request", "bad request\n");
        return;
    }

    // Request line: METHOD SP TARGET SP VERSION
    char method[8] = {};
    char target[1024] = {};
    if (std::sscanf(req, "%7s %1023s", method, target) != 2) {
        respond_text(fd, 400, "Bad Request", "bad request\n");
        return;
    }
    char* query = std::strchr(target, '?');
    if (query != nullptr) {
        *query++ = '\0';
    }
    const bool get = std::strcmp(method, "GET") == 0;
    const bool post = std::strcmp(method, "POST") == 0;

    if (get && (std::strcmp(target, "/") == 0 || std::strcmp(target, "/index.html") == 0)) {
        const char* page = web_page();
        respond(fd, 200, "OK", "text/html; charset=utf-8", page, std::strlen(page));
        return;
    }
    if (get && std::strcmp(target, "/api/status") == 0) {
        static char json[kJsonMax];
        const std::size_t n = format_status_json(w, json, sizeof json);
        respond(fd, 200, "OK", "application/json", json, n);
        return;
    }
    if (get && std::strcmp(target, "/api/cell") == 0) {
        static char json[kJsonMax];
        const std::size_t n = format_cell_json(w, json, sizeof json);
        respond(fd, 200, "OK", "application/json", json, n);
        return;
    }
    if (std::strcmp(target, "/api/ctl") == 0) {
        if (!post) {
            respond_text(fd, 405, "Method Not Allowed", "use POST\n");
            return;
        }
        if (!has_header(req, "X-ms2mm", "1")) {
            respond_text(fd, 403, "Forbidden", "missing X-ms2mm header\n");
            return;
        }
        char s_what[32];
        char s_a[64];
        char s_b[64];
        const char* what = query_get(query, "what", s_what, sizeof s_what);
        const char* a = query_get(query, "a", s_a, sizeof s_a);
        const char* b = query_get(query, "b", s_b, sizeof s_b);
        const CtlResult r = apply_ctl(w, what, a, b);
        char body[96];
        std::snprintf(body, sizeof body, "{\"ok\":%s,\"result\":\"%s\"}",
                      r == CtlResult::Ok ? "true" : "false", to_string(r));
        respond(fd, r == CtlResult::Ok ? 200 : 400, r == CtlResult::Ok ? "OK" : "Bad Request",
                "application/json", body, std::strlen(body));
        return;
    }
    respond_text(fd, 404, "Not Found", "not found\n");
}

}  // namespace

int run_web(World& w, int port) {
    ::signal(SIGINT, on_signal);
    ::signal(SIGTERM, on_signal);
    ::signal(SIGPIPE, SIG_IGN);

    const int srv = ::socket(AF_INET, SOCK_STREAM, 0);
    if (srv < 0) {
        std::perror("web: socket");
        return 1;
    }
    const int one = 1;
    ::setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(static_cast<std::uint16_t>(port));
    if (::bind(srv, reinterpret_cast<sockaddr*>(&addr), sizeof addr) < 0) {
        std::perror("web: bind");
        ::close(srv);
        return 1;
    }
    if (::listen(srv, 8) < 0) {
        std::perror("web: listen");
        ::close(srv);
        return 1;
    }
    std::printf("web: panel on port %d (open http://<target address>:%d/)\n", port, port);
    std::fflush(stdout);

    while (g_stop == 0) {
        health_beat(w, Role::Web);
        pollfd pfd{srv, POLLIN, 0};
        const int ready = ::poll(&pfd, 1, 200);
        if (ready <= 0) {
            continue;  // timeout, or a signal: the loop condition decides
        }
        const int fd = ::accept(srv, nullptr, nullptr);
        if (fd < 0) {
            continue;
        }
        timeval tv{};
        tv.tv_sec = 1;  // a slow or silent client cannot hold the panel
        ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
        ::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
        handle(w, fd);
        ::close(fd);
    }
    ::close(srv);
    return 0;
}

}  // namespace ms2mm::app
