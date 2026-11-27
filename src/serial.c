/* umac host serial bridges
 *
 * Bridges the emulated SCC's two serial channels to host resources:
 * pseudo-terminals, TCP listeners, or Unix-domain sockets.  The Mac
 * channel A is the modem port and channel B is the printer port.
 *
 * The host side is deliberately raw byte-oriented: the Mac's SCC
 * handles framing/baud configuration, while the host just sees the
 * byte stream.
 *
 * Copyright 2024 Matt Evans
 *
 * Permission is hereby granted, free of charge, to any person
 * obtaining a copy of this software and associated documentation files
 * (the "Software"), to deal in the Software without restriction,
 * including without limitation the rights to use, copy, modify, merge,
 * publish, distribute, sublicense, and/or sell copies of the Software,
 * and to permit persons to whom the Software is furnished to do so,
 * subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be
 * included in all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
 * NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS
 * BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN
 * ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
 * CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "serial.h"
#include "scc.h"

#if defined(__unix__) || defined(__APPLE__)

#include <poll.h>
#include <signal.h>
#include <termios.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <netinet/in.h>
#include <sys/un.h>

#define SERIAL_TX_BUFFER        4096

enum serial_type {
        SERIAL_NONE = 0,
        SERIAL_STDIO,
        SERIAL_PTY,
        SERIAL_TCP,
        SERIAL_UX
};

struct serial_port {
        int             type;
        int             fd;             /* PTY master / socket / stdin */
        int             out_fd;         /* output fd (same as fd except stdio) */
        int             listen_fd;      /* TCP/Unix listener */
        char            path[108];      /* PTY slave or Unix socket path */
        int             cts;
        uint8_t         txbuf[SERIAL_TX_BUFFER];
        unsigned int    tx_head, tx_tail, tx_count;
};

static struct serial_port ports[2] = {
        { .type = SERIAL_NONE, .fd = -1, .out_fd = -1, .listen_fd = -1 },
        { .type = SERIAL_NONE, .fd = -1, .out_fd = -1, .listen_fd = -1 }
};
static int serial_initialized;

/* stdio mode keeps a private duplicate of the original stdout so that
 * emulator status output can be redirected to stderr. */
static int serial_stdio_out_fd = -1;
static int serial_stdio_owner = -1;
static int serial_stdio_termios_saved;
static struct termios serial_stdio_termios;

int serial_stdio_prepare(void)
{
        int out;
        struct termios tio;

        if (serial_stdio_out_fd >= 0)
                return 0;

        fflush(stdout);
        out = dup(STDOUT_FILENO);
        if (out < 0)
                return -1;

        /* Keep stdout for serial data and send printf/status output to
         * stderr from here on. */
        if (dup2(STDERR_FILENO, STDOUT_FILENO) < 0) {
                close(out);
                return -1;
        }
        serial_stdio_out_fd = out;

        /* On an interactive terminal, turn off canonical input and echo
         * so bytes pass through immediately.  Keep ISIG, so Ctrl-C still
         * terminates the emulator. */
        if (isatty(STDIN_FILENO) && tcgetattr(STDIN_FILENO, &tio) == 0) {
                serial_stdio_termios = tio;
                serial_stdio_termios_saved = 1;
                tio.c_lflag &= ~(ICANON | ECHO);
                tio.c_iflag &= ~(ICRNL | INLCR | IXON | IXOFF);
                tio.c_oflag &= ~OPOST;
                tio.c_cc[VMIN] = 1;
                tio.c_cc[VTIME] = 0;
                tcsetattr(STDIN_FILENO, TCSANOW, &tio);
        }
        return 0;
}

static void serial_set_cts(int channel, int state)
{
        struct serial_port *p = &ports[channel];

        if (p->cts == !!state)
                return;
        p->cts = !!state;
        scc_set_cts_line(channel, state);
}

static int serial_set_nonblock(int fd)
{
        int flags = fcntl(fd, F_GETFL, 0);

        if (flags < 0)
                return -1;
        return fcntl(fd, F_SETFL, flags | O_NONBLOCK);
}

static void serial_disconnect(int channel, struct serial_port *p)
{
        if (p->fd >= 0) {
                close(p->fd);
                p->fd = -1;
        }
        p->out_fd = -1;
        p->tx_head = p->tx_tail = p->tx_count = 0;
        if (p->type == SERIAL_TCP || p->type == SERIAL_UX)
                serial_set_cts(channel, 0);
        fprintf(stderr, "Serial %c: disconnected\n", channel ? 'B' : 'A');
}

static int serial_open_pty(int channel, struct serial_port *p)
{
        int master, slave;
        char *name;
        struct termios tio;

        master = posix_openpt(O_RDWR | O_NOCTTY);
        if (master < 0)
                return -1;
        if (grantpt(master) < 0 || unlockpt(master) < 0) {
                close(master);
                return -1;
        }

        name = ptsname(master);
        if (!name) {
                close(master);
                return -1;
        }
        snprintf(p->path, sizeof(p->path), "%s", name);

        /* The slave is opened briefly so its line discipline can be put
         * into raw 8N1 mode before an external terminal opens it.
         */
        slave = open(p->path, O_RDWR | O_NOCTTY);
        if (slave >= 0) {
                if (tcgetattr(slave, &tio) == 0) {
                        cfmakeraw(&tio);
                        tcsetattr(slave, TCSANOW, &tio);
                }
                close(slave);
        }

        if (serial_set_nonblock(master) < 0) {
                close(master);
                return -1;
        }

        p->fd = master;
        p->out_fd = master;
        p->type = SERIAL_PTY;
        serial_set_cts(channel, 1);
        printf("Serial %c: PTY %s\n", channel ? 'B' : 'A', p->path);
        return 0;
}

static int serial_open_tcp(int channel, struct serial_port *p,
                           unsigned int port)
{
        struct sockaddr_in addr;
        socklen_t addrlen = sizeof(addr);
        int one = 1;
        int fd;

        fd = socket(AF_INET, SOCK_STREAM, 0);
        if (fd < 0)
                return -1;

        setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

        memset(&addr, 0, sizeof(addr));
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        addr.sin_port = htons((uint16_t)port);

        if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0 ||
            listen(fd, 1) < 0 ||
            serial_set_nonblock(fd) < 0) {
                close(fd);
                return -1;
        }

        if (getsockname(fd, (struct sockaddr *)&addr, &addrlen) == 0)
                port = ntohs(addr.sin_port);

        p->listen_fd = fd;
        p->fd = -1;
        p->out_fd = -1;
        p->type = SERIAL_TCP;
        serial_set_cts(channel, 0);
        printf("Serial %c: TCP port %u\n", channel ? 'B' : 'A', port);
        return 0;
}

static int serial_open_unix(int channel, struct serial_port *p,
                            const char *path)
{
        struct sockaddr_un addr;
        int fd;

        if (strlen(path) >= sizeof(addr.sun_path))
                return -1;

        fd = socket(AF_UNIX, SOCK_STREAM, 0);
        if (fd < 0)
                return -1;

        memset(&addr, 0, sizeof(addr));
        addr.sun_family = AF_UNIX;
        snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", path);
        unlink(path);

        if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0 ||
            listen(fd, 1) < 0 ||
            serial_set_nonblock(fd) < 0) {
                close(fd);
                unlink(path);
                return -1;
        }

        snprintf(p->path, sizeof(p->path), "%s", path);
        p->listen_fd = fd;
        p->fd = -1;
        p->out_fd = -1;
        p->type = SERIAL_UX;
        serial_set_cts(channel, 0);
        printf("Serial %c: Unix socket %s\n", channel ? 'B' : 'A', path);
        return 0;
}

static int serial_accept(int channel, struct serial_port *p)
{
        int fd;

        if (p->listen_fd < 0 || p->fd >= 0)
                return 0;

        fd = accept(p->listen_fd, NULL, NULL);
        if (fd < 0)
                return 0;
        if (serial_set_nonblock(fd) < 0) {
                close(fd);
                return 0;
        }

        p->fd = fd;
        p->out_fd = fd;
        p->tx_head = p->tx_tail = p->tx_count = 0;
        serial_set_cts(channel, 1);
        printf("Serial %c: connected\n", channel ? 'B' : 'A');
        return 1;
}

static ssize_t serial_write_bytes(struct serial_port *p, const uint8_t *data,
                                  size_t len)
{
        if (p->type == SERIAL_TCP || p->type == SERIAL_UX) {
#ifdef MSG_NOSIGNAL
                return send(p->out_fd, data, len, MSG_NOSIGNAL);
#else
                return write(p->out_fd, data, len);
#endif
        }
        return write(p->out_fd, data, len);
}

static void serial_flush(int channel, struct serial_port *p)
{
        while (p->out_fd >= 0 && p->tx_count) {
                size_t contiguous = SERIAL_TX_BUFFER - p->tx_head;
                ssize_t n;

                if (contiguous > p->tx_count)
                        contiguous = p->tx_count;
                n = serial_write_bytes(p, p->txbuf + p->tx_head, contiguous);
                if (n > 0) {
                        p->tx_head = (p->tx_head + (unsigned int)n) %
                                     SERIAL_TX_BUFFER;
                        p->tx_count -= (unsigned int)n;
                        continue;
                }
                if (n < 0 && errno == EINTR)
                        continue;
                if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
                        return;
                if (n < 0 && errno == EIO && p->type == SERIAL_PTY) {
                        /* No process has the slave open yet. */
                        p->tx_head = p->tx_tail = p->tx_count = 0;
                        return;
                }
                if (p->type == SERIAL_STDIO) {
                        close(p->out_fd);
                        p->out_fd = -1;
                        serial_stdio_out_fd = -1;
                        p->tx_head = p->tx_tail = p->tx_count = 0;
                        return;
                }
                serial_disconnect(channel, p);
                return;
        }

        if (!p->tx_count)
                p->tx_head = p->tx_tail = 0;
}

static void serial_read(int channel, struct serial_port *p)
{
        uint8_t buf[64];
        int free_space;
        ssize_t n;

        if (p->fd < 0)
                return;

        if (p->type == SERIAL_STDIO) {
                struct pollfd pfd = { .fd = p->fd, .events = POLLIN };

                if (poll(&pfd, 1, 0) <= 0)
                        return;
                if (!(pfd.revents & POLLIN)) {
                        if (pfd.revents & (POLLHUP | POLLERR | POLLNVAL))
                                p->fd = -1;
                        return;
                }
        }

        /* Do not read faster than the SCC receive FIFO can accept. */
        free_space = scc_rx_free(channel);
        if (free_space <= 0)
                return;
        if (free_space > (int)sizeof(buf))
                free_space = sizeof(buf);

        n = read(p->fd, buf, (size_t)free_space);
        if (n > 0) {
                for (ssize_t i = 0; i < n; i++)
                        scc_rx(channel, buf[i]);
                return;
        }
        if (n == 0) {
                if (p->type == SERIAL_STDIO)
                        p->fd = -1;
                else if (p->type != SERIAL_PTY)
                        serial_disconnect(channel, p);
                return;
        }
        if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)
                return;
        if (errno == EIO && p->type == SERIAL_PTY)
                return;
        if (p->type == SERIAL_STDIO)
                p->fd = -1;
        else
                serial_disconnect(channel, p);
}

int serial_init(int channel, const char *mode)
{
        struct serial_port *p;
        const char *arg;
        char *end;
        unsigned long port;
        int r = -1;

        if (channel != 0 && channel != 1)
                return -1;

        p = &ports[channel];
        if (!mode || !*mode || !strcmp(mode, "none")) {
                if (p->type != SERIAL_STDIO) {
                        if (p->fd >= 0)
                                close(p->fd);
                        if (p->listen_fd >= 0)
                                close(p->listen_fd);
                        if (p->type == SERIAL_UX && p->path[0])
                                unlink(p->path);
                }
                if (serial_stdio_owner == channel)
                        serial_stdio_owner = -1;
                memset(p, 0, sizeof(*p));
                p->type = SERIAL_NONE;
                p->fd = p->listen_fd = p->out_fd = -1;
                p->cts = 0;
                scc_set_cts_line(channel, 0);
                return 0;
        }

        if (!serial_initialized) {
                signal(SIGPIPE, SIG_IGN);
                serial_initialized = 1;
        }

        /* Replace any previous bridge for this channel. */
        if (p->type != SERIAL_STDIO) {
                if (p->fd >= 0)
                        close(p->fd);
                if (p->listen_fd >= 0)
                        close(p->listen_fd);
                if (p->type == SERIAL_UX && p->path[0])
                        unlink(p->path);
        }
        if (serial_stdio_owner == channel)
                serial_stdio_owner = -1;
        memset(p, 0, sizeof(*p));
        p->fd = p->listen_fd = p->out_fd = -1;

        if (!strcmp(mode, "pty")) {
                r = serial_open_pty(channel, p);
        } else if (!strncmp(mode, "tcp:", 4)) {
                arg = mode + 4;
                errno = 0;
                port = strtoul(arg, &end, 10);
                if (!errno && end != arg && *end == '\0' && port <= 65535)
                        r = serial_open_tcp(channel, p, (unsigned int)port);
        } else if (!strncmp(mode, "unix:", 5)) {
                r = serial_open_unix(channel, p, mode + 5);
        } else if (!strcmp(mode, "stdio")) {
                if (serial_stdio_owner >= 0 &&
                    serial_stdio_owner != channel) {
                        fprintf(stderr, "Serial %c: stdio is already used by the other channel\n",
                                channel ? 'B' : 'A');
                        r = -1;
                } else if (serial_stdio_prepare() < 0) {
                        r = -1;
                } else {
                        p->type = SERIAL_STDIO;
                        p->fd = STDIN_FILENO;
                        p->out_fd = serial_stdio_out_fd;
                        serial_stdio_owner = channel;
                        serial_set_cts(channel, 1);
                        printf("Serial %c: stdio\n", channel ? 'B' : 'A');
                        r = 0;
                }
        }

        if (r < 0) {
                p->type = SERIAL_NONE;
                fprintf(stderr, "Serial %c: unsupported or unavailable mode '%s'\n",
                        channel ? 'B' : 'A', mode);
                return -1;
        }
        return 0;
}

void serial_poll(void)
{
        for (int channel = 0; channel < 2; channel++) {
                struct serial_port *p = &ports[channel];

                if (p->type == SERIAL_NONE)
                        continue;

                serial_accept(channel, p);
                serial_flush(channel, p);
                serial_read(channel, p);
        }
}

void serial_tx(int channel, uint8_t data)
{
        struct serial_port *p;

        if (channel != 0 && channel != 1)
                return;
        p = &ports[channel];
        if (p->type == SERIAL_NONE || p->out_fd < 0)
                return;

        if (p->tx_count >= SERIAL_TX_BUFFER)
                return;
        p->txbuf[p->tx_tail] = data;
        p->tx_tail = (p->tx_tail + 1) % SERIAL_TX_BUFFER;
        p->tx_count++;
}

int serial_is_enabled(int channel)
{
        if (channel != 0 && channel != 1)
                return 0;
        return ports[channel].type != SERIAL_NONE;
}

const char *serial_get_path(int channel)
{
        if (channel != 0 && channel != 1)
                return "";
        if (ports[channel].type != SERIAL_PTY &&
            ports[channel].type != SERIAL_UX)
                return "";
        return ports[channel].path;
}

void serial_shutdown(void)
{
        for (int channel = 0; channel < 2; channel++) {
                struct serial_port *p = &ports[channel];

                if (p->type != SERIAL_STDIO) {
                        if (p->fd >= 0)
                                close(p->fd);
                        if (p->listen_fd >= 0)
                                close(p->listen_fd);
                        if (p->type == SERIAL_UX && p->path[0])
                                unlink(p->path);
                }
                p->fd = p->listen_fd = p->out_fd = -1;
                p->type = SERIAL_NONE;
        }

        if (serial_stdio_termios_saved) {
                tcsetattr(STDIN_FILENO, TCSANOW, &serial_stdio_termios);
                serial_stdio_termios_saved = 0;
        }
        if (serial_stdio_out_fd >= 0) {
                fflush(stdout);
                dup2(serial_stdio_out_fd, STDOUT_FILENO);
                close(serial_stdio_out_fd);
                serial_stdio_out_fd = -1;
        }
        serial_stdio_owner = -1;
}

#else /* !Unix */

int serial_stdio_prepare(void) { return 0; }

int serial_init(int channel, const char *mode)
{
        (void)channel;
        if (!mode || !*mode || !strcmp(mode, "none"))
                return 0;
        fprintf(stderr, "Serial bridges are not supported on this platform\n");
        return -1;
}

void serial_poll(void) {}
void serial_tx(int channel, uint8_t data) { (void)channel; (void)data; }
int serial_is_enabled(int channel) { (void)channel; return 0; }
const char *serial_get_path(int channel) { (void)channel; return ""; }
void serial_shutdown(void) {}

#endif
