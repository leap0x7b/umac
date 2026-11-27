/*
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

#ifndef SERIAL_H
#define SERIAL_H

#include <stdint.h>

/*
 * Host serial bridges for SCC channels A (modem) and B (printer).
 *
 * Channel is 0 for A and 1 for B.  Mode strings:
 *   none            no host bridge (default)
 *   stdio           use stdin for receive and stdout for transmit
 *   pty             create a pseudo-terminal, print its slave path
 *   tcp:<port>      listen for a TCP connection on <port>
 *   unix:<path>     listen on a Unix-domain socket
 *
 * Only one channel may use stdio.  Call serial_stdio_prepare() early
 * (before status output) so emulator messages are moved to stderr and
 * stdout stays clean for serial data.
 *
 * serial_init() returns 0 on success, -1 on error.
 */
int     serial_stdio_prepare(void);
int     serial_init(int channel, const char *mode);
void    serial_poll(void);
void    serial_tx(int channel, uint8_t data);
int     serial_is_enabled(int channel);
/* PTY slave path or Unix socket path, or "" when not applicable. */
const char *serial_get_path(int channel);
void    serial_shutdown(void);

#endif
