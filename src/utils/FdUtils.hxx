/** \copyright
 * Copyright (c) 2018, Balazs Racz
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are  permitted provided that the following conditions are met:
 *
 *  - Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 *
 *  - Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 * \file FdUtils.hxx
 *
 * Helper functions for dealing with posix fds.
 *
 * @author Balazs Racz
 * @date 18 Sep 2018
 */

#ifndef _UTILS_FD_UTILS_HXX_
#define _UTILS_FD_UTILS_HXX_

#include <unistd.h>
#ifdef __WINNT__
#include <winsock2.h>
#else
#include <fcntl.h>
#endif

#include "openmrn_features.h"
#include "utils/logging.h"
#include "utils/macros.h"

struct FdUtils
{
    /// Puts a file descriptor into non-blocking mode, preserving its other
    /// status flags. Crashes if the fcntl call fails.
    ///
    /// Returns the fd so that it can be used inline, e.g. in a constructor
    /// initializer list, to ensure the fd is non-blocking before any flow
    /// that does select-based I/O on it is started.
    ///
    /// @param fd the file descriptor. If negative, nothing is done.
    /// @return fd.
    static int set_nonblocking(int fd)
    {
        if (fd < 0)
        {
            return fd;
        }
#ifdef __WINNT__
        unsigned long par = 1;
        int ret = ioctlsocket(fd, FIONBIO, &par);
        HASSERT(ret == 0);
#else
        int flags = ::fcntl(fd, F_GETFL, 0);
        HASSERT(flags >= 0);
        int ret = ::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
        HASSERT(ret >= 0);
#endif
        return fd;
    }

    /// Performs a reliable read from the given FD. Crashes if the read fails.
    ///
    /// @param fd the file to read data from
    /// @param buf the location to write data to
    /// @param size how many bytes to read
    static void repeated_read(int fd, void *buf, size_t size)
    {
        uint8_t *dst = static_cast<uint8_t *>(buf);
        while (size)
        {
            ssize_t ret = ::read(fd, dst, size);
            ERRNOCHECK("read", ret);
            if (ret == 0)
            {
                DIE("Unexpected EOF reading the config file.");
            }
            size -= ret;
            dst += ret;
        }
    }

    /// Performs a reliable write to the given FD. Crashes if the write fails.
    ///
    /// @param fd the file to write data to
    /// @param buf the location of the data to write
    /// @param size how many bytes to write
    static void repeated_write(int fd, const void *buf, size_t size)
    {
        const uint8_t *dst = static_cast<const uint8_t *>(buf);
        while (size)
        {
            ssize_t ret = ::write(fd, dst, size);
            ERRNOCHECK("write_config", ret);
            if (ret == 0)
            {
                DIE("Unexpected EOF writing the config file.");
            }
            size -= ret;
            dst += ret;
        }
    }

    /// Optimizes the kernel settings like socket and TCP options for an fd
    /// that is an outgoing TCP socket.
    /// @param fd socket file descriptor.
    static void optimize_socket_fd(int fd);

#if OPENMRN_FEATURE_BSD_SOCKETS
    /// Disables the Nagle algorithm on a connected TCP socket, so that small
    /// writes are sent without waiting for the ACK of earlier data. Errors are
    /// ignored, since some socket implementations do not support the option.
    /// @param fd connected socket file descriptor.
    static void set_nodelay(int fd);
#endif

    /// Sets the kernel settings like queuing and terminal settings for an fd
    /// that is an outgoing tty.
    /// @param fd tty file descriptor.
    static void optimize_tty_fd(int fd);

    /// For an fd that is an outgoing link, detects what kind of file
    /// descriptor this is and calls the appropriate optimize call for it.
    static void optimize_fd(int fd);
};

#endif // _UTILS_FD_UTILS_HXX_
