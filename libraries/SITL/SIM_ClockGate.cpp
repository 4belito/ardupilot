/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/*
  Clock gate: see SIM_ClockGate.h
 */
#include "SIM_ClockGate.h"

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace SITL {

bool ClockGate::gated;

bool ClockGate::configure(const char *spec)
{
    // HOST:PORT:PID
    const char *c1 = strchr(spec, ':');
    const char *c2 = c1 ? strchr(c1 + 1, ':') : nullptr;
    if (c1 == nullptr || c2 == nullptr || size_t(c1 - spec) >= sizeof(host)) {
        ::fprintf(stderr, "clock-gate: expected HOST:PORT:PID, got '%s'\n", spec);
        return false;
    }
    memcpy(host, spec, c1 - spec);
    host[c1 - spec] = '\0';
    port = uint16_t(strtoul(c1 + 1, nullptr, 10));
    pid = uint32_t(strtoul(c2 + 1, nullptr, 10));
    if (!sock.connect(host, port)) {
        ::fprintf(stderr, "clock-gate: cannot reach %s:%u\n", host, unsigned(port));
        return false;
    }
    active = true;
    gated = true;
    joined = false;
    granted_us = 0;
    ::printf("clock-gate: conductor %s:%u, participant %u\n", host, unsigned(port), unsigned(pid));
    return true;
}

void ClockGate::send(Kind kind, uint64_t time_us)
{
    last_sent = Msg{MAGIC, uint8_t(kind), PHASE_ADVANCE, ROLE_SIMULATOR, 0, pid, time_us};
    sock.send(&last_sent, sizeof(last_sent));
}

void ClockGate::wait(uint64_t time_now_us)
{
    if (!active || time_now_us < granted_us) {
        return;
    }
    if (!joined) {
        send(Kind::HELLO, 0);
        joined = true;
    } else {
        send(Kind::REPORT, time_now_us);  // reached the grant
    }
    while (time_now_us >= granted_us) {
        Msg msg;
        const ssize_t n = sock.recv(&msg, sizeof(msg), RESEND_MS);
        if (n != ssize_t(sizeof(msg)) || msg.magic != MAGIC) {
            // nothing (or junk) within RESEND_MS: our datagram may be lost
            sock.send(&last_sent, sizeof(last_sent));
            continue;
        }
        switch (Kind(msg.kind)) {
        case Kind::GRANT:
            if (msg.phase != PHASE_ADVANCE) {
                break;
            }
            if (msg.time_us > granted_us) {
                granted_us = msg.time_us;
            } else {
                // a repeated grant: the conductor missed our report
                sock.send(&last_sent, sizeof(last_sent));
            }
            break;
        case Kind::STOP:
            // the run is over: fall back to free-running wall-clock time
            ::printf("clock-gate: conductor stopped at %.3fs\n", time_now_us * 1.0e-6);
            active = false;
            gated = false;
            return;
        default:
            break;
        }
    }
}

}  // namespace SITL

#endif  // CONFIG_HAL_BOARD == HAL_BOARD_SITL
