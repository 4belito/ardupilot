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
  Clock gate: hold SITL time at the grants of an external conductor.

  Enabled with --clock-gate HOST:PORT:PID (uav-cyber-sim). The conductor grants
  sim time in steps; SITL runs up to each grant, reports the time it reached,
  and blocks until the next grant. Wall-clock pacing (sync_frame_time) is then
  the conductor's job. Without the option nothing here runs.

  Wire format (little endian, 20 bytes), shared with simulator/clock/protocol.py:
    uint32 magic 'UCLK', uint8 kind, uint8 phase, uint8 role, uint8 pad,
    uint32 pid, uint64 time_us
 */
#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL

#include <stdint.h>
#include <AP_Common/AP_Common.h>
#include <AP_HAL/utility/Socket_native.h>

namespace SITL {

class ClockGate {
public:
    // parse "HOST:PORT:PID" and open the socket; false if malformed
    bool configure(const char *spec);

    bool enabled() const { return active; }

    // true while any gate holds this process's clock: code that would wait
    // on another thread by advancing sim time must not, or that wait would
    // last a wall-clock-dependent number of sim steps
    static bool any_active() { return gated; }

    // block while time_now_us has reached the latest grant
    void wait(uint64_t time_now_us);

private:
    enum class Kind : uint8_t { HELLO = 1, REPORT = 2, GRANT = 3, BYE = 4, STOP = 5 };
    static constexpr uint8_t PHASE_ADVANCE = 0;
    static constexpr uint8_t ROLE_SIMULATOR = 0;
    static constexpr uint32_t MAGIC = 0x4B4C4355;  // "UCLK"
    static constexpr uint32_t RESEND_MS = 500;

    struct PACKED Msg {
        uint32_t magic;
        uint8_t kind;
        uint8_t phase;
        uint8_t role;
        uint8_t pad;
        uint32_t pid;
        uint64_t time_us;
    };

    void send(Kind kind, uint64_t time_us);

    SocketAPM_native sock{true};
    char host[64];
    uint16_t port;
    uint32_t pid;
    bool active;
    bool joined;
    uint64_t granted_us;  // may run while time_now_us < granted_us
    Msg last_sent;
    static bool gated;
};

}  // namespace SITL

#endif  // CONFIG_HAL_BOARD == HAL_BOARD_SITL
