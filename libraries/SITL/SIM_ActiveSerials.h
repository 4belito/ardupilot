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
  Active serials: MAVLink ports that count as active from boot.

  Enabled with --active-serial N (repeatable; uav-cyber-sim). ArduPilot sends
  some broadcasts (parameter changes, COLLISION) only on "active" MAVLink
  channels, and a channel becomes active only once it has received a packet.
  A port that is read but never written to (a view-only ground station behind
  a one-way relay) would never get them. Marking it active here only adds what
  ArduPilot sends on it; nothing is received. Without the option nothing
  changes.
 */
#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL

#include <stdint.h>

namespace SITL {

class ActiveSerials {
public:
    // mark SERIALn (0-31) active from boot; false if out of range
    static bool add(int serial);

    // whether SERIALn was marked active (a negative n is never)
    static bool contains(int serial);

private:
    static uint32_t mask;
};

}  // namespace SITL

#endif  // CONFIG_HAL_BOARD == HAL_BOARD_SITL
