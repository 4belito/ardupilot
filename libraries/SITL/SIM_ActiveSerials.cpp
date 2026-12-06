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
#include "SIM_ActiveSerials.h"

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL

using namespace SITL;

uint32_t ActiveSerials::mask = 0;

bool ActiveSerials::add(int serial)
{
    if (serial < 0 || serial > 31) {
        return false;
    }
    mask |= (1U << serial);
    return true;
}

bool ActiveSerials::contains(int serial)
{
    return serial >= 0 && serial <= 31 && (mask & (1U << serial)) != 0;
}

#endif  // CONFIG_HAL_BOARD == HAL_BOARD_SITL
