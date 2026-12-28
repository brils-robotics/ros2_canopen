//    Copyright 2022 Harshavadan Deshpande
//                   Christoph Hellmann Santos
//
//    Licensed under the Apache License, Version 2.0 (the "License");
//    you may not use this file except in compliance with the License.
//    You may obtain a copy of the License at
//
//        http://www.apache.org/licenses/LICENSE-2.0
//
//    Unless required by applicable law or agreed to in writing, software
//    distributed under the License is distributed on an "AS IS" BASIS,
//    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//    See the License for the specific language governing permissions and
//    limitations under the License.

#ifndef CANOPEN_402_DRIVER__CYCLIC_OBJECTS_HPP_
#define CANOPEN_402_DRIVER__CYCLIC_OBJECTS_HPP_

#include <cstdint>
#include <vector>

#include "canopen_402_driver/base.hpp"

namespace ros2_canopen
{
/**
 * @brief Objects that Motor402 accesses by SDO in every poll cycle, whatever the mode
 *
 * 0x6077 is missing here, because Motor402 only reads it if it is mapped to a TPDO.
 *
 * @tparam Driver Provides is_tpdo_mapped() and is_rpdo_mapped(), see LelyDriverBridge
 */
template <class Driver>
std::vector<uint16_t> cyclic_sdo_objects(const Driver & driver, uint16_t channel_offset)
{
  std::vector<uint16_t> objects;
  // Status word, mode display, position, velocity
  for (const uint16_t base : {0x6041, 0x6061, 0x6064, 0x606C})
  {
    const uint16_t index = base + channel_offset;
    if (!driver.is_tpdo_mapped(index, 0)) objects.push_back(index);
  }
  const uint16_t control_word = 0x6040 + channel_offset;
  if (!driver.is_rpdo_mapped(control_word, 0)) objects.push_back(control_word);
  return objects;
}

/// Whether the target of the mode is written by PDO. True for modes without a target object.
template <class Driver>
bool is_target_rpdo_mapped(const Driver & driver, uint16_t channel_offset, uint16_t mode)
{
  switch (mode)
  {
    case MotorBase::Profiled_Position:
    case MotorBase::Cyclic_Synchronous_Position:
      return driver.is_rpdo_mapped(0x607A + channel_offset, 0);
    case MotorBase::Velocity:
      return driver.is_rpdo_mapped(0x6042 + channel_offset, 0);
    case MotorBase::Profiled_Velocity:
    case MotorBase::Cyclic_Synchronous_Velocity:
      return driver.is_rpdo_mapped(0x60FF + channel_offset, 0);
    case MotorBase::Profiled_Torque:
    case MotorBase::Cyclic_Synchronous_Torque:
      return driver.is_rpdo_mapped(0x6071 + channel_offset, 0);
    case MotorBase::Interpolated_Position:
      return driver.is_rpdo_mapped(0x60C1 + channel_offset, 1);
    default:
      return true;
  }
}
}  // namespace ros2_canopen

#endif  // CANOPEN_402_DRIVER__CYCLIC_OBJECTS_HPP_
