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

#include <gtest/gtest.h>

#include <cstdint>
#include <set>
#include <utility>
#include <vector>

#include "canopen_402_driver/cyclic_objects.hpp"

using ros2_canopen::cyclic_sdo_objects;
using ros2_canopen::is_target_rpdo_mapped;
using ros2_canopen::MotorBase;

namespace
{
struct FakeMapping
{
  std::set<std::pair<uint16_t, uint8_t>> tpdo;
  std::set<std::pair<uint16_t, uint8_t>> rpdo;
  bool is_tpdo_mapped(uint16_t idx, uint8_t sub) const { return tpdo.count({idx, sub}) > 0; }
  bool is_rpdo_mapped(uint16_t idx, uint8_t sub) const { return rpdo.count({idx, sub}) > 0; }
};
const FakeMapping FULL{{{0x6041, 0}, {0x6061, 0}, {0x6064, 0}, {0x606C, 0}}, {{0x6040, 0}}};
}  // namespace

TEST(CyclicObjects, FullyMappedDeviceNeedsNoSdo)
{
  EXPECT_TRUE(cyclic_sdo_objects(FULL, 0).empty());
}

TEST(CyclicObjects, EachUnmappedObjectIsReported)
{
  for (const uint16_t index : {0x6041, 0x6061, 0x6064, 0x606C, 0x6040})
  {
    auto mapping = FULL;
    mapping.tpdo.erase({index, 0});
    mapping.rpdo.erase({index, 0});
    EXPECT_EQ(cyclic_sdo_objects(mapping, 0), std::vector<uint16_t>{index});
  }
}

TEST(CyclicObjects, SecondChannelIsCheckedAtItsOffset)
{
  EXPECT_EQ(
    cyclic_sdo_objects(FULL, 0x800),
    (std::vector<uint16_t>{0x6841, 0x6861, 0x6864, 0x686C, 0x6840}));
}

TEST(CyclicObjects, MappingInTheWrongDirectionNeedsSdo)
{
  const FakeMapping swapped{FULL.rpdo, FULL.tpdo};
  EXPECT_EQ(cyclic_sdo_objects(swapped, 0).size(), 5u);
}

TEST(CyclicObjects, TargetDependsOnModeAndChannel)
{
  const FakeMapping mapping{{}, {{0x607A, 0}, {0x60C1, 1}}};
  EXPECT_TRUE(is_target_rpdo_mapped(mapping, 0, MotorBase::Profiled_Position));
  EXPECT_TRUE(is_target_rpdo_mapped(mapping, 0, MotorBase::Cyclic_Synchronous_Position));
  EXPECT_TRUE(is_target_rpdo_mapped(mapping, 0, MotorBase::Interpolated_Position));
  EXPECT_FALSE(is_target_rpdo_mapped(mapping, 0, MotorBase::Profiled_Velocity));
  EXPECT_FALSE(is_target_rpdo_mapped(mapping, 0, MotorBase::Profiled_Torque));
  EXPECT_FALSE(is_target_rpdo_mapped(mapping, 0x800, MotorBase::Profiled_Position));
  EXPECT_TRUE(is_target_rpdo_mapped(mapping, 0, MotorBase::No_Mode));
}
