// Copyright 2022 RobeeRobotics LTD
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gmock/gmock.h>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "test_output.hpp"
#include "robee_transmissions/scara_transmission.hpp"

using hardware_interface::HW_IF_EFFORT;
using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;
using testing::DoubleNear;
using transmission_interface::ActuatorHandle;
using robee_transmission_interface::ScaraTransmission;
using transmission_interface::Exception;
using transmission_interface::JointHandle;
// Floating-point value comparison threshold
const double EPS = 1e-6;

TEST_F(TransmissionTest, ExceptionThrowing)
{
  const std::vector<double> reduction_good = {1.0, 1.0};
  const std::vector<double> reduction_bad1 = {0.0, 0.0};
  const std::vector<double> reduction_bad2 = {1.0, 0.0};
  const std::vector<double> reduction_bad3 = {0.0, 1.0};
  const std::vector<double> offset_good = {1.0, 1.0};
  const std::vector<double> zero_offset = {0, 0};
  const std::vector<double> ppr = {1000.0, 1000.0};

  // Invalid instance creation: Transmission cannot have zero reduction
  EXPECT_THROW(ScaraTransmission(250.0,reduction_bad1,ppr,zero_offset), Exception);
  EXPECT_THROW(ScaraTransmission(250.0,reduction_bad2,ppr,zero_offset), Exception);
  EXPECT_THROW(ScaraTransmission(250.0,reduction_bad3,ppr,zero_offset), Exception);


  EXPECT_THROW(ScaraTransmission(250.0,reduction_bad1,ppr, offset_good), Exception);
  EXPECT_THROW(ScaraTransmission(250.0,reduction_bad2,ppr, offset_good), Exception);
  EXPECT_THROW(ScaraTransmission(250.0,reduction_bad3,ppr, offset_good), Exception);

  // Invalid instance creation: Wrong parameter sizes
  const std::vector<double> reduction_bad_size = {1.0};
  const std::vector<double> & offset_bad_size = reduction_bad_size;
  EXPECT_THROW(ScaraTransmission(250.0,reduction_bad_size,ppr,zero_offset), Exception);
  EXPECT_THROW(ScaraTransmission(250.0,reduction_good, ppr,offset_bad_size), Exception);

  // Valid instance creation
  EXPECT_NO_THROW(ScaraTransmission(250.0,reduction_good,ppr,zero_offset));
  EXPECT_NO_THROW(ScaraTransmission(250.0,reduction_good,ppr, offset_good));
}




TEST_F(TransmissionTest, AccessorValidation)
{
  std::vector<double> jnt_reduction = {4.0, -4.0};
  std::vector<double> jnt_offset = {1.0, -1.0};

  ScaraTransmission trans(250,jnt_reduction, {1000.0,1000.0}, jnt_offset);

  EXPECT_EQ(2u, trans.num_actuators());
  EXPECT_EQ(2u, trans.num_joints());
  EXPECT_EQ(4.0, trans.get_joint_reduction()[0]);
  EXPECT_EQ(-4.0, trans.get_joint_reduction()[1]);
  EXPECT_EQ(1.0, trans.get_joint_offset()[0]);
  EXPECT_EQ(-1.0, trans.get_joint_offset()[1]);
}

void testConfigureWithBadHandles(std::string interface_name)
{
  ScaraTransmission trans(250,{1.0, 1.0},{1000.0,1000.0}, {0.0, 0.0});
  double dummy;

  auto a1_handle = ActuatorHandle("act1", interface_name, &dummy);
  auto a2_handle = ActuatorHandle("act2", interface_name, &dummy);
  auto a3_handle = ActuatorHandle("act3", interface_name, &dummy);
  auto j1_handle = JointHandle("joint1", interface_name, &dummy);
  auto j2_handle = JointHandle("joint2", interface_name, &dummy);
  auto j3_handle = JointHandle("joint3", interface_name, &dummy);
  auto invalid_a1_handle = ActuatorHandle("act1", interface_name, nullptr);
  auto invalid_j1_handle = JointHandle("joint1", interface_name, nullptr);

  EXPECT_THROW(trans.configure({}, {}), Exception);
  EXPECT_THROW(trans.configure({j1_handle}, {}), Exception);
  EXPECT_THROW(trans.configure({j1_handle}, {a1_handle}), Exception);
  EXPECT_THROW(trans.configure({}, {a1_handle}), Exception);
  EXPECT_THROW(trans.configure({j1_handle, j2_handle}, {a1_handle}), Exception);
  EXPECT_THROW(trans.configure({j1_handle}, {a1_handle, a2_handle}), Exception);
  EXPECT_THROW(
    trans.configure({j1_handle, j2_handle, j3_handle}, {a1_handle, a2_handle}), Exception);
  EXPECT_THROW(
    trans.configure({j1_handle, j2_handle}, {a1_handle, a2_handle, a3_handle}), Exception);
  EXPECT_THROW(
    trans.configure({j1_handle, j2_handle, j3_handle}, {a1_handle, a2_handle, a3_handle}),
    Exception);
  EXPECT_THROW(trans.configure({j1_handle, j2_handle}, {invalid_a1_handle, a2_handle}), Exception);
  EXPECT_THROW(trans.configure({invalid_j1_handle, j2_handle}, {a1_handle, a2_handle}), Exception);
  EXPECT_THROW(
    trans.configure({invalid_j1_handle, j2_handle}, {invalid_a1_handle, a2_handle}), Exception);
}

TEST_F(TransmissionTest, FailsWithBadHandles)
{
  testConfigureWithBadHandles(HW_IF_POSITION);
  testConfigureWithBadHandles(HW_IF_VELOCITY);
  testConfigureWithBadHandles(HW_IF_EFFORT);
}

// Check independent expected encoder counts, including aliased hardware storage.
class ScaraConversionTest : public TransmissionTest,
                            public ::testing::WithParamInterface<bool>
{
protected:
    void check_conversion(const std::string & interface_name,
                          const std::vector<double> & offset,
                          const std::vector<double> & expected_joint)
    {
        double actuator[2] = {200.0, -375.0};
        double separate_joint[2] = {0.0, 0.0};
        double * joint = GetParam() ? actuator : separate_joint;
        ScaraTransmission transmission(2.0,
                                       {2.0, -3.0},
                                       {400.0, 1000.0},
                                       offset);
        transmission.configure({JointHandle("joint1",
                                            interface_name,
                                            &joint[0]),
                                JointHandle("joint2",
                                            interface_name,
                                            &joint[1])},
                               {ActuatorHandle("act1",
                                               interface_name,
                                               &actuator[0]),
                                ActuatorHandle("act2",
                                               interface_name,
                                               &actuator[1])});
        transmission.actuator_to_joint();
        EXPECT_NEAR(joint[0],
                    expected_joint[0],
                    EPS);
        EXPECT_NEAR(joint[1],
                    expected_joint[1],
                    EPS);

        // Reset inputs independently so inverse bugs cannot cancel forward bugs.
        joint[0] = expected_joint[0];
        joint[1] = expected_joint[1];
        transmission.joint_to_actuator();
        EXPECT_NEAR(actuator[0],
                    200.0,
                    EPS);
        EXPECT_NEAR(actuator[1],
                    -375.0,
                    EPS);
    }
};

TEST_P(ScaraConversionTest, PositionIncludesOffsets)
{
    check_conversion(HW_IF_POSITION,
                     {0.25, -0.5},
                     {M_PI / 8.0 + 0.25, M_PI / 4.0 - 0.5});
}

TEST_P(ScaraConversionTest, VelocityIgnoresOffsets)
{
    check_conversion(HW_IF_VELOCITY,
                     {0.25, -0.5},
                     {M_PI / 8.0, M_PI / 4.0});
}

INSTANTIATE_TEST_SUITE_P(Storage,
                        ScaraConversionTest,
                        ::testing::Bool());
