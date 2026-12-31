/*
 * SimulatorTest.cc
 * RVO2-3D Library
 *
 * SPDX-FileCopyrightText: 2008 University of North Carolina at Chapel Hill
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     https://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * Please send all bug reports to <geom@cs.unc.edu>.
 *
 * The authors may be contacted via:
 *
 * Jur van den Berg, Stephen J. Guy, Jamie Snape, Ming C. Lin, Dinesh Manocha
 * Dept. of Computer Science
 * 201 S. Columbia St.
 * Frederick P. Brooks, Jr. Computer Science Bldg.
 * Chapel Hill, N.C. 27599-3175
 * United States of America
 *
 * <https://gamma.cs.unc.edu/RVO2/>
 */

#include <gtest/gtest.h>

#include <cmath>

#include "RVO.h"

TEST(SimulatorTest, InitialState) {
  RVO::RVOSimulator sim;
  sim.setTimeStep(0.25F);

  EXPECT_EQ(sim.getNumAgents(), 0U);
  EXPECT_FLOAT_EQ(sim.getGlobalTime(), 0.0F);
  EXPECT_FLOAT_EQ(sim.getTimeStep(), 0.25F);

  sim.doStep();
  EXPECT_FLOAT_EQ(sim.getGlobalTime(), 0.25F);
}

TEST(SimulatorTest, AgentDefaultsAndOverrides) {
  RVO::RVOSimulator sim;
  EXPECT_EQ(sim.addAgent(RVO::Vector3(0.0F, 0.0F, 0.0F)), RVO::RVO3D_ERROR);

  sim.setAgentDefaults(15.0F, 10U, 10.0F, 1.5F, 2.0F);
  const std::size_t agent0 = sim.addAgent(RVO::Vector3(1.0F, 2.0F, 3.0F));
  EXPECT_EQ(agent0, 0U);
  EXPECT_FLOAT_EQ(sim.getAgentNeighborDist(agent0), 15.0F);
  EXPECT_EQ(sim.getAgentMaxNeighbors(agent0), 10U);
  EXPECT_FLOAT_EQ(sim.getAgentTimeHorizon(agent0), 10.0F);
  EXPECT_FLOAT_EQ(sim.getAgentRadius(agent0), 1.5F);
  EXPECT_FLOAT_EQ(sim.getAgentMaxSpeed(agent0), 2.0F);
  EXPECT_FLOAT_EQ(sim.getAgentPosition(agent0).x(), 1.0F);
  EXPECT_FLOAT_EQ(sim.getAgentPosition(agent0).y(), 2.0F);
  EXPECT_FLOAT_EQ(sim.getAgentPosition(agent0).z(), 3.0F);

  const std::size_t agent1 =
      sim.addAgent(RVO::Vector3(4.0F, 5.0F, 6.0F), 20.0F, 5U, 8.0F, 1.0F, 3.0F,
                   RVO::Vector3(0.5F, 0.0F, 0.0F));
  EXPECT_EQ(agent1, 1U);
  EXPECT_FLOAT_EQ(sim.getAgentNeighborDist(agent1), 20.0F);
  EXPECT_EQ(sim.getAgentMaxNeighbors(agent1), 5U);
  EXPECT_FLOAT_EQ(sim.getAgentRadius(agent1), 1.0F);
  EXPECT_FLOAT_EQ(sim.getAgentMaxSpeed(agent1), 3.0F);
  EXPECT_FLOAT_EQ(sim.getAgentVelocity(agent1).x(), 0.5F);

  sim.setAgentMaxSpeed(agent1, 4.0F);
  sim.setAgentPosition(agent1, RVO::Vector3(7.0F, 8.0F, 9.0F));
  EXPECT_FLOAT_EQ(sim.getAgentMaxSpeed(agent1), 4.0F);
  EXPECT_FLOAT_EQ(sim.getAgentPosition(agent1).z(), 9.0F);
}

TEST(SimulatorTest, SingleAgentFollowsPrefVelocity) {
  RVO::RVOSimulator sim(0.25F, 15.0F, 10U, 5.0F, 1.0F, 2.0F);
  const std::size_t agent = sim.addAgent(RVO::Vector3(0.0F, 0.0F, 0.0F));
  sim.setAgentPrefVelocity(agent, RVO::Vector3(5.0F, 0.0F, 0.0F));

  for (int step = 0; step < 20; ++step) {
    sim.doStep();
    EXPECT_NEAR(sim.getAgentVelocity(agent).x(), 2.0F, 1e-4F);
    EXPECT_LE(RVO::abs(sim.getAgentVelocity(agent)), 2.0F + 1e-4F);
    EXPECT_NEAR(sim.getAgentPosition(agent).y(), 0.0F, 1e-4F);
    EXPECT_NEAR(sim.getAgentPosition(agent).z(), 0.0F, 1e-4F);
  }

  EXPECT_GT(sim.getAgentPosition(agent).x(), 0.0F);
}

TEST(SimulatorTest, RemoveAgent) {
  RVO::RVOSimulator sim(0.25F, 15.0F, 10U, 5.0F, 1.0F, 2.0F);
  sim.addAgent(RVO::Vector3(1.0F, 0.0F, 0.0F));
  sim.addAgent(RVO::Vector3(2.0F, 0.0F, 0.0F));
  EXPECT_EQ(sim.getNumAgents(), 2U);

  sim.removeAgent(0U);
  EXPECT_EQ(sim.getNumAgents(), 1U);
  EXPECT_FLOAT_EQ(sim.getAgentPosition(0U).x(), 2.0F);
}
