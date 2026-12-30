/*
 * EdgeCaseTest.cc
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

TEST(EdgeCaseTest, ZeroPrefVelocity) {
  RVO::RVOSimulator sim(0.25F, 15.0F, 10U, 5.0F, 1.0F, 2.0F);
  const std::size_t agent = sim.addAgent(RVO::Vector3(3.0F, 4.0F, 5.0F));
  sim.setAgentPrefVelocity(agent, RVO::Vector3(0.0F, 0.0F, 0.0F));

  for (int step = 0; step < 10; ++step) {
    sim.doStep();
  }

  EXPECT_FLOAT_EQ(sim.getAgentPosition(agent).x(), 3.0F);
  EXPECT_FLOAT_EQ(sim.getAgentPosition(agent).y(), 4.0F);
  EXPECT_FLOAT_EQ(sim.getAgentPosition(agent).z(), 5.0F);
  EXPECT_FLOAT_EQ(sim.getAgentVelocity(agent).x(), 0.0F);
  EXPECT_FLOAT_EQ(sim.getAgentVelocity(agent).y(), 0.0F);
  EXPECT_FLOAT_EQ(sim.getAgentVelocity(agent).z(), 0.0F);
}

TEST(EdgeCaseTest, CoincidentStartPositions) {
  RVO::RVOSimulator sim(0.25F, 15.0F, 10U, 5.0F, 1.0F, 2.0F);
  const std::size_t agent0 = sim.addAgent(RVO::Vector3(0.0F, 0.0F, 0.0F));
  const std::size_t agent1 = sim.addAgent(RVO::Vector3(0.0F, 0.0F, 0.0F));
  sim.setAgentPrefVelocity(agent0, RVO::Vector3(1.0F, 0.0F, 0.0F));
  sim.setAgentPrefVelocity(agent1, RVO::Vector3(-1.0F, 0.0F, 0.0F));

  for (int step = 0; step < 20; ++step) {
    sim.doStep();
    EXPECT_TRUE(std::isfinite(sim.getAgentPosition(agent0).x()));
    EXPECT_TRUE(std::isfinite(sim.getAgentPosition(agent0).y()));
    EXPECT_TRUE(std::isfinite(sim.getAgentPosition(agent0).z()));
    EXPECT_TRUE(std::isfinite(sim.getAgentPosition(agent1).x()));
    EXPECT_TRUE(std::isfinite(sim.getAgentPosition(agent1).y()));
    EXPECT_TRUE(std::isfinite(sim.getAgentPosition(agent1).z()));
  }

  EXPECT_GT(
      RVO::abs(sim.getAgentPosition(agent0) - sim.getAgentPosition(agent1)),
      0.0F);
}

TEST(EdgeCaseTest, ZeroNeighborsOrDistance) {
  RVO::RVOSimulator sim(0.25F, 0.0F, 0U, 5.0F, 1.0F, 2.0F);
  const std::size_t agent0 = sim.addAgent(RVO::Vector3(-1.0F, 0.0F, 0.0F));
  const std::size_t agent1 = sim.addAgent(RVO::Vector3(1.0F, 0.0F, 0.0F));
  sim.setAgentPrefVelocity(agent0, RVO::Vector3(1.0F, 0.0F, 0.0F));
  sim.setAgentPrefVelocity(agent1, RVO::Vector3(-1.0F, 0.0F, 0.0F));

  sim.doStep();
  EXPECT_EQ(sim.getAgentNumAgentNeighbors(agent0), 0U);
  EXPECT_EQ(sim.getAgentNumAgentNeighbors(agent1), 0U);
  EXPECT_TRUE(std::isfinite(sim.getAgentPosition(agent0).x()));
  EXPECT_TRUE(std::isfinite(sim.getAgentPosition(agent1).x()));
}

TEST(EdgeCaseTest, ZeroNeighborDistOnly) {
  RVO::RVOSimulator sim(0.25F, 0.0F, 10U, 5.0F, 1.0F, 2.0F);
  const std::size_t agent0 = sim.addAgent(RVO::Vector3(-1.0F, 0.0F, 0.0F));
  sim.addAgent(RVO::Vector3(1.0F, 0.0F, 0.0F));
  sim.doStep();
  EXPECT_EQ(sim.getAgentNumAgentNeighbors(agent0), 0U);
}

TEST(EdgeCaseTest, ZeroMaxNeighborsOnly) {
  RVO::RVOSimulator sim(0.25F, 15.0F, 0U, 5.0F, 1.0F, 2.0F);
  const std::size_t agent0 = sim.addAgent(RVO::Vector3(-1.0F, 0.0F, 0.0F));
  sim.addAgent(RVO::Vector3(1.0F, 0.0F, 0.0F));
  sim.doStep();
  EXPECT_EQ(sim.getAgentNumAgentNeighbors(agent0), 0U);
}
