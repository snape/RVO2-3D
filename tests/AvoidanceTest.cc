/*
 * AvoidanceTest.cc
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
#include <vector>

#include "RVO.h"

namespace {
const float RVO3D_EPSILON = 1e-2F;
const float RVO3D_TWO_PI = 6.28318530717958647692F;

void setPreferredVelocities(RVO::RVOSimulator *sim,
                            const std::vector<RVO::Vector3> &goals,
                            float maxSpeed) {
  for (std::size_t i = 0U; i < sim->getNumAgents(); ++i) {
    RVO::Vector3 goalVector = goals[i] - sim->getAgentPosition(i);
    const float distSq = RVO::absSq(goalVector);
    if (distSq > maxSpeed * maxSpeed) {
      goalVector = RVO::normalize(goalVector) * maxSpeed;
    }
    sim->setAgentPrefVelocity(i, goalVector);
  }
}

void assertNoCollisions(const RVO::RVOSimulator &sim) {
  for (std::size_t i = 0U; i < sim.getNumAgents(); ++i) {
    const RVO::Vector3 &positionI = sim.getAgentPosition(i);
    ASSERT_TRUE(std::isfinite(positionI.x()) && std::isfinite(positionI.y()) &&
                std::isfinite(positionI.z()));
    for (std::size_t j = i + 1U; j < sim.getNumAgents(); ++j) {
      const float minDist = sim.getAgentRadius(i) + sim.getAgentRadius(j);
      EXPECT_GE(RVO::abs(positionI - sim.getAgentPosition(j)),
                minDist - RVO3D_EPSILON);
    }
  }
}

bool reachedGoal(const RVO::RVOSimulator &sim,
                 const std::vector<RVO::Vector3> &goals) {
  for (std::size_t i = 0U; i < sim.getNumAgents(); ++i) {
    const float r = sim.getAgentRadius(i);
    if (RVO::absSq(sim.getAgentPosition(i) - goals[i]) > r * r) {
      return false;
    }
  }
  return true;
}
}  // namespace

TEST(AvoidanceTest, TwoAgentsHeadOnSwapExactSymmetryNoCollision) {
  RVO::RVOSimulator sim(0.25F, 15.0F, 10U, 5.0F, 1.0F, 2.0F);
  std::vector<RVO::Vector3> goals;
  sim.addAgent(RVO::Vector3(-10.0F, 0.0F, 0.0F));
  goals.push_back(RVO::Vector3(10.0F, 0.0F, 0.0F));
  sim.addAgent(RVO::Vector3(10.0F, 0.0F, 0.0F));
  goals.push_back(RVO::Vector3(-10.0F, 0.0F, 0.0F));

  for (int step = 0; step < 120; ++step) {
    setPreferredVelocities(&sim, goals, 1.5F);
    sim.doStep();
    assertNoCollisions(sim);
  }
}

TEST(AvoidanceTest, TwoAgentsHeadOnSwapReachesTargets) {
  RVO::RVOSimulator sim(0.25F, 15.0F, 10U, 5.0F, 1.0F, 2.0F);
  std::vector<RVO::Vector3> goals;
  sim.addAgent(RVO::Vector3(-10.0F, 0.05F, 0.0F));
  goals.push_back(RVO::Vector3(10.0F, 0.0F, 0.0F));
  sim.addAgent(RVO::Vector3(10.0F, -0.05F, 0.0F));
  goals.push_back(RVO::Vector3(-10.0F, 0.0F, 0.0F));

  bool done = false;
  for (int step = 0; step < 200; ++step) {
    setPreferredVelocities(&sim, goals, 1.5F);
    sim.doStep();
    assertNoCollisions(sim);
    if (reachedGoal(sim, goals)) {
      done = true;
      break;
    }
  }
  EXPECT_TRUE(done);
}

TEST(AvoidanceTest, TwoAgentsCrossingPerpendicular) {
  RVO::RVOSimulator sim(0.25F, 15.0F, 10U, 5.0F, 1.0F, 2.0F);
  std::vector<RVO::Vector3> goals;
  sim.addAgent(RVO::Vector3(-10.0F, 0.0F, 0.0F));
  goals.push_back(RVO::Vector3(10.0F, 0.0F, 0.0F));
  sim.addAgent(RVO::Vector3(0.0F, -10.3F, 0.0F));
  goals.push_back(RVO::Vector3(0.0F, 10.0F, 0.0F));

  bool done = false;
  for (int step = 0; step < 200; ++step) {
    setPreferredVelocities(&sim, goals, 1.5F);
    sim.doStep();
    assertNoCollisions(sim);
    if (reachedGoal(sim, goals)) {
      done = true;
      break;
    }
  }
  EXPECT_TRUE(done);
}

TEST(AvoidanceTest, AgentAvoidsStationaryAgent) {
  RVO::RVOSimulator sim(0.25F, 15.0F, 10U, 5.0F, 1.0F, 2.0F);
  std::vector<RVO::Vector3> goals;
  sim.addAgent(RVO::Vector3(-10.0F, 0.05F, 0.0F));
  goals.push_back(RVO::Vector3(10.0F, 0.0F, 0.0F));
  sim.addAgent(RVO::Vector3(0.0F, 0.0F, 0.0F));
  sim.setAgentMaxSpeed(1U, 0.0F);
  goals.push_back(RVO::Vector3(0.0F, 0.0F, 0.0F));

  bool done = false;
  for (int step = 0; step < 200; ++step) {
    setPreferredVelocities(&sim, goals, 1.5F);
    sim.setAgentPrefVelocity(1U, RVO::Vector3(0.0F, 0.0F, 0.0F));
    sim.doStep();
    assertNoCollisions(sim);
    EXPECT_FLOAT_EQ(sim.getAgentPosition(1U).x(), 0.0F);
    EXPECT_FLOAT_EQ(sim.getAgentPosition(1U).y(), 0.0F);
    EXPECT_FLOAT_EQ(sim.getAgentPosition(1U).z(), 0.0F);
    if (reachedGoal(sim, goals)) {
      done = true;
      break;
    }
  }
  EXPECT_TRUE(done);
}

TEST(AvoidanceTest, ThreeAgentsTriangleSwap) {
  RVO::RVOSimulator sim(0.25F, 15.0F, 10U, 5.0F, 1.0F, 2.0F);
  std::vector<RVO::Vector3> goals;
  for (std::size_t i = 0U; i < 3U; ++i) {
    const float angle = static_cast<float>(i) * (RVO3D_TWO_PI / 3.0F);
    const RVO::Vector3 pos(10.0F * std::cos(angle), 10.0F * std::sin(angle),
                           0.0F);
    const RVO::Vector3 offset(-0.3F * std::sin(angle), 0.3F * std::cos(angle),
                              0.0F);
    sim.addAgent(pos + offset);
    goals.push_back(-pos);
  }

  bool done = false;
  for (int step = 0; step < 300; ++step) {
    setPreferredVelocities(&sim, goals, 1.5F);
    sim.doStep();
    assertNoCollisions(sim);
    if (reachedGoal(sim, goals)) {
      done = true;
      break;
    }
  }
  EXPECT_TRUE(done);
}

TEST(AvoidanceTest, SixAgents3DAxisSwap) {
  RVO::RVOSimulator sim(0.25F, 15.0F, 10U, 5.0F, 1.0F, 2.0F);
  std::vector<RVO::Vector3> goals;
  const RVO::Vector3 starts[6] = {
      RVO::Vector3(10.0F, 0.3F, 0.0F),  RVO::Vector3(-10.0F, 0.3F, 0.0F),
      RVO::Vector3(-0.3F, 10.0F, 0.0F), RVO::Vector3(-0.3F, -10.0F, 0.0F),
      RVO::Vector3(0.0F, 0.3F, 10.0F),  RVO::Vector3(0.0F, 0.3F, -10.0F),
  };
  for (int i = 0; i < 6; ++i) {
    sim.addAgent(starts[i]);
    goals.push_back(-starts[i]);
  }

  bool done = false;
  for (int step = 0; step < 300; ++step) {
    setPreferredVelocities(&sim, goals, 1.5F);
    sim.doStep();
    assertNoCollisions(sim);
    if (reachedGoal(sim, goals)) {
      done = true;
      break;
    }
  }
  EXPECT_TRUE(done);
}

TEST(AvoidanceTest, NoSustainedOscillation) {
  RVO::RVOSimulator sim(0.25F, 15.0F, 10U, 5.0F, 1.0F, 2.0F);
  std::vector<RVO::Vector3> goals;
  sim.addAgent(RVO::Vector3(-10.0F, 0.1F, 0.0F));
  goals.push_back(RVO::Vector3(10.0F, 0.1F, 0.0F));
  sim.addAgent(RVO::Vector3(10.0F, -0.1F, 0.0F));
  goals.push_back(RVO::Vector3(-10.0F, -0.1F, 0.0F));

  int signFlips = 0;
  float prevNonZeroVx0 = 0.0F;
  for (int step = 0; step < 200; ++step) {
    setPreferredVelocities(&sim, goals, 1.5F);
    sim.doStep();
    assertNoCollisions(sim);

    const float vx0 = sim.getAgentVelocity(0U).x();
    if (std::fabs(vx0) > 0.05F) {
      if (prevNonZeroVx0 * vx0 < 0.0F) {
        ++signFlips;
      }
      prevNonZeroVx0 = vx0;
    }

    if (reachedGoal(sim, goals)) {
      break;
    }
  }

  EXPECT_TRUE(reachedGoal(sim, goals));
  EXPECT_LE(signFlips, 2);
}

TEST(AvoidanceTest, TwelveAgentsCircleSwap) {
  RVO::RVOSimulator sim(0.25F, 15.0F, 10U, 5.0F, 1.0F, 2.0F);
  std::vector<RVO::Vector3> goals;
  std::vector<float> startDistSq;
  for (std::size_t i = 0U; i < 12U; ++i) {
    const float angle = static_cast<float>(i) * (RVO3D_TWO_PI / 12.0F);
    const RVO::Vector3 pos(20.0F * std::cos(angle), 20.0F * std::sin(angle),
                           static_cast<float>(i % 3U) - 1.0F);
    const RVO::Vector3 offset(-0.3F * std::sin(angle), 0.3F * std::cos(angle),
                              0.0F);
    sim.addAgent(pos + offset);
    goals.push_back(-pos);
    startDistSq.push_back(RVO::absSq(sim.getAgentPosition(i) - goals[i]));
  }

  for (int step = 0; step < 80; ++step) {
    setPreferredVelocities(&sim, goals, 1.5F);
    sim.doStep();
    assertNoCollisions(sim);
  }
  for (std::size_t i = 0U; i < 12U; ++i) {
    EXPECT_LT(RVO::absSq(sim.getAgentPosition(i) - goals[i]), startDistSq[i]);
  }
}

TEST(AvoidanceTest, TightCrowdNoNaN) {
  RVO::RVOSimulator sim(0.25F, 15.0F, 10U, 5.0F, 1.0F, 2.0F);
  std::vector<RVO::Vector3> goals;
  for (std::size_t i = 0U; i < 12U; ++i) {
    const float angle = static_cast<float>(i) * (RVO3D_TWO_PI / 12.0F);
    const RVO::Vector3 pos(3.0F * std::cos(angle), 3.0F * std::sin(angle),
                           static_cast<float>(i % 3U) - 1.0F);
    sim.addAgent(pos);
    goals.push_back(-pos);
  }

  for (int step = 0; step < 40; ++step) {
    setPreferredVelocities(&sim, goals, 1.5F);
    sim.doStep();
    for (std::size_t i = 0U; i < sim.getNumAgents(); ++i) {
      const RVO::Vector3 &pos = sim.getAgentPosition(i);
      const RVO::Vector3 &vel = sim.getAgentVelocity(i);
      ASSERT_TRUE(std::isfinite(pos.x()) && std::isfinite(pos.y()) &&
                  std::isfinite(pos.z()));
      ASSERT_TRUE(std::isfinite(vel.x()) && std::isfinite(vel.y()) &&
                  std::isfinite(vel.z()));
    }
  }
}
