/*
 * SimulatorTest.java
 * RVO2 Library Java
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

package edu.unc.cs.gamma.rvo;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.apache.commons.math3.geometry.euclidean.twod.Vector2D;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

@SuppressWarnings({
  "PMD.UnitTestAssertionsShouldIncludeMessage",
  "PMD.UnitTestContainsTooManyAsserts"
})
class SimulatorTest {
  @BeforeEach
  void setUp() {
    Simulator.instance.clear();
  }

  @Test
  void initialState() {
    final Simulator sim = Simulator.instance;
    sim.setTimeStep(0.25);

    assertEquals(0, sim.getNumAgents());
    assertEquals(0.0, sim.getGlobalTime());
    assertEquals(0.25, sim.getTimeStep());

    sim.doStep();
    assertEquals(0.25, sim.getGlobalTime());
  }

  @Test
  void agentDefaultsAndOverrides() {
    final Simulator sim = Simulator.instance;
    assertEquals(-1, sim.addAgent(Vector2D.ZERO));

    sim.setAgentDefaults(15.0, 10, 10.0, 5.0, 1.5, 2.0, Vector2D.ZERO);
    final int agent0 = sim.addAgent(new Vector2D(1.0, 2.0));
    assertEquals(0, agent0);
    assertEquals(15.0, sim.getAgentNeighborDistance(agent0));
    assertEquals(10, sim.getAgentMaxNeighbors(agent0));
    assertEquals(10.0, sim.getAgentTimeHorizonAgents(agent0));
    assertEquals(5.0, sim.getAgentTimeHorizonObstacles(agent0));
    assertEquals(1.5, sim.getAgentRadius(agent0));
    assertEquals(2.0, sim.getAgentMaxSpeed(agent0));
    assertEquals(1.0, sim.getAgentPosition(agent0).getX());
    assertEquals(2.0, sim.getAgentPosition(agent0).getY());

    final int agent1 =
        sim.addAgent(new Vector2D(3.0, 4.0), 20.0, 5, 8.0, 4.0, 1.0, 3.0, new Vector2D(0.5, 0.0));
    assertEquals(1, agent1);
    assertEquals(20.0, sim.getAgentNeighborDistance(agent1));
    assertEquals(5, sim.getAgentMaxNeighbors(agent1));
    assertEquals(1.0, sim.getAgentRadius(agent1));
    assertEquals(3.0, sim.getAgentMaxSpeed(agent1));
    assertEquals(0.5, sim.getAgentVelocity(agent1).getX());

    sim.setAgentMaxSpeed(agent1, 4.0);
    sim.setAgentPosition(agent1, new Vector2D(5.0, 6.0));
    assertEquals(4.0, sim.getAgentMaxSpeed(agent1));
    assertEquals(5.0, sim.getAgentPosition(agent1).getX());
    assertEquals(6.0, sim.getAgentPosition(agent1).getY());
  }

  @Test
  void singleAgentFollowsPrefVelocity() {
    final Simulator sim = Simulator.instance;
    sim.setTimeStep(0.25);
    sim.setAgentDefaults(15.0, 10, 5.0, 5.0, 1.0, 2.0, Vector2D.ZERO);
    final int agent = sim.addAgent(Vector2D.ZERO);
    sim.setAgentPreferredVelocity(agent, new Vector2D(5.0, 0.0));

    for (int step = 0; step < 20; step++) {
      sim.doStep();
      assertEquals(2.0, sim.getAgentVelocity(agent).getX(), 1e-4);
      assertTrue(sim.getAgentVelocity(agent).getNorm() <= 2.0 + 1e-4);
      assertEquals(0.0, sim.getAgentPosition(agent).getY(), 1e-4);
    }

    assertTrue(sim.getAgentPosition(agent).getX() > 0.0);
  }

  @Test
  void clearResetsSimulation() {
    final Simulator sim = Simulator.instance;
    sim.setTimeStep(0.25);
    sim.setAgentDefaults(15.0, 10, 5.0, 5.0, 1.0, 2.0, Vector2D.ZERO);
    sim.addAgent(Vector2D.ZERO);
    sim.doStep();
    assertEquals(1, sim.getNumAgents());
    assertEquals(0.25, sim.getGlobalTime());

    sim.clear();
    assertEquals(0, sim.getNumAgents());
    assertEquals(0.0, sim.getGlobalTime());
    assertEquals(0.0, sim.getTimeStep());
    assertEquals(-1, sim.addAgent(Vector2D.ZERO));
  }
}
