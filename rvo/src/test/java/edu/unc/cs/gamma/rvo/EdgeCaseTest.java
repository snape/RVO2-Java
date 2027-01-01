/*
 * EdgeCaseTest.java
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
class EdgeCaseTest {
  @BeforeEach
  void setUp() {
    Simulator.instance.clear();
    Simulator.instance.setTimeStep(0.25);
  }

  @Test
  void zeroPrefVelocity() {
    final Simulator sim = Simulator.instance;
    sim.setAgentDefaults(15.0, 10, 5.0, 5.0, 1.0, 2.0, Vector2D.ZERO);
    final int agent = sim.addAgent(new Vector2D(3.0, 4.0));
    sim.setAgentPreferredVelocity(agent, Vector2D.ZERO);

    for (int step = 0; step < 10; step++) {
      sim.doStep();
    }

    assertEquals(3.0, sim.getAgentPosition(agent).getX());
    assertEquals(4.0, sim.getAgentPosition(agent).getY());
    assertEquals(0.0, sim.getAgentVelocity(agent).getX());
    assertEquals(0.0, sim.getAgentVelocity(agent).getY());
  }

  @Test
  void coincidentStartPositions() {
    final Simulator sim = Simulator.instance;
    sim.setAgentDefaults(15.0, 10, 5.0, 5.0, 1.0, 2.0, Vector2D.ZERO);
    final int agent0 = sim.addAgent(Vector2D.ZERO);
    final int agent1 = sim.addAgent(Vector2D.ZERO);
    sim.setAgentPreferredVelocity(agent0, new Vector2D(1.0, 0.0));
    sim.setAgentPreferredVelocity(agent1, new Vector2D(-1.0, 0.0));

    for (int step = 0; step < 20; step++) {
      sim.doStep();
      assertTrue(Double.isFinite(sim.getAgentPosition(agent0).getX()));
      assertTrue(Double.isFinite(sim.getAgentPosition(agent0).getY()));
      assertTrue(Double.isFinite(sim.getAgentPosition(agent1).getX()));
      assertTrue(Double.isFinite(sim.getAgentPosition(agent1).getY()));
    }

    assertTrue(sim.getAgentPosition(agent0).distance(sim.getAgentPosition(agent1)) > 0.0);
  }

  @Test
  void zeroNeighborsOrDistance() {
    final Simulator sim = Simulator.instance;
    sim.setAgentDefaults(0.0, 0, 5.0, 5.0, 1.0, 2.0, Vector2D.ZERO);
    final int agent0 = sim.addAgent(new Vector2D(-1.0, 0.0));
    final int agent1 = sim.addAgent(new Vector2D(1.0, 0.0));
    sim.setAgentPreferredVelocity(agent0, new Vector2D(1.0, 0.0));
    sim.setAgentPreferredVelocity(agent1, new Vector2D(-1.0, 0.0));

    sim.doStep();
    assertEquals(0, sim.getAgentNumAgentNeighbors(agent0));
    assertEquals(0, sim.getAgentNumAgentNeighbors(agent1));
    assertTrue(Double.isFinite(sim.getAgentPosition(agent0).getX()));
    assertTrue(Double.isFinite(sim.getAgentPosition(agent1).getX()));
  }

  @Test
  void zeroNeighborDistanceOnly() {
    final Simulator sim = Simulator.instance;
    sim.setAgentDefaults(0.0, 10, 5.0, 5.0, 1.0, 2.0, Vector2D.ZERO);
    final int agent0 = sim.addAgent(new Vector2D(-1.0, 0.0));
    sim.addAgent(new Vector2D(1.0, 0.0));
    sim.doStep();
    assertEquals(0, sim.getAgentNumAgentNeighbors(agent0));
  }

  @Test
  void zeroMaxNeighborsOnly() {
    final Simulator sim = Simulator.instance;
    sim.setAgentDefaults(15.0, 0, 5.0, 5.0, 1.0, 2.0, Vector2D.ZERO);
    final int agent0 = sim.addAgent(new Vector2D(-1.0, 0.0));
    sim.addAgent(new Vector2D(1.0, 0.0));
    sim.doStep();
    assertEquals(0, sim.getAgentNumAgentNeighbors(agent0));
  }
}
