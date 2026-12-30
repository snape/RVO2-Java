/*
 * ObstacleTest.java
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
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import org.apache.commons.math3.geometry.euclidean.twod.Vector2D;
import org.apache.commons.math3.util.FastMath;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

@SuppressWarnings({
  "PMD.ControlFlowInTest",
  "PMD.UnitTestAssertionsShouldIncludeMessage",
  "PMD.UnitTestContainsTooManyAsserts"
})
class ObstacleTest {
  private static double distanceToBox(
      Vector2D p, double minX, double maxX, double minY, double maxY) {
    final double dx = FastMath.max(FastMath.max(minX - p.getX(), 0.0), p.getX() - maxX);
    final double dy = FastMath.max(FastMath.max(minY - p.getY(), 0.0), p.getY() - maxY);
    return FastMath.sqrt(dx * dx + dy * dy);
  }

  @BeforeEach
  void setUp() {
    Simulator.instance.clear();
    Simulator.instance.setTimeStep(0.25);
    Simulator.instance.setAgentDefaults(15.0, 10, 5.0, 5.0, 1.0, 2.0, Vector2D.ZERO);
  }

  @Test
  void invalidObstacleReturnsError() {
    assertEquals(-1, Simulator.instance.addObstacle(Collections.singletonList(Vector2D.ZERO)));
  }

  @Test
  void visibilityAndAvoidance() {
    final Simulator sim = Simulator.instance;
    final List<Vector2D> box =
        Arrays.asList(
            new Vector2D(-2.0, -2.0),
            new Vector2D(2.0, -2.0),
            new Vector2D(2.0, 2.0),
            new Vector2D(-2.0, 2.0));
    assertNotEquals(-1, sim.addObstacle(box));
    sim.processObstacles();

    assertFalse(sim.queryVisibility(new Vector2D(-10.0, 0.0), new Vector2D(10.0, 0.0), 0.5));
    assertTrue(sim.queryVisibility(new Vector2D(-10.0, 5.0), new Vector2D(10.0, 5.0), 0.5));

    final int agent = sim.addAgent(new Vector2D(-8.0, 0.2));
    final Vector2D goal = new Vector2D(8.0, 0.2);

    for (int step = 0; step < 200; step++) {
      Vector2D goalVector = goal.subtract(sim.getAgentPosition(agent));
      if (goalVector.getNormSq() > 2.25) {
        goalVector = goalVector.normalize().scalarMultiply(1.5);
      }
      sim.setAgentPreferredVelocity(agent, goalVector);
      sim.doStep();

      final Vector2D p = sim.getAgentPosition(agent);
      assertTrue(Double.isFinite(p.getX()) && Double.isFinite(p.getY()));
      assertTrue(distanceToBox(p, -2.0, 2.0, -2.0, 2.0) >= 1.0 - 1e-2);
    }
  }

  @Test
  void queryVisibilityBeforeProcessReturnsTrue() {
    final Simulator sim = Simulator.instance;
    final List<Vector2D> segment = Arrays.asList(new Vector2D(0.0, -2.0), new Vector2D(0.0, 2.0));
    assertNotEquals(-1, sim.addObstacle(segment));
    assertTrue(sim.queryVisibility(new Vector2D(-5.0, 0.0), new Vector2D(5.0, 0.0), 0.5));
  }

  @Test
  void twoVertexSegmentObstacle() {
    final Simulator sim = Simulator.instance;
    final List<Vector2D> segment = Arrays.asList(new Vector2D(0.0, -2.0), new Vector2D(0.0, 2.0));
    assertNotEquals(-1, sim.addObstacle(segment));
    sim.processObstacles();

    assertFalse(sim.queryVisibility(new Vector2D(-5.0, 0.0), new Vector2D(5.0, 0.0), 0.5));

    final int agent = sim.addAgent(new Vector2D(-3.0, 0.1));
    sim.setAgentPreferredVelocity(agent, new Vector2D(1.5, 0.0));
    for (int step = 0; step < 20; step++) {
      sim.doStep();
      final Vector2D pos = sim.getAgentPosition(agent);
      assertTrue(Double.isFinite(pos.getX()) && Double.isFinite(pos.getY()));
    }
  }

  @Test
  void concaveObstacleAndCloseAgent() {
    final Simulator sim = Simulator.instance;
    final List<Vector2D> lShape =
        Arrays.asList(
            new Vector2D(-3.0, -3.0),
            new Vector2D(3.0, -3.0),
            new Vector2D(3.0, 0.0),
            new Vector2D(0.0, 0.0),
            new Vector2D(0.0, 3.0),
            new Vector2D(-3.0, 3.0));
    assertNotEquals(-1, sim.addObstacle(lShape));
    sim.processObstacles();

    final int agent = sim.addAgent(new Vector2D(0.5, 0.5));
    sim.setAgentPreferredVelocity(agent, new Vector2D(-1.0, -1.0));
    for (int step = 0; step < 20; step++) {
      sim.doStep();
      final Vector2D pos = sim.getAgentPosition(agent);
      assertTrue(Double.isFinite(pos.getX()) && Double.isFinite(pos.getY()));
    }
  }

  @Test
  void narrowDoorwayTwoAgents() {
    final Simulator sim = Simulator.instance;
    final List<Vector2D> topWall =
        Arrays.asList(
            new Vector2D(-1.0, 2.5),
            new Vector2D(1.0, 2.5),
            new Vector2D(1.0, 10.0),
            new Vector2D(-1.0, 10.0));
    final List<Vector2D> bottomWall =
        Arrays.asList(
            new Vector2D(-1.0, -10.0),
            new Vector2D(1.0, -10.0),
            new Vector2D(1.0, -2.5),
            new Vector2D(-1.0, -2.5));
    assertNotEquals(-1, sim.addObstacle(topWall));
    assertNotEquals(-1, sim.addObstacle(bottomWall));
    sim.processObstacles();

    final int agent0 = sim.addAgent(new Vector2D(-6.0, 0.2));
    final int agent1 = sim.addAgent(new Vector2D(6.0, -0.2));
    final Vector2D goal0 = new Vector2D(6.0, 0.2);
    final Vector2D goal1 = new Vector2D(-6.0, -0.2);

    for (int step = 0; step < 200; step++) {
      Vector2D g0 = goal0.subtract(sim.getAgentPosition(agent0));
      if (g0.getNormSq() > 2.25) {
        g0 = g0.normalize().scalarMultiply(1.5);
      }
      Vector2D g1 = goal1.subtract(sim.getAgentPosition(agent1));
      if (g1.getNormSq() > 2.25) {
        g1 = g1.normalize().scalarMultiply(1.5);
      }
      sim.setAgentPreferredVelocity(agent0, g0);
      sim.setAgentPreferredVelocity(agent1, g1);
      sim.doStep();

      final Vector2D p0 = sim.getAgentPosition(agent0);
      final Vector2D p1 = sim.getAgentPosition(agent1);
      assertTrue(Double.isFinite(p0.getX()) && Double.isFinite(p0.getY()));
      assertTrue(Double.isFinite(p1.getX()) && Double.isFinite(p1.getY()));
      assertTrue(p0.distance(p1) >= 2.0 - 1e-2);
      assertTrue(distanceToBox(p0, -1.0, 1.0, 2.5, 10.0) >= 1.0 - 1e-2);
      assertTrue(distanceToBox(p0, -1.0, 1.0, -10.0, -2.5) >= 1.0 - 1e-2);
      assertTrue(distanceToBox(p1, -1.0, 1.0, 2.5, 10.0) >= 1.0 - 1e-2);
      assertTrue(distanceToBox(p1, -1.0, 1.0, -10.0, -2.5) >= 1.0 - 1e-2);
    }
  }

  @Test
  void overlappingObstacleRecovery() {
    final Simulator sim = Simulator.instance;
    final List<Vector2D> segment = Arrays.asList(new Vector2D(0.0, -4.0), new Vector2D(0.0, 4.0));
    assertNotEquals(-1, sim.addObstacle(segment));
    sim.processObstacles();

    final int agent = sim.addAgent(new Vector2D(0.2, 0.0));
    sim.setAgentPreferredVelocity(agent, new Vector2D(1.5, 0.0));
    for (int step = 0; step < 20; step++) {
      sim.doStep();
      final Vector2D pos = sim.getAgentPosition(agent);
      final Vector2D vel = sim.getAgentVelocity(agent);
      assertTrue(Double.isFinite(pos.getX()) && Double.isFinite(pos.getY()));
      assertTrue(Double.isFinite(vel.getX()) && Double.isFinite(vel.getY()));
    }
    assertTrue(distanceToBox(sim.getAgentPosition(agent), 0.0, 0.0, -4.0, 4.0) > 0.2);
  }
}
