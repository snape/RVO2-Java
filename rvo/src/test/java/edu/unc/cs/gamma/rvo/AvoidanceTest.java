/*
 * AvoidanceTest.java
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

import java.util.ArrayList;
import java.util.Arrays;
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
class AvoidanceTest {
  private static final double EPS = 1e-2;
  private static final double TWO_PI = 2.0 * FastMath.PI;

  @BeforeEach
  void setUp() {
    Simulator.instance.clear();
    Simulator.instance.setTimeStep(0.25);
    Simulator.instance.setAgentDefaults(15.0, 10, 5.0, 5.0, 1.0, 2.0, Vector2D.ZERO);
  }

  private static void setPreferredVelocities(List<Vector2D> goals, double maxSpeed) {
    final Simulator sim = Simulator.instance;
    for (int i = 0; i < sim.getNumAgents(); i++) {
      Vector2D goalVector = goals.get(i).subtract(sim.getAgentPosition(i));
      final double distSq = goalVector.getNormSq();
      if (distSq > maxSpeed * maxSpeed) {
        goalVector = goalVector.normalize().scalarMultiply(maxSpeed);
      }
      sim.setAgentPreferredVelocity(i, goalVector);
    }
  }

  private static void assertNoCollisions() {
    final Simulator sim = Simulator.instance;
    for (int i = 0; i < sim.getNumAgents(); i++) {
      final Vector2D positionI = sim.getAgentPosition(i);
      assertTrue(Double.isFinite(positionI.getX()) && Double.isFinite(positionI.getY()));
      for (int j = i + 1; j < sim.getNumAgents(); j++) {
        final double minDist = sim.getAgentRadius(i) + sim.getAgentRadius(j);
        final double dist = positionI.distance(sim.getAgentPosition(j));
        assertTrue(dist >= minDist - EPS, () -> "dist=" + dist + " minDist=" + minDist);
      }
    }
  }

  private static boolean reachedGoal(List<Vector2D> goals) {
    final Simulator sim = Simulator.instance;
    for (int i = 0; i < sim.getNumAgents(); i++) {
      final double r = sim.getAgentRadius(i);
      if (sim.getAgentPosition(i).distanceSq(goals.get(i)) > r * r) {
        return false;
      }
    }
    return true;
  }

  @Test
  void twoAgentsHeadOnSwapExactSymmetryNoCollision() {
    final Simulator sim = Simulator.instance;
    final List<Vector2D> goals = Arrays.asList(new Vector2D(10.0, 0.0), new Vector2D(-10.0, 0.0));
    sim.addAgent(new Vector2D(-10.0, 0.0));
    sim.addAgent(new Vector2D(10.0, 0.0));

    for (int step = 0; step < 120; step++) {
      setPreferredVelocities(goals, 1.5);
      sim.doStep();
      assertNoCollisions();
    }
  }

  @Test
  void twoAgentsHeadOnSwapReachesTargets() {
    final Simulator sim = Simulator.instance;
    final List<Vector2D> goals = Arrays.asList(new Vector2D(10.0, 0.0), new Vector2D(-10.0, 0.0));
    sim.addAgent(new Vector2D(-10.0, 0.05));
    sim.addAgent(new Vector2D(10.0, -0.05));

    boolean done = false;
    for (int step = 0; step < 200; step++) {
      setPreferredVelocities(goals, 1.5);
      sim.doStep();
      assertNoCollisions();
      if (reachedGoal(goals)) {
        done = true;
        break;
      }
    }
    assertTrue(done);
  }

  @Test
  void twoAgentsCrossingPerpendicular() {
    final Simulator sim = Simulator.instance;
    final List<Vector2D> goals = Arrays.asList(new Vector2D(10.0, 0.0), new Vector2D(0.0, 10.0));
    sim.addAgent(new Vector2D(-10.0, 0.0));
    sim.addAgent(new Vector2D(0.0, -10.3));

    boolean done = false;
    for (int step = 0; step < 200; step++) {
      setPreferredVelocities(goals, 1.5);
      sim.doStep();
      assertNoCollisions();
      if (reachedGoal(goals)) {
        done = true;
        break;
      }
    }
    assertTrue(done);
  }

  @Test
  void agentAvoidsStationaryAgent() {
    final Simulator sim = Simulator.instance;
    final List<Vector2D> goals = Arrays.asList(new Vector2D(10.0, 0.0), Vector2D.ZERO);
    sim.addAgent(new Vector2D(-10.0, 0.05));
    sim.addAgent(Vector2D.ZERO);
    sim.setAgentMaxSpeed(1, 0.0);

    boolean done = false;
    for (int step = 0; step < 200; step++) {
      setPreferredVelocities(goals, 1.5);
      sim.setAgentPreferredVelocity(1, Vector2D.ZERO);
      sim.doStep();
      assertNoCollisions();
      assertEquals(0.0, sim.getAgentPosition(1).getX());
      assertEquals(0.0, sim.getAgentPosition(1).getY());
      if (reachedGoal(goals)) {
        done = true;
        break;
      }
    }
    assertTrue(done);
  }

  @Test
  void threeAgentsTriangleSwap() {
    final Simulator sim = Simulator.instance;
    final List<Vector2D> goals = new ArrayList<>();
    for (int i = 0; i < 3; i++) {
      final double angle = i * (TWO_PI / 3.0);
      final Vector2D pos = new Vector2D(10.0 * FastMath.cos(angle), 10.0 * FastMath.sin(angle));
      final Vector2D offset = new Vector2D(-0.3 * FastMath.sin(angle), 0.3 * FastMath.cos(angle));
      sim.addAgent(pos.add(offset));
      goals.add(pos.negate());
    }

    boolean done = false;
    for (int step = 0; step < 300; step++) {
      setPreferredVelocities(goals, 1.5);
      sim.doStep();
      assertNoCollisions();
      if (reachedGoal(goals)) {
        done = true;
        break;
      }
    }
    assertTrue(done);
  }

  @Test
  void fourAgentsSymmetricCross() {
    final Simulator sim = Simulator.instance;
    final Vector2D[] starts = {
      new Vector2D(10.0, 0.4),
      new Vector2D(-10.0, -0.4),
      new Vector2D(-0.4, 10.0),
      new Vector2D(0.4, -10.0),
    };
    final List<Vector2D> goals =
        Arrays.asList(
            new Vector2D(-10.0, 0.0),
            new Vector2D(10.0, 0.0),
            new Vector2D(0.0, -10.0),
            new Vector2D(0.0, 10.0));
    for (final Vector2D start : starts) {
      sim.addAgent(start);
    }

    boolean done = false;
    for (int step = 0; step < 360; step++) {
      setPreferredVelocities(goals, 1.5);
      sim.doStep();
      assertNoCollisions();
      if (reachedGoal(goals)) {
        done = true;
        break;
      }
    }
    assertTrue(done);
  }

  @Test
  void noSustainedOscillation() {
    final Simulator sim = Simulator.instance;
    final List<Vector2D> goals = Arrays.asList(new Vector2D(10.0, 0.1), new Vector2D(-10.0, -0.1));
    sim.addAgent(new Vector2D(-10.0, 0.1));
    sim.addAgent(new Vector2D(10.0, -0.1));

    int signFlips = 0;
    double prevVx0 = 0.0;
    for (int step = 0; step < 200; step++) {
      setPreferredVelocities(goals, 1.5);
      sim.doStep();
      assertNoCollisions();

      final double vx0 = sim.getAgentVelocity(0).getX();
      if (step > 0 && prevVx0 * vx0 < -0.05) {
        signFlips++;
      }
      prevVx0 = vx0;

      if (reachedGoal(goals)) {
        break;
      }
    }

    assertTrue(reachedGoal(goals));
    assertTrue(signFlips <= 2);
  }

  @Test
  void twelveAgentsCircleSwap() {
    final Simulator sim = Simulator.instance;
    final List<Vector2D> goals = new ArrayList<>();
    final List<Double> startDistSq = new ArrayList<>();
    for (int i = 0; i < 12; i++) {
      final double angle = i * (TWO_PI / 12.0);
      final Vector2D pos = new Vector2D(20.0 * FastMath.cos(angle), 20.0 * FastMath.sin(angle));
      final Vector2D offset = new Vector2D(-0.3 * FastMath.sin(angle), 0.3 * FastMath.cos(angle));
      sim.addAgent(pos.add(offset));
      goals.add(pos.negate());
      startDistSq.add(sim.getAgentPosition(i).distanceSq(goals.get(i)));
    }

    for (int step = 0; step < 80; step++) {
      setPreferredVelocities(goals, 1.5);
      sim.doStep();
      assertNoCollisions();
    }
    for (int i = 0; i < 12; i++) {
      assertTrue(sim.getAgentPosition(i).distanceSq(goals.get(i)) < startDistSq.get(i));
    }
  }

  @Test
  void tightCrowdNoNaN() {
    final Simulator sim = Simulator.instance;
    final List<Vector2D> goals = new ArrayList<>();
    for (int i = 0; i < 12; i++) {
      final double angle = i * (TWO_PI / 12.0);
      final Vector2D pos = new Vector2D(3.0 * FastMath.cos(angle), 3.0 * FastMath.sin(angle));
      sim.addAgent(pos);
      goals.add(pos.negate());
    }

    for (int step = 0; step < 40; step++) {
      setPreferredVelocities(goals, 1.5);
      sim.doStep();
      for (int i = 0; i < sim.getNumAgents(); i++) {
        final Vector2D pos = sim.getAgentPosition(i);
        final Vector2D vel = sim.getAgentVelocity(i);
        assertTrue(Double.isFinite(pos.getX()) && Double.isFinite(pos.getY()));
        assertTrue(Double.isFinite(vel.getX()) && Double.isFinite(vel.getY()));
      }
    }
  }
}
