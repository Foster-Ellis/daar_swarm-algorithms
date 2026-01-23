/* ******************************************************
 * Simovies - Eurobot 2015 Robomovies Simulator.
 * Copyright (C) 2014 <Binh-Minh.Bui-Xuan@ens-lyon.org>.
 * GPL version>=3 <http://www.gnu.org/licenses/>.
 * $Id: algorithms/CampFire.java 2014-11-04 buixuan.
 * ******************************************************/
package algorithms;

import java.util.ArrayList;
import java.util.Random;

import robotsimulator.Brain;
import characteristics.IFrontSensorResult;
import characteristics.IRadarResult;
import characteristics.Parameters;

public class ProjectCampFire extends Brain {
  private static final int TEAM = 0xBADDAD;
  private static final int FIRE = 0xB52;
  private static final int OVER = 0xC00010FF;

  private static final int ALPHA = 0x1EADDA;
  private static final int BETA = 0x5EC0;
  private static final int GAMMA = 0x333;

  private boolean turnTask, turnRight, endMove, taskOne;
  private int moveCountdown; // Time until moving to next corner if no enemies spotted
  private static final int WANDER_TIME = 100; // Time to wander before returning
  private double myX, myY;
  private int whoAmI;
  private double endTaskDirection;
  private int endTaskCounter, id, latence;
  private static IFrontSensorResult.Types WALL = IFrontSensorResult.Types.WALL;
  private Random gen;

  public ProjectCampFire() {
    super();
    gen = new Random();
  }

  public void activate() {
    latence = -1;
    turnTask = true;
    endMove = false;
    taskOne = true;
    moveCountdown = 0;
    endTaskDirection = getHeading() + 0.5 * Math.PI;

    // ODOMETRY CODE
    whoAmI = GAMMA;
    for (IRadarResult o : detectRadar())
      if (isSameDirection(o.getObjectDirection(), Parameters.NORTH)) {
        whoAmI = ALPHA;
      }
    for (IRadarResult o : detectRadar())
      if (isSameDirection(o.getObjectDirection(), Parameters.SOUTH) && whoAmI != GAMMA) {
        whoAmI = BETA;
      }
    if (whoAmI == GAMMA) {
      myX = Parameters.teamAMainBot1InitX;
      myY = Parameters.teamAMainBot1InitY;
    } else {
      myX = Parameters.teamAMainBot2InitX;
      myY = Parameters.teamAMainBot2InitY;
    }
    if (whoAmI == ALPHA) {
      myX = Parameters.teamAMainBot3InitX;
      myY = Parameters.teamAMainBot3InitY;
    }

    stepTurn(Parameters.Direction.RIGHT);
    sendLogMessage("Rocking and rolling.");
  }

  public void step() {
    if (getHealth() <= 0) {
      sendLogMessage("I'm dead.");
      return;
    }
    if (endMove) {
      sendLogMessage("Camping point. Task one complete.");
      campFire();
      return;
    }
    if (turnTask) {
      if (isHeading(endTaskDirection)) {
        turnTask = false;
        if (taskOne)
          endTaskCounter = 700;
        else if (id == 1)
          endTaskCounter = 400;
        else
          endTaskCounter = 250;
        move();
      } else {
        if (taskOne)
          stepTurn(Parameters.Direction.RIGHT);
        else
          stepTurn(Parameters.Direction.LEFT);
      }
      return;
    }
    if (endTaskCounter > 0) {
      endTaskCounter--;
      move();
      return;
    } else {
      if (taskOne)
        taskOne = false;
      else {
        endMove = true;
        return;
      }
      id = 0;
      ArrayList<IRadarResult> radarResults = detectRadar();
      for (IRadarResult r : radarResults)
        if (r.getObjectType() == IRadarResult.Types.TeamMainBot ||
            r.getObjectType() == IRadarResult.Types.TeamSecondaryBot)
          id++;
      if (id == 2)
        id = 3;
      else if (id == 3)
        id = 2;
      if (id == 3) {
        endMove = true;
      } else {
        turnTask = true;
        endTaskDirection = getHeading() - 0.5 * Math.PI;
        stepTurn(Parameters.Direction.LEFT);
      }
      return;
    }
  }

  private void campFire() {
    ArrayList<IRadarResult> radarResults = detectRadar();
    int enemyFighters = 0, enemyPatrols = 0;
    double enemyDirection = 0;
    for (IRadarResult r : radarResults) {
      if (r.getObjectType() == IRadarResult.Types.OpponentMainBot) {
        double enemyX = myX + r.getObjectDistance() * Math.cos(r.getObjectDirection());
        double enemyY = myY + r.getObjectDistance() * Math.sin(r.getObjectDirection());

        broadcast(whoAmI + ":" + TEAM + ":" + FIRE + ":" + enemyX + ":" + enemyY + ":" + OVER);
        enemyFighters++;
        enemyDirection = r.getObjectDirection();
        continue;
      }
      if (r.getObjectType() == IRadarResult.Types.OpponentSecondaryBot) {
        if (enemyFighters == 0) {
          enemyDirection = r.getObjectDirection();
        }
        enemyPatrols++;
      }
    }
    if (latence < 0) {
      if (enemyFighters + enemyPatrols == 0) {
        if (id == 1)
          fire(Math.PI * (0.98 + 0.04 * gen.nextDouble()));
        if (id == 2)
          fire(Math.PI * (0.60 + 0.4 * gen.nextDouble()));
        if (id == 3)
          fire(Math.PI * (0.60 + 0.2 * gen.nextDouble()));
        latence = 21;
        return;
      }
      fire(enemyDirection);
      latence = 21;
      return;
    } else
      latence--;

  }

  private boolean isHeading(double dir) {
    return Math.abs(Math.sin(getHeading() - dir)) < Parameters.teamBSecondaryBotStepTurnAngle;
  }
}
