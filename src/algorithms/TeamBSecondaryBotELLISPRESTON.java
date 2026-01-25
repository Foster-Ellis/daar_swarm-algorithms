package algorithms;

import java.util.ArrayList;

import characteristics.IFrontSensorResult;
import characteristics.IRadarResult;
import characteristics.Parameters;
import robotsimulator.Brain;

public class TeamBSecondaryBotELLISPRESTON extends Brain {
    private static final double ANGLEPRECISION = 0.01;
    private static final int BROADCAST_COOLDOWN = 20;
    private static final int POS_BROADCAST_INTERVAL = 20;
    private static final int EAST_MOVE_PERIOD = 5;
    private static final int EAST_MOVE_STEPS = 2;
    private static final int ENGAGED_TIMEOUT = 60;
    private static final double CHASE_MIN_RANGE = 400.0;
    private static final double CHASE_MAX_RANGE = 500.0;
    private static final int TARGET_Y_TOP = 500;
    private static final int TARGET_Y_BOTTOM = 1500;
    private static final int STUCK_TICKS = 12;
    private static final int UNSTUCK_TURN_TICKS = 18;
    private static final int UNSTUCK_MOVE_TICKS = 10;

    private static final int ROCKY = 0x1EADDA;
    private static final int MARIO = 0x5EC0;
    private static final String MSG_ENEMY = "ENEMY";
    private static final String MSG_POS = "ALLY_X";
    private static final String MSG_ENGAGED = "ENGAGED";

    private enum State {
        INIT_MOVE_TO_LANE,
        MOVE_EAST,
        CHASING,
        MATCH_X,
        UNSTUCK
    }

    private double myX;
    private double myY;
    private int whoAmI;
    private int tick;
    private int eastMoveTick;
    private int bypassRemaining;
    private boolean bypassTurnRight;
    private boolean patrolEast;
    private int stuckTicks;
    private int unstuckRemaining;
    private boolean unstuckTurnRight;
    private double lastX;
    private double lastY;
    private int broadcastCooldown;
    private boolean isMoving;
    private boolean chasing;
    private Double teammateX;
    private boolean teammateEngaged;
    private int teammateEngagedTick;
    private State state;
    private State lastState;
    private int lastStatusTick;

    public TeamBSecondaryBotELLISPRESTON() {
        super();
    }

    public void activate() {
        this.tick = 0;
        this.eastMoveTick = 0;
        this.bypassRemaining = 0;
        this.bypassTurnRight = true;
        this.patrolEast = false;
        this.stuckTicks = 0;
        this.unstuckRemaining = 0;
        this.unstuckTurnRight = true;
        this.broadcastCooldown = 0;
        this.isMoving = false;

        // ODOMETRY: infer which secondary bot we are.
        this.whoAmI = ROCKY;
        for (IRadarResult o : detectRadar()) {
            if (isSameDirection(o.getObjectDirection(), Parameters.NORTH)) {
                this.whoAmI = MARIO;
            }
        }
        if (this.whoAmI == ROCKY) {
            this.myX = Parameters.teamBSecondaryBot1InitX;
            this.myY = Parameters.teamBSecondaryBot1InitY;
        } else {
            this.myX = Parameters.teamBSecondaryBot2InitX;
            this.myY = Parameters.teamBSecondaryBot2InitY;
        }
        this.lastX = this.myX;
        this.lastY = this.myY;
        this.chasing = false;
        this.teammateX = null;
        this.teammateEngaged = false;
        this.teammateEngagedTick = -1;
        this.state = State.INIT_MOVE_TO_LANE;
        this.lastState = null;
        this.lastStatusTick = -50;
        sendLogMessage("Scout online as " + this.whoAmI + ".");
    }

    public void step() {
        this.tick++;
        if (this.broadcastCooldown > 0) {
            this.broadcastCooldown--;
        }

        if (this.isMoving) {
            this.myX += Parameters.teamBSecondaryBotSpeed * Math.cos(getHeading());
            this.myY += Parameters.teamBSecondaryBotSpeed * Math.sin(getHeading());
            this.isMoving = false;
        }

        double dx = this.myX - this.lastX;
        double dy = this.myY - this.lastY;
        boolean noProgress = Math.hypot(dx, dy) < 0.1;
        this.lastX = this.myX;
        this.lastY = this.myY;

        if (this.unstuckRemaining > 0) {
            setState(State.UNSTUCK);
            unstuckStep();
            this.unstuckRemaining--;
            logStatusEvery(25);
            return;
        }

        readMessages();
        broadcastPositionIfDue();
        if (this.teammateEngaged && this.teammateEngagedTick >= 0 &&
            (this.tick - this.teammateEngagedTick) > ENGAGED_TIMEOUT) {
            this.teammateEngaged = false;
            this.teammateEngagedTick = -1;
        }
        IRadarResult enemy = findClosestEnemy();
        if (enemy != null) {
            this.chasing = true;
            setState(State.CHASING);
            broadcast(MSG_ENGAGED + ":" + this.whoAmI + ":" + this.myX + ":" + this.myY + ":" + this.tick);
            broadcastEnemy(enemy);
            chaseEnemy(enemy);
            logStatusEvery(25);
            return;
        }
        if (this.chasing) {
            this.chasing = false;
        }

        if (shouldStartUnstuck(noProgress)) {
            setState(State.UNSTUCK);
            unstuckStep();
            this.unstuckRemaining--;
            logStatusEvery(25);
            return;
        }

        int targetY = (this.whoAmI == ROCKY) ? TARGET_Y_TOP : TARGET_Y_BOTTOM;
        if (Math.abs(this.myY - targetY) > Parameters.teamBSecondaryBotSpeed) {
            setState(State.INIT_MOVE_TO_LANE);
            attemptMoveToPoint(this.myX, targetY);
            return;
        }
        if (Math.abs(this.myY - targetY) > 0) {
            this.myY = targetY;
        }
        if (this.teammateEngaged && this.teammateX != null &&
            Math.abs(this.myX - this.teammateX) > Parameters.teamBSecondaryBotSpeed) {
            setState(State.MATCH_X);
            attemptMoveToPoint(this.teammateX, this.myY);
            logStatusEvery(25);
            return;
        }
        setState(State.MOVE_EAST);
        movePatrol();
        logStatusEvery(25);
    }

    private void broadcastEnemy(IRadarResult enemy) {
        if (this.broadcastCooldown > 0) {
            return;
        }
        double enemyX = this.myX + enemy.getObjectDistance() * Math.cos(enemy.getObjectDirection());
        double enemyY = this.myY + enemy.getObjectDistance() * Math.sin(enemy.getObjectDirection());
        broadcast(MSG_ENEMY + ":" + this.whoAmI + ":" + enemyX + ":" + enemyY + ":" +
            this.tick + ":" + this.myX + ":" + this.myY);
        this.broadcastCooldown = BROADCAST_COOLDOWN;
    }

    private boolean isSameDirection(double dir1, double dir2) {
        return Math.abs(dir1 - dir2) < ANGLEPRECISION;
    }

    private static double angleDiff(double from, double to) {
        return normalizeAngle(to - from);
    }

    private static double normalizeAngle(double angle) {
        while (angle <= -Math.PI) {
            angle += 2 * Math.PI;
        }
        while (angle > Math.PI) {
            angle -= 2 * Math.PI;
        }
        return angle;
    }

    private void readMessages() {
        ArrayList<String> messages = fetchAllMessages();
        for (String msg : messages) {
            String[] parts = msg.split(":");
            if (parts.length < 4) {
                continue;
            }
            String action = parts[0];
            String sender = parts[1];
            if (sender.equals(Integer.toString(this.whoAmI))) {
                continue;
            }
            if (MSG_POS.equals(action)) {
                try {
                    this.teammateX = Double.parseDouble(parts[2]);
                } catch (NumberFormatException ignored) {
                }
            } else if (MSG_ENGAGED.equals(action)) {
                try {
                    this.teammateX = Double.parseDouble(parts[2]);
                } catch (NumberFormatException ignored) {
                }
                try {
                    if (parts.length >= 5) {
                        this.teammateEngagedTick = Integer.parseInt(parts[4]);
                    } else {
                        this.teammateEngagedTick = Integer.parseInt(parts[3]);
                    }
                } catch (NumberFormatException ignored) {
                    this.teammateEngagedTick = this.tick;
                }
                this.teammateEngaged = true;
            }
        }
    }

    private IRadarResult findClosestEnemy() {
        ArrayList<IRadarResult> radar = detectRadar();
        IRadarResult closest = null;
        double bestDist = Double.MAX_VALUE;
        for (IRadarResult r : radar) {
            if (r.getObjectType() == IRadarResult.Types.OpponentMainBot ||
                r.getObjectType() == IRadarResult.Types.OpponentSecondaryBot) {
                if (r.getObjectDistance() < bestDist) {
                    bestDist = r.getObjectDistance();
                    closest = r;
                }
            }
        }
        return closest;
    }

    private void chaseEnemy(IRadarResult enemy) {
        double enemyX = this.myX + enemy.getObjectDistance() * Math.cos(enemy.getObjectDirection());
        double enemyY = this.myY + enemy.getObjectDistance() * Math.sin(enemy.getObjectDirection());
        double dist = enemy.getObjectDistance();
        if (dist > CHASE_MAX_RANGE) {
            attemptMoveToPoint(enemyX, enemyY);
        } else if (dist < CHASE_MIN_RANGE) {
            double awayX = this.myX - (enemyX - this.myX);
            double awayY = this.myY - (enemyY - this.myY);
            attemptMoveToPoint(awayX, awayY);
        }
    }

    private boolean attemptMoveToPoint(double x, double y) {
        double desiredDir = directionTo(this.myX, this.myY, x, y);
        double diff = angleDiff(getHeading(), desiredDir);
        if (Math.abs(diff) > ANGLEPRECISION) {
            stepTurn(diff > 0 ? Parameters.Direction.RIGHT : Parameters.Direction.LEFT);
            return true;
        } else if (isBlockedFront()) {
            bypassStep();
            return true;
        } else {
            this.isMoving = true;
            move();
            return true;
        }
    }

    private void movePatrol() {
        double desiredDir = this.patrolEast ? Parameters.EAST : Parameters.WEST;
        double diffToDir = angleDiff(getHeading(), desiredDir);
        if (Math.abs(diffToDir) > ANGLEPRECISION) {
            stepTurn(diffToDir > 0 ? Parameters.Direction.RIGHT : Parameters.Direction.LEFT);
            return;
        }
        if (detectFront().getObjectType() == IFrontSensorResult.Types.WALL) {
            this.patrolEast = !this.patrolEast;
            return;
        }
        int phase = this.eastMoveTick++ % EAST_MOVE_PERIOD;
        if (phase >= EAST_MOVE_STEPS) {
            return;
        }
        if (isBlockedFront()) {
            bypassStep();
            return;
        }
        if (detectFront().getObjectType() == IFrontSensorResult.Types.NOTHING) {
            this.isMoving = true;
            move();
        } else {
            stepTurn(Parameters.Direction.RIGHT);
        }
    }

    private boolean shouldStartUnstuck(boolean noProgress) {
        if (this.chasing) {
            return false;
        }
        if (!(this.state == State.MOVE_EAST || this.state == State.MATCH_X || this.state == State.INIT_MOVE_TO_LANE)) {
            this.stuckTicks = 0;
            return false;
        }
        if (!isBlockedFront()) {
            this.stuckTicks = 0;
            return false;
        }
        if (noProgress) {
            this.stuckTicks++;
        } else {
            this.stuckTicks = 0;
        }
        if (this.stuckTicks >= STUCK_TICKS) {
            this.stuckTicks = 0;
            this.unstuckRemaining = UNSTUCK_TURN_TICKS + UNSTUCK_MOVE_TICKS;
            this.unstuckTurnRight = !this.unstuckTurnRight;
            return true;
        }
        return false;
    }

    private void unstuckStep() {
        if (this.unstuckRemaining > UNSTUCK_MOVE_TICKS) {
            stepTurn(this.unstuckTurnRight ? Parameters.Direction.RIGHT : Parameters.Direction.LEFT);
            return;
        }
        if (isBlockedFront()) {
            stepTurn(this.unstuckTurnRight ? Parameters.Direction.RIGHT : Parameters.Direction.LEFT);
            return;
        }
        this.isMoving = true;
        move();
    }

    private void broadcastPositionIfDue() {
        if (this.tick % POS_BROADCAST_INTERVAL != 0) {
            return;
        }
        broadcast(MSG_POS + ":" + this.whoAmI + ":" + this.myX + ":" + this.myY + ":" + this.tick);
    }

    private static double directionTo(double fromX, double fromY, double toX, double toY) {
        return Math.atan2(toY - fromY, toX - fromX);
    }

    private void setState(State next) {
        if (next != this.state) {
            this.lastState = this.state;
            this.state = next;
            String msg = "B sec " + this.whoAmI + " state=" + this.state +
                " x=" + (int) this.myX + " y=" + (int) this.myY;
            sendLogMessage(msg);
            System.out.println(msg);
        }
    }

    private void logStatusEvery(int interval) {
        if (this.tick - this.lastStatusTick < interval) {
            return;
        }
        this.lastStatusTick = this.tick;
        String msg = "B sec " + this.whoAmI + " pos=(" + (int) this.myX + "," + (int) this.myY +
            ") state=" + this.state + " chasing=" + this.chasing;
        sendLogMessage(msg);
        System.out.println(msg);
        logRadarSnapshot();
    }

    private void logRadarSnapshot() {
        ArrayList<IRadarResult> radar = detectRadar();
        if (radar.isEmpty()) {
            System.out.println("B sec " + this.whoAmI + " radar: none");
            return;
        }
        StringBuilder sb = new StringBuilder();
        sb.append("B sec ").append(this.whoAmI).append(" radar:");
        for (IRadarResult r : radar) {
            double ox = this.myX + r.getObjectDistance() * Math.cos(r.getObjectDirection());
            double oy = this.myY + r.getObjectDistance() * Math.sin(r.getObjectDirection());
            sb.append(" ").append(r.getObjectType())
              .append("@d=").append((int) r.getObjectDistance())
              .append(",dir=").append(String.format("%.2f", r.getObjectDirection()))
              .append(",x=").append((int) ox)
              .append(",y=").append((int) oy).append(";");
        }
        System.out.println(sb.toString());
    }

    private boolean isBlockedFront() {
        IFrontSensorResult.Types t = detectFront().getObjectType();
        if (t == IFrontSensorResult.Types.NOTHING) {
            return false;
        }
        // Treat bullets as non-blocking for movement.
        return t != IFrontSensorResult.Types.BULLET;
    }

    private void bypassStep() {
        if (this.bypassRemaining <= 0) {
            this.bypassRemaining = 8;
            this.bypassTurnRight = !this.bypassTurnRight;
        }
        stepTurn(this.bypassTurnRight ? Parameters.Direction.RIGHT : Parameters.Direction.LEFT);
        if (detectFront().getObjectType() == IFrontSensorResult.Types.NOTHING) {
            this.isMoving = true;
            move();
        }
        this.bypassRemaining--;
    }
}
