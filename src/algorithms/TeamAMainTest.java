package algorithms;

import java.util.ArrayList;

import characteristics.IRadarResult;
import characteristics.IFrontSensorResult;
import characteristics.Parameters;
import robotsimulator.Brain;

public class TeamAMainTest extends Brain {
    private static final double ANGLEPRECISION = 0.01;
    private static final double AIM_EPSILON = 0.02;

    private static final int FIRE_COOLDOWN = 1;
    private static final int ENEMY_STALE_TICKS = 30;
    private static final int LOCAL_BROADCAST_COOLDOWN = 20;
    private static final int DODGE_TICKS = 8;
    private static final int SELF_BULLET_IGNORE_TICKS = 25;
    private static final double SELF_BULLET_IGNORE_CONE = 0.35;
    private static final double SELF_BULLET_IGNORE_DIST = 300.0;
    private static final double FRIENDLY_FIRE_CONE = 0.45;
    private static final double FRIENDLY_FIRE_MAX_DIST = 1400.0;

    private static final double MAX_FIRE_RANGE = 1000.0;
    private static final double MAX_CHASE_RANGE = 1500.0;
    private static final double MAIN_BEHIND_BUFFER = 120.0;
    private static final int SECONDARY_STALE_TICKS = 20;

    private static final int ALPHA = 0x1EADDA;
    private static final int BETA = 0x5EC0;
    private static final int GAMMA = 0x333;

    private static final String MSG_ENEMY = "ENEMY";
    private static final String MSG_POS = "ALLY_X";

    private enum State {
        LANE_ALIGN,
        MOVE_EAST,
        CHASE,
        AIM,
        FIRE,
        DODGE
    }

    private static class EnemyPing {
        double x;
        double y;
        int tick;
    }

    private double myX;
    private double myY;
    private int whoAmI;
    private int targetLaneY;
    private int tick;
    private int cooldown;
    private int lastFireTick;
    private int lastEnemyTick;
    private boolean hasTarget;
    private EnemyPing lastPing;
    private EnemyPing prevPing;
    private int dodgeRemaining;
    private int localBroadcastCooldown;
    private Double secondaryFrontX;
    private int secondaryFrontTick;
    private State state;
    private State lastState;
    private int bypassTicks;
    private int lastStatusTick;

    public TeamAMainTest() {
        super();
    }

    public void activate() {
        this.tick = 0;
        this.cooldown = 0;
        this.lastFireTick = -1000;
        this.lastEnemyTick = -1;
        this.hasTarget = false;
        this.lastPing = null;
        this.prevPing = null;
        this.dodgeRemaining = 0;
        this.localBroadcastCooldown = 0;
        this.secondaryFrontX = null;
        this.secondaryFrontTick = -1;
        this.bypassTicks = 0;
        this.lastStatusTick = -50;

        this.whoAmI = GAMMA;
        for (IRadarResult o : detectRadar()) {
            if (isSameDirection(o.getObjectDirection(), Parameters.NORTH)) {
                this.whoAmI = ALPHA;
            }
        }
        for (IRadarResult o : detectRadar()) {
            if (isSameDirection(o.getObjectDirection(), Parameters.SOUTH) && this.whoAmI != GAMMA) {
                this.whoAmI = BETA;
            }
        }
        if (this.whoAmI == GAMMA) {
            this.myX = Parameters.teamAMainBot1InitX;
            this.myY = Parameters.teamAMainBot1InitY;
            this.targetLaneY = 500;
        } else {
            this.myX = Parameters.teamAMainBot2InitX;
            this.myY = Parameters.teamAMainBot2InitY;
            this.targetLaneY = 1000;
        }
        if (this.whoAmI == ALPHA) {
            this.myX = Parameters.teamAMainBot3InitX;
            this.myY = Parameters.teamAMainBot3InitY;
            this.targetLaneY = 1500;
        }

        this.state = State.LANE_ALIGN;
        this.lastState = null;
        sendLogMessage("Artillery online as " + this.whoAmI + ".");
    }

    public void step() {
        this.tick++;
        if (this.cooldown > 0) {
            this.cooldown--;
        }
        if (this.localBroadcastCooldown > 0) {
            this.localBroadcastCooldown--;
        }

        readMessages();
        if (this.secondaryFrontTick >= 0 && (this.tick - this.secondaryFrontTick) > SECONDARY_STALE_TICKS) {
            this.secondaryFrontX = null;
            this.secondaryFrontTick = -1;
        }
        tryLocalTarget();

        if (detectIncomingBullet()) {
            this.dodgeRemaining = DODGE_TICKS;
        }
        if (this.dodgeRemaining > 0) {
            setState(State.DODGE);
            dodgeStep();
            this.dodgeRemaining--;
            logStatusEvery(25);
            return;
        }

        if (this.hasTarget && (this.tick - this.lastEnemyTick) <= ENEMY_STALE_TICKS) {
            double[] aim = getPredictedTarget();
            double dist = Math.hypot(aim[0] - this.myX, aim[1] - this.myY);
            if (dist > MAX_FIRE_RANGE && dist <= MAX_CHASE_RANGE) {
                setState(State.CHASE);
                moveTowardTarget(aim[0], aim[1]);
                logStatusEvery(25);
                return;
            }
            if (dist <= MAX_FIRE_RANGE) {
                aimAndFire(aim[0], aim[1]);
                logStatusEvery(25);
                return;
            }
        } else {
            this.hasTarget = false;
        }

        moveToLaneThenEast();
        logStatusEvery(25);
    }

    private void readMessages() {
        ArrayList<String> messages = fetchAllMessages();
        for (String msg : messages) {
            String[] parts = msg.split(":");
            if (parts.length < 4) {
                continue;
            }
            if (MSG_ENEMY.equals(parts[0])) {
                if (parts.length < 5) {
                    continue;
                }
                try {
                    double x = Double.parseDouble(parts[2]);
                    double y = Double.parseDouble(parts[3]);
                    int msgTick = Integer.parseInt(parts[4]);
                    if (msgTick < this.lastEnemyTick) {
                        continue;
                    }
                    updateEnemyPing(x, y, msgTick);
                } catch (NumberFormatException ignored) {
                }
            } else if (MSG_POS.equals(parts[0])) {
                try {
                    double x = Double.parseDouble(parts[2]);
                    int msgTick = Integer.parseInt(parts[3]);
                    if (this.secondaryFrontX == null || x > this.secondaryFrontX) {
                        this.secondaryFrontX = x;
                    }
                    this.secondaryFrontTick = msgTick;
                } catch (NumberFormatException ignored) {
                }
            }
        }
    }

    private void tryLocalTarget() {
        IRadarResult closest = null;
        double bestDist = Double.MAX_VALUE;
        for (IRadarResult r : detectRadar()) {
            if (r.getObjectType() == IRadarResult.Types.OpponentMainBot ||
                r.getObjectType() == IRadarResult.Types.OpponentSecondaryBot) {
                if (r.getObjectDistance() < bestDist) {
                    bestDist = r.getObjectDistance();
                    closest = r;
                }
            }
        }
        if (closest == null) {
            return;
        }
        double x = this.myX + closest.getObjectDistance() * Math.cos(closest.getObjectDirection());
        double y = this.myY + closest.getObjectDistance() * Math.sin(closest.getObjectDirection());
        updateEnemyPing(x, y, this.tick);
        if (this.localBroadcastCooldown == 0) {
            broadcast(MSG_ENEMY + ":" + this.whoAmI + ":" + x + ":" + y + ":" + this.tick);
            this.localBroadcastCooldown = LOCAL_BROADCAST_COOLDOWN;
        }
    }

    private void updateEnemyPing(double x, double y, int msgTick) {
        this.prevPing = this.lastPing;
        EnemyPing ping = new EnemyPing();
        ping.x = x;
        ping.y = y;
        ping.tick = msgTick;
        this.lastPing = ping;
        this.lastEnemyTick = msgTick;
        this.hasTarget = true;
    }

    private boolean detectIncomingBullet() {
        if (this.tick - this.lastFireTick <= SELF_BULLET_IGNORE_TICKS) {
            return false;
        }
        ArrayList<IRadarResult> radar = detectRadar();
        for (IRadarResult r : radar) {
            if (r.getObjectType() == IRadarResult.Types.BULLET) {
                double dist = r.getObjectDistance();
                double dir = r.getObjectDirection();
                if (dist <= SELF_BULLET_IGNORE_DIST &&
                    Math.abs(angleDiff(getHeading(), dir)) < SELF_BULLET_IGNORE_CONE) {
                    continue;
                }
                if (dist < 250) {
                    return true;
                }
            }
        }
        return false;
    }

    private void dodgeStep() {
        ArrayList<IRadarResult> radar = detectRadar();
        IRadarResult closest = null;
        double best = Double.MAX_VALUE;
        for (IRadarResult r : radar) {
            if (r.getObjectType() == IRadarResult.Types.BULLET) {
                if (r.getObjectDistance() < best) {
                    best = r.getObjectDistance();
                    closest = r;
                }
            }
        }
        if (closest == null) {
            return;
        }
        double bulletDir = closest.getObjectDirection();
        double dodgeDir = bulletDir + 0.5 * Math.PI;
        double diff = angleDiff(getHeading(), dodgeDir);
        if (Math.abs(diff) > ANGLEPRECISION) {
            stepTurn(diff > 0 ? Parameters.Direction.RIGHT : Parameters.Direction.LEFT);
        } else {
            moveForward();
        }
    }

    private void aimAndFire(double x, double y) {
        double desiredDir = Math.atan2(y - this.myY, x - this.myX);
        double diff = angleDiff(getHeading(), desiredDir);
        if (Math.abs(diff) > AIM_EPSILON) {
            setState(State.AIM);
            stepTurn(diff > 0 ? Parameters.Direction.RIGHT : Parameters.Direction.LEFT);
            return;
        }
        if (isTeammateInLineOfFire(desiredDir)) {
            setState(State.AIM);
            return;
        }
        if (this.cooldown == 0) {
            setState(State.FIRE);
            fire(desiredDir);
            this.cooldown = FIRE_COOLDOWN;
            this.lastFireTick = this.tick;
        } else {
            setState(State.AIM);
        }
    }

    private double[] getPredictedTarget() {
        if (this.lastPing == null || this.prevPing == null) {
            return new double[] { this.lastPing.x, this.lastPing.y };
        }
        int dt = this.lastPing.tick - this.prevPing.tick;
        if (dt <= 0) {
            return new double[] { this.lastPing.x, this.lastPing.y };
        }
        double vx = (this.lastPing.x - this.prevPing.x) / dt;
        double vy = (this.lastPing.y - this.prevPing.y) / dt;
        double d = Math.hypot(this.lastPing.x - this.myX, this.lastPing.y - this.myY);
        double tau = d / 10.0;
        if (tau > 200) {
            tau = 200;
        }
        double px = this.lastPing.x + vx * tau;
        double py = this.lastPing.y + vy * tau;
        return new double[] { px, py };
    }

    private void moveToLaneThenEast() {
        if (Math.abs(this.myY - this.targetLaneY) > Parameters.teamAMainBotSpeed) {
            setState(State.LANE_ALIGN);
            moveToward(this.myX, this.targetLaneY);
            return;
        }
        if (Math.abs(this.myY - this.targetLaneY) > 0) {
            this.myY = this.targetLaneY;
        }
        setState(State.MOVE_EAST);
        moveEast();
    }

    private void moveTowardTarget(double x, double y) {
        if (!canAdvancePastSecondaries(x)) {
            moveToLaneThenEast();
            return;
        }
        moveToward(x, y);
    }

    private void moveToward(double x, double y) {
        double desiredDir = Math.atan2(y - this.myY, x - this.myX);
        double diff = angleDiff(getHeading(), desiredDir);
        if (Math.abs(diff) > ANGLEPRECISION) {
            stepTurn(diff > 0 ? Parameters.Direction.RIGHT : Parameters.Direction.LEFT);
            return;
        }
        if (isBlockedFront()) {
            bypassStep();
            return;
        }
        moveForward();
    }

    private void moveEast() {
        if (!canAdvancePastSecondaries(this.myX + 1)) {
            return;
        }
        double diff = angleDiff(getHeading(), Parameters.EAST);
        if (Math.abs(diff) > ANGLEPRECISION) {
            stepTurn(diff > 0 ? Parameters.Direction.RIGHT : Parameters.Direction.LEFT);
            return;
        }
        if (isBlockedFront()) {
            bypassStep();
            return;
        }
        moveForward();
    }

    private void moveForward() {
        move();
        this.myX += Parameters.teamAMainBotSpeed * Math.cos(getHeading());
        this.myY += Parameters.teamAMainBotSpeed * Math.sin(getHeading());
    }

    private boolean canAdvancePastSecondaries(double desiredX) {
        if (this.secondaryFrontX == null) {
            return true;
        }
        if (this.tick - this.secondaryFrontTick > SECONDARY_STALE_TICKS) {
            return true;
        }
        return desiredX <= (this.secondaryFrontX - MAIN_BEHIND_BUFFER);
    }

    private void bypassStep() {
        if (this.bypassTicks <= 0) {
            this.bypassTicks = 8;
        }
        stepTurn(Parameters.Direction.RIGHT);
        if (detectFront().getObjectType() == IFrontSensorResult.Types.NOTHING) {
            moveForward();
        }
        this.bypassTicks--;
    }

    private boolean isBlockedFront() {
        IFrontSensorResult.Types t = detectFront().getObjectType();
        if (t == IFrontSensorResult.Types.NOTHING) {
            return false;
        }
        return t != IFrontSensorResult.Types.BULLET;
    }

    private boolean isTeammateInLineOfFire(double fireDir) {
        ArrayList<IRadarResult> radar = detectRadar();
        for (IRadarResult r : radar) {
            if (r.getObjectType() == IRadarResult.Types.TeamMainBot ||
                r.getObjectType() == IRadarResult.Types.TeamSecondaryBot) {
                double angle = r.getObjectDirection();
                double dist = r.getObjectDistance();
                if (dist < FRIENDLY_FIRE_MAX_DIST &&
                    Math.abs(angleDiff(fireDir, angle)) < FRIENDLY_FIRE_CONE) {
                    return true;
                }
            }
        }
        return false;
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

    private void setState(State next) {
        if (next != this.state) {
            this.lastState = this.state;
            this.state = next;
            String msg = "A main " + this.whoAmI + " state=" + this.state +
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
        String msg = "A main " + this.whoAmI + " pos=(" + (int) this.myX + "," + (int) this.myY +
            ") state=" + this.state + " target=" + (this.hasTarget ? "yes" : "no");
        sendLogMessage(msg);
        System.out.println(msg);
        logRadarSnapshot();
    }

    private void logRadarSnapshot() {
        ArrayList<IRadarResult> radar = detectRadar();
        if (radar.isEmpty()) {
            System.out.println("A main " + this.whoAmI + " radar: none");
            return;
        }
        StringBuilder sb = new StringBuilder();
        sb.append("A main ").append(this.whoAmI).append(" radar:");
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
}
