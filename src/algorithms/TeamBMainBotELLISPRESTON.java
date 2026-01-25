package algorithms;

import java.util.ArrayList;

import characteristics.IRadarResult;
import characteristics.IFrontSensorResult;
import characteristics.Parameters;
import robotsimulator.Brain;

public class TeamBMainBotELLISPRESTON extends Brain {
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
    private static final double FRIENDLY_FIRE_CLEARANCE = 80.0;
    private static final int STUCK_TICKS = 12;
    private static final int UNSTUCK_TURN_TICKS = 22;
    private static final int UNSTUCK_MOVE_TICKS = 10;
    private static final double SCOUT_DIR_EPS = 0.5;

    private static final double MAX_FIRE_RANGE = 1000.0;
    private static final double MAX_CHASE_RANGE = 1500.0;
    private static final double MAIN_BEHIND_BUFFER = 250.0;
    private static final int SECONDARY_STALE_TICKS = 20;
    private static final double SCOUT_LANE_SPLIT_Y = 1000.0;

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
        DODGE,
        UNSTUCK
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
    private Double lastScoutFireX;
    private Double lastScoutFireY;
    private int lastScoutFireTick;
    private int dodgeRemaining;
    private int localBroadcastCooldown;
    private Double scoutTopX;
    private int scoutTopTick;
    private boolean scoutTopEast;
    private Double scoutBottomX;
    private int scoutBottomTick;
    private boolean scoutBottomEast;
    private Double scoutAnyX;
    private int scoutAnyTick;
    private boolean scoutAnyEast;
    private boolean patrolEast;
    private State state;
    private State lastState;
    private int bypassTicks;
    private boolean bypassTurnRight;
    private int stuckTicks;
    private int unstuckRemaining;
    private boolean unstuckTurnRight;
    private double lastX;
    private double lastY;
    private int lastStatusTick;

    public TeamBMainBotELLISPRESTON() {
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
        this.lastScoutFireX = null;
        this.lastScoutFireY = null;
        this.lastScoutFireTick = -1;
        this.dodgeRemaining = 0;
        this.localBroadcastCooldown = 0;
        this.scoutTopX = null;
        this.scoutTopTick = -1;
        this.scoutTopEast = false;
        this.scoutBottomX = null;
        this.scoutBottomTick = -1;
        this.scoutBottomEast = false;
        this.scoutAnyX = null;
        this.scoutAnyTick = -1;
        this.scoutAnyEast = false;
        this.patrolEast = false;
        this.bypassTicks = 0;
        this.bypassTurnRight = true;
        this.stuckTicks = 0;
        this.unstuckRemaining = 0;
        this.unstuckTurnRight = true;
        this.lastX = this.myX;
        this.lastY = this.myY;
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
            this.myX = Parameters.teamBMainBot1InitX;
            this.myY = Parameters.teamBMainBot1InitY;
            this.targetLaneY = 500;
        } else {
            this.myX = Parameters.teamBMainBot2InitX;
            this.myY = Parameters.teamBMainBot2InitY;
            this.targetLaneY = 1000;
        }
        if (this.whoAmI == ALPHA) {
            this.myX = Parameters.teamBMainBot3InitX;
            this.myY = Parameters.teamBMainBot3InitY;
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

        double dx = this.myX - this.lastX;
        double dy = this.myY - this.lastY;
        boolean noProgress = Math.hypot(dx, dy) < 0.1;
        this.lastX = this.myX;
        this.lastY = this.myY;

        readMessages();
        expireStaleScouts();
        tryLocalTarget();

        if (this.unstuckRemaining > 0) {
            setState(State.UNSTUCK);
            unstuckStep();
            this.unstuckRemaining--;
            logStatusEvery(25);
            return;
        }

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

        boolean hasFreshTarget = this.hasTarget && (this.tick - this.lastEnemyTick) <= ENEMY_STALE_TICKS;
        if (hasFreshTarget) {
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

        if (shouldStartUnstuck(noProgress)) {
            setState(State.UNSTUCK);
            unstuckStep();
            this.unstuckRemaining--;
            logStatusEvery(25);
            return;
        }

        moveToLaneThenPatrol();
        logStatusEvery(25);
    }

    private boolean shouldStartUnstuck(boolean noProgress) {
        if (this.hasTarget && (this.tick - this.lastEnemyTick) <= ENEMY_STALE_TICKS) {
            return false;
        }
        if (!(this.state == State.MOVE_EAST || this.state == State.LANE_ALIGN || this.state == State.CHASE)) {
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
        moveForward();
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
                    if (parts.length >= 7) {
                        double scoutX = Double.parseDouble(parts[5]);
                        double scoutY = Double.parseDouble(parts[6]);
                        this.lastScoutFireX = scoutX;
                        this.lastScoutFireY = scoutY;
                        this.lastScoutFireTick = msgTick;
                    }
                } catch (NumberFormatException ignored) {
                }
            } else if (MSG_POS.equals(parts[0])) {
                try {
                    double x = Double.parseDouble(parts[2]);
                    Double y = null;
                    int msgTick;
                    if (parts.length >= 5) {
                        y = Double.parseDouble(parts[3]);
                        msgTick = Integer.parseInt(parts[4]);
                    } else {
                        msgTick = Integer.parseInt(parts[3]);
                    }
                    updateScoutPosition(x, y, msgTick);
                } catch (NumberFormatException ignored) {
                }
            }
        }
    }

    private void updateScoutPosition(double x, Double y, int msgTick) {
        if (y == null) {
            if (msgTick >= this.scoutAnyTick) {
                if (this.scoutAnyX != null) {
                    if (x > this.scoutAnyX + SCOUT_DIR_EPS) {
                        this.scoutAnyEast = true;
                    } else if (x < this.scoutAnyX - SCOUT_DIR_EPS) {
                        this.scoutAnyEast = false;
                    }
                }
                this.scoutAnyX = x;
                this.scoutAnyTick = msgTick;
            }
            return;
        }
        if (y <= SCOUT_LANE_SPLIT_Y) {
            if (msgTick >= this.scoutTopTick) {
                if (this.scoutTopX != null) {
                    if (x > this.scoutTopX + SCOUT_DIR_EPS) {
                        this.scoutTopEast = true;
                    } else if (x < this.scoutTopX - SCOUT_DIR_EPS) {
                        this.scoutTopEast = false;
                    }
                }
                this.scoutTopX = x;
                this.scoutTopTick = msgTick;
            }
        } else {
            if (msgTick >= this.scoutBottomTick) {
                if (this.scoutBottomX != null) {
                    if (x > this.scoutBottomX + SCOUT_DIR_EPS) {
                        this.scoutBottomEast = true;
                    } else if (x < this.scoutBottomX - SCOUT_DIR_EPS) {
                        this.scoutBottomEast = false;
                    }
                }
                this.scoutBottomX = x;
                this.scoutBottomTick = msgTick;
            }
        }
    }

    private void expireStaleScouts() {
        if (this.scoutTopTick >= 0 && (this.tick - this.scoutTopTick) > SECONDARY_STALE_TICKS) {
            this.scoutTopX = null;
            this.scoutTopTick = -1;
        }
        if (this.scoutBottomTick >= 0 && (this.tick - this.scoutBottomTick) > SECONDARY_STALE_TICKS) {
            this.scoutBottomX = null;
            this.scoutBottomTick = -1;
        }
        if (this.scoutAnyTick >= 0 && (this.tick - this.scoutAnyTick) > SECONDARY_STALE_TICKS) {
            this.scoutAnyX = null;
            this.scoutAnyTick = -1;
        }
        if (this.lastScoutFireTick >= 0 && (this.tick - this.lastScoutFireTick) > SECONDARY_STALE_TICKS) {
            this.lastScoutFireX = null;
            this.lastScoutFireY = null;
            this.lastScoutFireTick = -1;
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
        double targetDist = Math.hypot(x - this.myX, y - this.myY);
        if (isTeammateInLineOfFire(desiredDir, targetDist)) {
            setState(State.AIM);
            return;
        }
        if (isScoutInLineOfFire(desiredDir, targetDist)) {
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

    private void moveToLaneThenPatrol() {
        if (Math.abs(this.myY - this.targetLaneY) > Parameters.teamBMainBotSpeed) {
            setState(State.LANE_ALIGN);
            moveToward(this.myX, this.targetLaneY);
            return;
        }
        if (Math.abs(this.myY - this.targetLaneY) > 0) {
            this.myY = this.targetLaneY;
        }
        Double frontX = getFrontScoutForLane();
        if (frontX != null) {
            boolean scoutEast = getScoutDirForLane();
            this.patrolEast = scoutEast;
            double desiredX = scoutEast ? (frontX - MAIN_BEHIND_BUFFER) : (frontX + MAIN_BEHIND_BUFFER);
            if (Math.abs(this.myX - desiredX) <= Parameters.teamBMainBotSpeed) {
                setState(State.MOVE_EAST);
                return;
            }
            setState(State.MOVE_EAST);
            moveToward(desiredX, this.targetLaneY);
            return;
        }
        setState(State.MOVE_EAST);
        movePatrol();
    }

    private void moveTowardTarget(double x, double y) {
        if (!canAdvancePastSecondaries(x)) {
            moveToLaneThenPatrol();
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

    private void movePatrol() {
        double desiredDir = this.patrolEast ? Parameters.EAST : Parameters.WEST;
        double diff = angleDiff(getHeading(), desiredDir);
        if (Math.abs(diff) > ANGLEPRECISION) {
            stepTurn(diff > 0 ? Parameters.Direction.RIGHT : Parameters.Direction.LEFT);
            return;
        }
        if (detectFront().getObjectType() == IFrontSensorResult.Types.WALL) {
            this.patrolEast = !this.patrolEast;
            return;
        }
        double desiredX = this.myX + Parameters.teamBMainBotSpeed * Math.cos(getHeading());
        if (!canAdvancePastSecondaries(desiredX)) {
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
        this.myX += Parameters.teamBMainBotSpeed * Math.cos(getHeading());
        this.myY += Parameters.teamBMainBotSpeed * Math.sin(getHeading());
    }

    private boolean canAdvancePastSecondaries(double desiredX) {
        boolean movingEast = desiredX >= this.myX;
        Double frontX = getFrontScoutForLane();
        if (frontX == null) {
            return true;
        }
        if (movingEast) {
            if (frontX < this.myX) {
                return true;
            }
            return desiredX <= (frontX - MAIN_BEHIND_BUFFER);
        }
        if (frontX > this.myX) {
            return true;
        }
        return desiredX >= (frontX + MAIN_BEHIND_BUFFER);
    }

    private Double getFrontScoutForLane() {
        Double top = this.scoutTopX;
        Double bottom = this.scoutBottomX;
        Double any = this.scoutAnyX;
        if (this.targetLaneY <= 750) {
            if (top != null) {
                return top;
            }
            if (any != null) {
                return any;
            }
            return bottom;
        }
        if (this.targetLaneY >= 1250) {
            if (bottom != null) {
                return bottom;
            }
            if (any != null) {
                return any;
            }
            return top;
        }
        if (top != null && bottom != null) {
            return Math.min(top, bottom);
        }
        if (top != null) {
            return top;
        }
        if (bottom != null) {
            return bottom;
        }
        return any;
    }

    private boolean getScoutDirForLane() {
        Double top = this.scoutTopX;
        Double bottom = this.scoutBottomX;
        Double any = this.scoutAnyX;
        if (this.targetLaneY <= 750) {
            if (top != null) {
                return this.scoutTopEast;
            }
            if (any != null) {
                return this.scoutAnyEast;
            }
            if (bottom != null) {
                return this.scoutBottomEast;
            }
            return this.patrolEast;
        }
        if (this.targetLaneY >= 1250) {
            if (bottom != null) {
                return this.scoutBottomEast;
            }
            if (any != null) {
                return this.scoutAnyEast;
            }
            if (top != null) {
                return this.scoutTopEast;
            }
            return this.patrolEast;
        }
        if (top != null && bottom != null) {
            return top <= bottom ? this.scoutTopEast : this.scoutBottomEast;
        }
        if (top != null) {
            return this.scoutTopEast;
        }
        if (bottom != null) {
            return this.scoutBottomEast;
        }
        if (any != null) {
            return this.scoutAnyEast;
        }
        return this.patrolEast;
    }

    private void bypassStep() {
        if (this.bypassTicks <= 0) {
            this.bypassTicks = 8;
            this.bypassTurnRight = !this.bypassTurnRight;
        }
        stepTurn(this.bypassTurnRight ? Parameters.Direction.RIGHT : Parameters.Direction.LEFT);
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

    private boolean isTeammateInLineOfFire(double fireDir, double targetDist) {
        ArrayList<IRadarResult> radar = detectRadar();
        for (IRadarResult r : radar) {
            if (r.getObjectType() == IRadarResult.Types.TeamMainBot ||
                r.getObjectType() == IRadarResult.Types.TeamSecondaryBot) {
                double angle = r.getObjectDirection();
                double dist = r.getObjectDistance();
                if (dist >= FRIENDLY_FIRE_MAX_DIST || dist >= targetDist) {
                    continue;
                }
                double off = Math.abs(angleDiff(fireDir, angle));
                if (off > FRIENDLY_FIRE_CONE) {
                    continue;
                }
                double along = dist * Math.cos(off);
                if (along <= 0 || along >= targetDist) {
                    continue;
                }
                double lateral = Math.abs(dist * Math.sin(off));
                if (lateral <= FRIENDLY_FIRE_CLEARANCE) {
                    return true;
                }
            }
        }
        return false;
    }

    private boolean isScoutInLineOfFire(double fireDir, double targetDist) {
        if (this.lastScoutFireX == null || this.lastScoutFireY == null) {
            return false;
        }
        if ((this.tick - this.lastScoutFireTick) > SECONDARY_STALE_TICKS) {
            return false;
        }
        double dx = this.lastScoutFireX - this.myX;
        double dy = this.lastScoutFireY - this.myY;
        double dist = Math.hypot(dx, dy);
        if (dist <= 0 || dist >= targetDist) {
            return false;
        }
        double angle = Math.atan2(dy, dx);
        double off = Math.abs(angleDiff(fireDir, angle));
        if (off > FRIENDLY_FIRE_CONE) {
            return false;
        }
        double along = dist * Math.cos(off);
        if (along <= 0 || along >= targetDist) {
            return false;
        }
        double lateral = Math.abs(dist * Math.sin(off));
        return lateral <= FRIENDLY_FIRE_CLEARANCE;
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
            String msg = "B main " + this.whoAmI + " state=" + this.state +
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
        String msg = "B main " + this.whoAmI + " pos=(" + (int) this.myX + "," + (int) this.myY +
            ") state=" + this.state + " target=" + (this.hasTarget ? "yes" : "no");
        sendLogMessage(msg);
        System.out.println(msg);
        logRadarSnapshot();
    }

    private void logRadarSnapshot() {
        ArrayList<IRadarResult> radar = detectRadar();
        if (radar.isEmpty()) {
            System.out.println("B main " + this.whoAmI + " radar: none");
            return;
        }
        StringBuilder sb = new StringBuilder();
        sb.append("B main ").append(this.whoAmI).append(" radar:");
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
