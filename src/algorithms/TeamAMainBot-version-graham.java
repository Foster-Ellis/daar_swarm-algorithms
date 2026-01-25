package algorithms;

import java.util.ArrayList;
import java.util.Random;

import characteristics.IRadarResult;
import characteristics.Parameters;
import robotsimulator.Brain;

public class TeamAMainBotELLISPRESTON extends Brain {
    // ---PARAMETERS---//
    private static final double ANGLEPRECISION = 0.01;
    private static final int FIRE_TIME = 250;

    private static final int TEAM = 0xBADDAD;
    private static final int FIRE = 0xB52;
    private static final int OVER = 0xC00010FF;

    private static final int ALPHA = 0x1EADDA;
    private static final int BETA = 0x5EC0;
    private static final int GAMMA = 0x333;

    private static final int TIME_BEFORE_MOVE = 1000; // Time to stay in one corner

    private double myX, myY;
    private int whoAmI;
    private State currentState;
    private Corner currentCorner;
    private int endTaskCounter;
    private double endTaskDirection;
    private int latence;
    private Random gen;

    enum State {
        TURN_RIGHT,
        INITIAL_MOVE,
        INITIAL_TURN_LEFT,
        INITIAL_CORNER_ADJUST,
        FIRE,
        MOVE_TO_NEXT_CORNER,
        TURN_LEFT,
    }

    enum Corner {
        TOP_RIGHT,
        TOP_LEFT,
        BOTTOM_LEFT,
        BOTTOM_RIGHT
    }

    public TeamAMainBotELLISPRESTON() {
        super();
        gen = new Random();
    }

    public void activate() {
        this.latence = -1;

        // ODOMETRY CODE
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
        } else {
            this.myX = Parameters.teamAMainBot2InitX;
            this.myY = Parameters.teamAMainBot2InitY;
        }
        if (this.whoAmI == ALPHA) {
            this.myX = Parameters.teamAMainBot3InitX;
            this.myY = Parameters.teamAMainBot3InitY;
        }

        stepTurn(Parameters.Direction.RIGHT);
        this.transitionState();
        this.endTaskCounter = 700;
        sendLogMessage("Rocking and rolling as " + this.whoAmI + ".");
    }

    public void step() {
        // sendLogMessage("DEBUG - currentState " + this.currentState + ", endTaskCounter " + this.endTaskCounter);

        switch (this.currentState) {
            case State.TURN_RIGHT:
                this.turnRight();
                return;
            case State.INITIAL_MOVE:
                this.campMove();
                return;
            case State.INITIAL_TURN_LEFT:
                this.turnLeft();
                return;
            case State.INITIAL_CORNER_ADJUST:
                this.initialCornerAdjust();
                return;
            case State.FIRE:
                this.campFire();
                return;
            case State.MOVE_TO_NEXT_CORNER:
                this.campMove();
                return;
            case State.TURN_LEFT:
                this.turnLeft();
                return;
        }
    }

    private void turnRight() {
        if (isHeading(endTaskDirection)) {
            this.transitionState();
        }

        stepTurn(Parameters.Direction.LEFT);
    }

    private void turnLeft() {
        if (isHeading(endTaskDirection)) {
            this.transitionState();
        }

        stepTurn(Parameters.Direction.RIGHT);
    }

    private void campMove() {
        if (this.endTaskCounter <= 0) {
            this.transitionState();
        }

        move();
        this.endTaskCounter--;
    }

    private void initialCornerAdjust() {
        if (this.endTaskCounter <= 0) {
            this.transitionState();
        }

        move();
        this.endTaskCounter--;
    }

    private void campFire() {
        if (this.endTaskCounter <= 0) {
            this.transitionState();
        }

        ArrayList<IRadarResult> radarResults = detectRadar();
        int enemyFighters = 0, enemyPatrols = 0;
        double enemyDirection = 0;
        for (IRadarResult r : radarResults) {
            if (r.getObjectType() == IRadarResult.Types.OpponentMainBot) {
                sendLogMessage("Firing at enemy main bot.");
                double enemyX = myX + r.getObjectDistance() * Math.cos(r.getObjectDirection());
                double enemyY = myY + r.getObjectDistance() * Math.sin(r.getObjectDirection());

                broadcast(whoAmI + ":" + TEAM + ":" + FIRE + ":" + enemyX + ":" + enemyY + ":" + OVER);
                enemyFighters++;
                enemyDirection = r.getObjectDirection();
                continue;
            } else if (r.getObjectType() == IRadarResult.Types.OpponentSecondaryBot) {
                sendLogMessage("Firing at enemy secondary bot.");
                if (enemyFighters == 0) {
                    enemyDirection = r.getObjectDirection();
                }
                enemyPatrols++;
            }
        }

        if (this.latence < 0) {
            if (enemyFighters + enemyPatrols == 0) {
                if (this.whoAmI == GAMMA) {
                    double dir = this.fireDirection();
                    sendLogMessage("GAMMA firing in direction " + dir);
                    fire(dir);
                } if (this.whoAmI == BETA) {
                    double dir = this.fireDirection();
                    sendLogMessage("BETA firing in direction " + dir);
                    fire(dir);
                } if (this.whoAmI == ALPHA) {
                    double dir = this.fireDirection();
                    sendLogMessage("ALPHA firing in direction " + dir);
                    fire(dir);
                }
                latence = 21;
                return;
            }
            sendLogMessage("Firing at enemy in direction " + enemyDirection);
            fire(enemyDirection);
            this.latence = 21;
            return;
        } else {
            this.latence--;
        }

        this.endTaskCounter--;
    }

    private void transitionState() {
        // For each possible current state, set:
        // - the next state
        // - the end condition for the next state

        switch (this.currentState) {
            case null:
                this.currentState = State.TURN_RIGHT;
                this.endTaskDirection = getHeading() - 0.5 * Math.PI;
                break;

            case State.TURN_RIGHT:
                this.currentState = State.INITIAL_MOVE;
                this.endTaskCounter = 700;
                break;

            case State.INITIAL_MOVE:
                this.currentState = State.INITIAL_TURN_LEFT;
                this.currentCorner = Corner.TOP_LEFT;
                this.endTaskDirection = getHeading() + 0.5 * Math.PI;
                break;

            case State.INITIAL_TURN_LEFT:
                this.currentState = State.INITIAL_CORNER_ADJUST;

                switch (this.whoAmI) {
                    case GAMMA:
                        this.endTaskCounter = 400;
                        break;
                    case BETA:
                        this.endTaskCounter = 250;
                        break;
                    case ALPHA:
                        this.endTaskCounter = 0;
                        break;
                }
                break;

            case State.INITIAL_CORNER_ADJUST:
                this.currentState = State.FIRE;
                this.endTaskCounter = FIRE_TIME;
                break;

            case State.FIRE:
                this.currentState = State.MOVE_TO_NEXT_CORNER;
                this.endTaskCounter = this.cornerMoveCounter();
                break;

            case State.MOVE_TO_NEXT_CORNER:
                this.currentState = State.TURN_LEFT;
                this.currentCorner = this.nextCorner();
                this.endTaskDirection = getHeading() + 0.5 * Math.PI;
                break;

            case State.TURN_LEFT:
                this.currentState = State.FIRE;
                this.endTaskCounter = FIRE_TIME;
                break;
        }
    }

    private Corner nextCorner() {
        switch (this.currentCorner) {
            case Corner.TOP_LEFT:
                return Corner.TOP_RIGHT;
            case Corner.TOP_RIGHT:
                return Corner.BOTTOM_RIGHT;
            case Corner.BOTTOM_RIGHT:
                return Corner.BOTTOM_LEFT;
            default:
                return Corner.TOP_LEFT;
        }
    }

    private int cornerMoveCounter() {
        switch (this.whoAmI) {
            case GAMMA:
                switch (this.currentCorner) {
                    case Corner.TOP_LEFT:
                        return 1900;
                    case Corner.TOP_RIGHT:
                        return 1800;
                    case Corner.BOTTOM_RIGHT:
                        return 1900;
                    case Corner.BOTTOM_LEFT:
                        return 1800;
                }

            case BETA:
                switch (this.currentCorner) {
                    case Corner.TOP_LEFT:
                        return 2200;
                    case Corner.TOP_RIGHT:
                        return 1400;
                    case Corner.BOTTOM_RIGHT:
                        return 2200;
                    case Corner.BOTTOM_LEFT:
                        return 1400;
                }

            default:
                switch (this.currentCorner) {
                    case Corner.TOP_LEFT:
                        return 2700;
                    case Corner.TOP_RIGHT:
                        return 1100;
                    case Corner.BOTTOM_RIGHT:
                        return 2700;
                    default:
                        return 1100;
                }
        }
    }

    private double fireDirection() {
        double right = mirrorAngleY(Math.PI * (0.98 + 0.04 * gen.nextDouble()));
        double downRight = mirrorAngleY(Math.PI * (0.60 + 0.4 * gen.nextDouble()));
        double down = mirrorAngleY(Math.PI * (0.46 + 0.1 * gen.nextDouble()));

        switch (this.whoAmI) {
            case GAMMA:
                switch (this.currentCorner) {
                    case Corner.TOP_LEFT:
                        return right;
                    case Corner.TOP_RIGHT:
                        return mirrorAngleY(right);
                    case Corner.BOTTOM_RIGHT:
                        return mirrorAngleY(right);
                    case Corner.BOTTOM_LEFT:
                        return right;
                }

            case BETA:
                switch (this.currentCorner) {
                    case Corner.TOP_LEFT:
                        return downRight;
                    case Corner.TOP_RIGHT:
                        return mirrorAngleY(downRight);
                    case Corner.BOTTOM_RIGHT:
                        return mirrorAngleX(mirrorAngleY(downRight));
                    case Corner.BOTTOM_LEFT:
                        return mirrorAngleX(downRight);
                }

            default: // ALPHA
                switch (this.currentCorner) {
                    case Corner.TOP_LEFT:
                        return down;
                    case Corner.TOP_RIGHT:
                        return down;
                    case Corner.BOTTOM_RIGHT:
                        return mirrorAngleX(down);
                    default:
                        return mirrorAngleX(down);
                }
        }
    }

    private static double mirrorAngleY(double angle) {
        return Math.PI - angle;
    }

    private static double mirrorAngleX(double angle) {
        return (2 * Math.PI) - angle;
    }

    private boolean isHeading(double dir) {
        return Math.abs(Math.sin(getHeading() - dir)) < Parameters.teamBSecondaryBotStepTurnAngle;
    }

    private boolean isSameDirection(double dir1, double dir2) {
        return Math.abs(dir1 - dir2) < ANGLEPRECISION;
    }
}
