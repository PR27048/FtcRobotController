package org.firstinspires.ftc.teamcode.Autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

/*
 * Blue alliance, start position at the top wall. Goal: 3 hive tips, then park.
 * Every pose is copied from BlueFullStart / BlueHiveUp / BlueHiveDown.
 * Throw code is the same as those autos.
 *
 * Hive rule (same as BlueFullStart): the hive tag faces one side at a time. Throwing from the
 * side the tag faces tips the hive, and then the tag faces the other side. If the camera can't
 * see the tag from a side we just threw from, the hive has tipped, so go to the other side.
 *
 * Hive tip checks:
 *   - While the robot throws (once feeding has started) and for TIP_CHECK_TIME after, the camera
 *     watches the tag. Tag seen, then lost for HIVE_LOST_TIME = the hive tipped. The throw stops
 *     right away (no pollen thrown into a tipped hive) and the tip is counted.
 *   - Camera check when the robot reaches a throw spot:
 *       tag seen                               -> hive faces us, throw
 *       not seen, we threw from here last time -> it tipped after we left, count it, go to the other side
 *       not seen, we just came from the other side -> throw anyway (same as BlueFullStart)
 *   - A tip is counted only when the side the hive faces changes, so a tip is never counted twice.
 *
 * Order (hive tipping on time each throw = 3 tips):
 *  1. Throw preloaded pollen into the hive from the start position (top).       -> tip 1
 *  2. Pick up pollen from the top corner flower bed, camera check at the top throw spot,
 *     hive tipped -> drive to the other (bottom) side and throw.                 -> tip 2
 *     (hive still standing at the top check -> throw at the top first, like BlueFullStart)
 *  3. Grab pollen from the bottom flower (BlueHiveDown pickup + wiggle).
 *       hive did NOT tip -> throw again on the bottom side (BlueHiveDown throw spot)
 *       hive tipped      -> carry it back and throw from the start position      -> tip 3
 *  4. Park.
 *  Fallback if the hive still faces top and the robot is empty at the top: top flower
 *  (BlueHiveUp), then throw from the start position.
 *  Time check: at PARK_TIME (26 s) whatever the robot is doing stops and it parks.
 *
 * Top -> bottom with pollen uses the BlueFullStart "hive tipped" route
 * (top throw -> point9 -> point10 -> point11 -> point12) with the same timeouts.
 * Bottom -> top uses point10 -> point9 -> start position.
 */
@Autonomous(name = "BlueFullAuto3Tips")
public class BlueFullAuto3Tips extends OpMode {

    private final AutoUtilities utilities = new AutoUtilities();
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ---------- top side (BlueFullStart / BlueHiveUp) ----------
    private final Pose start = poseFactory.of(84.2178, 133.6832, 90);
    private final Pose topBackOff = poseFactory.of(84.2199, 126.5229, 90);          // point1
    private final Pose topCornerLineUp = poseFactory.of(131.8313, 126.4145, 90);    // point2
    private final Pose topCorner = poseFactory.of(132.6, 132.9, 90);                // point3
    private final Pose topCornerOut = poseFactory.of(132.6561, 132.9, 90);          // point4
    private final Pose topThrow = poseFactory.of(84.1008, 132.9, 90);               // point5
    private final Pose flowerLineUp = poseFactory.of(120.6741, 96.8176, 0);         // point6
    private final Pose flower = poseFactory.of(125.65, 96.879, 2);                  // point7
    private final Pose flowerWiggleA = poseFactory.of(125.65, 98.379, 2);
    private final Pose flowerWiggleB = poseFactory.of(125.65, 95.379, 2);
    private final Pose flowerOut = poseFactory.of(119.8477, 96.8859, 0);            // point8
    private final Pose topSafe = poseFactory.of(119.818, 93.3512, 0);               // point9
    private final Pose topPark = poseFactory.of(128.225, 52.6631, 0);               // BlueHiveUp point10

    // ---------- bottom side, throw spot reached from the top (BlueFullStart) ----------
    private final Pose bottomLane = poseFactory.of(104.0347, 31.5781, 270);         // point10
    private final Pose bottomApproach = poseFactory.of(83.5858, 19.6, 270);         // point11
    private final Pose bottomThrow = poseFactory.of(83.5759, 15.9, 270);            // point12
    private final Pose bottomPark = poseFactory.of(128.9538, 30.1118, 270);         // point14

    // ---------- bottom pollen under the flower (BlueHiveDown) ----------
    private final Pose bottomPollenLineUp = poseFactory.of(93.5688, 27.4451, 270);  // point2
    private final Pose bottomPollen = poseFactory.of(94.3079, 13.171, 270);        // point3
    private final Pose bottomWiggleA = poseFactory.of(95.8079, 13.171, 270);
    private final Pose bottomWiggleB = poseFactory.of(92.8079, 13.171, 270);
    private final Pose bottomPollenOut = poseFactory.of(94.0347, 21.5781, 270);    // point4
    private final Pose bottomThrowLane = poseFactory.of(82.0858, 15.7838, 270);    // point5
    private final Pose bottomPollenThrow = poseFactory.of(82.0759, 9.532, 270);    // point6

    private final Pose[] flowerWiggle = {flowerWiggleA, flowerWiggleB, flowerWiggleA, flowerWiggleB, flower};
    private final Pose[] bottomWiggle = {bottomWiggleA, bottomWiggleB, bottomWiggleA, bottomWiggleB, bottomPollen};

    // ---------- tune values ----------
    private static final int TARGET_TIPS = 3;
    private static final double PARK_TIME = 26.0;          // s, stop everything and park
    private static final int BLUE_PIPELINE = 3;
    private static final double FALLBACK_VELOCITY = 1460;  // shooter speed
    private static final double SPINUP_TIMEOUT = 1.5;      // s to wait for shooter to reach speed
    private static final double FEED_TIME = 3.0;           // s to feed pollen into the shooter
    private static final double CORNER_WAIT = 1.5;         // s in the corner, intake running, hive settles
    private static final double SWEEP_WAIT = 1.5;          // s to hold while the sweep moves in
    private static final double SWEEP_OUT = 0.92;
    private static final double SWEEP_IN = 0.07;
    private static final double CAMERA_CHECK_TIME = 0.5;   // s to look for the hive at a throw spot
    private static final double HIVE_LOST_TIME = 0.3;      // s the tag must be gone to call it tipped (camera flicker)
    private static final double TIP_CHECK_TIME = 0.75;     // s to watch for a tip after the throw finishes
    private static final double WIGGLE_TIMEOUT = 0.6;      // s max per wiggle move
    private static final double PARK_LEG_TIMEOUT = 3.0;
    private static final double FIELD_MID_Y = 70.75;

    private enum Side {
        TOP, BOTTOM;
        Side other() { return this == TOP ? BOTTOM : TOP; }
    }

    private enum State {
        PRELOAD_THROW, TO_CORNER, CORNER_IN, CORNER_WAIT,
        TRAVEL, HIVE_CHECK, THROW, TIP_CHECK,
        PICKUP_APPROACH, PICKUP_IN, PICKUP_WIGGLE, PICKUP_OUT, PICKUP_SWEEP_IN,
        PARK, DONE
    }

    // One move in a route. timeout <= 0 means work it out from the distance.
    private static class Leg {
        final Pose to;
        final double timeout;
        Leg(Pose to, double timeout) { this.to = to; this.timeout = timeout; }
    }

    private Follower follower;
    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime shotTimer = new ElapsedTime();
    private final ElapsedTime pathTimer = new ElapsedTime();
    private final ElapsedTime hiveLostTimer = new ElapsedTime();
    private double pathTimeout = 0;
    private List<LynxModule> allHubs;

    // route runner
    private Leg[] route = new Leg[0];
    private int routeIndex = 0;
    private Pose lastPose;          // planned end of the last leg started

    // state
    private State state = State.PRELOAD_THROW;
    private Side atSide = Side.TOP;          // side of the field the robot is working on
    private Side travelSide = Side.TOP;      // throw spot side the current TRAVEL ends at
    private Side hiveFacing = Side.TOP;      // side the hive tag faces (side we can throw from)
    private Side lastThrowSide = Side.TOP;
    private int tipCount = 0;
    private final double[] tipTimes = new double[TARGET_TIPS + 2];
    private boolean hasPollen = true;        // preload
    private boolean feeding = false;
    private boolean sawHive = false;         // tag seen during the current throw / tip check
    private boolean sweepOut = false;
    private boolean flowerUsed = false;
    private boolean bottomPollenUsed = false;
    private String parkReason = "";

    // current pickup (flower or bottom pollen)
    private Pose pickupPose;
    private Pose[] pickupWiggle;
    private Leg pickupOutLeg;
    private boolean pickupAtBottom;
    private double pickupInTimeout;

    double gateOpenPos = 0.8;
    double gateClosePos = 0.08;

    // ---------- driving ----------

    private Leg leg(Pose to, double timeout) {
        return new Leg(to, timeout);
    }

    private Leg leg(Pose to) {
        return new Leg(to, -1);
    }

    private double autoTimeout(Pose from, Pose to) {
        double dist = Math.hypot(to.x() - from.x(), to.y() - from.y());
        return Math.max(1.0, Math.min(3.5, 0.8 + dist / 30.0));
    }

    private void followPath(Path path, double timeout) {
        follower.follow(path);
        pathTimeout = timeout;
        pathTimer.reset();
    }

    private boolean pathDone() {
        return !follower.isBusy() || pathTimer.seconds() >= pathTimeout;
    }

    private void startRoute(Leg... legs) {
        route = legs;
        routeIndex = 0;
        nextLeg();
    }

    private void nextLeg() {
        Leg l = route[routeIndex++];
        Pose from = lastPose;
        double timeout = l.timeout > 0 ? l.timeout : autoTimeout(from, l.to);
        followPath(Paths.line(from, l.to).linear(from, l.to), timeout);
        lastPose = l.to;
    }

    // true once every leg of the route is finished
    private boolean routeDone() {
        if (!pathDone()) {
            return false;
        }
        if (routeIndex < route.length) {
            nextLeg();
            return false;
        }
        return true;
    }

    private Leg[] wiggleLegs(Pose[] points) {
        Leg[] legs = new Leg[points.length];
        for (int i = 0; i < points.length; i++) {
            legs[i] = leg(points[i], WIGGLE_TIMEOUT);
        }
        return legs;
    }

    // ---------- throw, same as BlueFullStart ----------

    private void beginShot() {
        feeding = false;
        shotTimer.reset();
    }

    // Call every loop while shooting, returns true once all pollen has been thrown
    private boolean updateShot() {
        utilities.SetShooterVelocity(FALLBACK_VELOCITY);
        utilities.SetGate(gateOpenPos);
        if (!feeding) {
            if (utilities.isTurretAtSpeed(FALLBACK_VELOCITY) || shotTimer.seconds() >= SPINUP_TIMEOUT) {
                feeding = true;
                shotTimer.reset();
            }
            return false;
        }

        // Only feed when the slinger is up and the shooter is at speed
        if (utilities.SlingerUp() && utilities.isTurretAtSpeed(FALLBACK_VELOCITY)) {
            utilities.Setintake(0.7, 0.4); // slower transfer spaces the pollen out
            utilities.SetFeeder(1.0);
        } else {
            utilities.Setintake(0.0, 0.0);
            utilities.SetFeeder(0.0);
        }

        if (shotTimer.seconds() >= FEED_TIME) {
            stopShooting();
            return true;
        }
        return false;
    }

    private void stopShooting() {
        utilities.Setintake(0.0, 0.0);
        utilities.SetFeeder(0.0);
        utilities.SetGate(gateClosePos);
        utilities.SetShooterVelocity(0);
        feeding = false;
    }

    private void setSweep(boolean out) {
        utilities.SetSweep(out ? SWEEP_OUT : SWEEP_IN);
        sweepOut = out;
    }

    // ---------- hive tip checks ----------

    // Call every loop while watching the hive
    private void updateTipWatch() {
        if (utilities.HiveUp()) {
            sawHive = true;
            hiveLostTimer.reset();
        }
    }

    // Tag was seen, then gone for HIVE_LOST_TIME
    private boolean hiveTipped() {
        return sawHive && hiveLostTimer.seconds() >= HIVE_LOST_TIME;
    }

    // Count a tip only when the side the hive faces changes
    private void markFacing(Side side) {
        if (side != hiveFacing) {
            hiveFacing = side;
            if (tipCount < tipTimes.length) {
                tipTimes[tipCount] = matchTimer.seconds();
            }
            tipCount++;
        }
    }

    private void beginHiveCheck(Side side) {
        atSide = side;
        timer.reset();
        state = State.HIVE_CHECK;
    }

    private void beginThrow() {
        lastThrowSide = atSide;
        sawHive = false;
        hiveLostTimer.reset();
        updateTipWatch();
        beginShot();
        state = State.THROW;
    }

    // ---------- what to do next ----------

    private void decideNext() {
        stopShooting();

        if (tipCount >= TARGET_TIPS) {
            startPark(TARGET_TIPS + " tips done");
            return;
        }

        if (hasPollen) {
            if (hiveFacing == atSide) {
                beginHiveCheck(atSide); // look again and throw
            } else if (hiveFacing == Side.BOTTOM) {
                startTravel(Side.BOTTOM,
                        // BlueFullStart hive-tipped route, same timeouts
                        leg(topSafe, 3.0), leg(bottomLane, 1.0), leg(bottomApproach, 1.0), leg(bottomThrow, 1.5));
            } else {
                // same route in reverse, throw from the start position
                startTravel(Side.TOP,
                        leg(bottomApproach), leg(bottomLane), leg(topSafe), leg(start));
            }
            return;
        }

        // Empty:
        //  just threw at the bottom, or hive faces bottom -> bottom flower (step 3)
        //  hive still faces top and robot is at the top    -> top flower (fallback)
        if (!bottomPollenUsed && (atSide == Side.BOTTOM || hiveFacing == Side.BOTTOM)) {
            startBottomPollenPickup();
        } else if (!flowerUsed && hiveFacing == Side.TOP) {
            startFlowerPickup();
        } else {
            startPark("no pollen left");
        }
    }

    // Pickup finished: throw on the side the hive faces right now (it may have tipped late)
    private void startPickupReturn() {
        if (pickupAtBottom) {
            if (hiveFacing == Side.BOTTOM) {
                // hive did not tip: throw again on the bottom side (BlueHiveDown)
                startTravel(Side.BOTTOM, leg(bottomThrowLane, 1.5), leg(bottomPollenThrow, 1.5));
            } else {
                // hive tipped: carry it back and throw from the start position
                startTravel(Side.TOP, leg(bottomLane), leg(topSafe), leg(start));
            }
        } else {
            if (hiveFacing == Side.TOP) {
                startTravel(Side.TOP, leg(start));
            } else {
                startTravel(Side.BOTTOM,
                        leg(topSafe), leg(bottomLane, 1.0), leg(bottomApproach, 1.0), leg(bottomThrow, 1.5));
            }
        }
    }

    private void startTravel(Side side, Leg... legs) {
        travelSide = side;
        utilities.SetShooterVelocity(FALLBACK_VELOCITY); // spin up on the way
        startRoute(legs);
        state = State.TRAVEL;
    }

    private void startFlowerPickup() {
        flowerUsed = true;
        pickupPose = flower;
        pickupInTimeout = 1.5;
        pickupWiggle = flowerWiggle;
        pickupOutLeg = leg(flowerOut, 1.5);
        pickupAtBottom = false;

        if (atSide == Side.TOP) {
            startRoute(leg(flowerLineUp, 3.0));
        } else {
            startRoute(leg(bottomApproach), leg(bottomLane), leg(topSafe), leg(flowerLineUp));
        }
        state = State.PICKUP_APPROACH;
    }

    private void startBottomPollenPickup() {
        bottomPollenUsed = true;
        pickupPose = bottomPollen;
        pickupInTimeout = 2.0;
        pickupWiggle = bottomWiggle;
        pickupOutLeg = leg(bottomPollenOut, 1.5);
        pickupAtBottom = true;

        if (atSide == Side.TOP) {
            startRoute(leg(topSafe, 3.0), leg(bottomLane), leg(bottomPollenLineUp));
        } else {
            startRoute(leg(bottomPollenLineUp, 2.0));
        }
        state = State.PICKUP_APPROACH;
    }

    private void startPark(String reason) {
        parkReason = reason;
        stopShooting();

        Pose here = follower.pose();
        lastPose = here;
        boolean backingOut = false;

        if (here.y() > FIELD_MID_Y) {
            if (here.x() > flowerOut.x() + 1.0 && Math.abs(here.y() - flower.y()) < 6.0) {
                // at the flower: back out first, like BlueHiveUp
                backingOut = true;
                startRoute(leg(flowerOut, 1.5), leg(topPark, PARK_LEG_TIMEOUT));
            } else if (here.y() > topSafe.y() + 5.0) {
                // straight from the top to park would hit the hive, go round through point9
                startRoute(leg(topSafe, PARK_LEG_TIMEOUT), leg(topPark, PARK_LEG_TIMEOUT));
            } else {
                startRoute(leg(topPark, PARK_LEG_TIMEOUT));
            }
        } else {
            if (Math.abs(here.x() - bottomPollen.x()) < 4.0 && here.y() < bottomPollenOut.y() - 3.0) {
                // under the bottom flower: back out first, like BlueHiveDown
                backingOut = true;
                startRoute(leg(bottomPollenOut, 1.5), leg(bottomPark, PARK_LEG_TIMEOUT));
            } else {
                startRoute(leg(bottomPark, PARK_LEG_TIMEOUT));
            }
        }

        if (!backingOut && sweepOut) {
            setSweep(false);
        }
        state = State.PARK;
    }

    // ---------- OpMode ----------

    @Override
    public void init() {
        // Utilities must init before the follower so Pedro's motor directions win
        utilities.init(hardwareMap, "auto");
        utilities.SetPipeline(BLUE_PIPELINE);
        utilities.SetGate(gateClosePos);

        follower = Constants.create(hardwareMap);
        follower.setPose(start);

        // Same as the other autos: put the drive motors back the way they were during Pedro tuning
        for (String name : new String[]{"front_left", "front_right", "back_left", "back_right"}) {
            DcMotor motor = hardwareMap.get(DcMotor.class, name);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }

    @Override
    public void start() {
        matchTimer.reset();
        lastPose = start;
        atSide = Side.TOP;
        hiveFacing = Side.TOP;
        lastThrowSide = Side.TOP;
        hasPollen = true;
        sawHive = false;
        hiveLostTimer.reset();
        utilities.SetShooterVelocity(FALLBACK_VELOCITY);
        beginShot();
        state = State.PRELOAD_THROW;
    }

    @Override
    public void loop() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
        utilities.setBlinkinPattern(RevBlinkinLedDriver.BlinkinPattern.BLUE);
        follower.update();

        // Time check: at 26 s stop whatever is going on and park
        if (state != State.PARK && state != State.DONE && matchTimer.seconds() >= PARK_TIME) {
            startPark(PARK_TIME + " s reached");
        }

        switch (state) {
            case PRELOAD_THROW: { // throw preloaded pollen from the start pose, watch for a tip
                updateTipWatch();
                boolean tippedNow = feeding && hiveTipped();
                if (tippedNow) {
                    stopShooting();
                    markFacing(Side.BOTTOM);
                }
                if (tippedNow || updateShot()) {
                    hasPollen = false;
                    startRoute(leg(topBackOff, 1.5), leg(topCornerLineUp, 3.0));
                    state = State.TO_CORNER;
                }
                break;
            }

            case TO_CORNER: // backed off and strafed to the corner, drive in with intake on
                if (routeDone()) {
                    utilities.Setintake(0.7, 0.4);
                    startRoute(leg(topCorner, 1.5));
                    state = State.CORNER_IN;
                }
                break;

            case CORNER_IN:
                if (routeDone()) {
                    timer.reset();
                    state = State.CORNER_WAIT;
                }
                break;

            case CORNER_WAIT: // a tipping hive settles, intake keeps grabbing
                if (timer.seconds() >= CORNER_WAIT) {
                    utilities.Setintake(0.0, 0.0);
                    hasPollen = true;
                    startTravel(Side.TOP, leg(topCornerOut, 1.0), leg(topThrow, 3.0));
                }
                break;

            case TRAVEL: // drive to a throw spot, shooter spins up on the way
                if (routeDone()) {
                    beginHiveCheck(travelSide);
                }
                break;

            case HIVE_CHECK: // camera check at the throw spot
                if (utilities.HiveUp()) {
                    markFacing(atSide);
                    if (hasPollen) {
                        beginThrow();
                    } else {
                        decideNext();
                    }
                } else if (timer.seconds() >= CAMERA_CHECK_TIME) {
                    if (lastThrowSide == atSide) {
                        // we threw from here and the tag is gone: it tipped
                        markFacing(atSide.other());
                        decideNext();
                    } else if (hasPollen) {
                        // just came from the other side, throw anyway (same as BlueFullStart)
                        beginThrow();
                    } else {
                        decideNext();
                    }
                }
                break;

            case THROW: // throw, stop early if the hive tips
                updateTipWatch();
                if (feeding && hiveTipped()) {
                    hasPollen = false;
                    markFacing(atSide.other());
                    decideNext();
                } else if (updateShot()) {
                    hasPollen = false;
                    timer.reset();
                    state = State.TIP_CHECK;
                }
                break;

            case TIP_CHECK: // watch a little longer for the hive to tip
                updateTipWatch();
                if (hiveTipped()) {
                    markFacing(atSide.other());
                    decideNext();
                } else if (timer.seconds() >= TIP_CHECK_TIME) {
                    decideNext(); // hive still standing (or tag never seen)
                }
                break;

            // ---------- pickup: flower (top) or bottom pollen ----------

            case PICKUP_APPROACH: // sweep out once the last approach leg starts
                if (routeIndex >= route.length && !sweepOut) {
                    setSweep(true);
                }
                if (routeDone()) {
                    setSweep(true);
                    utilities.Setintake(0.7, 0.4);
                    startRoute(leg(pickupPose, pickupInTimeout));
                    state = State.PICKUP_IN;
                }
                break;

            case PICKUP_IN:
                if (routeDone()) {
                    startRoute(wiggleLegs(pickupWiggle));
                    state = State.PICKUP_WIGGLE;
                }
                break;

            case PICKUP_WIGGLE: // wiggle side to side, intake running, to push the pollen out
                if (routeDone()) {
                    startRoute(pickupOutLeg);
                    state = State.PICKUP_OUT;
                }
                break;

            case PICKUP_OUT: // backed out, bring the sweep in
                if (routeDone()) {
                    setSweep(false);
                    timer.reset();
                    state = State.PICKUP_SWEEP_IN;
                }
                break;

            case PICKUP_SWEEP_IN:
                if (timer.seconds() >= SWEEP_WAIT) {
                    utilities.Setintake(0.0, 0.0);
                    hasPollen = true;
                    startPickupReturn();
                }
                break;

            // ---------- park ----------

            case PARK:
                if (sweepOut && routeIndex >= 2) {
                    setSweep(false); // backed out of the flower
                }
                if (routeDone()) {
                    stopShooting();
                    if (sweepOut) {
                        setSweep(false);
                    }
                    state = State.DONE;
                }
                break;

            case DONE:
                break;
        }

        telemetry.addData("State", state);
        telemetry.addData("Match time", "%.1f / %.0f", matchTimer.seconds(), PARK_TIME);
        telemetry.addData("Hive tips", "%d / %d", tipCount, TARGET_TIPS);
        for (int i = 0; i < Math.min(tipCount, tipTimes.length); i++) {
            telemetry.addData("  Tip " + (i + 1) + " at", "%.1f s", tipTimes[i]);
        }
        telemetry.addData("Hive faces", hiveFacing);
        telemetry.addData("Robot side", atSide);
        telemetry.addData("Has pollen", hasPollen);
        telemetry.addData("Hive seen now", utilities.HiveUp());
        telemetry.addData("Park reason", parkReason);
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Actual Velocity", utilities.getTurretVelocity());
        telemetry.update();
    }

    @Override
    public void stop() {
        stopShooting();
    }
}
