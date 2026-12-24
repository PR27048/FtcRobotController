package org.firstinspires.ftc.teamcode.AutosOLD;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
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
 * Order (hive tipping on time each throw = 3 tips):
 *  1. Throw preloaded pollen into the hive from the start position (top).       -> tip 1
 *  2. Pick up pollen from the top corner flower bed, camera check at the top throw spot,
 *     hive tipped -> drive to the other (bottom) side and throw.                 -> tip 2
 *     (hive still standing at the top check -> throw at the top first, like BlueFullStart)
 *  3. Grab pollen from the bottom flower (BlueHiveDown pickup + wiggle), camera check:
 *       hive did NOT tip -> throw again on the bottom side (BlueHiveDown throw spot)
 *       hive tipped      -> carry it back and throw from the start position      -> tip 3
 *  4. Park.
 *  Fallback if the hive still faces top and the robot is empty at the top: top flower
 *  (BlueHiveUp), then throw from the start position.
 *  Time check: at PARK_TIME (26 s) whatever the robot is doing stops and it parks.
 *
 * Hive tip checks:
 *   - The camera is read once per loop (hiveVisible) and the time it last saw the tag is kept.
 *   - While throwing (once feeding) and for TIP_CHECK_TIME after: tag seen, then gone for
 *     HIVE_LOST_TIME = tipped. The throw stops at once and the tip is counted.
 *   - At a throw spot: tag seen in the last APPROACH_SEEN_TIME (also while driving in) -> throw
 *     straight away. Not seen and we threw from here last time -> it tipped, go to the other side.
 *     Not seen and we just came from the other side -> throw anyway (same as BlueFullStart).
 *   - After the bottom flower pickup the sweep-in wait doubles as a camera check.
 *   - A tip is counted only when the side the hive faces changes, never twice.
 *
 * SPEED-UPS compared with the first version (same poses):
 *   - via(...) waypoints: the robot drives THROUGH in-between points without stopping. The next
 *     path starts once it is within PASS_THROUGH_DISTANCE of the point. leg(...) points (throw
 *     spots, flowers, park) still stop exactly.
 *   - Dropped the 0.06 in corner "back off" move (point3 -> point4), up to 1 s saved.
 *   - CORNER_WAIT 1.5 -> 0.75 s: the drive back to the throw spot already gives the hive time
 *     to settle before the camera check.
 *   - Wiggle 5 moves x 0.6 s -> 3 moves x 0.4 s.
 *   - SWEEP_WAIT 1.5 -> 0.5 s.
 *   - No tip-check wait after a bottom throw when the next move is the bottom flower anyway
 *     (the check happens during the pickup). TIP_CHECK_TIME 0.75 -> 0.4 s elsewhere.
 *   - CAMERA_CHECK_TIME 0.5 -> 0.3 s, and the camera already looks while driving in.
 *   - Shooter spins up while driving to every throw spot.
 */
@Autonomous(name = "BlueFullAuto3Tips")
@Disabled
public class BlueFullAuto3Tips extends OpMode {

    private final AutoUtilities utilities = new AutoUtilities();
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ---------- top side (BlueFullStart / BlueHiveUp) ----------
    private final Pose start = poseFactory.of(84.2178, 133.6832, 90);
    private final Pose topBackOff = poseFactory.of(84.2199, 126.5229, 90);          // point1
    private final Pose topCornerLineUp = poseFactory.of(131.8313, 126.4145, 90);    // point2
    private final Pose topCorner = poseFactory.of(132.6, 132.9, 90);                // point3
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

    // Wiggle: one side, other side, back to the middle
    private final Pose[] flowerWiggle = {flowerWiggleA, flowerWiggleB, flower};
    private final Pose[] bottomWiggle = {bottomWiggleA, bottomWiggleB, bottomPollen};

    // ---------- tune values ----------
    private static final int TARGET_TIPS = 3;
    private static final double PARK_TIME = 26.0;          // s, stop everything and park
    private static final int BLUE_PIPELINE = 3;
    private static final double FALLBACK_VELOCITY = 1460;  // shooter speed
    private static final double SPINUP_TIMEOUT = 1.5;      // s to wait for shooter to reach speed
    private static final double FEED_TIME = 2.5;           // s to feed pollen (biggest time left, see notes)
    private static final double CORNER_WAIT = 0.75;        // s in the corner, intake running
    private static final double SWEEP_WAIT = 0.5;          // s to hold while the sweep moves in
    private static final double SWEEP_OUT = 0.92;
    private static final double SWEEP_IN = 0.07;
    private static final double CAMERA_CHECK_TIME = 0.3;   // s to look for the hive at a throw spot
    private static final double APPROACH_SEEN_TIME = 0.25; // s, tag seen this recently = hive faces us
    private static final double HIVE_LOST_TIME = 0.3;      // s the tag must be gone to call it tipped (camera flicker)
    private static final double TIP_CHECK_TIME = 0.4;      // s to watch for a tip after the throw finishes
    private static final double WIGGLE_TIMEOUT = 0.4;      // s max per wiggle move
    private static final double PASS_THROUGH_DISTANCE = 4.0; // in, via() points: start the next path this close
    private static final double PARK_LEG_TIMEOUT = 3.0;
    private static final double FIELD_MID_Y = 70.75;

    private enum Side {
        TOP, BOTTOM;
        Side other() { return this == TOP ? BOTTOM : TOP; }
    }

    private enum State {
        PRELOAD_THROW, TO_CORNER, CORNER_WAIT,
        TRAVEL, HIVE_CHECK, THROW, TIP_CHECK,
        PICKUP_APPROACH, PICKUP_IN, PICKUP_WIGGLE, PICKUP_OUT, PICKUP_SWEEP_IN,
        PARK, DONE
    }

    // One move in a route. timeout <= 0 means work it out from the distance.
    // passThrough = drive through this point without stopping (only if it is not the last leg).
    private static class Leg {
        final Pose to;
        final double timeout;
        final boolean passThrough;
        Leg(Pose to, double timeout, boolean passThrough) {
            this.to = to;
            this.timeout = timeout;
            this.passThrough = passThrough;
        }
    }

    private Follower follower;
    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime shotTimer = new ElapsedTime();
    private final ElapsedTime pathTimer = new ElapsedTime();
    private double pathTimeout = 0;
    private List<LynxModule> allHubs;

    // route runner
    private Leg[] route = new Leg[0];
    private int routeIndex = 0;
    private Leg currentLeg;
    private Pose lastPose;          // planned end of the last leg started

    // camera, read once per loop
    private boolean hiveVisible = false;
    private double lastSeenTime = -100;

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

    // Stop exactly at this point
    private Leg leg(Pose to, double timeout) {
        return new Leg(to, timeout, false);
    }

    private Leg leg(Pose to) {
        return new Leg(to, -1, false);
    }

    // Drive through this point without stopping
    private Leg via(Pose to) {
        return new Leg(to, -1, true);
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
        currentLeg = route[routeIndex++];
        Pose from = lastPose;
        double timeout = currentLeg.timeout > 0 ? currentLeg.timeout : autoTimeout(from, currentLeg.to);
        followPath(Paths.line(from, currentLeg.to).linear(from, currentLeg.to), timeout);
        lastPose = currentLeg.to;
    }

    // Leg finished: path done, or close enough to a via() point that is not the last one
    private boolean legDone() {
        if (currentLeg.passThrough && routeIndex < route.length) {
            Pose here = follower.pose();
            double dist = Math.hypot(here.x() - currentLeg.to.x(), here.y() - currentLeg.to.y());
            if (dist <= PASS_THROUGH_DISTANCE) {
                return true;
            }
        }
        return pathDone();
    }

    // true once every leg of the route is finished
    private boolean routeDone() {
        if (!legDone()) {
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

    private boolean seenWithin(double seconds) {
        return matchTimer.seconds() - lastSeenTime <= seconds;
    }

    // Tag was seen during this throw, then gone for HIVE_LOST_TIME
    private boolean hiveTipped() {
        return sawHive && !seenWithin(HIVE_LOST_TIME);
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
        sawHive = hiveVisible;
        beginShot();
        state = State.THROW;
    }

    // Throw finished (or stopped because the hive tipped)
    private void afterThrow() {
        hasPollen = false;
        stopShooting();
        if (atSide == Side.BOTTOM && !bottomPollenUsed) {
            // The next move is the bottom flower either way, the camera check happens there
            decideNext();
        } else {
            timer.reset();
            state = State.TIP_CHECK;
        }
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
                // BlueFullStart hive-tipped route, driving through the in-between points
                startTravel(Side.BOTTOM, via(topSafe), via(bottomLane), via(bottomApproach), leg(bottomThrow, 1.5));
            } else {
                // same route in reverse, throw from the start position
                startTravel(Side.TOP, via(bottomApproach), via(bottomLane), via(topSafe), leg(start));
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
                startTravel(Side.BOTTOM, via(bottomThrowLane), leg(bottomPollenThrow, 1.5));
            } else {
                // hive tipped: carry it back and throw from the start position
                startTravel(Side.TOP, via(bottomLane), via(topSafe), leg(start));
            }
        } else {
            if (hiveFacing == Side.TOP) {
                startTravel(Side.TOP, leg(start));
            } else {
                startTravel(Side.BOTTOM, via(topSafe), via(bottomLane), via(bottomApproach), leg(bottomThrow, 1.5));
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
            startRoute(via(bottomApproach), via(bottomLane), via(topSafe), leg(flowerLineUp));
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
            startRoute(via(topSafe), via(bottomLane), leg(bottomPollenLineUp));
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
                startRoute(via(topSafe), leg(topPark, PARK_LEG_TIMEOUT));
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
        lastSeenTime = -100;
        lastPose = start;
        atSide = Side.TOP;
        hiveFacing = Side.TOP;
        lastThrowSide = Side.TOP;
        hasPollen = true;
        sawHive = false;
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

        // Camera: read once per loop, remember when the tag was last seen
        hiveVisible = utilities.HiveUp();
        if (hiveVisible) {
            lastSeenTime = matchTimer.seconds();
        }

        // Time check: at 26 s stop whatever is going on and park
        if (state != State.PARK && state != State.DONE && matchTimer.seconds() >= PARK_TIME) {
            startPark(PARK_TIME + " s reached");
        }

        switch (state) {
            case PRELOAD_THROW: { // throw preloaded pollen from the start pose, watch for a tip
                if (hiveVisible) {
                    sawHive = true;
                }
                boolean tippedNow = feeding && hiveTipped();
                if (tippedNow) {
                    stopShooting();
                    markFacing(Side.BOTTOM);
                }
                if (tippedNow || updateShot()) {
                    hasPollen = false;
                    startRoute(via(topBackOff), leg(topCornerLineUp, 3.0));
                    state = State.TO_CORNER;
                }
                break;
            }

            case TO_CORNER: // strafed to the corner, drive in with intake on
                if (routeDone()) {
                    if (currentLeg.to == topCornerLineUp) {
                        utilities.Setintake(0.7, 0.4);
                        startRoute(leg(topCorner, 1.5));
                    } else {
                        timer.reset();
                        state = State.CORNER_WAIT;
                    }
                }
                break;

            case CORNER_WAIT: // intake keeps grabbing
                if (timer.seconds() >= CORNER_WAIT) {
                    utilities.Setintake(0.0, 0.0);
                    hasPollen = true;
                    startTravel(Side.TOP, leg(topThrow, 3.0));
                }
                break;

            case TRAVEL: // drive to a throw spot, shooter spins up and camera looks on the way
                if (routeDone()) {
                    beginHiveCheck(travelSide);
                }
                break;

            case HIVE_CHECK: // camera check at the throw spot (a sighting while driving in counts)
                if (seenWithin(APPROACH_SEEN_TIME)) {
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
                if (hiveVisible) {
                    sawHive = true;
                }
                if (feeding && hiveTipped()) {
                    markFacing(atSide.other());
                    afterThrow();
                } else if (updateShot()) {
                    afterThrow();
                }
                break;

            case TIP_CHECK: // watch a little longer for the hive to tip
                if (hiveVisible) {
                    sawHive = true;
                }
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

            case PICKUP_SWEEP_IN: // sweep moving in; at the bottom this is also the camera check
                if (timer.seconds() >= SWEEP_WAIT) {
                    if (pickupAtBottom) {
                        if (seenWithin(APPROACH_SEEN_TIME)) {
                            markFacing(Side.BOTTOM); // tag seen from the bottom: hive faces bottom
                        } else if (lastThrowSide == Side.BOTTOM && !seenWithin(SWEEP_WAIT)) {
                            markFacing(Side.TOP);    // we threw from the bottom and the tag is gone: tipped
                        }
                    }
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
        telemetry.addData("Hive seen now", hiveVisible);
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
