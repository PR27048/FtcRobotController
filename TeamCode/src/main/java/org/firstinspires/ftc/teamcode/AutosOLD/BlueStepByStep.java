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
 * BLUE - step by step auto. Start position at the top wall.
 * All positions are copied from BlueFullStart, BlueHiveUp and BlueHiveDown.
 *
 * HOW TO READ THIS FILE
 *   The robot runs one "case" at a time (pathState). Each case waits for something
 *   (a path to finish, a timer, the throw to finish), then starts the next thing and
 *   changes pathState. The case numbers match the steps below:
 *     10s = step 1, 20s = step 2, 30s = step 3 ... 80s = step 8, 100s = 26 s park.
 *   The driver station shows pathState and stepName, so you can see where it is.
 *
 * STEPS
 *   1. Throw the preloaded pollen from the start position
 *   2. Go to the flower bed in the corner and collect pollen
 *   3. Drive back towards the start position, camera watches the hive on the way
 *   4. Hive tipped   -> go to the other side and throw the pollen
 *      Hive standing -> throw here first, then go to the other side
 *   5. Collect pollen from the flower on the other side, check the hive:
 *      not tipped -> throw again on the other side
 *      tipped     -> keep the pollen
 *   6. On the way back to the start side, collect pollen from the side flower
 *   7. Throw the pollen from the start position
 *   8. Park
 *   9. At 26 seconds, whatever it is doing, stop and go park
 *
 * HOW TO KNOW IF THE HIVE TIPPED
 *   utilities.HiveUp() is true when the camera sees the hive tag.
 *   Tag seen = hive is standing on our side, we can throw.
 *   Tag not seen = hive tipped, the tag is on the other side now.
 */
@Disabled
@Autonomous(name = "BlueStepByStep")
public class BlueStepByStep extends OpMode {

    private final AutoUtilities utilities = new AutoUtilities();
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ===================== POSITIONS (x, y, heading) =====================
    // Heading is where the intake (front) points. The shooter is on the back.

    // Start side (top) - from BlueFullStart
    private final Pose start = poseFactory.of(84.2178, 133.6832, 90);
    private final Pose point1 = poseFactory.of(84.2199, 126.5229, 90);     // back off the wall
    private final Pose point2 = poseFactory.of(131.8313, 126.4145, 90);    // line up with corner flower bed
    private final Pose point3 = poseFactory.of(132.6, 132.9, 90);          // in the corner flower bed
    private final Pose point4 = poseFactory.of(132.6561, 132.9, 90);       // back off a little
    private final Pose point5 = poseFactory.of(84.1008, 132.9, 90);        // throw spot near start

    // Side flower (on the way back to the start side) - from BlueFullStart
    private final Pose point6 = poseFactory.of(120.6741, 96.8176, 0);      // line up with side flower
    private final Pose point7 = poseFactory.of(125.65, 96.879, 2);         // in the side flower
    private final Pose point8 = poseFactory.of(119.8477, 96.8859, 0);      // back out of side flower
    private final Pose point9 = poseFactory.of(119.818, 93.3512, 0);       // go round the hive here
    private final Pose sideWiggleA = poseFactory.of(125.65, 98.379, 2);
    private final Pose sideWiggleB = poseFactory.of(125.65, 95.379, 2);

    // Other side (bottom) - from BlueFullStart
    private final Pose point10 = poseFactory.of(104.0347, 31.5781, 270);   // bottom lane
    private final Pose point11 = poseFactory.of(83.5858, 19.6, 270);       // near other side throw spot
    private final Pose point12 = poseFactory.of(83.5759, 15.9, 270);       // other side throw spot

    // Other side flower - from BlueHiveDown
    private final Pose otherFlowerLineUp = poseFactory.of(93.5688, 27.4451, 270);
    private final Pose otherFlower = poseFactory.of(94.3079, 13.171, 270);
    private final Pose otherFlowerOut = poseFactory.of(94.0347, 21.5781, 270);
    private final Pose otherThrowLane = poseFactory.of(82.0858, 15.7838, 270);
    private final Pose otherThrowSpot = poseFactory.of(82.0759, 9.532, 270);
    private final Pose otherWiggleA = poseFactory.of(95.8079, 13.171, 270);
    private final Pose otherWiggleB = poseFactory.of(92.8079, 13.171, 270);

    // Park - parkTop from BlueHiveUp, parkBottom from BlueFullStart
    private final Pose parkTop = poseFactory.of(128.225, 52.6631, 0);
    private final Pose parkBottom = poseFactory.of(128.9538, 30.1118, 270);

    // Wiggle moves under a flower: side to side, then back to the middle
    private final Pose[] sideFlowerWiggle = {sideWiggleA, sideWiggleB, sideWiggleA, sideWiggleB, point7};
    private final Pose[] otherFlowerWiggle = {otherWiggleA, otherWiggleB, otherWiggleA, otherWiggleB, otherFlower};

    // ===================== TUNE VALUES =====================
    private static final double PARK_TIME = 26.0;          // seconds - go park at this time no matter what
    private static final int BLUE_PIPELINE = 3;
    private static final double SHOOTER_VELOCITY = 1460;   // shooter speed
    private static final double SPINUP_TIMEOUT = 1.5;      // seconds to wait for shooter to reach speed
    private static final double FEED_TIME = 3.0;           // seconds to feed pollen into the shooter
    private static final double CORNER_WAIT = 1.5;         // seconds in the corner with intake running
    private static final double SWEEP_WAIT = 1.5;          // seconds to wait while the sweep comes in
    private static final double CAMERA_CHECK_TIME = 0.5;   // seconds to look for the hive tag
    private static final double WIGGLE_TIMEOUT = 0.6;      // seconds max per wiggle move
    private static final double SWEEP_OUT = 0.92;
    private static final double SWEEP_IN = 0.07;
    private static final double GATE_OPEN = 0.8;
    private static final double GATE_CLOSED = 0.08;

    // ===================== PATHS (made in init) =====================
    private Path startToPoint1, point1ToPoint2, point2ToPoint3, point3ToPoint4, point4ToPoint5;
    private Path point5ToPoint9, point9ToPoint10, point10ToPoint11, point11ToPoint12;
    private Path point12ToOtherFlowerLineUp, lineUpToOtherFlower, otherFlowerToOut;
    private Path outToOtherThrowLane, laneToOtherThrowSpot;
    private Path otherThrowSpotToPoint11, point11ToPoint10, otherFlowerOutToPoint10, point10ToPoint9;
    private Path point9ToPoint6, point6ToPoint7, point7ToPoint8, point8ToStart;
    private Path startToPoint9, point9ToParkTop;

    // ===================== ROBOT STATE =====================
    private Follower follower;
    private final ElapsedTime autoTimer = new ElapsedTime();   // time since start was pressed
    private final ElapsedTime timer = new ElapsedTime();       // for waits and camera checks
    private final ElapsedTime shotTimer = new ElapsedTime();
    private final ElapsedTime pathTimer = new ElapsedTime();
    private double pathTimeout = 0;
    private List<LynxModule> allHubs;

    private int pathState = 0;
    private String stepName = "";
    private boolean feeding = false;
    private boolean hasPollen = true;       // true when the robot is carrying pollen
    private boolean hiveSeen = false;       // camera saw the hive tag on the way back (step 3)
    private boolean hiveTipped = false;
    private boolean threwOnOtherSideAgain = false;
    private int wiggleStep = 0;
    private Pose[] wigglePoints;
    private Pose wiggleFrom;

    // ===================== PATH HELPERS =====================

    // Straight line from a to b, heading turns smoothly from a's heading to b's heading
    private Path line(Pose a, Pose b) {
        return Paths.line(a, b).linear(a, b);
    }

    // Start a path. timeout = max seconds, so the robot never gets stuck on a wall
    private void followPath(Path path, double timeout) {
        follower.follow(path);
        pathTimeout = timeout;
        pathTimer.reset();
    }

    // True when the path is finished (or its time ran out)
    private boolean pathDone() {
        return !follower.isBusy() || pathTimer.seconds() >= pathTimeout;
    }

    // Start wiggling side to side under a flower
    private void startWiggle(Pose from, Pose[] points) {
        wiggleFrom = from;
        wigglePoints = points;
        wiggleStep = 0;
    }

    // Call every loop, returns true when all wiggle moves are done
    private boolean updateWiggle() {
        if (!pathDone()) {
            return false;
        }
        if (wiggleStep < wigglePoints.length) {
            Pose from = (wiggleStep == 0) ? wiggleFrom : wigglePoints[wiggleStep - 1];
            followPath(line(from, wigglePoints[wiggleStep]), WIGGLE_TIMEOUT);
            wiggleStep++;
            return false;
        }
        return true;
    }

    // ===================== THROW (same as BlueFullStart) =====================

    private void beginShot() {
        feeding = false;
        shotTimer.reset();
    }

    // Call every loop while throwing, returns true when the throw is finished
    private boolean updateShot() {
        utilities.SetShooterVelocity(SHOOTER_VELOCITY);
        utilities.SetGate(GATE_OPEN);

        if (!feeding) {
            if (utilities.isTurretAtSpeed(SHOOTER_VELOCITY) || shotTimer.seconds() >= SPINUP_TIMEOUT) {
                feeding = true;
                shotTimer.reset();
            }
            return false;
        }

        // Only feed when the slinger is up and the shooter is at speed
        if (utilities.SlingerUp() && utilities.isTurretAtSpeed(SHOOTER_VELOCITY)) {
            utilities.Setintake(0.7, 0.4);
            utilities.SetFeeder(1.0);
        } else {
            utilities.Setintake(0.0, 0.0);
            utilities.SetFeeder(0.0);
        }

        if (shotTimer.seconds() >= FEED_TIME) {
            stopShooting();
            hasPollen = false;
            return true;
        }
        return false;
    }

    private void stopShooting() {
        utilities.Setintake(0.0, 0.0);
        utilities.SetFeeder(0.0);
        utilities.SetGate(GATE_CLOSED);
        utilities.SetShooterVelocity(0);
    }

    private void intakeOn() {
        utilities.Setintake(0.7, 0.4);
    }

    private void intakeOff() {
        utilities.Setintake(0.0, 0.0);
    }

    // ===================== STEP 9: PARK AT 26 SECONDS =====================

    private void goParkNow() {
        stopShooting();
        utilities.SetSweep(SWEEP_IN);
        Pose here = follower.pose();

        if (here.y() > 70) {
            // Top half. If we are above point9, go round the hive through point9 first.
            if (here.y() > point9.y() + 5) {
                followPath(line(here, point9), 3.0);
                pathState = 100;
            } else {
                followPath(line(here, parkTop), 3.0);
                pathState = 101;
            }
        } else {
            // Bottom half, the park spot is straight across
            followPath(line(here, parkBottom), 3.0);
            pathState = 101;
        }
        stepName = "9. 26 s - going to park";
    }

    // ===================== INIT =====================

    @Override
    public void init() {
        // Utilities must init before the follower so Pedro's motor directions win
        utilities.init(hardwareMap, "auto");
        utilities.SetPipeline(BLUE_PIPELINE);
        utilities.SetGate(GATE_CLOSED);

        follower = Constants.create(hardwareMap);
        follower.setPose(start);

        // Same as the other autos: drive motors the way they were during Pedro tuning
        for (String name : new String[]{"front_left", "front_right", "back_left", "back_right"}) {
            DcMotor motor = hardwareMap.get(DcMotor.class, name);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Step 2 and 3 - corner flower bed and back
        startToPoint1 = line(start, point1);
        point1ToPoint2 = line(point1, point2);
        point2ToPoint3 = line(point2, point3);
        point3ToPoint4 = line(point3, point4);
        point4ToPoint5 = line(point4, point5);

        // Step 4 - to the other side (BlueFullStart "hive tipped" route)
        point5ToPoint9 = line(point5, point9);
        point9ToPoint10 = line(point9, point10);
        point10ToPoint11 = line(point10, point11);
        point11ToPoint12 = line(point11, point12);

        // Step 5 - other side flower (BlueHiveDown)
        point12ToOtherFlowerLineUp = line(point12, otherFlowerLineUp);
        lineUpToOtherFlower = line(otherFlowerLineUp, otherFlower);
        otherFlowerToOut = line(otherFlower, otherFlowerOut);
        outToOtherThrowLane = line(otherFlowerOut, otherThrowLane);
        laneToOtherThrowSpot = line(otherThrowLane, otherThrowSpot);

        // Step 6 - back towards the start side, side flower on the way
        otherThrowSpotToPoint11 = line(otherThrowSpot, point11);
        point11ToPoint10 = line(point11, point10);
        otherFlowerOutToPoint10 = line(otherFlowerOut, point10);
        point10ToPoint9 = line(point10, point9);
        point9ToPoint6 = line(point9, point6);
        point6ToPoint7 = line(point6, point7);
        point7ToPoint8 = line(point7, point8);

        // Step 7 and 8 - throw at start, park
        point8ToStart = line(point8, start);
        startToPoint9 = line(start, point9);
        point9ToParkTop = line(point9, parkTop);
    }

    @Override
    public void start() {
        autoTimer.reset();
        utilities.SetShooterVelocity(SHOOTER_VELOCITY);
        beginShot();
        pathState = 10;
    }

    // ===================== LOOP =====================

    @Override
    public void loop() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
        utilities.setBlinkinPattern(RevBlinkinLedDriver.BlinkinPattern.BLUE);
        follower.update();

        // STEP 9: at 26 seconds go park, whatever we are doing (100s are the park cases)
        if (autoTimer.seconds() >= PARK_TIME && pathState < 80) {
            goParkNow();
        }

        switch (pathState) {

            // ---------- STEP 1: throw the preload from the start position ----------
            case 10:
                stepName = "1. Throw preload";
                if (updateShot()) {
                    followPath(startToPoint1, 1.5);
                    pathState = 20;
                }
                break;

            // ---------- STEP 2: corner flower bed ----------
            case 20: // backing off the wall
                stepName = "2. To corner flower bed";
                if (pathDone()) {
                    followPath(point1ToPoint2, 3.0);
                    pathState = 21;
                }
                break;

            case 21: // strafing to the corner, then drive in with intake on
                if (pathDone()) {
                    intakeOn();
                    followPath(point2ToPoint3, 1.5);
                    pathState = 22;
                }
                break;

            case 22: // driving into the flower bed
                if (pathDone()) {
                    timer.reset();
                    pathState = 23;
                }
                break;

            case 23: // wait in the corner, intake grabbing pollen
                stepName = "2. Collecting pollen in corner";
                if (timer.seconds() >= CORNER_WAIT) {
                    hasPollen = true;
                    followPath(point3ToPoint4, 1.0);
                    pathState = 30;
                }
                break;

            // ---------- STEP 3: drive back, camera watches the hive ----------
            case 30: // backing off a little
                stepName = "3. Back towards start";
                if (pathDone()) {
                    intakeOff();
                    utilities.SetShooterVelocity(SHOOTER_VELOCITY); // spin up on the way
                    hiveSeen = false;
                    followPath(point4ToPoint5, 3.0);
                    pathState = 31;
                }
                break;

            case 31: // driving back, look for the hive tag the whole way
                stepName = "3. Back towards start, camera on";
                if (utilities.HiveUp()) {
                    hiveSeen = true;
                }
                if (pathDone()) {
                    timer.reset();
                    pathState = 32;
                }
                break;

            case 32: // at the throw spot, one more short look
                stepName = "3. Camera check";
                if (utilities.HiveUp()) {
                    hiveSeen = true;
                }
                if (timer.seconds() >= CAMERA_CHECK_TIME) {
                    if (hiveSeen) {
                        hiveTipped = false;
                        beginShot();
                        pathState = 40;         // hive standing: throw here first
                    } else {
                        hiveTipped = true;
                        stopShooting();
                        followPath(point5ToPoint9, 3.0);
                        pathState = 41;         // hive tipped: go to the other side
                    }
                }
                break;

            // ---------- STEP 4: other side, throw ----------
            case 40: // hive was standing: throw here, then go to the other side
                stepName = "4. Hive standing - throw at start side";
                if (updateShot()) {
                    followPath(point5ToPoint9, 3.0);
                    pathState = 41;
                }
                break;

            case 41: // going round the hive (point9)
                stepName = "4. Going to the other side";
                if (pathDone()) {
                    followPath(point9ToPoint10, 1.0);
                    pathState = 42;
                }
                break;

            case 42: // down the bottom lane
                if (pathDone()) {
                    followPath(point10ToPoint11, 1.0);
                    pathState = 43;
                }
                break;

            case 43:
                if (pathDone()) {
                    if (hasPollen) {
                        utilities.SetShooterVelocity(SHOOTER_VELOCITY); // spin up
                    }
                    followPath(point11ToPoint12, 1.5);
                    pathState = 44;
                }
                break;

            case 44: // at the other side throw spot
                if (pathDone()) {
                    if (hasPollen) {
                        beginShot();
                        pathState = 45;
                    } else {
                        // already threw at the start side, nothing to throw: go to the flower
                        utilities.SetSweep(SWEEP_OUT);
                        followPath(point12ToOtherFlowerLineUp, 2.0);
                        pathState = 50;
                    }
                }
                break;

            case 45: // throw the corner pollen on the other side
                stepName = "4. Throw on other side";
                if (updateShot()) {
                    utilities.SetSweep(SWEEP_OUT);
                    followPath(point12ToOtherFlowerLineUp, 2.0);
                    pathState = 50;
                }
                break;

            // ---------- STEP 5: other side flower, check hive, throw again if not tipped ----------
            case 50: // lining up with the flower, sweep out
                stepName = "5. To other side flower";
                if (pathDone()) {
                    intakeOn();
                    followPath(lineUpToOtherFlower, 2.0);
                    pathState = 51;
                }
                break;

            case 51: // driving into the flower
                if (pathDone()) {
                    startWiggle(otherFlower, otherFlowerWiggle);
                    pathState = 52;
                }
                break;

            case 52: // wiggle side to side to knock the pollen out
                stepName = "5. Collecting pollen (wiggle)";
                if (updateWiggle()) {
                    followPath(otherFlowerToOut, 1.5);
                    pathState = 53;
                }
                break;

            case 53: // backing out, bring the sweep in
                if (pathDone()) {
                    utilities.SetSweep(SWEEP_IN);
                    timer.reset();
                    pathState = 54;
                }
                break;

            case 54: // wait for the sweep
                if (timer.seconds() >= SWEEP_WAIT) {
                    intakeOff();
                    hasPollen = true;
                    timer.reset();
                    pathState = 55;
                }
                break;

            case 55: // camera check: tag seen = hive NOT tipped -> throw again here
                stepName = "5. Camera check on other side";
                if (utilities.HiveUp()) {
                    hiveTipped = false;
                    threwOnOtherSideAgain = true;
                    utilities.SetShooterVelocity(SHOOTER_VELOCITY);
                    followPath(outToOtherThrowLane, 1.5);
                    pathState = 56;
                } else if (timer.seconds() >= CAMERA_CHECK_TIME) {
                    hiveTipped = true;          // tipped: keep the pollen for the start side
                    threwOnOtherSideAgain = false;
                    followPath(otherFlowerOutToPoint10, 2.0);
                    pathState = 61;
                }
                break;

            case 56: // to the throw lane
                if (pathDone()) {
                    followPath(laneToOtherThrowSpot, 1.5);
                    pathState = 57;
                }
                break;

            case 57: // at the throw spot
                if (pathDone()) {
                    beginShot();
                    pathState = 58;
                }
                break;

            case 58: // throw again on the other side
                stepName = "5. Hive not tipped - throw again";
                if (updateShot()) {
                    followPath(otherThrowSpotToPoint11, 1.5);
                    pathState = 60;
                }
                break;

            // ---------- STEP 6: back towards start side, side flower on the way ----------
            case 60: // from the throw spot to the bottom lane
                stepName = "6. Back towards start side";
                if (pathDone()) {
                    followPath(point11ToPoint10, 2.0);
                    pathState = 61;
                }
                break;

            case 61: // bottom lane -> go round the hive at point9
                stepName = "6. Back towards start side";
                if (pathDone()) {
                    followPath(point10ToPoint9, 3.0);
                    pathState = 62;
                }
                break;

            case 62: // line up with the side flower, sweep out
                if (pathDone()) {
                    utilities.SetSweep(SWEEP_OUT);
                    followPath(point9ToPoint6, 1.0);
                    pathState = 63;
                }
                break;

            case 63: // drive into the side flower with intake on
                stepName = "6. To side flower";
                if (pathDone()) {
                    intakeOn();
                    followPath(point6ToPoint7, 1.5);
                    pathState = 64;
                }
                break;

            case 64:
                if (pathDone()) {
                    startWiggle(point7, sideFlowerWiggle);
                    pathState = 65;
                }
                break;

            case 65: // wiggle to knock the pollen out
                stepName = "6. Collecting pollen (wiggle)";
                if (updateWiggle()) {
                    followPath(point7ToPoint8, 1.5);
                    pathState = 66;
                }
                break;

            case 66: // backed out, bring the sweep in
                if (pathDone()) {
                    utilities.SetSweep(SWEEP_IN);
                    timer.reset();
                    pathState = 67;
                }
                break;

            case 67: // wait for the sweep, then go to the start position
                if (timer.seconds() >= SWEEP_WAIT) {
                    intakeOff();
                    hasPollen = true;
                    utilities.SetShooterVelocity(SHOOTER_VELOCITY); // spin up on the way
                    followPath(point8ToStart, 3.0);
                    pathState = 70;
                }
                break;

            // ---------- STEP 7: throw from the start position ----------
            case 70: // driving to the start position
                stepName = "7. To start position";
                if (pathDone()) {
                    beginShot();
                    pathState = 71;
                }
                break;

            case 71:
                stepName = "7. Throw at start position";
                if (updateShot()) {
                    followPath(startToPoint9, 3.0);
                    pathState = 80;
                }
                break;

            // ---------- STEP 8: park ----------
            case 80: // go round the hive at point9
                stepName = "8. Going to park";
                if (pathDone()) {
                    followPath(point9ToParkTop, 3.0);
                    pathState = 81;
                }
                break;

            case 81:
                if (pathDone()) {
                    stopShooting();
                    stepName = "8. Parked";
                    pathState = 82;
                }
                break;

            case 82: // done
                break;

            // ---------- STEP 9: 26 s park (started by goParkNow) ----------
            case 100: // went round the hive at point9 first
                if (pathDone()) {
                    followPath(point9ToParkTop, 3.0);
                    pathState = 101;
                }
                break;

            case 101:
                if (pathDone()) {
                    stopShooting();
                    stepName = "9. Parked at 26 s";
                    pathState = 102;
                }
                break;

            case 102: // done
                break;
        }

        // ===================== DEBUG ON DRIVER STATION =====================
        telemetry.addData("Time", "%.1f s", autoTimer.seconds());
        telemetry.addData("Path State", pathState);
        telemetry.addData("Step", stepName);
        telemetry.addData("Has pollen", hasPollen);
        telemetry.addData("Hive seen now", utilities.HiveUp());
        telemetry.addData("Hive tipped", hiveTipped);
        telemetry.addData("Threw again on other side", threwOnOtherSideAgain);
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Shooter velocity", utilities.getTurretVelocity());
        telemetry.update();
    }

    @Override
    public void stop() {
        stopShooting();
    }
}
