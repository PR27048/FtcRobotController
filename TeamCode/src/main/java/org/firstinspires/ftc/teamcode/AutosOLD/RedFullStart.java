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
 * Red alliance, start position at the bottom wall. Coordinates are exactly as in red-PartialStartPos.pp.
 * Heading is the intake (front) direction. At 270 the intake faces the bottom wall and the
 * shooter (back) faces the hive. The start heading is 270 to match path1 (the file's start says 90,
 * which makes Pedro drive the whole field mirrored). Throw code is the same as RedPartialTest.
 *
 *  1. Throw preloaded pollen from the start pose
 *  2. path1 - back off the wall
 *  3. path2 - strafe to the bottom-left corner
 *  4. path3 - drive into the pollen with intake running, grab pollen
 *  5. Wait 1.5 s so a hive that is tipping has time to finish
 *  6. path4 - back off the wall a little
 *  7. path5 - drive to the throw spot (shooter spins up)
 *  8. Camera check:
 *       hive standing:
 *         throw
 *         path6 - turn to 180 and line up with the Red Alliance flower (sweep out)
 *         path7 - drive into the flower with intake running, grab pollen
 *         path8 - back out of the flower, sweep in
 *         path9 - turn to 90
 *         path10 - park
 *       hive tipped (keep the pollen):
 *         path5 -> path9 point - turn to 90 on the way left of the hive
 *         path10 - park
 *         (straight from path5 to park would hit the bottom corner of the hive)
 */

@Autonomous(name = "RedFullStart")
@Disabled
public class RedFullStart extends OpMode {

    private final AutoUtilities utilities = new AutoUtilities();
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(57.2822, 7.8168, 270);
    private final Pose point1 = poseFactory.of(57.2801, 14.9771, 270);
    private final Pose point2Start = poseFactory.of(57.2801, 14.9771, 270);
    private final Pose point2 = poseFactory.of(9.6687, 15.0855, 270);
    private final Pose point3Start = poseFactory.of(9.6687, 15.0855, 270);
    private final Pose point3 = poseFactory.of(8.9, 8.5, 270); //x=9.4 y=8.9
    private final Pose point4Start = poseFactory.of(8.9, 8.5, 270); //y=9.7650
    private final Pose point4 = poseFactory.of(9.0, 8.85, 270); //x=9.8 y=9.9
    private final Pose point5Start = poseFactory.of(9.0, 8.85, 270);//y=9.8
    //case 9
    private final Pose point5 = poseFactory.of(57.3992, 8.85, 270); //y=9.8
    private final Pose point6Start = poseFactory.of(57.3992, 8.85, 270);
    private final Pose point6 = poseFactory.of(20.8259, 42.6824, 180); //46.6824
    //moving towards flower
    private final Pose point7Start = poseFactory.of(20.8259, 42.6824, 180);
    private final Pose point7 = poseFactory.of(14.85, 42.6210, 182); //x = 13.8742 to see if it stops ramming to flower
    // Wiggle under the flower: slide 1.5 in each way along the flower and back to point7
    private final Pose wiggleA = poseFactory.of(14.85, 44.121, 182);
    private final Pose wiggleB = poseFactory.of(14.85, 41.121, 182);
    private final Pose[] wigglePoints = {wiggleA, wiggleB, wiggleA, wiggleB, point7};
    private final Pose point8Start = poseFactory.of(14.85, 42.6210, 182); //x= 13.8742
    private final Pose point8 = poseFactory.of(22.6523  , 44.6141, 180);
    //case 14 - moving away from flower
    private final Pose point9Start = poseFactory.of(22.6523, 46.6141, 180);
    private final Pose point9 = poseFactory.of(22.6820, 48.1488, 180); //changed angle from 180 to 90 for all below
    //case 15 - park
    private final Pose point10Start = poseFactory.of(22.6820, 48.1488, 180);
    private final Pose point10 = poseFactory.of(37.4653, 109.9219, 90); //47.4653, 119.9219
    private final Pose point11Start = poseFactory.of(37.4653, 109.9219, 90); //47.4653, 119.9219
    private final Pose point11 = poseFactory.of(58.4142, 125.9, 90);
    private final Pose point12Start = poseFactory.of(58.4142, 125.9, 90);
    private final Pose point12 = poseFactory.of(58.4241, 126, 90); //throw spot y=133
    private final Pose point13Start = poseFactory.of(58.4241, 126, 90); //y=133 x=59
    private final Pose point13 = poseFactory.of(60.0436, 113.6053, 90);//x=59
    private final Pose point14Start = poseFactory.of(60.0436, 113.6053, 90);
    private final Pose point14 = poseFactory.of(12.5462, 113.3882, 90);
//go park after flower
    private final Pose point30Start = poseFactory.of(21.6523, 46.6141, 180);
    private final Pose point30 = poseFactory.of(21.6820, 48.1488, 180); //changed angle from 180 to 90 for all below
    //case 15 - park
    private final Pose point31Start = poseFactory.of(21.6820, 48.1488, 180);
    private final Pose point31 = poseFactory.of(13.2750, 88.8369, 180); //y=93.8369

    // Tune values
    private static final int RED_PIPELINE = 2;
    private static final double FALLBACK_VELOCITY = 1460;  // shooter speed
    private static final double SPINUP_TIMEOUT = 1.5;      // seconds to wait for shooter to reach speed
    private static final double FEED_TIME = 3.0;           // seconds to feed pollen into the shooter
    private static final double CORNER_WAIT = 1.5;         // 1.5 seconds in the corner, intake running, hive settles
    private static final double INTAKE_DWELL = 2.0;        // seconds at the flower with intake running
    private static final double SWEEP_WAIT = 1.5;          // seconds to hold while the sweep moves in
    private static final double CAMERA_CHECK_TIME = 0.4;   // 0.5 seconds to look for the hive before calling it tipped
    private static final double WIGGLE_TIMEOUT = 0.6;      // seconds max per wiggle move

    // Max seconds per path. If the robot can't reach the end (wall, pollen in the way)
    // isBusy() never goes false, so move on after this instead of getting stuck.
    private static final double PATH1_TIMEOUT = 1.5;
    private static final double PATH2_TIMEOUT = 3.0;
    private static final double PATH3_TIMEOUT = 1.5;
    private static final double PATH4_TIMEOUT = 1.0;
    private static final double PATH5_TIMEOUT = 3.0;
    private static final double PATH6_TIMEOUT = 3.0;
    private static final double PATH7_TIMEOUT = 1.5;
    private static final double PATH8_TIMEOUT = 1.5;
    private static final double PATH9_TIMEOUT = 1.5;
    private static final double PATH10_TIMEOUT = 1.0;
    private static final double PATH16_TIMEOUT = 1.0;

    private Follower follower;
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime shotTimer = new ElapsedTime();
    private final ElapsedTime pathTimer = new ElapsedTime();
    private double pathTimeout = 0;

    private Path firstPath;
    private Path secondPath;
    private Path thirdPath;
    private Path fourthPath;
    private Path fifthPath;
    private Path sixthPath;
    private Path seventhPath;
    private Path eighthPath;
    private Path ninthPath;
    private Path tenthPath, elevenPath,twelvePath,thirteenPath,forteenPath,thirtyPath,thirtyonePath;
    private Path tippedToPoint9Path;

    private int pathState = 0;
    private boolean feeding = false;
    private boolean hiveTipped = false;
    private int wiggleStep = 0;
    private List<LynxModule> allHubs;
    double gateOpenPos = 0.8;
    double gateClosePos = 0.08;
    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }
// case 13 - moving to flower
    public Path path7() {
        return Paths.line(point7Start, point7).linear(point7Start, point7);
    }

    public Path path8() {
        return Paths.line(point8Start, point8).linear(point8Start, point8);
    }
//case 14
    public Path path9() {
        return Paths.line(point9Start, point9).linear(point9Start, point9);
    }
//case 15
    public Path path10() {return Paths.line(point10Start, point10).linear(point10Start, point10); }
    public Path path11() {return Paths.line(point11Start, point11).linear(point11Start, point11); }
    public Path path12() {return Paths.line(point12Start, point12).linear(point12Start, point12); }
    public Path path13() {return Paths.line(point13Start, point13).linear(point13Start, point13); }
    public Path path14() { return Paths.line(point14Start, point14).linear(point14Start, point14);}
    // Hive tipped: from the throw spot to the path9 point, then path10 to park
    public Path tippedToPoint9() {
        return Paths.line(point5, point9).linear(point5, point9);
    }
    public Path path30() {return Paths.line(point30Start, point30).linear(point30Start, point30); }
    public Path path31() {return Paths.line(point31Start, point31).linear(point31Start, point31); }
    private void followPath(Path path, double timeout) {
        follower.follow(path);
        pathTimeout = timeout;
        pathTimer.reset();
    }

    private boolean pathDone() {
        return !follower.isBusy() || pathTimer.seconds() >= pathTimeout;
    }

    // ---------- throw, same as RedPartialTest ----------

    private void beginShot() {
        feeding = false;
        shotTimer.reset();
    }
    private void updateShooterVelocity() {
        // HiveUp() null-checks the Limelight result, GetDistance() does not
        if (utilities.HiveUp()) {
            double x = utilities.GetDistance();

            if (!Double.isNaN(x) && x > 0) {
                // velocity = 1450; //velocityFromDistance(x);
            }
        }
        //velocity = FALLBACK_VELOCITY;
        utilities.SetShooterVelocity(FALLBACK_VELOCITY);
    }
    // Call every loop while shooting, returns true once all pollen has been thrown
    private boolean updateShot() {
        updateShooterVelocity();
        //utilities.SetShooterVelocity(FALLBACK_VELOCITY);
        //utilities.SetGate(0.79);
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
    }

    @Override
    public void init() {

        // Utilities must init before the follower so Pedro's motor directions win
        utilities.init(hardwareMap, "auto");
        utilities.SetPipeline(RED_PIPELINE);
        utilities.SetGate(gateClosePos);

        follower = Constants.create(hardwareMap);
        follower.setPose(start);

        // Utilities puts the drive motors in RUN_USING_ENCODER and BRAKE. Put them back the way they
        // were during Pedro tuning: velocity PID fights Pedro (shaking), and BRAKE stops much harder
        // than the coasting deceleration Pedro was tuned with (sudden stops).
        for (String name : new String[]{"front_left", "front_right", "back_left", "back_right"}) {
            DcMotor motor = hardwareMap.get(DcMotor.class, name);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        // Faster loop for the follower, cache is cleared once at the start of every loop()
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        firstPath = path1();
        secondPath = path2();
        thirdPath = path3();
        fourthPath = path4();
        fifthPath = path5();
        sixthPath = path6();
        seventhPath = path7();
        eighthPath = path8();
        ninthPath = path9();
        tenthPath = path10();
        elevenPath = path11();
        twelvePath = path12();
        thirteenPath = path13();
        forteenPath = path14();
        tippedToPoint9Path = tippedToPoint9();
        thirtyPath = path30();
        thirtyonePath = path31();
    }

    @Override
    public void start() {
        utilities.SetShooterVelocity(FALLBACK_VELOCITY);
        beginShot();
        pathState = 1;
    }

    @Override
    public void loop() {
        // Refresh all hub sensor/encoder data once at the start of the loop
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
        utilities.setBlinkinPattern(RevBlinkinLedDriver.BlinkinPattern.RED);

        follower.update();

        switch (pathState) {
            case 1: // throw preloaded pollen from the start pose
                if (updateShot()) {
                    followPath(firstPath, PATH1_TIMEOUT);
                    pathState = 2;
                }
                break;

            case 2: // backed off the wall, strafe to the corner
                if (pathDone()) {
                    followPath(secondPath, PATH2_TIMEOUT);
                    pathState = 3;
                }
                break;

            case 3: // drive into the corner pollen with intake on
                if (pathDone()) {
                    utilities.Setintake(0.7, 0.4);
                    followPath(thirdPath, PATH3_TIMEOUT);
                    pathState = 4;
                }
                break;

            case 4:
                if (pathDone()) {
                    timer.reset();
                    pathState = 5;
                }
                break;

            case 5: // wait so a tipping hive has settled, intake keeps grabbing
                if (timer.seconds() >= CORNER_WAIT) {
                    followPath(fourthPath, PATH4_TIMEOUT);
                    pathState = 6;
                }
                break;

            case 6: // drive to the throw spot, shooter spins up on the way
                if (pathDone()) {
                    utilities.Setintake(0.0, 0.0);
                    utilities.SetShooterVelocity(FALLBACK_VELOCITY);
                    followPath(fifthPath, PATH5_TIMEOUT);
                    pathState = 7;
                }
                break;

            case 7:
                if (pathDone()) {
                    timer.reset();
                    pathState = 8;
                }
                break;

            case 8: // camera check: hive standing -> throw here, hive tipped -> park
                if (utilities.HiveUp()) {
                    hiveTipped = false;
                    beginShot();
                    pathState = 9;
                } else if (timer.seconds() >= CAMERA_CHECK_TIME) {
                    hiveTipped = true;
                    stopShooting(); // keep the pollen
                    followPath(tippedToPoint9Path, PATH6_TIMEOUT);
                    pathState = 15;
                }
                break;

            // ---------- hive standing: throw, flower, park ----------

            case 9: // throw grabbed pollen, then line up with the flower
                if (updateShot()) {
                    utilities.SetSweep(0.92);
                    followPath(sixthPath, PATH6_TIMEOUT);
                    pathState = 10;
                }
                break;

            case 10: // lined up with the flower, drive in with intake on
                if (pathDone()) {
                    utilities.Setintake(0.7, 0.4);
                    followPath(seventhPath, PATH7_TIMEOUT);
                    pathState = 11;
                }
                break;

            case 11:
                if (pathDone()) {
                    timer.reset();
                    wiggleStep = 0;
                    pathState = 12;
                }
                break;

            case 12: // let the intake finish grabbing pollen, keep it running while backing out
                if (pathDone()) {
                    if (wiggleStep < wigglePoints.length) {
                        Pose from = (wiggleStep == 0) ? point7 : wigglePoints[wiggleStep - 1];
                        Pose to = wigglePoints[wiggleStep];
                        followPath(Paths.line(from, to).linear(from, to), WIGGLE_TIMEOUT);
                        wiggleStep++;
                    } else {
                        followPath(eighthPath, PATH8_TIMEOUT);
                        pathState = 13;
                    }
                }

                break;

            case 13: // backed out of the flower, bring the sweep in
                if (pathDone()) {
                    utilities.SetSweep(0.07);
                    timer.reset();
                    pathState = 14;
                }
                break;

            case 14: // hold for 1.5 s while the sweep moves, then turn to 90
                if (timer.seconds() >= SWEEP_WAIT) {
                    utilities.Setintake(0.0, 0.0);
                    followPath(thirtyPath, PATH9_TIMEOUT);
                    pathState = 30;
                }
                break;
            case 30: //  go park
                if (pathDone()) {
                    followPath(thirtyonePath, PATH10_TIMEOUT);
                    pathState = 31;
                }
                break;

            case 31: // park
                if (pathDone()) {
                    stopShooting();
                    pathState = 32;
                }
                break;

            case 32:
                break;

            // ---------- if hive tipped then go to Other side to throw ----------

            case 15: // at the path9 point, go park
                if (pathDone()) {
                    followPath(tenthPath, PATH10_TIMEOUT);
                    pathState = 16;
                }
                break;

            case 16: // park
                if (pathDone()) {
                    timer.reset();
                    stopShooting();
                    followPath(elevenPath, PATH16_TIMEOUT);
                    pathState = 17;
                }
                break;

            case 17:
                if (pathDone()) {
                    followPath(twelvePath, 1.5);
                    pathState = 18;
                }
                break;
            case 18: // only start the throw once the robot has stopped at the throw spot
                if (pathDone()) {
                    beginShot();
                    pathState = 19;
                }
                break;
            case 19: // throw grabbed pollen
                if (updateShot()) {
                    followPath(thirteenPath, PATH7_TIMEOUT);
                    pathState = 20;
                }
                break;
            case 20: // backed off the wall, go park
                if (pathDone()) {
                    followPath(forteenPath, PATH8_TIMEOUT);
                    pathState = 21;
                }
                break;

            case 21: // park
                if (pathDone()) {
                    stopShooting();
                    pathState = 22;
                }
                break;
            case 22:
                break;
        }

        telemetry.addData("Path State", pathState);
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Hive tipped", hiveTipped);
        telemetry.addData("Actual Velocity", utilities.getTurretVelocity());
        telemetry.addData("Slinger Up", utilities.SlingerUp());
        telemetry.addData("Runtime", getRuntime());
        telemetry.update();
    }

    @Override
    public void stop() {
        stopShooting();
    }
}
