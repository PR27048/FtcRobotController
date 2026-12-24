package org.firstinspires.ftc.teamcode.AutosOLD;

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
 * Blue alliance, start position at the top wall. Same as RedPartialStartOnly with every point turned
 * 180 degrees around the field center (x -> 141.5 - x, y -> 141.5 - y, heading + 180).
 * Heading is the intake (front) direction. At 90 the intake faces the top wall and the
 * shooter (back) faces the hive.
 * Throw code is the same as RedPartialTest.
 *
 *  1. Throw preloaded pollen from the start pose
 *  2. path1 - back off the wall
 *  3. path2 - strafe to the top-right corner
 *  4. path3 - drive into the pollen with intake running, grab pollen
 *  5. Wait 1.5 s so a hive that is tipping has time to finish
 *  6. path4 - back off the wall a little
 *  7. path5 - drive to the throw spot (shooter spins up)
 *  8. Camera check:
 *       hive standing:
 *         throw
 *         path6 - turn to 0 and line up with the Blue Alliance flower (sweep out)
 *         path7 - drive into the flower with intake running, grab pollen
 *         path8 - back out of the flower, sweep in
 *         path9 - move clear of the flower
 *         path10 - park
 *       hive tipped (keep the pollen):
 *         path5 -> path9 point - turn on the way right of the hive
 *         path10 - park
 *         (straight from path5 to park would hit the top corner of the hive)
 */
@Autonomous(name = "BlueHiveUp")
public class BlueHiveUp extends OpMode {

    private final AutoUtilities utilities = new AutoUtilities();
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(84.2178, 133.6832, 90);
    private final Pose point1 = poseFactory.of(84.2199, 126.5229, 90);
    private final Pose point2Start = poseFactory.of(84.2199, 126.5229, 90);
    private final Pose point2 = poseFactory.of(131.8313, 126.4145, 90);
    private final Pose point3Start = poseFactory.of(131.8313, 126.4145, 90);
    private final Pose point3 = poseFactory.of(132.6, 132.9, 90);
    private final Pose point4Start = poseFactory.of(132.6, 132.9, 90); //y=132.6
    private final Pose point4 = poseFactory.of(132.6561, 132.9, 90);
    private final Pose point5Start = poseFactory.of(132.6561, 132.9, 90);
    //case 9
    private final Pose point5 = poseFactory.of(84.1008, 132.9, 90);
    private final Pose point6Start = poseFactory.of(84.1008, 131.6318, 90);
    private final Pose point6 = poseFactory.of(120.6741, 96.8176, 0);
    //moving towards flower
    private final Pose point7Start = poseFactory.of(120.6741, 96.8176, 0);
    private final Pose point7 = poseFactory.of(125.65, 96.879, 2);
    // Wiggle under the flower: slide 1.5 in each way along the flower and back to point7
    private final Pose wiggleA = poseFactory.of(125.65, 98.379, 2);
    private final Pose wiggleB = poseFactory.of(125.65, 95.379, 2);
    private final Pose[] wigglePoints = {wiggleA, wiggleB, wiggleA, wiggleB, point7};
    private final Pose point8Start = poseFactory.of(125.65, 96.879, 2);
    private final Pose point8 = poseFactory.of(119.8477, 96.8859, 0);
    //case 14 - moving away from flower
    private final Pose point9Start = poseFactory.of(119.8477, 94.8859, 0);
    private final Pose point9 = poseFactory.of(119.818, 93.3512, 0);
    //case 15 - park
    private final Pose point10Start = poseFactory.of(119.818, 93.3512, 0);
    private final Pose point10 = poseFactory.of(128.225, 52.6631, 0);

    // Tune values
    private static final int BLUE_PIPELINE = 3;
    private static final double FALLBACK_VELOCITY = 1460;  // shooter speed
    private static final double SPINUP_TIMEOUT = 1.5;      // seconds to wait for shooter to reach speed
    private static final double FEED_TIME = 3.0;           // seconds to feed pollen into the shooter
    private static final double CORNER_WAIT = 1.5;         // seconds in the corner, intake running, hive settles
    private static final double INTAKE_DWELL = 2.0;        // seconds at the flower with intake running
    private static final double SWEEP_WAIT = 1.5;          // seconds to hold while the sweep moves in
    private static final double SWEEP_OUT = 0.92;          // sweep position under the flower
    private static final double SWEEP_SHAKE = 0.03;        // how far the sweep shakes back, keep small (sweep is delicate)
    private static final double SWEEP_SHAKE_TIME = 0.2;    // seconds per shake step
    private static final double CAMERA_CHECK_TIME = 0.5;   // seconds to look for the hive before calling it tipped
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
    private static final double PATH10_TIMEOUT = 3.0;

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
    private Path tenthPath;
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
    public Path path10() {
        return Paths.line(point10Start, point10).linear(point10Start, point10);
    }

    // Hive tipped: from the throw spot to the path9 point, then path10 to park
    public Path tippedToPoint9() {
        return Paths.line(point5, point9).linear(point5, point9);
    }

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
        utilities.SetPipeline(BLUE_PIPELINE);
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
        tippedToPoint9Path = tippedToPoint9();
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
        utilities.setBlinkinPattern(RevBlinkinLedDriver.BlinkinPattern.BLUE);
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

            case 12: // wiggle side to side under the flower, intake running, to push the pollen out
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

            case 14: // hold for 1.5 s while the sweep moves, then move clear of the flower
                if (timer.seconds() >= SWEEP_WAIT) {
                    utilities.Setintake(0.0, 0.0);
                    followPath(ninthPath, PATH9_TIMEOUT);
                    pathState = 15;
                }
                break;

            // ---------- both: park ----------

            case 15: // at the path9 point, go park
                if (pathDone()) {
                    followPath(tenthPath, PATH10_TIMEOUT);
                    pathState = 16;
                }
                break;

            case 16: // park
                if (pathDone()) {
                    stopShooting();
                    pathState = 17;
                }
                break;

            case 17:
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
