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
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import java.util.List;

/*
 * Red alliance, start position at the top wall (2nd hive side), two throws.
 * Heading is the intake (front) direction. At 90 the intake faces the top wall
 * and the shooter (back) faces the hive.
 *
 *  1. Throw preloaded pollen into the hive from the start pose
 *  2. path1 - back off the wall
 *  3. path2 - line up under the pollen at the top wall
 *  4. path3 - drive up to the wall with intake running, grab pollen
 *  5. path4 - back off the wall
 *  6. path5 - move over to the throw lane (shooter spins up)
 *  7. path6 - drive up near the wall to the throw spot
 *  8. Throw grabbed pollen
 *  9. path7 - back off the wall
 * 10. path8 - park
 */
@Disabled
public class RedHiveDown extends OpMode {

    //  private final Utilities utilities = new Utilities();
    private final AutoUtilities utilities = new AutoUtilities();
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59.5006, 133.655, 90);
    private final Pose point1 = poseFactory.of(59.8691, 124.2533, 90);
    private final Pose point2Start = poseFactory.of(59.8691, 124.2533, 90);
    private final Pose point2 = poseFactory.of(47.9312, 114.0549, 90);
    private final Pose point3Start = poseFactory.of(47.9312, 114.0549, 90);
    private final Pose point3 = poseFactory.of(47.1921, 128.7, 92); //changed angle
    // Wiggle under the flower: slide 1.5 in each way along the flower and back to point3
    private final Pose wiggleA = poseFactory.of(48.6921, 128.7, 91);
    private final Pose wiggleB = poseFactory.of(45.6921, 128.7, 91);
    private final Pose[] wigglePoints = {wiggleA, wiggleB, wiggleA, wiggleB, point3};
    private final Pose point4Start = poseFactory.of(47.1921, 128.7, 92);
    private final Pose point4 = poseFactory.of(47.4653, 119.9219, 90);
    private final Pose point5Start = poseFactory.of(47.4653, 119.9219, 90);
    private final Pose point5 = poseFactory.of(59.4142, 125.7162, 90);
    private final Pose point6Start = poseFactory.of(59.4142, 125.7162, 90);
    private final Pose point6 = poseFactory.of(59.4241, 133, 90); //131.968 - here
    private final Pose point7Start = poseFactory.of(59.4241, 133, 90);
    private final Pose point7 = poseFactory.of(59.0436, 125.6053, 90);
    private final Pose point8Start = poseFactory.of(59.0436, 125.6053, 90);
    private final Pose point8 = poseFactory.of(12.5462, 118.3882, 90);

    // Tune values
    private static final int RED_PIPELINE = 2;
    private static final double FALLBACK_VELOCITY = 1460;  // used when the Limelight can't see the hive
    private static final double SPINUP_TIMEOUT = 1.5;      // seconds to wait for shooter to reach speed
    private static final double FEED_TIME = 3.0;           // seconds to feed pollen into the shooter
    private static final double INTAKE_DWELL = 2.0;        // seconds to sit at the wall with intake running
    private static final double SWEEP_WAIT = 1.5;          // seconds to hold while the sweep moves in
    private static final double WIGGLE_TIMEOUT = 0.6;      // seconds max per wiggle move
    private static final double HIVE_WAIT_TIME = 7.0;      // no hive seen for this long before a throw -> park, keep the pollen
    // Max seconds per path. If the robot can't reach the end (wall, pollen in the way)
    // isBusy() never goes false, so move on after this instead of getting stuck.
    private static final double PATH1_TIMEOUT = 1;
    private static final double PATH2_TIMEOUT = 1.0;
    private static final double PATH3_TIMEOUT = 1.0; //2.0
    private static final double PATH4_TIMEOUT = 1.3; //1.5
    private static final double PATH5_TIMEOUT = 1.3;
    private static final double PATH6_TIMEOUT = 1;
    private static final double PATH7_TIMEOUT = 1.3;
    private static final double PATH8_TIMEOUT = 3.0;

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

    private int pathState = 0;
    private double velocity = FALLBACK_VELOCITY;
    private boolean feeding = false;
    private int wiggleStep = 0;
    private String hiveStatus = "not checked";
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

    public Path path7() {
        return Paths.line(point7Start, point7).linear(point7Start, point7);
    }

    public Path path8() {
        return Paths.line(point8Start, point8).linear(point8Start, point8);
    }

    private void followPath(Path path, double timeout) {
        follower.follow(path);
        pathTimeout = timeout;
        pathTimer.reset();
    }

    private boolean pathDone() {
        return !follower.isBusy() || pathTimer.seconds() >= pathTimeout;
    }

    // Same distance -> velocity curve as Teleop
    private double velocityFromDistance(double x) {

        return Range.clip(
                (0.0255264) * x * x * x * x
                        - 3.66515 * x * x * x
                        + 196.41257 * x * x
                        - 4653.25326 * x
                        + 42541.8995,
                1430, 1500);
    }
    private void updateShooterVelocity() {
        // HiveUp() null-checks the Limelight result, GetDistance() does not
        if (utilities.HiveUp()) {
            double x = utilities.GetDistance();

            if (!Double.isNaN(x) && x > 0) {
                velocity = 1450; //velocityFromDistance(x);
            }
        }
       // velocity = FALLBACK_VELOCITY;
        utilities.SetShooterVelocity(FALLBACK_VELOCITY);
    }

    private void beginShot() {
        velocity = FALLBACK_VELOCITY;
        feeding = false;
        shotTimer.reset();
    }

    // Call every loop while shooting, returns true once all pollen has been thrown
    private boolean updateShot() {
        updateShooterVelocity();
        utilities.SetGate(gateOpenPos);

        if (!feeding) {
            if (utilities.isTurretAtSpeed(velocity) || shotTimer.seconds() >= SPINUP_TIMEOUT) {
                feeding = true;
                shotTimer.reset();
            }
            return false;
        }

        // Only feed when the slinger is up and the shooter is at speed
        if (utilities.SlingerUp() && utilities.isTurretAtSpeed(velocity)) {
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
    }

    @Override
    public void start() {
        utilities.SetShooterVelocity(FALLBACK_VELOCITY); // spin up while the camera looks for the hive
        timer.reset();
        pathState = 20;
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
            case 20: // hive check before the preload throw: hive up -> throw, not seen for 4 s -> park
                if (utilities.HiveUp()) {
                    hiveStatus = "up, throwing preload";
                    beginShot();
                    pathState = 1;
                } else if (timer.seconds() >= HIVE_WAIT_TIME) {
                    hiveStatus = "not up for 4 s, park (kept preload)";
                    stopShooting();
                    followPath(firstPath, PATH1_TIMEOUT); // back off the wall first
                    pathState = 22;
                }
                break;

            case 22: // backed off the wall, go park
                if (pathDone()) {
                    followPath(eighthPath, PATH8_TIMEOUT);
                    pathState = 12;
                }
                break;

            case 1: // throw preloaded pollen from the start pose
                if (updateShot()) {
                    followPath(firstPath, PATH1_TIMEOUT);
                    pathState = 2;
                }
                break;

            case 2: // backed off the wall, line up under the pollen
                if (pathDone()) {
                    utilities.SetSweep(0.92);
                    followPath(secondPath, PATH2_TIMEOUT);
                    pathState = 3;
                }
                break;

            case 3: // lined up under the pollen, drive up to the wall with intake on
                if (pathDone()) {
                    utilities.Setintake(0.7, 0.4);
                    //utilities.SetSweep(0.85);
                    followPath(thirdPath, PATH3_TIMEOUT);
                    pathState = 4;
                }
                break;

            case 4:
                if (pathDone()) {
                    timer.reset();
                    wiggleStep = 0;
                    pathState = 5;
                }
                break;

            case 5: // let the intake finish grabbing pollen, keep it running while backing off
                if (pathDone()) {
                    if (wiggleStep < wigglePoints.length) {
                        Pose from = (wiggleStep == 0) ? point3 : wigglePoints[wiggleStep - 1];
                        Pose to = wigglePoints[wiggleStep];
                        followPath(Paths.line(from, to).linear(from, to), WIGGLE_TIMEOUT);
                        wiggleStep++;
                    } else {
                        followPath(fourthPath, PATH4_TIMEOUT);
                        pathState = 6;
                    }
                }
                break;

            case 6: // backed off the wall, bring the sweep in
                if (pathDone()) {
                    utilities.SetSweep(0.07);
                    timer.reset();
                    pathState = 7;
                }
                break;

            case 7: // hold for 1.5 s while the sweep moves (follower.update() keeps holding the pose)
                if (timer.seconds() >= SWEEP_WAIT) {
                    utilities.Setintake(0.0, 0.0);
                    utilities.SetShooterVelocity(FALLBACK_VELOCITY); // spin up early to save time
                    followPath(fifthPath, PATH5_TIMEOUT);
                    pathState = 8;
                }
                break;

            case 8: // drive up to the throw spot near the wall
                if (pathDone()) {
                    followPath(sixthPath, PATH6_TIMEOUT);
                    pathState = 9;
                }
                break;

            case 9: // stopped at the throw spot, start the hive check
                if (pathDone()) {
                    timer.reset();
                    pathState = 21;
                }
                break;

            case 21: // hive check: hive up -> throw, not seen for 4 s -> park without throwing
                if (utilities.HiveUp()) {
                    hiveStatus = "up, throwing";
                    beginShot();
                    pathState = 10;
                } else if (timer.seconds() >= HIVE_WAIT_TIME) {
                    hiveStatus = "not up for 4 s, park (kept pollen)";
                    stopShooting();
                    followPath(seventhPath, PATH7_TIMEOUT); // back off the wall, then park
                    pathState = 11;
                }
                break;

            case 10: // throw grabbed pollen
                if (updateShot()) {
                    followPath(seventhPath, PATH7_TIMEOUT);
                    pathState = 11;
                }
                break;

            case 11: // backed off the wall, go park
                if (pathDone()) {
                    followPath(eighthPath, PATH8_TIMEOUT);
                    pathState = 12;
                }
                break;

            case 12: // park
                if (pathDone()) {
                    stopShooting();
                    pathState = 13;
                }
                break;

            case 13:
                break;
        }

        telemetry.addData("Path State", pathState);
        telemetry.addData("Hive", hiveStatus);
        telemetry.addData("Hive seen now", utilities.HiveUp());
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Commanded Velocity", velocity);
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
