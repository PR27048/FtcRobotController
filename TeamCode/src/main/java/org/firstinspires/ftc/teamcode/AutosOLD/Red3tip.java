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

@Autonomous(name = "Red3tip")
@Disabled
public class Red3tip extends OpMode {

    private final AutoUtilities utilities = new AutoUtilities();
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Same starting position
    private final Pose start = poseFactory.of(57.2822, 7.8168, 270);

    // Trip 1: wall backoff, bottom-left corner intake, throw spot
    private final Pose point1 = poseFactory.of(57.2801, 14.9771, 270);
    private final Pose point2 = poseFactory.of(9.6687, 15.0855, 270);
    private final Pose point3 = poseFactory.of(8.9, 8.5, 270);
    private final Pose point4 = poseFactory.of(9.0, 8.85, 270);
    private final Pose point5 = poseFactory.of(57.3992, 8.85, 270);

    // Trip 2: flower intake -> back out -> return to throw spot (point5)
    private final Pose point6 = poseFactory.of(20.8259, 42.6824, 180);
    private final Pose point7 = poseFactory.of(14.85, 42.6210, 182);
    private final Pose wiggleA = poseFactory.of(14.85, 44.121, 182);
    private final Pose wiggleB = poseFactory.of(14.85, 41.121, 182);
    private final Pose[] wigglePoints = {wiggleA, wiggleB, wiggleA, wiggleB, point7};
    private final Pose point8 = poseFactory.of(22.6523, 44.6141, 180);
    private final Pose point9 = poseFactory.of(22.6820, 48.1488, 180);

    // Trip 3: second flower pass -> back out -> same ending position (point10)
    private final Pose point6B = poseFactory.of(20.8259, 42.6824, 180);
    private final Pose point7B = poseFactory.of(14.85, 42.6210, 182);
    private final Pose point8B = poseFactory.of(22.6523, 44.6141, 180);
    private final Pose point9B = poseFactory.of(22.6820, 48.1488, 180);

    // Same ending position
    private final Pose point10 = poseFactory.of(13.2750, 88.8369, 180);

    // Tune values
    private static final int RED_PIPELINE = 2;
    private static final double FALLBACK_VELOCITY = 1460;
    private static final double SPINUP_TIMEOUT = 0.8;
    private static final double FEED_TIME = 1.6;
    private static final double CORNER_WAIT = 1.0;
    private static final double SWEEP_WAIT = 0.8;
    private static final double CAMERA_CHECK_TIME = 0.4;
    private static final double WIGGLE_TIMEOUT = 0.45;

    // Path timeouts (seconds)
    private static final double PATH1_TIMEOUT = 1.2;
    private static final double PATH2_TIMEOUT = 2.5;
    private static final double PATH3_TIMEOUT = 1.2;
    private static final double PATH4_TIMEOUT = 0.8;
    private static final double PATH5_TIMEOUT = 2.5;
    private static final double PATH6_TIMEOUT = 2.5;
    private static final double PATH7_TIMEOUT = 1.2;
    private static final double PATH8_TIMEOUT = 1.2;
    private static final double PATH9_TIMEOUT = 1.2;
    private static final double PATH10_TIMEOUT = 2.5;

    private Follower follower;
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime shotTimer = new ElapsedTime();
    private final ElapsedTime pathTimer = new ElapsedTime();
    private double pathTimeout = 0;
    private boolean pathActive = false;

    private final double gateOpenPos = 0.8;
    private final double gateClosePos = 0.08;

    private Path path1, path2, path3, path4, path5;
    private Path path6, path7, path8, path9;
    private Path path6B, path7B, path8B, path9B;
    private Path returnToThrowPath, path10, tippedToPoint9Path;

    private int pathState = 0;
    private int tripCount = 0;
    private boolean feeding = false;
    private boolean hiveTipped = false;
    private int wiggleStep = 0;
    private List<LynxModule> allHubs;

    private Path linePath(Pose from, Pose to) {
        return Paths.line(from, to).linear(from, to);
    }

    private void followPath(Path path, double timeout) {
        follower.follow(path);
        pathTimeout = timeout;
        pathActive = true;
        pathTimer.reset();
    }

    private boolean pathDone() {
        if (!pathActive) {
            return false;
        }
        // Give Pedro at least 0.08s or until isBusy() is true before checking completion
        if (pathTimer.seconds() < 0.08) {
            return false;
        }
        boolean done = !follower.isBusy() || pathTimer.seconds() >= pathTimeout;
        if (done) {
            pathActive = false;
        }
        return done;
    }

    // ---------- Throw logic ----------

    private void beginShot() {
        feeding = false;
        shotTimer.reset();
    }

    private void updateShooterVelocity() {
        if (utilities.HiveUp()) {
            double x = utilities.GetDistance();
            if (!Double.isNaN(x) && x > 0) {
                // optional distance velocity adjustment
            }
        }
        utilities.SetShooterVelocity(FALLBACK_VELOCITY);
    }

    private boolean updateShot() {
        updateShooterVelocity();
        utilities.SetGate(gateOpenPos);

        if (!feeding) {
            if (utilities.isTurretAtSpeed(FALLBACK_VELOCITY) || shotTimer.seconds() >= SPINUP_TIMEOUT) {
                feeding = true;
                shotTimer.reset();
            }
            return false;
        }

        if (utilities.SlingerUp() && utilities.isTurretAtSpeed(FALLBACK_VELOCITY)) {
            utilities.Setintake(0.7, 0.4);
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
        utilities.init(hardwareMap, "auto");
        utilities.SetPipeline(RED_PIPELINE);
        utilities.SetGate(gateClosePos);

        follower = Constants.create(hardwareMap);
        follower.setPose(start);

        for (String name : new String[]{"front_left", "front_right", "back_left", "back_right"}) {
            DcMotor motor = hardwareMap.get(DcMotor.class, name);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        path1 = linePath(start, point1);
        path2 = linePath(point1, point2);
        path3 = linePath(point2, point3);
        path4 = linePath(point3, point4);
        path5 = linePath(point4, point5);

        path6 = linePath(point5, point6);
        path7 = linePath(point6, point7);
        path8 = linePath(point7, point8);
        path9 = linePath(point8, point9);
        returnToThrowPath = linePath(point9, point5);

        path6B = linePath(point5, point6B);
        path7B = linePath(point6B, point7B);
        path8B = linePath(point7B, point8B);
        path9B = linePath(point8B, point9B);

        path10 = linePath(point9B, point10);
        tippedToPoint9Path = linePath(point5, point9B);
    }

    @Override
    public void start() {
        utilities.SetShooterVelocity(FALLBACK_VELOCITY);
        beginShot();
        tripCount = 0;
        pathState = 1;
    }

    @Override
    public void loop() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
        utilities.setBlinkinPattern(RevBlinkinLedDriver.BlinkinPattern.RED);
        follower.update();

        switch (pathState) {
            // --- Preload shot at start ---
            case 1:
                if (updateShot()) {
                    tripCount = 1;
                    followPath(path1, PATH1_TIMEOUT);
                    pathState = 2;
                }
                break;

            // --- Trip 1: Back off wall, strafe corner, grab pollen, go to throw spot ---
            case 2:
                if (pathDone()) {
                    followPath(path2, PATH2_TIMEOUT);
                    pathState = 3;
                }
                break;

            case 3:
                if (pathDone()) {
                    utilities.Setintake(0.7, 0.4);
                    followPath(path3, PATH3_TIMEOUT);
                    pathState = 4;
                }
                break;

            case 4:
                if (pathDone()) {
                    timer.reset();
                    pathState = 5;
                }
                break;

            case 5:
                if (timer.seconds() >= CORNER_WAIT) {
                    followPath(path4, PATH4_TIMEOUT);
                    pathState = 6;
                }
                break;

            case 6:
                if (pathDone()) {
                    utilities.Setintake(0.0, 0.0);
                    utilities.SetShooterVelocity(FALLBACK_VELOCITY);
                    followPath(path5, PATH5_TIMEOUT);
                    pathState = 7;
                }
                break;

            case 7:
                if (pathDone()) {
                    timer.reset();
                    pathState = 8;
                }
                break;

            case 8:
                if (utilities.HiveUp()) {
                    hiveTipped = false;
                    beginShot();
                    pathState = 9;
                } else if (timer.seconds() >= CAMERA_CHECK_TIME) {
                    hiveTipped = true;
                    stopShooting();
                    followPath(tippedToPoint9Path, PATH6_TIMEOUT);
                    pathState = 30; // dedicated tipped-hive park path
                }
                break;

            // --- Shot 1 at throw spot, then start Trip 2 (flower) ---
            case 9:
                if (updateShot()) {
                    tripCount = 2;
                    utilities.SetSweep(0.92);
                    followPath(path6, PATH6_TIMEOUT);
                    pathState = 10;
                }
                break;

            case 10:
                if (pathDone()) {
                    utilities.Setintake(0.7, 0.4);
                    followPath(path7, PATH7_TIMEOUT);
                    pathState = 11;
                }
                break;

            case 11:
                if (pathDone()) {
                    wiggleStep = 0;
                    Pose firstTarget = wigglePoints[0];
                    followPath(linePath(point7, firstTarget), WIGGLE_TIMEOUT);
                    wiggleStep = 1;
                    pathState = 12;
                }
                break;

            case 12:
                if (pathDone()) {
                    if (wiggleStep < wigglePoints.length) {
                        Pose from = wigglePoints[wiggleStep - 1];
                        Pose to = wigglePoints[wiggleStep];
                        followPath(linePath(from, to), WIGGLE_TIMEOUT);
                        wiggleStep++;
                    } else {
                        followPath(path8, PATH8_TIMEOUT);
                        pathState = 13;
                    }
                }
                break;

            case 13:
                if (pathDone()) {
                    utilities.SetSweep(0.07);
                    timer.reset();
                    pathState = 14;
                }
                break;

            case 14:
                if (timer.seconds() >= SWEEP_WAIT) {
                    utilities.Setintake(0.0, 0.0);
                    followPath(path9, PATH9_TIMEOUT);
                    pathState = 15;
                }
                break;

            // --- Return to throw spot for Trip 2 shot ---
            case 15:
                if (pathDone()) {
                    utilities.SetShooterVelocity(FALLBACK_VELOCITY);
                    followPath(returnToThrowPath, PATH6_TIMEOUT);
                    pathState = 16;
                }
                break;

            case 16:
                if (pathDone()) {
                    beginShot();
                    pathState = 17;
                }
                break;

            // --- Shot 2 complete -> start Trip 3 (second flower pass) ---
            case 17:
                if (updateShot()) {
                    tripCount = 3;
                    utilities.SetSweep(0.92);
                    followPath(path6B, PATH6_TIMEOUT);
                    pathState = 18;
                }
                break;

            case 18:
                if (pathDone()) {
                    utilities.Setintake(0.7, 0.4);
                    followPath(path7B, PATH7_TIMEOUT);
                    pathState = 19;
                }
                break;

            case 19:
                if (pathDone()) {
                    wiggleStep = 0;
                    Pose firstTarget = wigglePoints[0];
                    followPath(linePath(point7B, firstTarget), WIGGLE_TIMEOUT);
                    wiggleStep = 1;
                    pathState = 20;
                }
                break;

            case 20:
                if (pathDone()) {
                    if (wiggleStep < wigglePoints.length) {
                        Pose from = wigglePoints[wiggleStep - 1];
                        Pose to = wigglePoints[wiggleStep];
                        followPath(linePath(from, to), WIGGLE_TIMEOUT);
                        wiggleStep++;
                    } else {
                        followPath(path8B, PATH8_TIMEOUT);
                        pathState = 21;
                    }
                }
                break;

            case 21:
                if (pathDone()) {
                    utilities.SetSweep(0.07);
                    timer.reset();
                    pathState = 22;
                }
                break;

            // --- Final staging & park at point10 ---
            case 22:
                if (timer.seconds() >= SWEEP_WAIT) {
                    utilities.Setintake(0.0, 0.0);
                    followPath(path9B, PATH9_TIMEOUT);
                    pathState = 23;
                }
                break;

            case 23:
                if (pathDone()) {
                    followPath(path10, PATH10_TIMEOUT);
                    pathState = 24;
                }
                break;

            case 24:
                if (pathDone()) {
                    stopShooting();
                    pathState = 25;
                }
                break;

            // --- Hive tipped bypass ---
            case 30:
                if (pathDone()) {
                    followPath(path10, PATH10_TIMEOUT);
                    pathState = 24;
                }
                break;

            case 25:
                break;
        }

        telemetry.addData("Trip", tripCount);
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