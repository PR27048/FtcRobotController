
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

@Disabled
@Autonomous(name = "RedHiveDownAN")
public class RedHiveDownAN extends OpMode {

    private final AutoUtilities utilities = new AutoUtilities();
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Starting position and normal collection route
    private final Pose start = poseFactory.of(59.5006, 133.655, 90);
    private final Pose point1 = poseFactory.of(59.8691, 124.2533, 90);
    private final Pose point2Start = poseFactory.of(59.8691, 124.2533, 90);
    private final Pose point2 = poseFactory.of(47.9312, 114.0549, 90);
    private final Pose point3Start = poseFactory.of(47.9312, 114.0549, 90);
    private final Pose point3 = poseFactory.of(47.1921, 128.7, 92);

    private final Pose wiggleA = poseFactory.of(48.6921, 128.7, 91);
    private final Pose wiggleB = poseFactory.of(45.6921, 128.7, 91);

    private final Pose[] wigglePoints = {
            wiggleA, wiggleB, wiggleA, wiggleB, point3
    };

    private final Pose point4Start = poseFactory.of(47.1921, 128.7, 92);
    private final Pose point4 = poseFactory.of(47.4653, 119.9219, 90);
    private final Pose point5Start = poseFactory.of(47.4653, 119.9219, 90);
    private final Pose point5 = poseFactory.of(59.4142, 125.7162, 90);
    private final Pose point6Start = poseFactory.of(59.4142, 125.7162, 90);
    private final Pose point6 = poseFactory.of(59.4241, 133, 90);
    private final Pose point7Start = poseFactory.of(59.4241, 133, 90);
    private final Pose point7 = poseFactory.of(59.0436, 125.6053, 90);

    // Parking point and middle waypoint
    private final Pose point8 = poseFactory.of(12.5462, 118.3882, 90);
    private final Pose parkMid = poseFactory.of(59.5006, 120.0, 273);

    // Fallback endpoint while driving: maintain 180-degree heading
    private final Pose point9Drive = poseFactory.of(59.5006, 9.3, 180);

    // Small offset at point9 to rotate from 180 to 273 degrees
    private final Pose point9TurnEnd = poseFactory.of(59.6006, 9.3, 273);

    // Turn waypoints at the beginning of the fallback route
    private final Pose startTurn = poseFactory.of(62.00, 133.555, 180);
    private final Pose point6Turn = poseFactory.of(59.4241, 132.9, 180);

    private static final int RED_PIPELINE = 2;

    private static final double FALLBACK_VELOCITY = 1460;
    private static final double SPINUP_TIMEOUT = 1.5;
    private static final double FEED_TIME = 2.5;
    private static final double WIGGLE_TIMEOUT = 0.6;
    private static final double HIVE_WAIT_TIME = 4.0;

    private static final double PATH1_TIMEOUT = 1.0;
    private static final double PATH2_TIMEOUT = 1.0;
    private static final double PATH3_TIMEOUT = 1.0;
    private static final double PATH4_TIMEOUT = 1.0;
    private static final double PATH5_TIMEOUT = 1.3;
    private static final double PATH6_TIMEOUT = 1.0;
    private static final double PATH7_TIMEOUT = 1.3;

    private static final double FALLBACK_SHOT_PATH_TIMEOUT = 8.0;
    private static final double RETURN_TO_MID_TIMEOUT = 8.0;
    private static final double PARK_PATH_TIMEOUT = 6.0;
    private static final double PARK_MID_TIMEOUT = 2.5;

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

    // Fallback turn paths
    private Path fallbackTurnFromStartPath;
    private Path fallbackTurnFromPoint6Path;

    // Fallback driving paths
    private Path fallbackFromStartPath;
    private Path fallbackFromPoint6Path;

    // Turn at point9 after the fallback drive
    private Path fallbackTurnAtPoint9Path;

    // Return and parking paths
    private Path fallbackReturnToMidPath;
    private Path parkFromMidPath;
    private Path normalParkMidPath;

    private int pathState = 0;
    private double velocity = FALLBACK_VELOCITY;
    private boolean feeding = false;
    private int wiggleStep = 0;

    private String hiveStatus = "not checked";
    private List<LynxModule> allHubs;

    private final double gateOpenPos = 0.8;
    private final double gateClosePos = 0.08;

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

    // Turn to 180 degrees before strafing along the fallback route
    private Path pathTurnFromStart() {
        return Paths.line(start, startTurn).linear(start, startTurn);
    }

    private Path pathTurnFromPoint6() {
        return Paths.line(point6, point6Turn).linear(point6, point6Turn);
    }

    // Strafe along the fallback route while holding 180 degrees
    private Path pathFromStartToPoint9() {
        return Paths.line(startTurn, point9Drive)
                .linear(startTurn, point9Drive);
    }

    private Path pathFromPoint6ToPoint9() {
        return Paths.line(point6Turn, point9Drive)
                .linear(point6Turn, point9Drive);
    }

    // Turn to 273 degrees after reaching point9
    private Path pathTurnAtPoint9() {
        return Paths.line(point9Drive, point9TurnEnd)
                .linear(point9Drive, point9TurnEnd);
    }

    private Path pathFromPoint9ToParkMid() {
        return Paths.line(point9TurnEnd, parkMid)
                .linear(point9TurnEnd, parkMid);
    }

    private Path pathFromParkMidToPoint8() {
        return Paths.line(parkMid, point8)
                .linear(parkMid, point8);
    }

    private Path pathFromPoint7ToParkMid() {
        return Paths.line(point7, parkMid)
                .linear(point7, parkMid);
    }

    private void followPath(Path path, double timeout) {
        follower.follow(path);
        pathTimeout = timeout;
        pathTimer.reset();
    }

    private boolean pathDone() {
        return !follower.isBusy() || pathTimer.seconds() >= pathTimeout;
    }

    private double velocityFromDistance(double distance) {
        return Range.clip(
                0.0255264 * distance * distance * distance * distance
                        - 3.66515 * distance * distance * distance
                        + 196.41257 * distance * distance
                        - 4653.25326 * distance
                        + 42541.8995,
                1430, 1500
        );
    }

    private void updateShooterVelocity() {
        if (utilities.HiveUp()) {
            double distance = utilities.GetDistance();

            if (!Double.isNaN(distance) && distance > 0) {
                velocity = velocityFromDistance(distance);
            } else {
                velocity = FALLBACK_VELOCITY;
            }
        } else {
            velocity = FALLBACK_VELOCITY;
        }

        utilities.SetShooterVelocity(velocity);
    }

    private void beginShot() {
        velocity = FALLBACK_VELOCITY;
        feeding = false;
        shotTimer.reset();
    }

    private boolean updateShot() {
        updateShooterVelocity();
        utilities.SetGate(gateOpenPos);

        if (!feeding) {
            if (utilities.isTurretAtSpeed(velocity)
                    || shotTimer.seconds() >= SPINUP_TIMEOUT) {
                feeding = true;
                shotTimer.reset();
            }
            return false;
        }

        if (utilities.SlingerUp() && utilities.isTurretAtSpeed(velocity)) {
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

    private void startNormalParkingRoute() {
        stopShooting();
        followPath(seventhPath, PATH7_TIMEOUT);
        pathState = 30;
    }

    // Fallback from the starting position:
    // turn to 180, strafe to point9, then turn to 273
    private void startFallbackFromStart() {
        stopShooting();

        hiveStatus = "not visible; turning to 180";

        followPath(fallbackTurnFromStartPath, FALLBACK_SHOT_PATH_TIMEOUT);
        pathState = 43;
    }

    // Fallback from point6:
    // turn to 180, strafe to point9, then turn to 273
    private void startFallbackFromPoint6() {
        stopShooting();

        hiveStatus = "not visible; turning to 180";

        followPath(fallbackTurnFromPoint6Path, FALLBACK_SHOT_PATH_TIMEOUT);
        pathState = 44;
    }

    private void startFallbackReturnToParking() {
        stopShooting();

        followPath(fallbackReturnToMidPath, RETURN_TO_MID_TIMEOUT);
        pathState = 42;
    }

    @Override
    public void init() {
        utilities.init(hardwareMap, "auto");
        utilities.SetPipeline(RED_PIPELINE);
        utilities.SetGate(gateClosePos);

        follower = Constants.create(hardwareMap);
        follower.setPose(start);

        for (String name : new String[]{
                "front_left", "front_right", "back_left", "back_right"
        }) {
            DcMotor motor = hardwareMap.get(DcMotor.class, name);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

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

        fallbackTurnFromStartPath = pathTurnFromStart();
        fallbackTurnFromPoint6Path = pathTurnFromPoint6();

        fallbackFromStartPath = pathFromStartToPoint9();
        fallbackFromPoint6Path = pathFromPoint6ToPoint9();

        fallbackTurnAtPoint9Path = pathTurnAtPoint9();

        fallbackReturnToMidPath = pathFromPoint9ToParkMid();
        parkFromMidPath = pathFromParkMidToPoint8();
        normalParkMidPath = pathFromPoint7ToParkMid();
    }

    @Override
    public void start() {
        utilities.SetShooterVelocity(FALLBACK_VELOCITY);

        timer.reset();
        pathState = 20;
    }

    @Override
    public void loop() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

        utilities.setBlinkinPattern(RevBlinkinLedDriver.BlinkinPattern.RED);
        follower.update();

        switch (pathState) {

            // Initial hive check while holding the preload
            case 20:
                if (utilities.HiveUp()) {
                    hiveStatus = "visible; shooting preload";
                    beginShot();
                    pathState = 1;
                } else if (timer.seconds() >= HIVE_WAIT_TIME) {
                    startFallbackFromStart();
                }
                break;

            // Shoot preload when hive is visible at the start
            case 1:
                if (updateShot()) {
                    followPath(firstPath, PATH1_TIMEOUT);
                    pathState = 2;
                }
                break;

            case 2:
                if (pathDone()) {
                    utilities.SetSweep(0.92);
                    followPath(secondPath, PATH2_TIMEOUT);
                    pathState = 3;
                }
                break;

            case 3:
                if (pathDone()) {
                    utilities.Setintake(0.7, 0.4);
                    followPath(thirdPath, PATH3_TIMEOUT);
                    pathState = 4;
                }
                break;

            case 4:
                if (pathDone()) {
                    wiggleStep = 0;
                    pathState = 5;
                }
                break;

            case 5:
                if (pathDone()) {
                    if (wiggleStep < wigglePoints.length) {
                        Pose from = (wiggleStep == 0)
                                ? point3
                                : wigglePoints[wiggleStep - 1];

                        Pose to = wigglePoints[wiggleStep];

                        followPath(
                                Paths.line(from, to).linear(from, to),
                                WIGGLE_TIMEOUT
                        );

                        wiggleStep++;
                    } else {
                        followPath(fourthPath, PATH4_TIMEOUT);
                        pathState = 6;
                    }
                }
                break;

            case 6:
                if (pathDone()) {
                    // No sweep command here.
                    timer.reset();
                    pathState = 7;
                }
                break;

            case 7:
                if (timer.seconds() >= 0.1) {
                    utilities.Setintake(0.0, 0.0);
                    utilities.SetShooterVelocity(FALLBACK_VELOCITY);

                    followPath(fifthPath, PATH5_TIMEOUT);
                    pathState = 8;
                }
                break;

            case 8:
                if (pathDone()) {
                    followPath(sixthPath, PATH6_TIMEOUT);
                    pathState = 9;
                }
                break;

            case 9:
                if (pathDone()) {
                    timer.reset();
                    pathState = 21;
                }
                break;

            // Second hive check after the collection route
            case 21:
                if (utilities.HiveUp()) {
                    hiveStatus = "visible; shooting";
                    beginShot();
                    pathState = 10;
                } else if (timer.seconds() >= HIVE_WAIT_TIME) {
                    startFallbackFromPoint6();
                }
                break;

            case 10:
                if (updateShot()) {
                    startNormalParkingRoute();
                }
                break;

            // Normal parking:
            // point6 -> point7 -> parkMid -> point8
            case 30:
                if (pathDone()) {
                    followPath(normalParkMidPath, PARK_MID_TIMEOUT);
                    pathState = 31;
                }
                break;

            case 31:
                if (pathDone()) {
                    followPath(parkFromMidPath, PARK_PATH_TIMEOUT);
                    pathState = 12;
                }
                break;

            // Turn from the starting position to 180 degrees
            case 43:
                if (pathDone()) {
                    hiveStatus = "at 180; strafing to point9";

                    followPath(
                            fallbackFromStartPath,
                            FALLBACK_SHOT_PATH_TIMEOUT
                    );

                    pathState = 40;
                }
                break;

            // Turn from point6 to 180 degrees
            case 44:
                if (pathDone()) {
                    hiveStatus = "at 180; strafing to point9";

                    followPath(
                            fallbackFromPoint6Path,
                            FALLBACK_SHOT_PATH_TIMEOUT
                    );

                    pathState = 40;
                }
                break;

            // Drive to point9 while maintaining 180 degrees
            case 40:
                if (pathDone()) {
                    hiveStatus = "at point9; turning to 273";

                    followPath(
                            fallbackTurnAtPoint9Path,
                            2.0
                    );

                    pathState = 45;
                }
                break;

            // Finish turning to 273 degrees at point9
            case 45:
                if (pathDone()) {
                    beginShot();

                    hiveStatus = "at point9; shooting preload";
                    pathState = 41;
                }
                break;

            // Shoot preload at point9
            case 41:
                if (updateShot()) {
                    startFallbackReturnToParking();
                }
                break;

            // Return from point9 to parkMid, then point8
            case 42:
                if (pathDone()) {
                    followPath(parkFromMidPath, PARK_PATH_TIMEOUT);
                    pathState = 12;
                }
                break;

            // Final parking point (point8)
            case 12:
                if (pathDone()) {
                    stopShooting();

                    hiveStatus = "parked at point8";
                    pathState = 13;
                }
                break;

            case 13:
                // Finished. Remain stopped.
                break;
        }

        telemetry.addData("Path State", pathState);
        telemetry.addData("Hive Status", hiveStatus);
        telemetry.addData("Hive Visible Now", utilities.HiveUp());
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
