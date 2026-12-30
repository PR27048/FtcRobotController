package org.firstinspires.ftc.teamcode.NewAutos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.NewTeleops.UtilitiesAbsolute;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import java.util.List;

@Autonomous(name = "Red Hive Down", group = "Autos")
public class RedhiveDown extends OpMode {
    UtilitiesAbsolute utils = new UtilitiesAbsolute();

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Traditional Hive Down Paths
    private final Pose start = poseFactory.of(59.9, 133.5, 270);

    // One smooth curve: down, around, then straight up into "end"
    private final Pose curve1 = poseFactory.of(59.9, 114.0, 270); // pulls the path straight down first
    private final Pose curve2 = poseFactory.of(45.6, 114.0, 90);  // makes it finish straight up
    private final Pose end    = poseFactory.of(45.6, 115.33, 270);

    private final Pose CollectFlower = poseFactory.of(45.6, 125.52, 90);

    private final Pose Park = poseFactory.of(10, 117, 90);

    // Same spot as "end", turned around to face 90
    private final Pose turned = poseFactory.of(45.6, 122.33, 90);

    //SPECIAL CASES

    //Go to the other side and tip the hive
    private final Pose HiveUpShot = poseFactory.of(59.9, 12, 90);

    private final Pose MiddleZone = poseFactory.of(59.42, 121.05, 90);

    //

    // Waits (seconds)
    private static final double HIVE_WAIT_SECONDS = 5.0;  // wait after the turn, then check the tag
    private static final double HIVE_SHOT_DELAY   = 5.0;  // wait at HiveUpShot

    private static final double COLLECT_DELAY     = 4.0;  // wait at CollectFlower

    // Safety timeouts (seconds) - tune these on the field
    private double HIVE_X_IN = 57.21;
    private double HIVE_Y_IN = 72;
    private static final double PEN_TIMEOUT           = 5.0;
    private static final double TURN_TIMEOUT          = 2.0;
    private static final double COLLECT_TIMEOUT       = 3.0;
    private static final double PARK_TIMEOUT          = 6.0;
    private static final double TO_MIDDLE_TIMEOUT     = 4.0;
    private static final double CROSS_FIELD_TIMEOUT   = 6.0;

    private enum State {
        PEN_PATH,
        TURN_AROUND,
        WAIT_FOR_HIVE,

        // Tag seen: traditional route
        COLLECT_FLOWER,
        COLLECT_WAIT,

        // Tag not seen: special case
        TO_MIDDLE,
        TO_HIVE_SHOT,
        HIVE_SHOT_WAIT,
        BACK_TO_MIDDLE,

        // Shared by both routes
        PARK,
        DONE
    }

    // Pedro Pathing
    private Follower follower;

    // Timers & state
    private final ElapsedTime pathTimer = new ElapsedTime();
    private final ElapsedTime waitTimer = new ElapsedTime();
    private double pathTimeout = 0;
    private State state = State.PEN_PATH;

    // Bulk caching
    private List<LynxModule> allHubs;

    // ---------- Path builders ----------

    // Straight line that turns from the first heading to the second
    private Path turningLine(Pose from, Pose to) {
        return Paths.line(from, to).linear(from, to);
    }

    // Hold 270 on the curve, then turn in place at the end
    private Path penPath() {
        return Paths.curve(start, curve1, curve2, end).constant(Math.toRadians(270));
    }

    // ---------- Helper methods ----------

    private void followPath(State newState, Path path, double timeout) {
        state = newState;
        follower.follow(path);
        pathTimeout = timeout;
        pathTimer.reset();
    }

    private void startWait(State newState) {
        state = newState;
        waitTimer.reset();
    }

    private boolean pathDone() {
        return !follower.isBusy() || pathTimer.seconds() >= pathTimeout;
    }

    // True once the heading is within 3 degrees of the target
    private boolean facing(Pose target) {
        double error = Math.IEEEremainder(target.heading() - follower.pose().heading(), 2 * Math.PI);
        return Math.abs(error) < Math.toRadians(3);
    }

    @Override
    public void init() {
        utils.init(hardwareMap, "FALSE");

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        utils.SetTurretAngle(0.5);
        utils.setGate(0.0); //closed
        utils.setFlowerIntake(0.0); // up pos

        // Keep drive motors in RUN_WITHOUT_ENCODER and FLOAT to match Pedro tuning
        for (String name : new String[]{"front_left", "front_right", "back_left", "back_right"}) {
            DcMotor motor = hardwareMap.get(DcMotor.class, name);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        // Faster loop using manual bulk caching
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }

    @Override
    public void start() {
        followPath(State.PEN_PATH, penPath(), PEN_TIMEOUT);
        utils.SetTurretAngle(0.5);
        utils.setOdometryPose(59.9,133.5,270);


    }

    @Override
    public void loop() {
        // Refresh all hub sensor/encoder data once at the start of the loop
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

        follower.update();
        utils.OdometryTracking(HIVE_X_IN,HIVE_Y_IN);

        switch (state) {
            case PEN_PATH:
                if (pathDone()) {
                    // turn where the robot is now, instead of driving to a set point
                    follower.hold(poseFactory.of(follower.pose().x(), follower.pose().y(), 90));
                    startWait(State.TURN_AROUND);
                    utils.setFlowerIntake(0.45);
                }
                break;

            case TURN_AROUND:
                if (facing(turned) || waitTimer.seconds() >= TURN_TIMEOUT) {
                    startWait(State.WAIT_FOR_HIVE); // tag decision happens facing 90
                }
                break;

            case WAIT_FOR_HIVE:
                if (waitTimer.seconds() >= HIVE_WAIT_SECONDS) {
                    if (utils.HiveUp()) {
                        // flower intake here
                        followPath(State.COLLECT_FLOWER, turningLine(turned, CollectFlower), COLLECT_TIMEOUT);
                    } else {
                        followPath(State.TO_MIDDLE, turningLine(turned, MiddleZone), TO_MIDDLE_TIMEOUT);
                    }
                }
                break;

            // ---------- Traditional Hive Down ----------
            case COLLECT_FLOWER:
                if (pathDone()) {
                    startWait(State.COLLECT_WAIT); // timer starts on arrival
                }
                break;

            case COLLECT_WAIT:
                if (waitTimer.seconds() >= COLLECT_DELAY) {
                    followPath(State.PARK, turningLine(CollectFlower, Park), PARK_TIMEOUT);
                }
                break;

            // ---------- Special case ----------
            case TO_MIDDLE:
                if (pathDone()) {
                    utils.setFlowerIntake(0.0);
                    followPath(State.TO_HIVE_SHOT, turningLine(MiddleZone, HiveUpShot), CROSS_FIELD_TIMEOUT);
                }
                break;

            case TO_HIVE_SHOT:
                if (pathDone()) {
                    //do da hive tip here
                    startWait(State.HIVE_SHOT_WAIT);
                }
                break;

            case HIVE_SHOT_WAIT:
                if (waitTimer.seconds() >= HIVE_SHOT_DELAY) {
                    followPath(State.BACK_TO_MIDDLE, turningLine(HiveUpShot, MiddleZone), CROSS_FIELD_TIMEOUT);
                }
                break;

            case BACK_TO_MIDDLE:
                if (pathDone()) {
                    followPath(State.PARK, turningLine(MiddleZone, Park), PARK_TIMEOUT);
                }
                break;

            // ---------- Shared ----------
            case PARK:
                utils.setFlowerIntake(0.0);

                if (pathDone()) {
                    state = State.DONE;
                }
                break;

            case DONE:
                requestOpModeStop(); // stops the motors so it can't keep pushing
                break;
        }

        telemetry.addData("State", state);
        telemetry.addData("Wait timer", waitTimer.seconds());
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Runtime", getRuntime());
        telemetry.update();
    }

    @Override
    public void stop() {
    }
}