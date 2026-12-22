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

import org.firstinspires.ftc.teamcode.NewAutos.AutoUtils;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import java.util.List;

@Autonomous(name = "Red Hive Down", group = "Autos")
public class RedhiveDown extends OpMode {
    AutoUtils utils = new AutoUtils();

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Traditional Hive Down Paths
    private final Pose start = poseFactory.of(59.9, 133.5, 270);

    private final Pose InitialMove = poseFactory.of(59.8691, 130.52, 90);

    // Poses (from pen tool)
    private final Pose t1  = poseFactory.of(59.70,  126.83, 90);
    private final Pose t2  = poseFactory.of(59.14,  123.53, 90);
    private final Pose t3  = poseFactory.of(57.41,  121.53, 90);
    private final Pose t4  = poseFactory.of(54.89,  119.46, 90);
    private final Pose t5  = poseFactory.of(52.14,  117.73, 90);
    private final Pose t6  = poseFactory.of(48.56,  117.46, 90);
    private final Pose t7  = poseFactory.of(45.70,  118.29, 90);
    private final Pose end = poseFactory.of(45.60,  121.33, 90);

    private final Pose[] penPoints = {t1, t2, t3, t4, t5, t6, t7, end};

    private final Pose CollectFlower = poseFactory.of(59.8691, 130.52, 90);

    private final Pose Park = poseFactory.of(9.86, 119.84, 90);

    //SPECIAL CASES

    //Go to the other side and tip the hive
    private final Pose HiveUpShot = poseFactory.of(59.9, 36, 90);

    private final Pose MiddleZone = poseFactory.of(59.42, 121.05, 90);

    //

    // How long to wait for utils.HiveUp() before running the special case
    private static final double HIVE_WAIT_SECONDS = 12.0;

    // Safety timeouts (seconds) - tune these on the field
    private static final double INITIAL_TIMEOUT       = 1.0;
    private static final double PEN_TIMEOUT           = 5.0;
    private static final double COLLECT_TIMEOUT       = 3.0;
    private static final double PARK_TIMEOUT          = 3.5;
    private static final double TO_MIDDLE_TIMEOUT     = 2.0;
    private static final double CROSS_FIELD_TIMEOUT   = 4.0;

    private enum State {
        WAIT_FOR_HIVE,

        // Traditional Hive Down
        INITIAL_MOVE,
        PEN_PATH,
        COLLECT_FLOWER,

        // Special case
        TO_MIDDLE,
        TO_HIVE_SHOT,
        BACK_TO_MIDDLE,

        // Shared by both routes
        PARK,
        DONE
    }

    // Pedro Pathing
    private Follower follower;

    // Timers & state
    private final ElapsedTime waitTimer = new ElapsedTime();
    private final ElapsedTime pathTimer = new ElapsedTime();
    private double pathTimeout = 0;
    private State state = State.WAIT_FOR_HIVE;

    // Bulk caching
    private List<LynxModule> allHubs;

    // ---------- Path builders ----------

    // Straight line that turns from the first heading to the second
    private Path turningLine(Pose from, Pose to) {
        return Paths.line(from, to).linear(from, to);
    }

    // InitialMove -> t1 -> ... -> end, passing through every pen point
    private Path penPath() {
        Path[] segments = new Path[penPoints.length];
        Pose previous = InitialMove;

        for (int i = 0; i < penPoints.length; i++) {
            segments[i] = turningLine(previous, penPoints[i]);
            previous = penPoints[i];
        }

        return Paths.path(segments);
    }

    // ---------- Helper methods ----------

    private void followPath(State newState, Path path, double timeout) {
        state = newState;
        follower.follow(path);
        pathTimeout = timeout;
        pathTimer.reset();
    }

    private boolean pathDone() {
        return !follower.isBusy() || pathTimer.seconds() >= pathTimeout;
    }

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(start);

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
        state = State.WAIT_FOR_HIVE;
        waitTimer.reset();
    }

    @Override
    public void loop() {
        // Refresh all hub sensor/encoder data once at the start of the loop
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

        follower.update();

        switch (state) {
            case WAIT_FOR_HIVE:
                // The choice is made once; we never come back to this state
                if (utils.HiveUp()) {
                    followPath(State.INITIAL_MOVE, turningLine(start, InitialMove), INITIAL_TIMEOUT);
                } else if (waitTimer.seconds() >= HIVE_WAIT_SECONDS) {
                    followPath(State.TO_MIDDLE, turningLine(start, MiddleZone), TO_MIDDLE_TIMEOUT);
                }
                break;

            // ---------- Traditional Hive Down ----------
            case INITIAL_MOVE:
                if (pathDone()) {
                    followPath(State.PEN_PATH, penPath(), PEN_TIMEOUT);
                }
                break;

            case PEN_PATH:
                if (pathDone()) {
                    followPath(State.COLLECT_FLOWER, turningLine(end, CollectFlower), COLLECT_TIMEOUT);
                }
                break;

            case COLLECT_FLOWER:
                if (pathDone()) {
                    // TODO: run your flower collect action here, if it needs one
                    followPath(State.PARK, turningLine(CollectFlower, Park), PARK_TIMEOUT);
                }
                break;

            // ---------- Special case ----------
            case TO_MIDDLE:
                if (pathDone()) {
                    followPath(State.TO_HIVE_SHOT, turningLine(MiddleZone, HiveUpShot), CROSS_FIELD_TIMEOUT);
                }
                break;

            case TO_HIVE_SHOT:
                if (pathDone()) {
                    // TODO: run your hive tipping action here, and wait for it to finish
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
                if (pathDone()) {
                    state = State.DONE;
                }
                break;

            case DONE:
                break;
        }

        telemetry.addData("State", state);
        telemetry.addData("Hive wait", waitTimer.seconds());
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Runtime", getRuntime());
        telemetry.update();
    }

    @Override
    public void stop() {
    }
}