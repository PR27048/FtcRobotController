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

import org.firstinspires.ftc.teamcode.pedro.Constants;
import java.util.List;

/*
 * BOTH ROUTES: start -> pen curve -> turn to 90 -> wait -> check hive
 *
 * HIVE UP (traditional):
 *   CollectFlower -> HiveUpShot -> AlignGarden -> CollectGarden -> MoveBackToShoot
 *   -> AlignFlower -> Collectflower -> MoveBackToShoot -> (30,117) -> Park
 *
 * HIVE NOT UP (special case):
 *   MiddleZone -> HiveUpShot (tip) -> AlignFlower -> Collectflower -> SecondLaunch
 *   -> CollectFlower -> Park
 */
@Autonomous(name = "Red Hive Down 3 TIP", group = "Autos")
public class RedhiveDown3TIP extends OpMode {
    AutoUtils utils = new AutoUtils();

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ---------- Start / pen path ----------
    private final Pose start = poseFactory.of(59.9, 133.5, 270);

    // One smooth curve: down, around, then straight up into "end"
    private final Pose curve1 = poseFactory.of(59.9, 114.0, 270); // pulls the path straight down first
    private final Pose curve2 = poseFactory.of(45.6, 114.0, 90);  // makes it finish straight up
    private final Pose end    = poseFactory.of(45.6, 121.33, 270);

    // Same spot as "end", turned around to face 90
    private final Pose turned = poseFactory.of(45.6, 121.33, 90);

    // ---------- Traditional route ----------
    private final Pose CollectFlower   = poseFactory.of(45.6, 125.52, 90);
    private final Pose HiveUpShot      = poseFactory.of(59.9, 12, 90);
    private final Pose AlignGarden     = poseFactory.of(59.9, 9, 180);
    private final Pose CollectGarden   = poseFactory.of(12, 9, 180);
    private final Pose MoveBackToShoot = poseFactory.of(35, 9, 180);
    private final Pose AlignFlower     = poseFactory.of(19.26, 46.81, 180);
    private final Pose Collectflower   = poseFactory.of(12.53, 46.81, 180); // floor-side flower (lowercase f)
    private final Pose PrePark         = poseFactory.of(30, 117, 90);
    private final Pose Park            = poseFactory.of(10, 117, 90);

    // ---------- Special case ----------
    private final Pose MiddleZone   = poseFactory.of(59.42, 121.05, 90);
    private final Pose SecondLaunch = poseFactory.of(45.6, 123.3, 90);

    // Waits (seconds)
    private static final double HIVE_WAIT_SECONDS = 5.0;  // wait after the turn, then check the tag
    private static final double HIVE_SHOT_DELAY   = 5.0;  // wait at HiveUpShot
    private static final double SHOOT_SECONDS     = 1.0;  // wait at MoveBackToShoot / SecondLaunch

    // Safety timeouts (seconds) - tune these on the field
    private static final double PEN_TIMEOUT         = 5.0;
    private static final double TURN_TIMEOUT        = 2.0;
    private static final double SHORT_TIMEOUT       = 3.0;
    private static final double MEDIUM_TIMEOUT      = 4.0;
    private static final double PARK_TIMEOUT        = 6.0;
    private static final double CROSS_FIELD_TIMEOUT = 6.0;

    private enum State {
        PEN_PATH,
        TURN_AROUND,
        WAIT_FOR_HIVE,

        // Traditional route
        COLLECT_FLOWER,
        TO_HIVE_SHOT,
        HIVE_SHOT_WAIT,
        TO_ALIGN_GARDEN,
        COLLECT_GARDEN,
        GARDEN_TO_SHOOT,
        GARDEN_SHOOT_WAIT,
        TO_ALIGN_FLOWER,
        COLLECT_SIDE_FLOWER,
        FLOWER_TO_SHOOT,
        FLOWER_SHOOT_WAIT,
        TO_PRE_PARK,

        // Special case
        TO_MIDDLE,
        TIP_TO_HIVE_SHOT,
        TIP_WAIT,
        TIP_ALIGN_FLOWER,
        TIP_COLLECT_SIDE_FLOWER,
        TIP_TO_SECOND_LAUNCH,
        SECOND_LAUNCH_WAIT,
        TIP_COLLECT_FLOWER,

        // Shared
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

    private void drive(State newState, Pose from, Pose to, double timeout) {
        followPath(newState, turningLine(from, to), timeout);
    }

    private void startWait(State newState) {
        state = newState;
        waitTimer.reset();
    }

    private boolean pathDone() {
        return !follower.isBusy() || pathTimer.seconds() >= pathTimeout;
    }

    private boolean waited(double seconds) {
        return waitTimer.seconds() >= seconds;
    }

    // True once the heading is within 3 degrees of the target
    private boolean facing(Pose target) {
        double error = Math.IEEEremainder(target.heading() - follower.pose().heading(), 2 * Math.PI);
        return Math.abs(error) < Math.toRadians(3);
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
        resetRuntime();
        followPath(State.PEN_PATH, penPath(), PEN_TIMEOUT);
    }

    @Override
    public void loop() {
        // Refresh all hub sensor/encoder data once at the start of the loop
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

        follower.update();

        switch (state) {
            case PEN_PATH:
                if (pathDone()) {
                    // turn where the robot is now, instead of driving to a set point
                    follower.hold(poseFactory.of(follower.pose().x(), follower.pose().y(), 90));
                    startWait(State.TURN_AROUND);
                }
                break;

            case TURN_AROUND:
                if (facing(turned) || waited(TURN_TIMEOUT)) {
                    startWait(State.WAIT_FOR_HIVE); // tag decision happens facing 90
                }
                break;

            case WAIT_FOR_HIVE:
                if (waited(HIVE_WAIT_SECONDS)) {
                    if (utils.HiveUp()) {
                        // flower intake here
                        drive(State.COLLECT_FLOWER, turned, CollectFlower, SHORT_TIMEOUT);
                    } else {
                        drive(State.TO_MIDDLE, turned, MiddleZone, MEDIUM_TIMEOUT);
                    }
                }
                break;

            // ---------- Traditional route ----------
            case COLLECT_FLOWER:
                if (pathDone()) {
                    drive(State.TO_HIVE_SHOT, CollectFlower, HiveUpShot, CROSS_FIELD_TIMEOUT);
                }
                break;

            case TO_HIVE_SHOT:
                if (pathDone()) {
                    // hive up shot here
                    startWait(State.HIVE_SHOT_WAIT);
                }
                break;

            case HIVE_SHOT_WAIT:
                if (waited(HIVE_SHOT_DELAY)) {
                    drive(State.TO_ALIGN_GARDEN, HiveUpShot, AlignGarden, SHORT_TIMEOUT);
                }
                break;

            case TO_ALIGN_GARDEN:
                if (pathDone()) {
                    // garden intake on
                    drive(State.COLLECT_GARDEN, AlignGarden, CollectGarden, MEDIUM_TIMEOUT);
                }
                break;

            case COLLECT_GARDEN:
                if (pathDone()) {
                    drive(State.GARDEN_TO_SHOOT, CollectGarden, MoveBackToShoot, MEDIUM_TIMEOUT);
                }
                break;

            case GARDEN_TO_SHOOT:
                if (pathDone()) {
                    // shoot here
                    startWait(State.GARDEN_SHOOT_WAIT);
                }
                break;

            case GARDEN_SHOOT_WAIT:
                if (waited(SHOOT_SECONDS)) {
                    drive(State.TO_ALIGN_FLOWER, MoveBackToShoot, AlignFlower, MEDIUM_TIMEOUT);
                }
                break;

            case TO_ALIGN_FLOWER:
                if (pathDone()) {
                    // flower intake on
                    drive(State.COLLECT_SIDE_FLOWER, AlignFlower, Collectflower, SHORT_TIMEOUT);
                }
                break;

            case COLLECT_SIDE_FLOWER:
                if (pathDone()) {
                    drive(State.FLOWER_TO_SHOOT, Collectflower, MoveBackToShoot, MEDIUM_TIMEOUT);
                }
                break;

            case FLOWER_TO_SHOOT:
                if (pathDone()) {
                    // shoot here
                    startWait(State.FLOWER_SHOOT_WAIT);
                }
                break;

            case FLOWER_SHOOT_WAIT:
                if (waited(SHOOT_SECONDS)) {
                    drive(State.TO_PRE_PARK, MoveBackToShoot, PrePark, CROSS_FIELD_TIMEOUT);
                }
                break;

            case TO_PRE_PARK:
                if (pathDone()) {
                    drive(State.PARK, PrePark, Park, PARK_TIMEOUT);
                }
                break;

            // ---------- Special case ----------
            case TO_MIDDLE:
                if (pathDone()) {
                    drive(State.TIP_TO_HIVE_SHOT, MiddleZone, HiveUpShot, CROSS_FIELD_TIMEOUT);
                }
                break;

            case TIP_TO_HIVE_SHOT:
                if (pathDone()) {
                    // do da hive tip here
                    startWait(State.TIP_WAIT);
                }
                break;

            case TIP_WAIT:
                if (waited(HIVE_SHOT_DELAY)) {
                    drive(State.TIP_ALIGN_FLOWER, HiveUpShot, AlignFlower, MEDIUM_TIMEOUT);
                }
                break;

            case TIP_ALIGN_FLOWER:
                if (pathDone()) {
                    // flower intake on
                    drive(State.TIP_COLLECT_SIDE_FLOWER, AlignFlower, Collectflower, SHORT_TIMEOUT);
                }
                break;

            case TIP_COLLECT_SIDE_FLOWER:
                if (pathDone()) {
                    drive(State.TIP_TO_SECOND_LAUNCH, Collectflower, SecondLaunch, CROSS_FIELD_TIMEOUT);
                }
                break;

            case TIP_TO_SECOND_LAUNCH:
                if (pathDone()) {
                    // second launch here
                    startWait(State.SECOND_LAUNCH_WAIT);
                }
                break;

            case SECOND_LAUNCH_WAIT:
                if (waited(SHOOT_SECONDS)) {
                    drive(State.TIP_COLLECT_FLOWER, SecondLaunch, CollectFlower, SHORT_TIMEOUT);
                }
                break;

            case TIP_COLLECT_FLOWER:
                if (pathDone()) {
                    drive(State.PARK, CollectFlower, Park, PARK_TIMEOUT);
                }
                break;

            // ---------- Shared ----------
            case PARK:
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