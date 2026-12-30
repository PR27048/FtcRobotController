package org.firstinspires.ftc.teamcode.NewTeleops;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp

public class TeleopAbsolute extends OpMode {
    double forward, strafe, rotate, speed;
    double kP = 0.026;  // autotracking tune value

    private boolean initprevup = false;
    private boolean initprevdown = false;
    boolean Undertempo;

    private double HIVE_X_IN = 0;
    private double HIVE_Y_IN = 0;

    // ---------- Straight drive assist ----------
    private static final double K_HEADING = 1.0;          // turn power per radian of error
    private static final double K_LINE = 0.05;            // drive power per inch off the line
    private static final double MAX_CORRECTION = 0.3;     // limit on each correction
    private static final double STICK_DEADBAND = 0.05;
    private static final double SETTLE_SECONDS = 0.25;    // wait after turning before locking
    private static final double NEW_LINE_ANGLE = Math.toRadians(10);

    private boolean assistOn = true;
    private final ElapsedTime sinceTurn = new ElapsedTime();
    private double targetHeading;
    private Pose anchor;       // where the current straight line started
    private double anchorDir;  // stick direction of that line
    // -------------------------------------------

    // Declare the Pedro Pathing Follower
    private Follower follower;
    UtilitiesAbsolute utils = new UtilitiesAbsolute();

    @Override
    public void init() {
        // Initialize the Follower and start teleop drive mode
        follower = Constants.create(hardwareMap);
        utils.init(hardwareMap, "FALSE");
    }

    @Override
    public void init_loop() {
        boolean upPressed = gamepad1.dpad_up && !initprevup;
        boolean downPressed = gamepad1.dpad_down && !initprevdown;

        // select alliance color menu in init
        initprevup = gamepad1.dpad_up;
        initprevdown = gamepad1.dpad_down;
        String selection = "";
        telemetry.addLine("Select Alliance Color:");
        telemetry.addLine("\n---> DPAD_UP = RED");
        telemetry.addLine("---> DPAD_DOWN = BLUE");
        if (utils.getCurrentPipeline() == 2) {
            selection = "RED";
        } else {
            selection = "BLUE";
        }

        telemetry.addData("\nCURRENT SELECTION:", selection);
        telemetry.update();
        utils.updatePipelineMenu(upPressed, downPressed);
    }

    @Override
    public void start() {
        //middle of hive so it points in the general vicinity
        HIVE_X_IN = 57.21;
        HIVE_Y_IN = 72;
        //utils.SetTurretAngle(0.5); //CENTER TURRET
        utils.setGate(0.2); //closed
        utils.setFlowerIntake(0.0); // up pos

        follower.update();
        targetHeading = follower.pose().heading();
        sinceTurn.reset();
    }

    @Override
    public void loop() {
        follower.update();
        Pose currentPose = follower.pose();

        forward = -gamepad1.left_stick_y;
        strafe  = -gamepad1.left_stick_x;
        rotate  = gamepad1.right_stick_x;
        speed   = 1.0; // full speed default
        int tagId = utils.getDetectedTagId();

        //if (tagId == 34 || tagId == 35 || tagId == 36 || tagId == 37 || tagId == 42 || tagId == 43 || tagId == 44 || tagId == 45) {
            HIVE_X_IN = 58; // flower red: (58,83)
            HIVE_Y_IN = 83;
       // } else if(tagId == 30 || tagId == 31 || tagId == 32 || tagId == 33 || tagId == 38 || tagId == 39 || tagId == 40 || tagId == 41) {
         //   HIVE_X_IN = 58; // garden red: (58,83)
           // HIVE_Y_IN = 49; //  53
       // }

       // utils.SetShooterVelocity(1550);


        //utils.VisionTracking();
        //utils.OdometryTracking(HIVE_X_IN,HIVE_Y_IN);

        // D-pad left turns the assist on and off
        if (gamepad1.dpadLeftWasPressed()) {
            assistOn = !assistOn;
        }
        applyStraightAssist(currentPose);

        utils.drive(forward, strafe, rotate, speed);

        if (gamepad1.right_trigger > 0.1) {
            utils.SetIntake(0.9, 1.0);
            utils.setGate(0.4); // gate back
            utils.setFlowerIntake(0.0);
            utils.setBlinkinPattern(RevBlinkinLedDriver.BlinkinPattern.GREEN);
        } else if (gamepad1.left_trigger > 0.1 || gamepad2.left_trigger > 0.1) {
            utils.SetIntake(0.9, 0.5);
            utils.setGate(0.2);
            utils.setFlowerIntake(0.0);
            utils.setBlinkinPattern(RevBlinkinLedDriver.BlinkinPattern.RED);
        } else if (gamepad1.left_bumper) {
            utils.SetIntake(0.7, 0.5);
            utils.setGate(0.2);
            utils.setFlowerIntake(0.45); // flower intake down
            utils.setBlinkinPattern(RevBlinkinLedDriver.BlinkinPattern.GREEN);
        } else if (gamepad1.right_bumper) {
            utils.SetIntake(-0.5,-0.5);
        }
            else {
            utils.SetIntake(0, 0);
            utils.setGate(0.2);
            utils.setFlowerIntake(0.0);
            utils.setBlinkinPattern(RevBlinkinLedDriver.BlinkinPattern.GREEN);
        }

        if (gamepad1.a) { //relocalization
            utils.setOdometryPose(34,80,0);
        }

        // 5. Telemetry updates
        double[] reading = utils.OdometryTracking(HIVE_X_IN,HIVE_Y_IN);
        telemetry.addData("Pose (X, Y, Heading)", "%.2f, %.2f, %.2f", reading[0], reading[1], reading[2]);

        telemetry.addData("Robot X", currentPose.x());
        telemetry.addData("Robot Y", currentPose.y());
        telemetry.addData("Heading (Deg)", Math.toDegrees(currentPose.heading()));
        telemetry.addData("Straight Assist", assistOn ? "ON" : "OFF");
        telemetry.addData("Actual Velocity", utils.getTurretVelocity());
        telemetry.addData("Distance:", "%.2f", utils.GetDistance());
        telemetry.addData("Robot Speed:", "%.2f", utils.GetSpeed());
        telemetry.addData("TurretServo Postition: ","%.2f", utils.TurretServoPosition());
        telemetry.update();
    }

    /**
     * Adjusts forward, strafe and rotate so the robot holds its heading and line.
     * Positive means forward, left and counterclockwise.
     */
    private void applyStraightAssist(Pose pose) {
        boolean turning = Math.abs(rotate) > STICK_DEADBAND;
        boolean moving = Math.hypot(forward, strafe) > STICK_DEADBAND;

        // Also pause while A resets the pose, so the jump isn't treated as drift
        if (turning || gamepad1.a) {
            sinceTurn.reset();
        }

        // Driver is in control: remember the heading, forget the old line
        if (!assistOn || !moving || sinceTurn.seconds() < SETTLE_SECONDS) {
            targetHeading = pose.heading();
            anchor = null;
            return;
        }

        // 1. Heading lock
        rotate = -clip(K_HEADING * wrap(targetHeading - pose.heading()));

        // 2. Line lock
        double dir = Math.atan2(strafe, forward);
        if (anchor == null || Math.abs(wrap(dir - anchorDir)) > NEW_LINE_ANGLE) {
            anchor = pose;
            anchorDir = dir;
        }

        // Inches to the left of the intended line
        double line = targetHeading + anchorDir;
        double off = -(pose.x() - anchor.x()) * Math.sin(line)
                + (pose.y() - anchor.y()) * Math.cos(line);
        double fix = clip(-K_LINE * off);

        forward -= fix * Math.sin(anchorDir);
        strafe  += fix * Math.cos(anchorDir);
    }

    // Keeps an angle between -180 and 180 degrees (in radians)
    private static double wrap(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    private static double clip(double value) {
        return Math.max(-MAX_CORRECTION, Math.min(MAX_CORRECTION, value));
    }

    @Override
    public void stop() {
        utils.SetIntake(0,0);
    }
} // End of class