package org.firstinspires.ftc.teamcode.Teleops;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

@TeleOp

public class TeleopEnhanced extends OpMode {
    double forward, strafe, rotate, speed;
    double kP = 0.026; // autotracking tune value
    double kP_O = 0.011;
    private boolean initprevup = false;
    private boolean UseOdometry = true;
    private boolean initprevdown = false;
    private boolean slingerReachedForShot = false;
    boolean lastUp = false;
    boolean lastDown = false;
    boolean lastLeft = false;
    boolean lastRight = false;
    double Velocity;
    boolean Undertempo;
    double gateOpenPos = 0.75;
    double gateClosePos = 0.08;





    private double HIVE_X_IN = 0;
    private double HIVE_Y_IN = 0;

    // flower red: (58,83)
    // garden red: (58,53)
    // blue flower: (83,58)
    // blue garden: (83,83)

    UtilitiesEnhanced utils = new UtilitiesEnhanced();

    @Override
    public void init() {
        utils.init(hardwareMap, "FALSE");

        // utils.SetGate(0.07);
        utils.SetGate(gateClosePos);
        utils.SetSweep(0.095);
    }

    @Override
    public void init_loop() {
        boolean upPressed = gamepad1.dpad_up && !initprevup;
        boolean downPressed = gamepad1.dpad_down && !initprevdown;

        // select alliance color menu in init
        initprevup = gamepad1.dpad_up;
        initprevdown = gamepad1.dpad_down;
        String selection;
        telemetry.addLine("IMPORTANT");
        telemetry.addLine("SELECT ALLIANCE COLOR:");
        telemetry.addLine("\n---> DPAD_UP = RED");
        telemetry.addLine("---> DPAD_DOWN = BLUE");
        if (utils.getCurrentPipeline() == 2) {
            utils.setBlinkinPattern(RevBlinkinLedDriver.BlinkinPattern.RED);
            selection = "RED";
            HIVE_X_IN = 57;
            HIVE_Y_IN = 70;
        } else {
            utils.setBlinkinPattern(RevBlinkinLedDriver.BlinkinPattern.BLUE);
            selection = "BLUE";
            HIVE_X_IN = 85;
            HIVE_Y_IN = 70;
        }

        telemetry.addData("\nCURRENT SELECTION:", selection);
        telemetry.update();
        utils.updatePipelineMenu(upPressed, downPressed);
    }

    public void AlignToHive() {
        if (utils.IsAligned()) {
            rotate = 0.0;
        } else {
            if (utils.TX() == 0) {
                rotate = gamepad1.right_stick_x * 2.25;
            } else {
                rotate = utils.TX() * kP;
            }

            rotate = Math.max(-0.4, Math.min(0.4, rotate));
        }
    }

    public void AlignWithOdometry() {
        double[] reading = utils.OdometryTracking(HIVE_X_IN, HIVE_Y_IN);
        double turnErrorDeg = reading[3];

        if (utils.IsAligned()) {
            rotate = 0.0;
        } else if (utils.LimelightBlind()) {
            rotate = Math.max(-1.0, Math.min(1.0, turnErrorDeg * kP_O));
        } else {
            AlignToHive();
            return;
        }

    }

    @Override
    public void start() {
        //utils.SetShooterVelocity(1450); // Turret power
    }

    @Override
    public void loop() {

        double x = utils.GetDistance();
        forward = gamepad1.left_stick_y;
        strafe  = gamepad1.left_stick_x;
        rotate  = gamepad1.right_stick_x;
        speed   = 1.0; // full speed default
        // flower red: (58,83)
        // garden red: (58,53)
        // flower blue: (83,58)
        // garden blue: (83,83)
        int tagId = utils.getDetectedTagId();

        /*if (tagId == 34 || tagId == 35 || tagId == 36 || tagId == 37) {
            HIVE_X_IN = 58; // flower red: (58,83)
            HIVE_Y_IN = 83;
        } else if(tagId == 30 || tagId == 31 || tagId == 32 || tagId == 33) {
            HIVE_X_IN = 58; // garden red: (58,83)
            HIVE_Y_IN = 49; //  53
        } else if(tagId == 42 || tagId == 43 || tagId == 44 || tagId == 45) {
            HIVE_X_IN = 83; // flower blue: (58,83)
            HIVE_Y_IN = 58;
        }else if(tagId == 38 || tagId == 39 || tagId == 40 || tagId == 41) {
            HIVE_X_IN = 83; // garden blue: (58,83)
            HIVE_Y_IN = 83;
        }*/

        if (!Double.isNaN(x) && x > 0) {
            Velocity = Range.clip(
                    (0.0255264) * x * x * x * x
                            - 3.66515 * x * x * x
                            + 196.41257 * x * x
                            - 4653.25326 * x
                            + 42541.8995,
                    1430, 1500
            );

            Velocity += 40; // change equations
            //utils.SetShooterVelocity(Velocity); // Turret power
        }

        if(utils.HoldingFourPollen()) {
            utils.setBlinkinPattern(RevBlinkinLedDriver.BlinkinPattern.GREEN);
        } else{utils.setBlinkinPattern(RevBlinkinLedDriver.BlinkinPattern.RED);}

        if (gamepad1.aWasPressed()) {
            utils.setOdometryPose(0,0,0);
        }
        if (gamepad1.right_trigger > 0.1) { // outtake / auto-align takes priority over other mechanism buttons
            // utils.SetGate(0.74);

            //utils.SetGate(0.69);
            AlignToHive();
            //AlignWithOdometry();
            utils.SetGate(gateOpenPos);
            utils.SetShooterVelocity(Velocity);




            if (utils.SlingerUp()) {
                slingerReachedForShot = true;


            }

            if (!slingerReachedForShot) {
                utils.Setintake(0.0, -0.1);
                utils.SetFeeder(-0.8);
            } else if ((utils.IsAligned() && utils.isTurretAtSpeed(Velocity)) || gamepad1.left_trigger > 0.1) {
                utils.Setintake(0.7, 0.9); // shooting speed adjust
                utils.SetFeeder(1.0);
            } else {
                utils.Setintake(0.0, 0.0);
                utils.SetFeeder(0.0);
            }

        } else {
            slingerReachedForShot = false;

            if (gamepad1.right_bumper || gamepad2.right_bumper) {
                utils.SetSweep(0.92);
                utils.Setintake(0.7, 0.36);
                utils.SetFeeder(0.0);
                // utils.SetGate(0.035);
                utils.SetGate(gateClosePos);

            } else if (gamepad1.left_trigger > 0.1 || gamepad2.left_trigger > 0.1) { // intake
                utils.Setintake(0.7, 0.36);
                utils.SetFeeder(0.0);
                utils.SetGate(gateClosePos);
                utils.SetSweep(0.07);
            } else if (gamepad1.left_bumper || gamepad2.right_trigger > 0.1) {
                utils.Setintake(-0.5, -0.5);
                utils.SetFeeder(-1.0);
                utils.SetGate(gateClosePos);
                utils.SetSweep(0.07);
            }else {
                utils.Setintake(0.0, 0.0);
                utils.SetShooterVelocity(0.0);
                utils.SetFeeder(-0.1);
                utils.SetGate(gateClosePos);
                utils.SetSweep(0.07);
            }
        }
        // D-Pad Up / Down adjusts the value
        if (gamepad1.dpad_up && !lastUp) {
            kP_O += 0.001;
        }
        if (gamepad1.dpad_down && !lastDown) {
            kP_O -= 0.001;
        }

        // Save button states for the next loop
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastRight = gamepad1.dpad_right;
        lastLeft = gamepad1.dpad_left;

        // Print to Driver Station
        telemetry.addData("Tuned Value", "%.4f", kP_O);

        utils.drive(forward, strafe, rotate, speed);

        Undertempo = utils.getTurretVelocity() < Velocity;

        // Telemetry updates
        //telemetry.addData("tx:", utils.TX());
        //telemetry.addData("aligned?:", utils.IsAligned());
        //telemetry.addData("Using Odometry:", UseOdometry);
        //telemetry.addData("Commanded Velocity:", Velocity);
        //telemetry.addData("Actual Velocity", utils.getTurretVelocity());
        //telemetry.addData("Running low:", Undertempo)
        // ;
        double[] reading = utils.OdometryTracking(HIVE_X_IN,HIVE_Y_IN);
        telemetry.addData("Tag visible: ", utils.getDetectedTagId());
        telemetry.addData("Pose (X, Y, Heading)", "%.2f, %.2f, %.2f", reading[0], reading[1], reading[2]);
        telemetry.addData("turn error degrees:", reading[3]);
        telemetry.addData("target heading degrees", reading[4]);
        telemetry.update();

    }

    @Override
    public void stop() {
        utils.Setintake(0, 0);
        utils.SetGate(gateClosePos);
    }
} // End of class