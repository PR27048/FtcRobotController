package org.firstinspires.ftc.teamcode.TuningPrograms;

import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.NewTeleops.UtilitiesAbsolute;
import org.firstinspires.ftc.teamcode.TeleopsOLD.Utilities;
import org.firstinspires.ftc.teamcode.pedro.Constants;


@TeleOp
public class AFStuner extends OpMode {
    double forward, strafe, rotate, speed;
    double kP = 0.026;  // autotracking tune value
    private boolean prevDpadUp = false;
    private boolean prevDpadDown = false;
    private boolean prevDpadLeft = false;
    private boolean prevDpadRight = false;

    double Velocity = 0;
    double TransferSpeed = 0.36;

    double[] stepSizes = {50.0, 10.0, 1.0, 0.1, 0.01};
    int stepIndex = 1;

    private boolean initprevup = false;
    private boolean initprevdown = false;
    private Follower follower;

    private double lastDisplayedDistance = 0.0;
    private final double DEADBAND_THRESHOLD = 0.4;

    UtilitiesAbsolute utils = new UtilitiesAbsolute();

    @Override
    public void init() {
        utils.init(hardwareMap, "FALSE");
        follower = Constants.create(hardwareMap);
        utils.SetTurretAngle(0.5); //CENTER TURRET
        utils.setGate(0.2); //closed
        utils.setFlowerIntake(0.0); // up pos
        //utils.SetGate(0.035);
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

    public void start() {
        follower.update();

    }

    @Override
    public void loop() {
        forward = gamepad1.left_stick_y;
        strafe  = gamepad1.left_stick_x;
        rotate  = gamepad1.right_stick_x;
        speed   = 1.0; // full speed default
        utils.SetShooterVelocity(Velocity); // Turret ON

        utils.OdometryTracking(58,83);


        utils.drive(forward, strafe, rotate, speed);

        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        if (gamepad1.dpad_up && !prevDpadUp) {
            Velocity += stepSizes[stepIndex];
            utils.SetShooterVelocity(Velocity);
        }
        if (gamepad1.dpad_down && !prevDpadDown) {
            Velocity -= stepSizes[stepIndex];
            utils.SetShooterVelocity(Velocity);
        }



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
            utils.setOdometryPose(0,141.5,0);
        }

        // Clamp TransferSpeed between -1.0 and 1.0 to protect the motor
       // TransferSpeed = Math.max(-1.0, Math.min(1.0, TransferSpeed));

        prevDpadUp = gamepad1.dpad_up;
        prevDpadDown = gamepad1.dpad_down;
        prevDpadLeft = gamepad1.dpad_left;
        prevDpadRight = gamepad1.dpad_right;




        telemetry.addData("Distance(X):", "%.2f", utils.GetDistance());
        telemetry.addData("Velocity(Y):", Velocity);
        telemetry.addData("Actual Velocity(Y):", utils.getTurretVelocity());
        //telemetry.addData("Transfer Speed: ", TransferSpeed);
        telemetry.addData("Stepsize:", stepSizes[stepIndex]);
        telemetry.update();
    }

    @Override
    public void stop() {

    }
}