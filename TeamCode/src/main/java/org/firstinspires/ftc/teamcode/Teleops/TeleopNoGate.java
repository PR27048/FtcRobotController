package org.firstinspires.ftc.teamcode.Teleops;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

/*
 * NO GATE TEST VERSION of TeleopEnhanced (take the gate plate off the robot).
 *  - the gate servo is never moved
 *  - the feeder is the gate: feeding starts once the shooter is at speed and then keeps going
 *    while the trigger is held (SlingerUp is the gate's sensor, so it can't be used without the gate)
 *  - the feeder turns slowly backwards (FEEDER_HOLD) whenever it is not feeding, to keep the top
 *    pollen away from the always-spinning flywheel
 */
@Disabled
@TeleOp(name = "TeleopNoGate")
public class TeleopNoGate extends OpMode {
    double forward, strafe, rotate, speed;
    double kP = 0.026; // autotracking tune value

    static final double SHOOTER_SPEED = 1450;   // shooter speed until the Limelight gives a distance
    static final double FEEDER_HOLD = -0.15;    // feeder slowly backwards to hold pollen off the flywheel (0 = off, more negative = holds harder)

    private boolean initprevup = false;
    private boolean prevA = false;
    private boolean UseOdometry = true;
    private boolean initprevdown = false;
    private boolean readyForShot = false;       // set once the shooter reaches speed, stays set while the trigger is held
    double Velocity = SHOOTER_SPEED;            // starts at the real shooter speed so "at speed" works before the hive is seen
    boolean Undertempo;

    UtilitiesEnhanced utils = new UtilitiesEnhanced();
    UtilitiesEnhanced.RelativeTagEstimate tagEstimate;

    @Override
    public void init() {
        utils.init(hardwareMap, "FALSE");

        utils.SetSweep(0.08);
        utils.SetFeeder(0.0);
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
        } else {
            utils.setBlinkinPattern(RevBlinkinLedDriver.BlinkinPattern.BLUE);
            selection = "BLUE";
        }

        telemetry.addData("\nCURRENT SELECTION:", selection);
        telemetry.update();
        utils.updatePipelineMenu(upPressed, downPressed);
    }

    public void AlignToHive() {
        if (utils.IsAligned()) {
            rotate = 0.0;
            return;
        }

        if (utils.HiveUp()) {
            rotate = utils.TX() * kP;
        } else if (tagEstimate != null && tagEstimate.valid && UseOdometry) {
            // Limelight lost sight: steer using odometry-tracked bearing to tag
            // Flip sign here if your chassis turns the opposite direction
            rotate = -tagEstimate.tagBearingDeg * kP;
        } else {
            rotate = gamepad1.right_stick_x * 2.25;
        }

        rotate = Range.clip(rotate, -0.4, 0.4);
    }

    @Override
    public void start() {
        utils.SetShooterVelocity(SHOOTER_SPEED); // Turret power
    }

    @Override
    public void loop() {
        // Update Pinpoint odometry & relative tag tracking once per loop
        tagEstimate = utils.updateRelativeTagTracking();

        boolean aPressed = gamepad1.a || gamepad2.a;
        if (aPressed && !prevA) {
            UseOdometry = !UseOdometry;
        }
        prevA = aPressed;

        double x = utils.GetDistance();
        if (x <= 0.0 && tagEstimate != null && tagEstimate.valid) {
            x = tagEstimate.tagDistance;
        }

        forward = gamepad1.left_stick_y;
        strafe  = gamepad1.left_stick_x;
        rotate  = gamepad1.right_stick_x;
        speed   = 1.0; // full speed default

        if (!Double.isNaN(x) && x > 0) {
            Velocity = Range.clip(
                    (0.0255264) * x * x * x * x
                            - 3.66515 * x * x * x
                            + 196.41257 * x * x
                            - 4653.25326 * x
                            + 42541.8995,
                    1430, 1500
            );

            Velocity += 20; // change equations
            utils.SetShooterVelocity(Velocity); // Turret power
        }

        boolean shooterReady = utils.isTurretAtSpeed(Velocity);

        if (utils.IsAligned() && shooterReady) {
            utils.setBlinkinPattern(RevBlinkinLedDriver.BlinkinPattern.GREEN);
        } else {
            utils.setBlinkinPattern(RevBlinkinLedDriver.BlinkinPattern.RED);
        }

        if (gamepad1.right_trigger > 0.1) { // outtake / auto-align takes priority over other mechanism buttons
            AlignToHive();

            // Feeder acts as the gate: wait once for the shooter to reach speed, then keep feeding
            // while the trigger is held (speed dips after each pollen, the shooter PID recovers)
            if (shooterReady) {
                readyForShot = true;
            }

            // left trigger = shoot without waiting for alignment
            if (readyForShot && (utils.IsAligned() || gamepad1.left_trigger > 0.1)) {
                utils.Setintake(0.7, 0.36); // shooting speed adjust
                utils.SetFeeder(1.0);
            } else {
                utils.Setintake(0.0, 0.0);
                // not ready yet: hold pollen back. Ready but lost alignment: just pause
                utils.SetFeeder(readyForShot ? 0.0 : FEEDER_HOLD);
            }
        } else {
            readyForShot = false;

            if (gamepad1.right_bumper || gamepad2.right_bumper) {
                utils.SetSweep(0.92);
                utils.Setintake(0.7, 0.36);
                utils.SetFeeder(FEEDER_HOLD);
            } else if (gamepad1.left_trigger > 0.1 || gamepad2.left_trigger > 0.1) { // intake
                utils.Setintake(0.7, 0.36);
                utils.SetFeeder(FEEDER_HOLD);
                utils.SetSweep(0.07);
            } else if (gamepad1.left_bumper) { // reverse / unjam
                utils.Setintake(-0.5, -0.5);
                utils.SetFeeder(-1.0);
                utils.SetSweep(0.07);
            } else {
                utils.Setintake(0.0, 0.0);
                utils.SetFeeder(FEEDER_HOLD);
                utils.SetSweep(0.07);
            }
        }

        utils.drive(forward, strafe, rotate, speed);

        Undertempo = utils.getTurretVelocity() < Velocity;

        // Telemetry updates
        telemetry.addData("aligned?:", utils.IsAligned());
        telemetry.addData("Using Odometry:", UseOdometry);
        telemetry.addData("Shooter at speed:", shooterReady);
        telemetry.addData("Ready for shot:", readyForShot);
        telemetry.addData("Commanded Velocity:", Velocity);
        telemetry.addData("Actual Velocity", utils.getTurretVelocity());
        telemetry.addData("Running low:", Undertempo);
        telemetry.update();
    }

    @Override
    public void stop() {
        utils.Setintake(0, 0);
        utils.SetFeeder(0);
    }
} // End of class
