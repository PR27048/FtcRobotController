package org.firstinspires.ftc.teamcode.Teleops;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
@Disabled
@TeleOp
public class DPTeleopEnhanced extends OpMode {
    double forward, strafe, rotate, speed;
    double kP = 0.026; // autotracking tune value

    private boolean initprevup = false;
    private boolean prevA = false;
    private boolean UseOdometry = true;
    private boolean initprevdown = false;
    private boolean slingerReachedForShot = false;
    double Velocity;

    // Gate protection
    // Tune GATE_OPEN / GATE_CLOSED on the robot: with the trigger held and released, the gate servo
    // must be quiet. If it hums or buzzes while not moving it is stalled against something - move the
    // value 0.01 at a time away from that end until it is quiet (and SlingerUp still triggers).
    static final double GATE_OPEN = 0.79;
    static final double GATE_CLOSED = 0.035;
    static final double GATE_CLOSE_DELAY = 0.3;     // s gate stays open after shooting so the last pollen clears
    static final double SLINGER_LOST_TIME = 0.2;    // s without SlingerUp before feeding stops (gate knocked shut)
    static final double INTAKE_TRANSFER = 0.36;     // transfer power while intaking, try 0.2 to push less on the closed gate

    private boolean wasShooting = false;
    private final ElapsedTime gateCloseTimer = new ElapsedTime();
    private final ElapsedTime slingerLostTimer = new ElapsedTime();
    boolean Undertempo;

    UtilitiesEnhanced utils = new UtilitiesEnhanced();
    UtilitiesEnhanced.RelativeTagEstimate tagEstimate;

    @Override
    public void init() {
        utils.init(hardwareMap, "FALSE");

        utils.SetGate(GATE_CLOSED);
        utils.SetSweep(0.08);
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
        utils.SetShooterVelocity(1450); // Turret power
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

        if(utils.IsAligned() && utils.isTurretAtSpeed(Velocity)) {
            utils.setBlinkinPattern(RevBlinkinLedDriver.BlinkinPattern.GREEN);
        } else {utils.setBlinkinPattern(RevBlinkinLedDriver.BlinkinPattern.RED);}

        if (gamepad1.right_trigger > 0.1) { // outtake / auto-align takes priority over other mechanism buttons
            AlignToHive();
            utils.SetGate(GATE_OPEN);
            wasShooting = true;

            // SlingerUp = gate confirmed open. If it goes away for SLINGER_LOST_TIME (gate knocked
            // partly shut), stop feeding so pollen is not pushed into the gate.
            if (utils.SlingerUp()) {
                slingerReachedForShot = true;
                slingerLostTimer.reset();
            } else if (slingerLostTimer.seconds() >= SLINGER_LOST_TIME) {
                slingerReachedForShot = false;
            }

            if (slingerReachedForShot && (utils.IsAligned() || gamepad1.left_trigger > 0.1) ) {
                utils.Setintake(0.7, 0.36); // shooting speed adjust
                utils.SetFeeder(1.0);
            } else {
                utils.Setintake(0.0, 0.0);
                utils.SetFeeder(0.0);
            }
        } else {
            slingerReachedForShot = false;

            // Just let go of the shoot trigger: stop feeding now, but keep the gate open a moment
            // so the last pollen clears instead of the gate closing onto it.
            if (wasShooting) {
                wasShooting = false;
                gateCloseTimer.reset();
            }

            if (gateCloseTimer.seconds() < GATE_CLOSE_DELAY) {
                utils.Setintake(0.0, 0.0);
                utils.SetFeeder(0.0);
                utils.SetGate(GATE_OPEN);
            } else if (gamepad1.right_bumper || gamepad2.right_bumper) {
                utils.SetSweep(0.92);
                utils.Setintake(0.7, INTAKE_TRANSFER);
                utils.SetFeeder(0.0);
                utils.SetGate(GATE_CLOSED);
            } else if (gamepad1.left_trigger > 0.1 || gamepad2.left_trigger > 0.1) { // intake
                utils.Setintake(0.7, INTAKE_TRANSFER);
                utils.SetFeeder(0.0);
                utils.SetGate(GATE_CLOSED);
                utils.SetSweep(0.07);
            } else if (gamepad1.left_bumper || gamepad2.right_trigger > 0.1) {
                utils.Setintake(-0.5, -0.5);
                utils.SetFeeder(-1.0);
                utils.SetGate(GATE_CLOSED);
                utils.SetSweep(0.07);
            }else {
                utils.Setintake(0.0, 0.0);
                utils.SetFeeder(0.0);
                utils.SetGate(GATE_CLOSED);
                utils.SetSweep(0.07);
            }
        }

        utils.drive(forward, strafe, rotate, speed);

        Undertempo = utils.getTurretVelocity() < Velocity;

        // Telemetry updates
        //telemetry.addData("tx:", utils.TX());
        telemetry.addData("aligned?:", utils.IsAligned());
        telemetry.addData("Using Odometry:", UseOdometry);
       // telemetry.addData("Distance:", x);
        //telemetry.addData("Tag Track Valid:", tagEstimate != null && tagEstimate.valid);
        //telemetry.addData("Fresh LL Lock:", tagEstimate != null && tagEstimate.fromFreshLimelight);
       /* if (tagEstimate != null && tagEstimate.valid) {
            telemetry.addData("Moved Fwd / Left (in):", "%.1f / %.1f",
                    tagEstimate.movedForward, tagEstimate.movedLeft);
            telemetry.addData("Moved Heading (deg):", "%.1f", tagEstimate.movedHeadingDeg);
            telemetry.addData("Tag Rel Fwd / Left (in):", "%.1f / %.1f",
                    tagEstimate.tagRelForward, tagEstimate.tagRelLeft);
            telemetry.addData("Tag Bearing (deg):", "%.1f", tagEstimate.tagBearingDeg);
        }*/
        telemetry.addData("Commanded Velocity:", Velocity);
        telemetry.addData("Actual Velocity", utils.getTurretVelocity());
        telemetry.addData("Running low:", Undertempo);
        telemetry.update();
    }

    @Override
    public void stop() {
        utils.Setintake(0, 0);
    }
} // End of class