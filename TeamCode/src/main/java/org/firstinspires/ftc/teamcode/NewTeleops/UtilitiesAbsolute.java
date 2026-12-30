package org.firstinspires.ftc.teamcode.NewTeleops;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

public class UtilitiesAbsolute {

    private DcMotor FrontLeft, FrontRight, BackLeft, BackRight, Intake, Transfer;
    private CRServo HFeeder1, HFeeder2;
    private DcMotorEx Shooter1, Shooter2;
    private TouchSensor FireReady;

    private RevBlinkinLedDriver blinkin;
    private DistanceSensor distanceSensor;
    private ServoImplEx TurretServo1,TurretServo2;
    private Servo Gate, FlowerIntake;
    private ElapsedTime driveTimer = new ElapsedTime();

    private ElapsedTime DistanceTimer = new ElapsedTime();

    private static final double TURRET_MAX_DEG_PER_SEC = 180.0; // lower = gentler
    private final com.qualcomm.robotcore.util.ElapsedTime turretTimer =
            new com.qualcomm.robotcore.util.ElapsedTime();
    private double turretTargetDeg = 0.0;   // where we want to go
    private double turretCommandDeg = 0.0;  // what the servos were last told (0 = 0.5)
    private boolean detection = false;


    private Limelight3A limelight;
    int currentPipeline = 2; // 2 = red
    private final double DEAD_ZONE_DEG = 4.0;

    private double KP = 0.025; //limelight vision tracking tuning-constant

    // --- Pinpoint odometry & relative tag tracking state ---
    private GoBildaPinpointDriver pinpoint;

    private RevBlinkinLedDriver.BlinkinPattern currentPattern =
            RevBlinkinLedDriver.BlinkinPattern.RAINBOW_RAINBOW_PALETTE;

    public void init(HardwareMap hwMap, String autoState) {
        FrontLeft = hwMap.get(DcMotor.class, "front_left");
        FrontRight = hwMap.get(DcMotor.class, "front_right");
        BackLeft = hwMap.get(DcMotor.class, "back_left");
        BackRight = hwMap.get(DcMotor.class, "back_right");
        Intake = hwMap.get(DcMotor.class, "Intake");
        Transfer = hwMap.get(DcMotor.class, "Transfer");

        Shooter1 = hwMap.get(DcMotorEx.class, "Shooter1");
        Shooter2 = hwMap.get(DcMotorEx.class, "Shooter2");

        //FireReady = hwMap.get(TouchSensor.class, "FireReady");
        distanceSensor = hwMap.get(DistanceSensor.class, "DistanceSensor");


        blinkin = hwMap.get(RevBlinkinLedDriver.class, "blinkin");
        // blinkin.setPattern(RevBlinkinLedDriver.BlinkinPattern.RAINBOW_RAINBOW_PALETTE);

        PIDFCoefficients pidfCoefficients =
                new PIDFCoefficients(88, 0, 0, 13.4);
        Shooter1.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        Shooter2.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        Shooter1.setDirection(DcMotor.Direction.FORWARD);
        Shooter2.setDirection(DcMotor.Direction.FORWARD);
        //-----------------------------------------------------------

        Gate = hwMap.get(Servo.class, "Gate");
        FlowerIntake = hwMap.get(Servo.class, "FlowerIntake");
        TurretServo1 = hwMap.get(ServoImplEx.class, "TurretServo1");
        TurretServo1.setPwmRange(new PwmControl.PwmRange(500, 2500));

        TurretServo2 = hwMap.get(ServoImplEx.class, "TurretServo2");
        TurretServo2.setPwmRange(new PwmControl.PwmRange(500, 2500));

        TurretServo2.setDirection(ServoImplEx.Direction.REVERSE);


        //-----------------------------------------------------------
       // HFeeder1 = hwMap.get(CRServo.class, "Hfeeder1");
        //HFeeder2 = hwMap.get(CRServo.class, "Hfeeder2");
        //-----------------------------------------------------------

        limelight = hwMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(currentPipeline);
        limelight.start();
        //-----------------------------------------------------------

        FrontRight.setDirection(DcMotor.Direction.REVERSE);
        BackRight.setDirection(DcMotor.Direction.REVERSE);
        FrontLeft.setDirection(DcMotor.Direction.REVERSE);
        BackLeft.setDirection(DcMotor.Direction.REVERSE);


        FrontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        FrontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BackLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BackRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        Shooter1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Shooter2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        FrontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FrontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BackLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BackRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        Shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        Shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Initialize Pinpoint odometry from Constants
        initOdometry(hwMap);

        driveTimer.reset();
    }

    public void setBlinkinPattern(RevBlinkinLedDriver.BlinkinPattern newPattern) {
        if (blinkin != null && newPattern != null && newPattern != currentPattern) {
            blinkin.setPattern(newPattern);
            currentPattern = newPattern;
        }
    }

    /**
     * Configures the goBILDA Pinpoint driver from Constants.localizerConfig.
     */
    public void initOdometry(HardwareMap hwMap) {
        pinpoint = hwMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        pinpoint.setOffsets(
                Constants.localizerConfig.xPodOffset.get(),
                Constants.localizerConfig.yPodOffset.get(),
                Constants.localizerConfig.offsetUnits.get()
        );
        pinpoint.setEncoderResolution(Constants.localizerConfig.podType.get());
        pinpoint.setEncoderDirections(
                Constants.localizerConfig.xPodDirection.get(),
                Constants.localizerConfig.yPodDirection.get()
        );
        pinpoint.resetPosAndIMU();
        pinpoint.update();
    }

    public void drive(double forward, double strafe, double rotate, double speed) {
        double FrontLeftPower = forward - strafe - rotate;
        double FrontRightPower = forward + strafe + rotate;
        double BackLeftPower = forward + strafe - rotate;
        double BackRightPower = forward - strafe + rotate;

        double maxPower = speed;
        double maxSpeed = speed;

        maxPower = Math.max(maxPower, Math.abs(FrontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(FrontRightPower));
        maxPower = Math.max(maxPower, Math.abs(BackLeftPower));
        maxPower = Math.max(maxPower, Math.abs(BackRightPower));

        FrontLeft.setPower(maxSpeed * FrontLeftPower / maxPower);
        FrontRight.setPower(maxSpeed * FrontRightPower / maxPower);
        BackLeft.setPower(maxSpeed * BackLeftPower / maxPower);
        BackRight.setPower(maxSpeed * BackRightPower / maxPower);
    }

    public boolean HiveUp() {
        LLResult result = (limelight != null) ? limelight.getLatestResult() : null;
        return result != null && result.isValid();
    }

    public boolean IsAligned() {
        LLResult result = (limelight != null) ? limelight.getLatestResult() : null;
        if (result == null || !result.isValid()) {
            return false;
        }
        double tx = result.getTx();
        return Math.abs(tx) < DEAD_ZONE_DEG;
    }

    public double TX() {
        LLResult result = (limelight != null) ? limelight.getLatestResult() : null;
        if (result == null || !result.isValid()) {
            return 0.0;
        }
        return result.getTx();
    }

    public void updatePipelineMenu(boolean dpadUp, boolean dpadDown) {
        int selectedPipeline = currentPipeline;

        if (dpadUp) {
            selectedPipeline = 2;
        } else if (dpadDown) {
            selectedPipeline = 3;
        }

        if (selectedPipeline != currentPipeline) {
            currentPipeline = selectedPipeline;
            if (limelight != null) {
                limelight.pipelineSwitch(currentPipeline);
            }
        }
    }

    public double TurretServoPosition() {
        return TurretServo1.getPosition();
    }

    public int getCurrentPipeline() {
        if (currentPipeline == 2) {
            return 2;
        } else if (currentPipeline == 3) {
            return 3;
        }
        return -1;
    }

    public boolean isTurretAtSpeed(double velocity) {
        return Math.abs(getTurretVelocity() - velocity) < 40;
    }

    public double getTurretVelocity() {
        return Shooter1.getVelocity();
    }

    public void SetShooterVelocity(double velocity) {
        Shooter1.setVelocity(velocity);
        Shooter2.setVelocity(velocity);
    }


    public void SetIntake(double intake, double transfer) {
        Intake.setPower(intake);
        Transfer.setPower(transfer);
    }

    public int getDetectedTagId() {
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
            if (fiducials != null && !fiducials.isEmpty()) {
                return fiducials.get(0).getFiducialId();
            }
        }
        return -1;
    }

    public void setGate(double pos) {
        Gate.setPosition(pos);
    }

    public double GetDistance() {
        Pose2D pose = pinpoint.getPosition();

        double x1 = pose.getX(DistanceUnit.INCH);
        double y1 = pose.getY(DistanceUnit.INCH);

        double x2 = 57.21;
        double y2 = 72;

        return Math.hypot(x2 - x1, y2 - y1);
    }




    public void setFlowerIntake(double pos) {
        FlowerIntake.setPosition(pos);
    }
    public void SetTurretAngle(double pos) {
        TurretServo1.setPosition(pos);
        TurretServo2.setPosition(pos);
    }
    public boolean HoldingFourPollen() {
        double dist = distanceSensor.getDistance(DistanceUnit.INCH);

        if (dist < 4) {
            if (!detection) {
                DistanceTimer.reset();
                detection = true;
            }

            if (DistanceTimer.seconds() > 0.25) {
                return true;
            }
        } else {
            detection = false; // Reset when the distance is no longer < 6.5
        }

        return false;
    }
    public void VisionTracking() {
        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            return; // hold last position
        }
        if (Math.abs(result.getTx()) > 1.0) { // more than one degree off
            double AngleOffset = result.getTx(); // do negative result.tx to flip
            double servoAngle = 4.0 * AngleOffset;
            servoAngle /= 1800.00;
            servoAngle = TurretServo1.getPosition() + (servoAngle * KP);

            servoAngle = Math.max(0.2, Math.min(1.0, servoAngle));

            SetTurretAngle(servoAngle);

        }
    }

    public double GetSpeed() {
        pinpoint.update();

        double vx = pinpoint.getVelX(DistanceUnit.INCH);
        double vy = pinpoint.getVelY(DistanceUnit.INCH);

        return Math.hypot(vx, vy);
    }

    public double[] OdometryTracking(double HiveX, double HiveY) {
        if (pinpoint == null) {
            return new double[]{0.0, 0.0, 0.0, 0.0};
        }

        pinpoint.update();
        Pose2D pose = pinpoint.getPosition();

        double x = pose.getX(DistanceUnit.INCH);
        double y = pose.getY(DistanceUnit.INCH);
        double dx = HiveX - x;
        double dy = HiveY - y;
        double hd = AngleUnit.normalizeDegrees(pose.getHeading(AngleUnit.DEGREES));

        double targetHeadingDeg = Math.toDegrees(Math.atan2(dy, dx));

        // flip the sign here if the turret turns the wrong way
        double turretDeg = AngleUnit.normalizeDegrees(targetHeadingDeg - hd);

        // servo range 0.2 to 1.0 = -135 to 225 degrees of turret
        if (turretDeg < -135.0) {
            turretDeg += 360.0;
        }

        // Time since last loop, capped so a pause can't cause a big jump
        double dt = Math.min(turretTimer.seconds(), 0.05);
        turretTimer.reset();

        if (TurretServo1 != null && TurretServo2 != null) {
            double change = Math.abs(turretDeg - turretTargetDeg);

            // ignore noise, and don't spin all the way around for a slight overshoot
            if (change >= DEAD_ZONE_DEG && change <= 340.0) {
                turretTargetDeg = turretDeg;
            }

            // Slew rate limit: take a small step toward the target each loop
            double maxStep = TURRET_MAX_DEG_PER_SEC * dt;
            double step = Math.max(-maxStep, Math.min(maxStep, turretTargetDeg - turretCommandDeg));
            turretCommandDeg += step;

            SetTurretAngle(0.5 + turretCommandDeg / 450.0);
        }

        return new double[]{x, y, hd, turretDeg};
    }
    public void setOdometryPose(double xInches, double yInches, double headingDegrees) {
        if (pinpoint == null) {
            return;
        }
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, xInches, yInches, AngleUnit.DEGREES, headingDegrees));
        pinpoint.update();
    }

} // End of class