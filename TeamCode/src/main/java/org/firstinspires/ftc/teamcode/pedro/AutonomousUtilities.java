package org.firstinspires.ftc.teamcode.pedro;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.util.Range;

import com.qualcomm.hardware.rev.RevBlinkinLedDriver;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import com.qualcomm.robotcore.hardware.TouchSensor;

public class AutonomousUtilities {

    private DcMotor FrontLeft, FrontRight, BackLeft, BackRight, Intake, Transfer;
    private CRServo HFeeder1,HFeeder2;
    private DcMotorEx Shooter1, Shooter2;
    private TouchSensor FireReady;

    private Servo Feeder, FrontalSweep, TurretServo;
    private ElapsedTime driveTimer = new ElapsedTime();

    private Limelight3A limelight;
    int currentPipeline = 2; // 2 = red
    private final double DEAD_ZONE_DEG = 4.0;

    // =========================================================
    // AUTOMATIC SHOOTING ADDITIONS
    // =========================================================

    private static final double SHOT_SPEED_TOLERANCE = 40;
    private static final double SHOT_SETTLE_TIME = 0.25;
    private static final double SHOT_SPINUP_TIMEOUT = 1.5;
    private static final double SHOT_DIP = 80;
    private static final double SHOT_RECOVER_TIMEOUT = 0.75;
    private static final double SHOT_EMPTY_TIME = 1.2;
    private static final double SHOT_TIMEOUT = 4.5;
    private static final double SHOT_SPIN_DOWN = 0.3;

    private static final int POLLEN_PER_SHOT = 4;

    private static final int SHOT_IDLE = 0;
    private static final int SHOT_SPINUP = 1;
    private static final int SHOT_FEED = 2;
    private static final int SHOT_RECOVER = 3;
    private static final int SHOT_FINISH = 4;

    private RevBlinkinLedDriver blinkin;

    private RevBlinkinLedDriver.BlinkinPattern currentPattern =
            RevBlinkinLedDriver.BlinkinPattern.RAINBOW_RAINBOW_PALETTE;

    private int shotPhase = SHOT_IDLE;
    private int shotCount = 0;

    private double shotVelocity = 0;
    private double feedStartVelocity = 0;

    private final ElapsedTime phaseTimer = new ElapsedTime();
    private final ElapsedTime settleTimer = new ElapsedTime();
    private final ElapsedTime shotTotalTimer = new ElapsedTime();
    private final ElapsedTime lastShotTimer = new ElapsedTime();

    private boolean settling = false;

    // =========================================================
    // INITIALIZATION
    // =========================================================

    public void init(HardwareMap hwMap, String autoState ) {
        FrontLeft = hwMap.get(DcMotor.class, "front_left");
        FrontRight = hwMap.get(DcMotor.class, "front_right");
        BackLeft = hwMap.get(DcMotor.class, "back_left");
        BackRight = hwMap.get(DcMotor.class, "back_right");
        Intake = hwMap.get(DcMotor.class, "Intake");
        Transfer = hwMap.get(DcMotor.class, "Transfer");

        Shooter1 = hwMap.get(DcMotorEx.class, "Shooter1");
        Shooter2 = hwMap.get(DcMotorEx.class, "Shooter2");

        FireReady = hwMap.get(TouchSensor.class, "FireReady");

        PIDFCoefficients pidfCoefficients =
                new PIDFCoefficients(83, 0, 0, 13.699);

        Shooter1.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        Shooter2.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        Shooter1.setDirection(DcMotor.Direction.REVERSE);
        Shooter2.setDirection(DcMotor.Direction.REVERSE);

        Feeder = hwMap.get(Servo.class, "Feeder");
        FrontalSweep = hwMap.get(Servo.class, "FrontalSweep");

        HFeeder1 = hwMap.get(CRServo.class, "Hfeeder1");
        HFeeder2 = hwMap.get(CRServo.class, "Hfeeder2");

        limelight = hwMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(currentPipeline);
        limelight.start();

        FrontRight.setDirection(DcMotor.Direction.REVERSE);
        BackRight.setDirection(DcMotor.Direction.REVERSE);

        FrontLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        FrontRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        BackLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        BackRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        Shooter1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Shooter2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        FrontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FrontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BackLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BackRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        Shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        Shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Added LED initialization
        blinkin = hwMap.get(RevBlinkinLedDriver.class, "blinkin");

        driveTimer.reset();

    }

    // =========================================================
    // ORIGINAL UTILITIES METHODS
    // =========================================================

    public void drive(double forward, double strafe, double rotate, double speed) {
        double FrontLeftPower = forward - strafe - rotate;
        double FrontRightPower = forward + strafe + rotate;
        double BackLeftPower =  forward + strafe - rotate;
        double BackRightPower = forward -strafe + rotate;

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

    public void Setintake(double Intakespeed,double Transferspeed) {
        Intake.setPower(Intakespeed);
        Transfer.setPower(-Transferspeed);
    }

    public boolean SlingerUp() {
        return FireReady.isPressed();
    }

    public boolean HiveUp() {
        LLResult result = limelight.getLatestResult();

        if(result != null && result.isValid()) {
            return true;
        } else {
            return false;
        }
    }

    public boolean IsAligned() {
        LLResult result = limelight.getLatestResult();

        double tx = result.getTx();

        if(Math.abs(tx) < DEAD_ZONE_DEG && result.isValid()) {
            return true;
        } else {
            return false;
        }
    }

    public double TX() {
        LLResult result = limelight.getLatestResult();

        return result.getTx();
    }

    public void SetPipeline(int selection) {
        limelight.pipelineSwitch(selection);
    }

    public void updatePipelineMenu(boolean dpadUp, boolean dpadDown) {

        int selectedPipeline = currentPipeline;

        if (dpadUp) {
            selectedPipeline = 2;
        }
        else if (dpadDown) {
            selectedPipeline = 3;
        }

        if (selectedPipeline != currentPipeline) {
            currentPipeline = selectedPipeline;
            limelight.pipelineSwitch(currentPipeline);
        }
    }

    public int getCurrentPipeline() {
        if (currentPipeline == 2) {
            return 2;
        } else if (currentPipeline == 3) {
            return 3;
        }
        return -1;
    }

    public double GetDistance() {
        LLResult result = limelight.getLatestResult();
        double h1 = 6.5;
        double h2 = 50.25;
        double a1 = Math.toRadians(63.43);

        double ty = result.getTy();
        double a2 = Math.toRadians(ty);

        double distance = (h2 - h1) / Math.tan(a1 + a2);
        return distance;
    }

    public double yawerror() {
        LLResult result = limelight.getLatestResult();

        if (result != null && result.isValid()) {
            Pose3D botpose = result.getBotpose();

            double xOffset = botpose.getPosition().x;
            double yDistance = botpose.getPosition().y;

            double yawDegrees = botpose.getOrientation().getYaw();

            return yawDegrees;
        }
        return 0;
    }

    public void SetTurretPos(double pos) {
        TurretServo.setPosition(pos);
    }

    public double GetTurretPos() {
        return TurretServo.getPosition();
    }

    public boolean isTurretAtSpeed(double velocity) {
        return Math.abs(getTurretVelocity() - velocity) < 40;
    }

    public double getTurretVelocity() {
        return Shooter1.getVelocity();
    }

    public void SetFeeder(double power) {
        HFeeder1.setPower(power);
        HFeeder2.setPower(-power);
    }

    public void SetGate(double pos) {
        Feeder.setPosition(pos);
    }

    public void SetSweep(double pos) {
        FrontalSweep.setPosition(pos);
    }

    // Original manual shooter control is preserved
    public void SetShooterVelocity(double velocity) {
        Shooter1.setVelocity(velocity);
    }

    // =========================================================
    // NEW AUTOMATIC SHOOTING MECHANISM
    // =========================================================

    public void BeginShot(double fallbackVelocity) {
        shotVelocity = fallbackVelocity;
        shotCount = 0;
        settling = false;
        shotPhase = SHOT_SPINUP;
        phaseTimer.reset();
    }

    // Both shooter motors must be within tolerance
    public boolean ShootersAtSpeed(double velocity) {
        return Math.abs(Shooter1.getVelocity() - velocity) < SHOT_SPEED_TOLERANCE
                && Math.abs(Shooter2.getVelocity() - velocity) < SHOT_SPEED_TOLERANCE;
    }

    // Call every OpMode loop until this returns true
    public boolean UpdateShot() {

        if (shotPhase == SHOT_IDLE) {
            return true;
        }

        if (HiveUp()) {
            double x = GetDistance();

            if (!Double.isNaN(x) && x > 0) {
                shotVelocity = 1460;
            }
        }

        // Automatic shooting commands BOTH motors
        Shooter1.setVelocity(shotVelocity);
        Shooter2.setVelocity(shotVelocity);

        SetGate(0.74);

        double slowest = Math.min(Shooter1.getVelocity(), Shooter2.getVelocity());

        switch (shotPhase) {

            case SHOT_SPINUP:

                if (ShootersAtSpeed(shotVelocity)) {
                    if (!settling) {
                        settling = true;
                        settleTimer.reset();
                    }
                } else {
                    settling = false;
                }

                if ((settling && settleTimer.seconds() >= SHOT_SETTLE_TIME)
                        || phaseTimer.seconds() >= SHOT_SPINUP_TIMEOUT) {

                    shotTotalTimer.reset();
                    StartFeeding(slowest);
                }
                break;

            case SHOT_FEED:

                if (SlingerUp()) {
                    Setintake(0.7, 0.4);
                    SetFeeder(1.0);
                } else {
                    Setintake(0.0, 0.0);
                    SetFeeder(0.0);
                }

                if (feedStartVelocity - slowest > SHOT_DIP) {

                    shotCount++;

                    Setintake(0.0, 0.0);
                    SetFeeder(0.0);

                    shotPhase = SHOT_RECOVER;
                    phaseTimer.reset();

                } else if (lastShotTimer.seconds() >= SHOT_EMPTY_TIME
                        || shotTotalTimer.seconds() >= SHOT_TIMEOUT) {

                    FinishShot();
                }
                break;

            case SHOT_RECOVER:

                Setintake(0.0, 0.0);
                SetFeeder(0.0);

                if (shotCount >= POLLEN_PER_SHOT
                        || shotTotalTimer.seconds() >= SHOT_TIMEOUT) {

                    FinishShot();

                } else if (ShootersAtSpeed(shotVelocity)
                        || phaseTimer.seconds() >= SHOT_RECOVER_TIMEOUT) {

                    StartFeeding(slowest);
                }
                break;

            case SHOT_FINISH:

                Setintake(0.0, 0.0);
                SetFeeder(0.0);

                if (phaseTimer.seconds() >= SHOT_SPIN_DOWN) {
                    StopShooting();
                    return true;
                }
                break;
        }

        return false;
    }

    private void StartFeeding(double currentVelocity) {
        feedStartVelocity = currentVelocity;
        lastShotTimer.reset();
        shotPhase = SHOT_FEED;
        phaseTimer.reset();
    }

    private void FinishShot() {
        shotPhase = SHOT_FINISH;
        phaseTimer.reset();
    }

    public void StopShooting() {
        shotPhase = SHOT_IDLE;

        Setintake(0.0, 0.0);
        SetFeeder(0.0);
        SetGate(0.07);

        Shooter1.setVelocity(0);
        Shooter2.setVelocity(0);
    }

    public double GetShotVelocity() {
        return shotVelocity;
    }

    public int GetShotCount() {
        return shotCount;
    }

    // =========================================================
    // NEW LED CONTROL
    // =========================================================

    public void setBlinkinPattern(RevBlinkinLedDriver.BlinkinPattern newPattern) {
        if (blinkin != null && newPattern != null && newPattern != currentPattern) {
            blinkin.setPattern(newPattern);
            currentPattern = newPattern;
        }
    }

} //End of class
