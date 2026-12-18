package org.firstinspires.ftc.teamcode.NewTeleops;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp
@Disabled
public class TeleopAbsolute extends OpMode {
    double forward, strafe, rotate, speed;
    double kP = 0.026;  // autotracking tune value

    private boolean initprevup = false;
    private boolean initprevdown = false;
    boolean Undertempo;

    private double HIVE_X_IN = 0;
    private double HIVE_Y_IN = 0;

    // Declare the Pedro Pathing Follower
    private Follower follower;
    UtilitiesAbsolute utils = new UtilitiesAbsolute();

    @Override
    public void init() {
        // Initialize the Follower and start teleop drive mode
        follower = Constants.create(hardwareMap);
        utils.init(hardwareMap, "FALSE");

        // utils.SetGate(0.07);
        // utils.SetSweep(0.1);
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
    public void loop() {
        follower.update();
        Pose currentPose = follower.pose();

        forward = gamepad1.left_stick_y;
        strafe  =  gamepad1.left_stick_x;
        rotate  =  gamepad1.right_stick_x;
        speed   =  1.0; // full speed default
        int tagId = utils.getDetectedTagId();

        if (tagId == 34 || tagId == 35 || tagId == 36 || tagId == 37) {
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
        }

        utils.OdometryTracking(HIVE_X_IN,HIVE_Y_IN);
        utils.drive(forward, strafe, rotate, speed);




        // 5. Telemetry updates
        double[] reading = utils.OdometryTracking(HIVE_X_IN,HIVE_Y_IN);
        telemetry.addData("Pose (X, Y, Heading)", "%.2f, %.2f, %.2f", reading[0], reading[1], reading[2]);
        telemetry.addData("Robot X", currentPose.x());
        telemetry.addData("Robot Y", currentPose.y());
        telemetry.addData("Heading (Deg)", Math.toDegrees(currentPose.heading()));
        telemetry.addData("Actual Velocity", utils.getTurretVelocity());
        telemetry.update();
    }

    @Override
    public void stop() {

    }
} // End of class