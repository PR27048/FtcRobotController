package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.TeleopsOLD.Utilities;
@Disabled
@Autonomous
public class leaveParkAuto extends LinearOpMode {

    Utilities robot = new Utilities();

    @Override
    public void runOpMode() {

        robot.init(hardwareMap, "auto");

        waitForStart();

        if (opModeIsActive()) {

            robot.drive(0.5, 0, 0, 0.5);

            sleep(1000);

            robot.drive(0, 0, 0, 0);
        }
    }
}