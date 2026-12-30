package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.NewTeleops.UtilitiesAbsolute;

@Autonomous
public class LaPhoenixHiveUp extends OpMode {

    private UtilitiesAbsolute utils = new UtilitiesAbsolute();

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(54, 8, 270);
    private final Pose path1 = poseFactory.of(7.4, 16.0676, 270);
    private final Pose point2Start = poseFactory.of(7.4, 16.0676, 270);
    private final Pose point2 = poseFactory.of(7.4, 8.7, 270);
    private final Pose point3Start = poseFactory.of(7.4, 8.7, 270);
    private final Pose point3 = poseFactory.of(7.4, 16.07, 270);
    private final Pose point4Start = poseFactory.of(7.4, 16.07, 270);
    private final Pose point4 = poseFactory.of(7.4, 8.7, 270);
    private final Pose point5Start = poseFactory.of(7.4, 8.7, 270);
    private final Pose point5 = poseFactory.of(53.7286, 10.8543, 270);
    private final Pose point6Start = poseFactory.of(53.7286, 10.8543, 270);
    private final Pose point6 = poseFactory.of(10.2129, 95.2214, 270);

    private Follower follower;
    private final ElapsedTime timer = new ElapsedTime();

    private Path firstPath;
    private Path secondPath;
    private Path thirdPath;
    private Path fourthPath;
    private Path fifthPath;
    private Path sixthPath;

    private int pathState = 0;

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }

    @Override
    public void init() {

        utils.init(hardwareMap, "auto");

        follower = Constants.create(hardwareMap);
        follower.setPose(start);

        firstPath = path1();
        secondPath = path2();
        thirdPath = path3();
        fourthPath = path4();
        fifthPath = path5();
        sixthPath = path6();
    }

    @Override
    public void start() {
        timer.reset();
        pathState = 1;
    }

    @Override
    public void loop() {
        follower.update();

        switch (pathState) {

            case 1:
                if (!follower.isBusy()) {
                    //shoot
                    timer.reset();
                    pathState = 2;
                }
                break;

            case 2:
                if (!follower.isBusy()) {
                    follower.follow(firstPath);
                    timer.reset();
                    pathState = 3;
                }
                break;

            case 3:
                if (!follower.isBusy()) {
                    utils.SetIntake(0.7, 0.7);
                    follower.follow(secondPath);
                    timer.reset();
                    pathState = 4;
                }
                break;

            case 4:
                if (!follower.isBusy()) {
                    follower.follow(thirdPath);
                    timer.reset();
                    pathState = 5;
                }
                break;

            case 5:
                if (!follower.isBusy()) {
                    follower.follow(fourthPath);
                    timer.reset();
                    pathState = 6;
                }
                break;

            case 6:
                if (!follower.isBusy()) {
                    utils.SetIntake(0.0, 0.0);
                    follower.follow(fifthPath);
                    timer.reset();
                    pathState = 7;
                }
                break;

            case 7:
                if (!follower.isBusy()) {
                    follower.follow(sixthPath);
                    timer.reset();
                }
                break;
        }
    }
}
