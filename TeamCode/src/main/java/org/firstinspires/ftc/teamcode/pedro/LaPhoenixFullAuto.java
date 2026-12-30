package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.*;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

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
public class LaPhoenixFullAuto extends OpMode {

    private UtilitiesAbsolute utils = new UtilitiesAbsolute();

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(54, 8, 270);
    private final Pose path1 = poseFactory.of(7.5, 13, 270);
    private final Pose point2Start = poseFactory.of(7.5, 13, 270);
    private final Pose point2 = poseFactory.of(7.5, 8, 270);
    private final Pose point3Start = poseFactory.of(7.5, 8, 270);
    private final Pose point3 = poseFactory.of(7.5, 13, 270);
    private final Pose point4Start = poseFactory.of(7.5, 13, 270);
    private final Pose point4 = poseFactory.of(7.5, 8, -90);
    private final Pose point5Start = poseFactory.of(7.5, 8, 270);
    private final Pose point5 = poseFactory.of(54, 10, 270);
    private final Pose point6Start = poseFactory.of(54, 10, 270);
    private final Pose point6 = poseFactory.of(57.6756, 130, 90);
    private final Pose point6Control1 = poseFactory.of(0, 71.3361, 0);
    private final Pose point7Start = poseFactory.of(57.6756, 130, 90);
    private final Pose point7 = poseFactory.of(46.62, 122, 90);
    private final Pose point8Start = poseFactory.of(46.62, 122, 90);
    private final Pose point8 = poseFactory.of(46.6, 125, 90);
    private final Pose point9Start = poseFactory.of(46.6, 125, 90);
    private final Pose point9 = poseFactory.of(46.62, 122, 90);
    private final Pose point10Start = poseFactory.of(46.62, 122, 90);
    private final Pose point10 = poseFactory.of(58, 130, 90);
    private final Pose point11Start = poseFactory.of(58, 130, 90);
    private final Pose point11 = poseFactory.of(21.75, 47, 180);
    private final Pose point11Control1 = poseFactory.of(28.8759, 104.7738, 0);
    private final Pose point12Start = poseFactory.of(21.75, 47, 180);
    private final Pose point12 = poseFactory.of(16, 47, 180);
    private final Pose point13Start = poseFactory.of(16, 47, 180);
    private final Pose point13 = poseFactory.of(21.75, 47, 180);
    private final Pose point14Start = poseFactory.of(21.75, 47, 180);
    private final Pose point14 = poseFactory.of(58, 9, 270);
    private final Pose point15Start = poseFactory.of(58, 9, 270);
    private final Pose point15 = poseFactory.of(10.2129, 95.2214, 270);
    private final Pose point15Control1 = poseFactory.of(19.2363, 27.6267, 0);

    private Follower follower;
    private final ElapsedTime timer = new ElapsedTime();

    private Path firstPath;
    private Path secondPath;
    private Path thirdPath;
    private Path fourthPath;
    private Path fifthPath;
    private Path sixthPath;
    private Path seventhPath;
    private Path eighthPath;
    private Path ninthPath;
    private Path tenthPath;
    private Path eleventhPath;
    private Path twelfthPath;
    private Path thirteenthPath;
    private Path fourteenthPath;
    private Path fifteenthPath;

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
        return Paths.curve(point6Start, point6Control1, point6).linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.line(point7Start, point7).linear(point7Start, point7);
    }

    public Path path8() {
        return Paths.line(point8Start, point8).linear(point8Start, point8);
    }

    public Path path9() {
        return Paths.line(point9Start, point9).linear(point9Start, point9);
    }

    public Path path10() {
        return Paths.line(point10Start, point10).linear(point10Start, point10);
    }

    public Path path11() {
        return Paths.curve(point11Start, point11Control1, point11).linear(point11Start, point11);
    }

    public Path path12() {
        return Paths.line(point12Start, point12).linear(point12Start, point12);
    }

    public Path path13() {
        return Paths.line(point13Start, point13).linear(point13Start, point13);
    }

    public Path path14() {
        return Paths.line(point14Start, point14).linear(point14Start, point14);
    }

    public Path path15() {
        return Paths.curve(point15Start, point15Control1, point15).linear(point15Start, point15);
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
        seventhPath = path7();
        eighthPath = path8();
        ninthPath = path9();
        tenthPath = path10();
        eleventhPath = path11();
        twelfthPath = path12();
        thirteenthPath = path13();
        fourteenthPath = path14();
        fifteenthPath = path15();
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
                    pathState = 8;
                }
                break;

            case 8:
                if (!follower.isBusy()) {
                    //shoot
                    timer.reset();
                    pathState = 9;
                }

            case 9:
                if (!follower.isBusy()) {
                    follower.follow(seventhPath);
                    timer.reset();
                    pathState = 10;
                }
                break;

            case 10:
                if (!follower.isBusy()) {
                    utils.SetIntake(0.7, 0.7);
                    follower.follow(eighthPath);
                    timer.reset();
                    pathState = 11;
                }
                break;

            case 11:
                if (!follower.isBusy()) {
                    follower.follow(ninthPath);
                    timer.reset();
                    pathState = 12;
                }
                break;

            case 12:
                if (!follower.isBusy()) {
                    utils.SetIntake(0.0, 0.0);
                    follower.follow(tenthPath);
                    timer.reset();
                    pathState = 13;
                }

            case 13:
                if (!follower.isBusy()) {
                    //shoot
                    timer.reset();
                    pathState = 14;
                }
                break;

            case 14:
                if (!follower.isBusy()) {
                    follower.follow(eleventhPath);
                    timer.reset();
                    pathState = 15;
                }
                break;

            case 15:
                if (timer.seconds() >= 1) {
                    utils.SetIntake(0.7, 0.7);
                    timer.reset();
                    pathState = 16;
                }
                break;

            case 16:
                if (!follower.isBusy()) {
                    follower.follow(twelfthPath);
                    timer.reset();
                    pathState = 17;
                }
                break;

            case 17:
                if (!follower.isBusy()) {
                    follower.follow(thirteenthPath);
                    timer.reset();
                    pathState = 18;
                }
                break;

            case 18:
                if (!follower.isBusy()) {
                    utils.SetIntake(0.0, 0.0);
                    follower.follow(fourteenthPath);
                    timer.reset();
                    pathState = 19;
                }
                break;

            case 19:
                if (!follower.isBusy()) {
                    //shoot
                    timer.reset();
                    pathState = 20;
                }
                break;

            case 20:
                if (!follower.isBusy()) {
                    follower.follow(fifteenthPath);
                    timer.reset();
                }

        }
    }
}
