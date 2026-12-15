package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.*;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import android.location.SettingInjectorService;

import org.firstinspires.ftc.teamcode.Teleops.Utilities;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous
public class twoTipFullAuto extends OpMode{

    private Utilities utilities = new Utilities();


    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 270);
    private final Pose path1 = poseFactory.of(56, 20, 270);
    private final Pose point2Start = poseFactory.of(56, 20, 270);
    private final Pose point2 = poseFactory.of(24, 46.6733, 180);
    private final Pose point3Start = poseFactory.of(24, 46.6733, 180);
    private final Pose point3 = poseFactory.of(20, 46.67, 180);
    private final Pose point4Start = poseFactory.of(20, 46.67, 180);
    private final Pose point4 = poseFactory.of(22, 46.67, 180);
    private final Pose point5Start = poseFactory.of(22, 46.67, 180);
    private final Pose point5 = poseFactory.of(56, 120, 90);
    private final Pose point5Control1 = poseFactory.of(26.7903, 114.5617, 0);
    private final Pose point6Start = poseFactory.of(56, 120, 90);
    private final Pose point6 = poseFactory.of(46.5, 110, 90);
    private final Pose point7Start = poseFactory.of(46.5, 110, 90);
    private final Pose point7 = poseFactory.of(46.624, 116, 90);
    private final Pose point8Start = poseFactory.of(46.624, 116, 90);
    private final Pose point8 = poseFactory.of(56, 120, 90);
    private final Pose point8Control1 = poseFactory.of(45.9332, 94.6294, 0);
    private final Pose point9Start = poseFactory.of(56, 120, 0);
    private final Pose point9 = poseFactory.of(10.3307, 117.6206, 0);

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
        return Paths.curve(point5Start, point5Control1, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.line(point7Start, point7).linear(point7Start, point7);
    }

    public Path path8() {
        return Paths.curve(point8Start, point8Control1, point8).linear(point8Start, point8);
    }

    public Path path9() {
        return Paths.line(point9Start, point9).linear(point9Start, point9);
    }

    @Override
    public void init() {

        utilities.init(hardwareMap, "auto");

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
                    timer.reset();
                    utilities.SetGate(0.79);
                    if(utilities.SlingerUp()) {
                        utilities.SetShooterVelocity(1450);
                    }else {
                        utilities.SetShooterVelocity(0);
                    }
                    pathState = 2;
                    timer.reset();
                }
                break;

            case 2:
                if (!follower.isBusy()) {
                    if (utilities.getTurretVelocity() > 1400) {
                        utilities.Setintake(0.7, 0.52);
                        utilities.SetFeeder(1.0);
                    } else {
                        utilities.Setintake(0, 0);
                        utilities.SetFeeder(0);
                    }
                    pathState = 3;
                    timer.reset();
                }
                break;

            case 3:
                if (timer.seconds() >= 2) {
                    follower.follow(firstPath);
                    pathState = 4;
                    timer.reset();
                }
                break;

            case 4:
                if (!follower.isBusy()) {
                    utilities.SetShooterVelocity(0);
                    utilities.Setintake(0.0, 0.0);
                    utilities.SetFeeder(0.0);
                    utilities.SetGate(0.035);
                    follower.follow(secondPath);
                    pathState = 5;
                    timer.reset();
                }
                break;

            case 5:
                if (!follower.isBusy()) {
                    utilities.Setintake(0.7, 0.36);
                    //utilities.SetSweep(0.81);
                    pathState = 6;
                    timer.reset();
                }
                break;

            case 6:
                if (timer.seconds() >= 1) {
                    follower.follow(thirdPath);
                    pathState = 7;
                    timer.reset();
                }
                break;

            case 7:
                if (timer.seconds() >= 2) {
                    follower.follow(fourthPath);
                    pathState = 8;
                    timer.reset();
                }
                break;

            case 8:
                if (!follower.isBusy()) {
                    //utilities.SetSweep(0.01);
                    pathState = 9;
                    timer.reset();
                }
                break;

            case 9:
                if (!follower.isBusy()) {
                    follower.follow(fifthPath);
                    pathState = 10;
                    timer.reset();
                }
                break;

            case 10:
                if (!follower.isBusy()) {
                    timer.reset();
                    utilities.SetGate(0.79);
                    if(utilities.SlingerUp()) {
                        utilities.SetShooterVelocity(1450);
                    }else {
                        utilities.SetShooterVelocity(0);
                    }
                    pathState = 11;
                    timer.reset();
                }
                break;
            case 11:
                if (!follower.isBusy()) {
                    if (utilities.getTurretVelocity() > 1400) {
                        utilities.Setintake(0.7, 0.52);
                        utilities.SetFeeder(1.0);
                    } else {
                        utilities.Setintake(0, 0);
                        utilities.SetFeeder(0);
                    }
                    pathState = 12;
                    timer.reset();
                }

            case 12:
                if (timer.seconds() >= 2) {
                    utilities.SetShooterVelocity(0);
                    utilities.Setintake(0.0, 0.0);
                    utilities.SetFeeder(0.0);
                    utilities.SetGate(0.035);
                    follower.follow(sixthPath);
                    pathState = 13;
                    timer.reset();
                }
                break;

            case 13:
                if (!follower.isBusy()) {
                    //utilities.SetSweep(0.81);
                    pathState = 14;
                    timer.reset();
                }
                break;

            case 14:
                if (timer.seconds() >= 1) {
                    follower.follow(seventhPath);
                    pathState = 15;
                    timer.reset();
                }
                break;

            case 15:
                if (timer.seconds() >= 2) {
                    follower.follow(eighthPath);
                    pathState = 16;
                    timer.reset();
                }
                break;

            case 16:
                if (!follower.isBusy()) {
                    timer.reset();
                    utilities.SetGate(0.79);
                    if(utilities.SlingerUp()) {
                        utilities.SetShooterVelocity(1450);
                    }else {
                        utilities.SetShooterVelocity(0);
                    }
                    pathState = 17;
                    timer.reset();
                }
                break;

            case 17:
                if (!follower.isBusy()) {
                    if (utilities.getTurretVelocity() > 1400) {
                        utilities.Setintake(0.7, 0.52);
                        utilities.SetFeeder(1.0);
                    } else {
                        utilities.Setintake(0, 0);
                        utilities.SetFeeder(0);
                    }
                    pathState = 18;
                    timer.reset();
                }
                break;

            case 18:
                if (timer.seconds() >= 2) {
                    utilities.SetShooterVelocity(0);
                    utilities.Setintake(0.0, 0.0);
                    utilities.SetFeeder(0.0);
                    utilities.SetGate(0.035);
                    follower.follow(ninthPath);
                    pathState = 18;
                    timer.reset();
                }
                break;
        }
    }
}
