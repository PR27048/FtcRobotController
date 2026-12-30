package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.*;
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
public class LaPhoenixLeavePark extends OpMode {

    private UtilitiesAbsolute utils = new UtilitiesAbsolute();


    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(13.5697, 134.8961, 270);
    private final Pose path1 = poseFactory.of(10.2129, 95.2214, 270);

    private int pathState = 0;

    private Follower follower;
    private final ElapsedTime timer = new ElapsedTime();

    private Path firstPath;


    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    @Override
    public void init() {

        utils.init(hardwareMap, "auto");

        follower = Constants.create(hardwareMap);
        follower.setPose(start);

        firstPath = path1();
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
                    follower.follow(firstPath);
                    timer.reset();
                }
                break;

        }
    }
}
