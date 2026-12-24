package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class LaPhoenixLeavePark {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(13.5697, 134.8961, 90);
    private final Pose path1 = poseFactory.of(12.9777, 106.6513, 180);

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }
}
