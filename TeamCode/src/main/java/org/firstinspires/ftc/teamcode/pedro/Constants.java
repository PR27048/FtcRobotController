package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("front_left");
        c.frontRightName.set("front_right");
        c.backLeftName.set("back_left");
        c.backRightName.set("back_right");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        c.xPodOffset.set(-1.374760575181856);
        c.yPodOffset.set(-6.410938172828494);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.4053727458061557);
                Controller secondaryTranslationalForward = Controller.proportional(0.1497743978161152);
                Controller primaryTranslationalLateral = Controller.proportional(0.8282363157177972);
                Controller secondaryTranslationalLateral = Controller.proportional(0.3060111877757798);
                //Controller primaryTranslationalLateral =
                  //      Controller.proportional(0.704);

                //Controller secondaryTranslationalLateral =
                  //      Controller.proportional(0.260);
               // Controller primaryTranslationalLateral = Controller.proportional(0.55);
                //Controller secondaryTranslationalLateral = Controller.proportional(0.20);
                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.014130888803298486));
                c.brake.set(Controller.proportionalFeedforward(0.012011255482803712));

                c.headingFeedback.set(Controller.proportional(5.912150758677669));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.056528400264293385, 0.008717510023989445));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10429638555227468, 0.05052065921471124));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0011152688662249438, 0.002365392151911118));

                c.maxAchievableForwardVelocity.set(70.7240042611201);
                c.maxAchievableStrafeVelocity.set(49.77850802382676);
                c.naturalForwardDeceleration.set(49.182893992545026);
                c.naturalStrafeDeceleration.set(74.42502827765914);
            }
    );
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }


}