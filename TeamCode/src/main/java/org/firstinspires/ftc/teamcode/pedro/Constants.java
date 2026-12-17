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
    c.frontLeftName.set("frontLeft");
    c.frontRightName.set("frontRight");
    c.backLeftName.set("backLeft");
    c.backRightName.set("backRight");
    c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
    c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
    c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
    c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    c.manualBrakeMode.set(true);
});

    // to be tuned
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
    c.name.set("pinpoint");
    c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
    c.xPodOffset.set(4.98);  // forward pod: 4.98 in LEFT of center (left = +)
    c.yPodOffset.set(1.575); // strafe pod: 40 mm (1.575 in) toward the intake/front (front = +)
    // Both REVERSED (tested 2026-11-28 with FORWARD: driving forward made x go DOWN, strafing left made y go
    // DOWN, and turning 90 degrees in place moved x/y about 17 in). Check: push forward and x must go UP,
    // push left and y must go UP, and turning in place must move x and y less than about 1 in.
    c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
    c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
    c.globalDistanceUnit.set(DistanceUnit.INCH);
    c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.45835340536104685);
                Controller secondaryTranslationalForward = Controller.proportional(0.16934933585235148);
                Controller primaryTranslationalLateral = Controller.proportional(0.9402793943038461);
                Controller secondaryTranslationalLateral = Controller.proportional(0.3474081114671266);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013176383428906587));
                c.brake.set(Controller.proportionalFeedforward(0.0111999259145706));

                c.headingFeedback.set(Controller.proportional(4.087214214435278));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.07061126447002242, 0.004516672325987637));

                c.linearBrakeCoefficients.set(Matrix.diag(0.08993342216961492, 0.047292277038534815));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0021150217325145017, 0.0027428970533328115));

                c.maxAchievableForwardVelocity.set(68.14361266242835);
                c.maxAchievableStrafeVelocity.set(56.56613704623851);
                c.naturalForwardDeceleration.set(35.50381487997957);
                c.naturalStrafeDeceleration.set(63.99405235620672);
            }
    );

    public static Follower create(HardwareMap hp) {
        Foresight foresight;
        try {
            foresight = new Foresight(foresightConfig);
        } catch (IllegalStateException e) {
            throw new IllegalStateException("Pedro is not tuned yet: run the Foresight Tuner "
                    + "(http://192.168.43.1:10158) and paste its results into Constants.foresightConfig.", e);
        }
        return new Follower(
                new PinpointLocalizer(hp, localizerConfig),
                new Mecanum(hp, drivetrainConfig),
                foresight
        );
    }
}
