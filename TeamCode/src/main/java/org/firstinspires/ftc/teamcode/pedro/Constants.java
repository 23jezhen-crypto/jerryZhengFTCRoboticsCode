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
            c.frontLeftName.set("frontLeftMotor");
            c.frontRightName.set("frontRightMotor");
            c.backLeftName.set("backLeftMotor");
            c.backRightName.set("backRightMotor");
            c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
            c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
            c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
            c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
            c.manualBrakeMode.set(true);
        });
        public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
            c.name.set("pinpoint");
            c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            c.xPodOffset.set(1.5370097122793123);
            c.yPodOffset.set(-0.011964396932932336);
            c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
            c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
            c.globalDistanceUnit.set(DistanceUnit.INCH);
            c.offsetUnits.set(DistanceUnit.INCH);
        });

        public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.1918291625866483);
                Controller secondaryTranslationalForward = Controller.proportional(0.07087574980613959);
                Controller primaryTranslationalLateral = Controller.proportional(0.3033013851903866);
                Controller secondaryTranslationalLateral = Controller.proportional(0.1120617574655754);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.016596474919806984));
                c.brake.set(Controller.proportionalFeedforward(0.014107003681835937));

                c.headingFeedback.set(Controller.proportional(3.4180557829400384));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.038735827584220756, 0.010269698863026134));

                c.linearBrakeCoefficients.set(Matrix.diag(0.051595871723475475, 0.04076088321615804));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0024859069964388455, 0.0024598548612313692));

                c.maxAchievableForwardVelocity.set(60.684406013708305);
                c.maxAchievableStrafeVelocity.set(50.50839923119109);
                c.naturalForwardDeceleration.set(25.548973231219968);
                c.naturalStrafeDeceleration.set(37.04175991087732);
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