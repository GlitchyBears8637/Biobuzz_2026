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

/**
 * Constants
 *
 * EDUCATIONAL OVERVIEW FOR ROOKIE PROGRAMMERS:
 * This class configures Pedro Pathing, which is the autonomous and movement path-following
 * engine used by our robot.
 *
 * Key configuration sections:
 * 1. MecanumConfig: Maps the 4 drive motor names and specifies their motor directions.
 * 2. PinpointConfig: Configures the goBILDA Pinpoint Odometry Computer (tracking pods and IMU).
 * 3. ForesightConfig: Configures path-following control coefficients and acceleration/deceleration limits.
 */
public class Constants {

    // --- Mecanum Drivetrain Configuration ---
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("motorFrontLeft");
        c.frontRightName.set("motorFrontRight");
        c.backLeftName.set("motorBackLeft");
        c.backRightName.set("motorBackRight");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    // --- Pinpoint Odometry Localizer Configuration ---
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-1.7837410273514396);
        c.yPodOffset.set(3.73434592419722);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    // --- Foresight Path Following Algorithm Configuration ---
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.23264736684317602);
                Controller secondaryTranslationalForward = Controller.proportional(0.08595698559642145);
                Controller primaryTranslationalLateral = Controller.proportional(0.29355114934355425);
                Controller secondaryTranslationalLateral = Controller.proportional(0.10845930585127095);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.017219160949207706));
                c.brake.set(Controller.proportionalFeedforward(0.01463628680682655));

                c.headingFeedback.set(Controller.proportional(4.316262422201482));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04186625600466714, 0.005502661179828061));

                c.linearBrakeCoefficients.set(Matrix.diag(0.06755506582479089, 0.05467004150662257));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001197148531561919, 0.0013622829252850019));

                c.maxAchievableForwardVelocity.set(57.88611614060518);
                c.maxAchievableStrafeVelocity.set(48.64548030728308);
                c.naturalForwardDeceleration.set(33.024588276193015);
                c.naturalStrafeDeceleration.set(57.2742987751252);
            }
    );

    /**
     * Helper factory method that constructs and returns the Pedro Pathing Follower instance.
     */
    public static Follower create(HardwareMap h) {
        Mecanum drivetrain = new Mecanum(h, drivetrainConfig);
        PinpointLocalizer localizer = new PinpointLocalizer(h, localizerConfig);
        Foresight algorithm = new Foresight(foresightConfig);

        return new Follower(localizer, drivetrain, algorithm);
    }
}
