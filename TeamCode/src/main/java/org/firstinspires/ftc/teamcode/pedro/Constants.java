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
    public static MecanumConfig mecanumConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("motorBackLeft");
        c.frontRightName.set("motorBackRight");
        c.backLeftName.set("motorFrontLeft");
        c.backRightName.set("motorFrontRight");

        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.manualBrakeMode.set(true);
    });

    // --- Pinpoint Odometry Localizer Configuration ---
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(0.0);
        c.yPodOffset.set(5.0);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
        //c.xPodOffset.set(-2.632560729980469);
        //c.yPodOffset.set(1.2048013942448172);
        //c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        //c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        //c.globalDistanceUnit.set(DistanceUnit.INCH);
        //c.offsetUnits.set(DistanceUnit.INCH);
    });

    // --- Foresight Path Following Algorithm Configuration ---
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        Controller forward = Controller.proportional(0.08);
        Controller strafe = Controller.proportional(0.08);

        c.forwardTranslational.set(forward);
        c.strafeTranslational.set(strafe);
        // Uses PD controller for heading: kP=1.2 to firmly hold orientation, kD=0.04 to damp and prevent overshoot
        c.headingFeedback.set(Controller.pid(1.2, 0.0, 0.04));

        c.coast.set(Controller.proportionalFeedforward(0.0));
        c.brake.set(Controller.proportionalFeedforward(0.0));

        c.linearBrakeCoefficients.set(Matrix.diag(0.1, 0.1));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.01, 0.01));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.1, 0.01));

        c.maxAchievableForwardVelocity.set(50.0);
        c.maxAchievableStrafeVelocity.set(40.0);
        c.naturalForwardDeceleration.set(50.0);
        c.naturalStrafeDeceleration.set(50.0);
    });

    /**
     * Helper factory method that constructs and returns the Pedro Pathing Follower instance.
     */
    public static Follower create(HardwareMap h) {
        Mecanum drivetrain = new Mecanum(h, mecanumConfig);
        PinpointLocalizer localizer = new PinpointLocalizer(h, localizerConfig);
        Foresight algorithm = new Foresight(foresightConfig);

        return new Follower(localizer, drivetrain, algorithm);
    }
}
