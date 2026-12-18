package org.firstinspires.ftc.teamcode.tuning;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * OdometryTestOpMode
 * 
 * Standalone diagnostic OpMode to verify that:
 * 1. The Pinpoint Odometry Computer is communicating properly.
 * 2. Pushing the robot forward increases X (or Y depending on orientation).
 * 3. Pushing the robot left increases Y (or strafe direction).
 * 4. Turning the robot counter-clockwise increases heading.
 * 5. Pinpoint raw encoder ticks are counting and not zero/reversed.
 * 
 * Controls:
 * - Left Stick: Drive the robot manually at slow speed to observe tracking.
 * - Button A: Reset current pose to (0, 0, 0).
 */
@TeleOp(name = "Tuning: Odometry / Pinpoint Test", group = "Tuning")
public class OdometryTestOpMode extends LinearOpMode {

    private boolean aWasPressed = false;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry.addData("Status", "Initializing Follower & Pinpoint Localizer...");
        telemetry.update();

        Follower follower = Constants.create(hardwareMap);

        GoBildaPinpointDriver pinpoint = null;
        try {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        } catch (Exception e) {
            telemetry.addData("Warning", "Pinpoint hardware device not found under name 'pinpoint'!");
        }

        telemetry.addData("Status", "Initialized. Press START to test odometry.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Update Pedro Pathing localizer & follower
            follower.update();

            // Allow slow manual driving with gamepad 1 left stick & right stick (matching DriveSubsystems)
            double forward = -gamepad1.left_stick_y * 0.35;
            double strafe  = -gamepad1.left_stick_x * 0.35;
            double turn    = -gamepad1.right_stick_x * 0.35;
            follower.manual(forward, strafe, turn);

            // Press A to reset position to (0, 0, 0)
            if (gamepad1.a && !aWasPressed) {
                follower.setPose(new Pose(0, 0, 0));
                if (pinpoint != null) {
                    pinpoint.resetPosAndIMU();
                }
            }
            aWasPressed = gamepad1.a;

            // Use follower.localizer.pose() instead of closestPose()
            // (closestPose() is null when no active path is being followed!)
            Pose currentPose = follower.localizer.pose();

            telemetry.addData("=== PEDRO LOCALIZER POSE ===", "");
            if (currentPose != null) {
                telemetry.addData("X (Inches)", "%.2f", currentPose.x());
                telemetry.addData("Y (Inches)", "%.2f", currentPose.y());
                telemetry.addData("Heading (Deg)", "%.2f°", Math.toDegrees(currentPose.heading()));
            } else {
                telemetry.addData("Pose", "NULL");
            }
            telemetry.addLine();

            if (pinpoint != null) {
                pinpoint.update();
                telemetry.addData("=== PINPOINT RAW SENSOR ===", "");
                telemetry.addData("Device Status", pinpoint.getDeviceStatus());
                telemetry.addData("X Encoder Position", pinpoint.getEncoderX());
                telemetry.addData("Y Encoder Position", pinpoint.getEncoderY());
                telemetry.addData("Pinpoint Heading", "%.2f°", pinpoint.getPosition().getHeading(org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES));
            } else {
                telemetry.addData("Pinpoint Hardware", "NOT FOUND");
            }

            telemetry.addLine();
            telemetry.addLine("Verification Directions:");
            telemetry.addLine("  1. Push FORWARD -> Y should INCREASE (+)");
            telemetry.addLine("  2. Push LEFT    -> X should INCREASE (+)");
            telemetry.addLine("  3. Rotate CCW   -> Heading should INCREASE (+)");
            telemetry.addLine("  Press [A] to re-zero pose at any time.");
            telemetry.update();
        }
    }
}
