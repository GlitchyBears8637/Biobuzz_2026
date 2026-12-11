package org.firstinspires.ftc.teamcode.tuning;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.RobotHdw.RobotHdw;
import org.firstinspires.ftc.teamcode.RobotHdw.RobotLogger;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * StepMotionTestOpMode
 * 
 * Diagnostic Autonomous Routine using Pedro Pathing's native coordinate frame:
 * - Forward = +X
 * - Left    = +Y
 * - Forward Heading = 0°
 * 
 * Motions:
 * 1. Move Forward 12 inches (X: 0 -> 12, Y: 0)
 * 2. Strafe Left 24 inches   (X: 12, Y: 0 -> 24)
 * 3. Move Forward 36 inches  (X: 12 -> 48, Y: 24)
 * 
 * Heading stays locked at 0° (forward-facing) throughout all movements.
 */
@Autonomous(name = "Tuning: Step Motion Test (12 Fwd, 24 Left, 36 Fwd)", group = "Tuning")
public class StepMotionTestOpMode extends LinearOpMode {

    private final RobotHdw robot = new RobotHdw();
    private Follower follower;

    // Pose factory in degrees
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // --- Key Waypoints (Verified: +X = Forward, +Y = Left, 0° = Forward) ---
    // Start at (0, 0)
    private final Pose startPose = poseFactory.of(0, 0, 0);

    // 1. Forward 12 inches (+X)
    private final Pose forward12Pose = poseFactory.of(12, 0, 0);

    // 2. Strafe Left 24 inches (+Y moves Left, confirmed by sensor feedback)
    private final Pose strafeLeft24Pose = poseFactory.of(12, 24, 0);

    // 3. Forward another 36 inches (X: 12 + 36 = 48, Y: 24)
    private final Pose forward36Pose = poseFactory.of(48, 24, 0);

    @Override
    public void runOpMode() throws InterruptedException {
        RobotLogger.start("StepMotionTest");

        try {
            // Step 1: Initialize hardware and follower
            robot.init(hardwareMap);
            follower = Constants.create(hardwareMap);

            // Set starting pose to (0, 0, 0°)
            follower.setPose(startPose);

            // Build linear paths holding constant 0° forward heading
            Path step1Forward12 = Paths.line(startPose, forward12Pose).constant(startPose);
            Path step2StrafeLeft24 = Paths.line(forward12Pose, strafeLeft24Pose).constant(startPose);
            Path step3Forward36 = Paths.line(strafeLeft24Pose, forward36Pose).constant(startPose);

            telemetry.addData("Status", "Initialized. Press START to run step test.");
            telemetry.addData("Step 1", "Forward 12 in (X -> 12, Y: 0)");
            telemetry.addData("Step 2", "Strafe Left 24 in (X: 12, Y -> 24)");
            telemetry.addData("Step 3", "Forward 36 in (X -> 48, Y: 24)");
            telemetry.update();

            waitForStart();

            if (opModeIsActive()) {
                // --- STEP 1: Forward 12 inches ---
                telemetry.addData("Auto Phase", "1/3: Moving Forward 12 inches");
                telemetry.update();
                RobotLogger.log("MOTION", "Step 1: Moving Forward 12 inches");
                followPathBlocking(step1Forward12);
                sleep(300); // Brief pause to settle and observe

                // --- STEP 2: Strafe Left 24 inches ---
                telemetry.addData("Auto Phase", "2/3: Strafing Left 24 inches");
                telemetry.update();
                RobotLogger.log("MOTION", "Step 2: Strafing Left 24 inches");
                followPathBlocking(step2StrafeLeft24);
                sleep(300);

                // --- STEP 3: Forward 36 inches ---
                telemetry.addData("Auto Phase", "3/3: Moving Forward 36 inches");
                telemetry.update();
                RobotLogger.log("MOTION", "Step 3: Moving Forward 36 inches");
                followPathBlocking(step3Forward36);

                telemetry.addData("Auto Phase", "Complete! Finished all 3 movements.");
                telemetry.update();
                RobotLogger.log("MOTION", "Step motion test complete.");
                sleep(1500);
            }
        } catch (Throwable t) {
            RobotLogger.error("CRASH", "Exception in StepMotionTestOpMode", t);
            throw t;
        } finally {
            RobotLogger.close();
        }
    }

    /**
     * Follows a Pedro Pathing path until completion while updating odometry.
     */
    private void followPathBlocking(Path path) {
        follower.follow(path);
        while (opModeIsActive() && !follower.atParametricEnd()) {
            follower.update();

            if (follower.localizer != null && follower.localizer.pose() != null) {
                Pose p = follower.localizer.pose();
                RobotLogger.logPose("Track", p.x(), p.y(), Math.toDegrees(p.heading()));
                telemetry.addData("Live X (in)", "%.2f", p.x());
                telemetry.addData("Live Y (in)", "%.2f", p.y());
                telemetry.addData("Live Heading", "%.1f°", Math.toDegrees(p.heading()));
                telemetry.update();
            }
        }
    }
}
