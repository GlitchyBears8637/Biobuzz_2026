package org.firstinspires.ftc.teamcode.RobotHdw;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PathsBlueParkSimple;
import org.firstinspires.ftc.teamcode.pedro.PathsRedParkSimple;
import org.firstinspires.ftc.teamcode.pedro.PathsRedShooting;

/**
 * RedAutonomous (Biobuzz Season Autonomous Program)
 *
 * Executes the Red Alliance autonomous sequence driven by PathsRed:
 * 1. Score preloaded game pieces at start.
 * 2. Move forward, turn toward garden.
 * 3. Drive into garden while running intake & tube wheel to collect game pieces.
 * 4. Move back from garden and return to shooting position.
 * 5. Spin up launcher and score collected pieces.
 * 6. Follow curved path to park.
 */
@Autonomous(name = "Blue Auto: Park Simple", group = "Autonomous")
public class BlueAutonomousParkingSimple extends LinearOpMode {

    // Robot hardware and subsystems
    RobotHdw robot = new RobotHdw();
    Follower follower;
    RobotAimSubsystem robotAimSubsystem;
    LauncherSubsystem launcherSubsystem;
    ColorSensorSubsystem colorSensorSubsystem;
    TubeOfDespairSubsystem tubeOfDespairSubsystem;
    IntakeSubsystem intakeSubsystem;
    PathsBlueParkSimple pathsBlueBPS;

    @Override
    public void runOpMode() throws InterruptedException {
        RobotLogger.start("BlueAutoParkSimple");

        try {
            // STEP 1: Initialize hardware, Pedro Follower, and Paths
            robot.init(hardwareMap);
            follower = Constants.create(hardwareMap);
            pathsBlueBPS = new PathsBlueParkSimple();

            follower.setPose(pathsBlueBPS.start);
            RobotLogger.logPose("Start Pose", pathsBlueBPS.start.x(), pathsBlueBPS.start.y(), Math.toDegrees(pathsBlueBPS.start.heading()));

            telemetry.addData("Status", "Blue Auto: Park Simple Initialized. Ready for START.");
            telemetry.addData("Start Pose", "X: %.1f, Y: %.1f, Heading: %.1f deg",
                    pathsBlueBPS.start.x(), pathsBlueBPS.start.y(), Math.toDegrees(pathsBlueBPS.start.heading()));
            telemetry.update();

            waitForStart();

            if (opModeIsActive()) {
                RobotLogger.log("PHASE", "Started autonomous routine");

                // --- STEP 2: MOVE FROM PARK SIMPLE ---
                telemetry.addData("Auto Phase", "1/2: Moving From Park Simple");
                telemetry.update();
                RobotLogger.log("PHASE", "1/2: Moving From Park Simple");
                followPathBlocking(pathsBlueBPS.moveFromParkSimpleBLUE());

                // --- STEP 3: MOVE BACK SIMPLE ---
                telemetry.addData("Auto Phase", "2/2: Moving Back Simple");
                telemetry.update();
                RobotLogger.log("PHASE", "2/2: Moving Back Simple");
                followPathBlocking(pathsBlueBPS.moveBackSimpleBLUE());

                telemetry.addData("Auto Phase", "Complete! Parked.");
                telemetry.update();
                RobotLogger.log("PHASE", "Complete! Parked.");
            }
        } catch (Throwable t) {
            RobotLogger.error("CRASH", "Exception in BlueAutonomousParkingSimple", t);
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
        ElapsedTime loopTimer = new ElapsedTime();
        while (opModeIsActive() && !follower.atParametricEnd()) {
            follower.update();

            // Periodic telemetry/pose logging every 0.25 seconds
            if (loopTimer.seconds() >= 0.25) {
                loopTimer.reset();
                if (follower.localizer != null && follower.localizer.pose() != null) {
                    com.pedropathing.math.Pose p = follower.localizer.pose();
                    RobotLogger.logPose("Tracking", p.x(), p.y(), Math.toDegrees(p.heading()));
                }
            }
        }
    }
}