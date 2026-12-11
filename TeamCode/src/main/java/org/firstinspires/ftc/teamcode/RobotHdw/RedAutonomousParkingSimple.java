package org.firstinspires.ftc.teamcode.RobotHdw;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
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
@Autonomous(name = "Red Auto: Park Simple", group = "Autonomous")
public class RedAutonomousParkingSimple extends LinearOpMode {

    // Robot hardware and subsystems
    RobotHdw robot = new RobotHdw();
    Follower follower;
    RobotAimSubsystem robotAimSubsystem;
    LauncherSubsystem launcherSubsystem;
    ColorSensorSubsystem colorSensorSubsystem;
    TubeOfDespairSubsystem tubeOfDespairSubsystem;
    IntakeSubsystem intakeSubsystem;
    PathsRedParkSimple pathsRedRPS;

    @Override
    public void runOpMode() throws InterruptedException {
        // STEP 1: Initialize hardware, Pedro Follower, and Paths
        robot.init(hardwareMap);
        follower = Constants.create(hardwareMap);
        pathsRedRPS = new PathsRedParkSimple();

        follower.setPose(pathsRedRPS.start);

        telemetry.addData("Status", "Red Auto: Park Simple Initialized. Ready for START.");
        telemetry.addData("Start Pose", "X: %.1f, Y: %.1f, Heading: %.1f deg",
                pathsRedRPS.start.x(), pathsRedRPS.start.y(), Math.toDegrees(pathsRedRPS.start.heading()));
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {

            // --- STEP 2: MOVE FROM PARK SIMPLE ---
            telemetry.addData("Auto Phase", "1/2: Moving From Park Simple");
            telemetry.update();
            followPathBlocking(pathsRedRPS.moveFromParkSimpleRED());

            // --- STEP 3: MOVE BACK SIMPLE ---
            telemetry.addData("Auto Phase", "2/2: Moving Back Simple");
            telemetry.update();
            followPathBlocking(pathsRedRPS.moveBackSimpleRED());

            telemetry.addData("Auto Phase", "Complete! Parked.");
            telemetry.update();
        }
    }

    /**
     * Follows a Pedro Pathing path until completion while updating odometry.
     */
    private void followPathBlocking(Path path) {
        follower.follow(path);
        while (opModeIsActive() && !follower.atParametricEnd()) {
            follower.update();
        }
    }
}