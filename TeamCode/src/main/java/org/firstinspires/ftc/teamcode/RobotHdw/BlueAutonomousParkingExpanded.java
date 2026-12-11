package org.firstinspires.ftc.teamcode.RobotHdw;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PathsBlueParkExpanded;
import org.firstinspires.ftc.teamcode.pedro.PathsRedParkExpanded;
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
@Autonomous(name = "Blue Auto: Park Expanded", group = "Autonomous")
public class BlueAutonomousParkingExpanded extends LinearOpMode {

    // Robot hardware and subsystems
    RobotHdw robot = new RobotHdw();
    Follower follower;
    RobotAimSubsystem robotAimSubsystem;
    LauncherSubsystem launcherSubsystem;
    ColorSensorSubsystem colorSensorSubsystem;
    TubeOfDespairSubsystem tubeOfDespairSubsystem;
    IntakeSubsystem intakeSubsystem;
    PathsBlueParkExpanded pathsBlueBPE;

    @Override
    public void runOpMode() throws InterruptedException {
        // STEP 1: Initialize hardware, Pedro Follower, and Paths
        robot.init(hardwareMap);
        follower = Constants.create(hardwareMap);
        pathsBlueBPE = new PathsBlueParkExpanded();

        follower.setPose(pathsBlueBPE.start);

        telemetry.addData("Status", "Blue Auto: Park Expanded Initialized. Ready for START.");
        telemetry.addData("Start Pose", "X: %.1f, Y: %.1f, Heading: %.1f deg",
                pathsBlueBPE.start.x(), pathsBlueBPE.start.y(), Math.toDegrees(pathsBlueBPE.start.heading()));
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {

            // --- STEP 2: PARK OTHER ---
            telemetry.addData("Auto Phase", "1/1: Parking Other");
            telemetry.update();
            followPathBlocking(pathsBlueBPE.parkOtherBLUE());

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