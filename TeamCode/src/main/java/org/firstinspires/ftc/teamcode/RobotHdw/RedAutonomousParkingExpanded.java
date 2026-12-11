package org.firstinspires.ftc.teamcode.RobotHdw;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PathsRedParkExpanded;

/**
 * RedAutonomousParkingExpanded
 *
 * Executes the Red Alliance park expanded sequence:
 * 1. Park in Red expanded parking zone.
 */
@Autonomous(name = "Red Auto: Park Expanded", group = "Autonomous")
public class RedAutonomousParkingExpanded extends LinearOpMode {

    // Robot hardware and subsystems
    RobotHdw robot = new RobotHdw();
    Follower follower;
    PathsRedParkExpanded pathsRedRPE;

    @Override
    public void runOpMode() throws InterruptedException {
        // STEP 1: Initialize hardware, Pedro Follower, and Paths
        robot.init(hardwareMap);
        follower = Constants.create(hardwareMap);
        pathsRedRPE = new PathsRedParkExpanded();

        follower.setPose(pathsRedRPE.start);

        while (!isStarted() && !isStopRequested()) {
            follower.setPose(pathsRedRPE.start);
            follower.update();
            telemetry.addData("Status", "Red Auto: Park Expanded Initialized. Ready for START.");
            telemetry.addData("Start Pose", "X: %.1f, Y: %.1f, Heading: %.1f deg",
                    pathsRedRPE.start.x(), pathsRedRPE.start.y(), Math.toDegrees(pathsRedRPE.start.heading()));
            telemetry.update();
        }

        waitForStart();

        if (opModeIsActive()) {

            // --- STEP 2: PARK OTHER ---
            telemetry.addData("Auto Phase", "1/1: Parking Other");
            telemetry.update();
            followPathBlocking(pathsRedRPE.parkOtherRED());

            telemetry.addData("Auto Phase", "Complete! Parked.");
            telemetry.update();
        }
    }

    /**
     * Follows a Pedro Pathing path until completion while updating odometry.
     */
    private void followPathBlocking(Path path) {
        follower.follow(path);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
        }
    }
}
