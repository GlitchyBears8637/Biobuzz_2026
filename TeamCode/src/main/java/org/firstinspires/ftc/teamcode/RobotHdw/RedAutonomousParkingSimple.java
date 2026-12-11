package org.firstinspires.ftc.teamcode.RobotHdw;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PathsRedParkSimple;

/**
 * RedAutonomousParkingSimple
 *
 * Executes the Red Alliance park simple sequence:
 * 1. Move out from start and align.
 * 2. Park in Red observation/parking zone.
 */
@Autonomous(name = "Red Auto: Park Simple", group = "Autonomous")
public class RedAutonomousParkingSimple extends LinearOpMode {

    // Robot hardware and subsystems
    RobotHdw robot = new RobotHdw();
    Follower follower;
    PathsRedParkSimple pathsRedRPS;

    @Override
    public void runOpMode() throws InterruptedException {
        // STEP 1: Initialize hardware, Pedro Follower, and Paths
        robot.init(hardwareMap);
        follower = Constants.create(hardwareMap);
        pathsRedRPS = new PathsRedParkSimple();

        follower.setPose(pathsRedRPS.start);

        while (!isStarted() && !isStopRequested()) {
            follower.setPose(pathsRedRPS.start);
            follower.update();
            telemetry.addData("Status", "Red Auto: Park Simple Initialized. Ready for START.");
            telemetry.addData("Start Pose", "X: %.1f, Y: %.1f, Heading: %.1f deg",
                    pathsRedRPS.start.x(), pathsRedRPS.start.y(), Math.toDegrees(pathsRedRPS.start.heading()));
            telemetry.update();
        }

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
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
        }
    }
}
