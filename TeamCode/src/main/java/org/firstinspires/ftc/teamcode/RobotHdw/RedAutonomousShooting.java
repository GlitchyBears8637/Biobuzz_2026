package org.firstinspires.ftc.teamcode.RobotHdw;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PathsRedShooting;

/**
 * RedAutonomousShooting (Biobuzz Season Autonomous Program)
 * 
 * Executes the Red Alliance autonomous sequence driven by PathsRedShooting:
 * 1. Score preloaded game pieces at start pose.
 * 2. Move forward toward shooting position.
 * 3. Deploy corner guides and turn toward garden collection area.
 * 4. Drive into garden while running intake & corner guides to collect game pieces.
 * 5. Retract guides, stop intake, and return to shooting position.
 * 6. Spin up launcher and score collected pieces.
 * 7. Park in observation/parking zone.
 */
@Autonomous(name = "Red Auto: Shooting", group = "Autonomous")
public class RedAutonomousShooting extends LinearOpMode {

    // Robot hardware and subsystems
    RobotHdw robot = new RobotHdw();
    Follower follower;
    RobotAimSubsystem robotAimSubsystem;
    LauncherSubsystem launcherSubsystem;
    ColorSensorSubsystem colorSensorSubsystem;
    TubeOfDespairSubsystem tubeOfDespairSubsystem;
    IntakeSubsystem intakeSubsystem;
    CornerGuideSubsystem cornerGuideSubsystem;
    PathsRedShooting pathsRedS;

    @Override
    public void runOpMode() throws InterruptedException {

        // --- STEP 1: INITIALIZATION PHASE ---
        robot.init(hardwareMap);
        follower = Constants.create(hardwareMap);
        pathsRedS = new PathsRedShooting();

        robotAimSubsystem = new RobotAimSubsystem(robot, null);
        launcherSubsystem = new LauncherSubsystem(hardwareMap, null, robotAimSubsystem, follower);
        colorSensorSubsystem = new ColorSensorSubsystem(robot);
        tubeOfDespairSubsystem = new TubeOfDespairSubsystem(robot, launcherSubsystem, colorSensorSubsystem);
        intakeSubsystem = new IntakeSubsystem(robot);
        cornerGuideSubsystem = new CornerGuideSubsystem(robot);

        // Initialize tube with 4 preloaded balls (sets starting position to step 4 ready for launch steps 5-8)
        tubeOfDespairSubsystem.setPreloaded();

        // Lock starting pose during INIT loop
        follower.setPose(pathsRedS.start);

        while (!isStarted() && !isStopRequested()) {
            follower.setPose(pathsRedS.start);
            follower.update();
            telemetry.addData("Status", "Red Auto: Shooting Initialized. Ready for START.");
            telemetry.addData("Preload", "4 Balls Loaded (Ready at Launch Index)");
            telemetry.addData("Start Pose", "X: %.1f, Y: %.1f, Heading: %.1f deg",
                    pathsRedS.start.x(), pathsRedS.start.y(), Math.toDegrees(pathsRedS.start.heading()));
            telemetry.update();
        }

        waitForStart();

        if (opModeIsActive()) {

            // --- STEP 2: SHOOT PRELOAD ---
            telemetry.addData("Auto Phase", "1/6: Shooting Preload");
            telemetry.update();

            shootGamePieces(LauncherSubsystem.BallTargetSpeed.YELLOW, 2.5); // Yellow launch speed (2250 RPM)

            // --- STEP 3: MOVE FORWARD AFTER SHOOT ---
            telemetry.addData("Auto Phase", "2/6: Moving Forward After Shoot");
            telemetry.update();
            followPathBlocking(pathsRedS.moveForwardToShootRED());

            // --- STEP 4: TURN TOWARD GARDEN & DEPLOY CORNER GUIDES ---
            telemetry.addData("Auto Phase", "3/6: Turn Toward Garden & Deploy Guides");
            telemetry.update();

            // Deploy corner guides and start intake before approaching garden corner
            cornerGuideSubsystem.deploy();
            intakeSubsystem.turnOn();

            followPathBlocking(pathsRedS.moveTowardsGardenRED());

            // --- STEP 5: INTAKE GARDEN BALLS IN CORNER ---
            telemetry.addData("Auto Phase", "4/6: Collecting Garden Balls");
            telemetry.update();

            followPathBlocking(pathsRedS.collectFromGardenRED());

            // --- STEP 6: RETRACT GUIDES & RETURN TO SHOOTING POSITION ---
            telemetry.addData("Auto Phase", "5/6: Retracting Guides & Returning To Shoot");
            telemetry.update();

            // Retract corner guides and stop intake once leaving garden corner
            cornerGuideSubsystem.retract();
            intakeSubsystem.turnOff();

            followPathBlocking(pathsRedS.moveToSecondShootRED());

            // Score collected game pieces (from garden: Yellow or Red balls)
            shootGamePieces(LauncherSubsystem.BallTargetSpeed.YELLOW, 3.0);

            // --- STEP 7: PARK ---
            telemetry.addData("Auto Phase", "6/6: Parking");
            telemetry.update();
            followPathBlocking(pathsRedS.parkAfterShootRED());

            telemetry.addData("Auto Phase", "Complete! Parked.");
            telemetry.update();
        }
    }

    /**
     * Follows a Pedro Pathing path until completion while updating odometry and corner guide PWM safety timer.
     */
    private void followPathBlocking(Path path) {
        follower.follow(path);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            cornerGuideSubsystem.update();
        }
    }

    /**
     * Overloaded helper allowing BallTargetSpeed enum (YELLOW = 2250, BLUE_RED = 3100).
     */
    private void shootGamePieces(LauncherSubsystem.BallTargetSpeed speed, double durationSeconds) {
        shootGamePieces(speed.rpm, durationSeconds);
    }

    /**
     * Spins up the flywheel and indexes the tube pockets to launch game pieces.
     */
    private void shootGamePieces(double targetRpm, double durationSeconds) {
        RobotLogger.log("SHOOT", "Starting shoot sequence. Target RPM: " + targetRpm);
        launcherSubsystem.setRPM(targetRpm);
        ElapsedTime timer = new ElapsedTime();

        // 1. Wait strictly until the flywheel reaches target speed (min 2150 RPM) or up to 3.5s
        while (opModeIsActive() && timer.seconds() < 3.5 && launcherSubsystem.getRPM() < (targetRpm - 100)) {
            follower.update();
            cornerGuideSubsystem.update();
            launcherSubsystem.updatePIDF();
        }

        RobotLogger.log("SHOOT", "Flywheel primed. Current RPM: " + launcherSubsystem.getRPM() + " (atSpeed=" + launcherSubsystem.isRpmWithinTolerance() + ")");

        // 2. Index each of the 4 pockets sequentially with 0.9s per pocket to allow the servo to fully turn
        double perPocketDelay = 0.9;
        for (int i = 0; i < 4 && opModeIsActive(); i++) {
            // Recovery check: wait up to 0.5s for speed to recover between balls if RPM dipped below 2150
            ElapsedTime recoveryTimer = new ElapsedTime();
            while (opModeIsActive() && recoveryTimer.seconds() < 0.5 && launcherSubsystem.getRPM() < (targetRpm - 100)) {
                follower.update();
                cornerGuideSubsystem.update();
                launcherSubsystem.updatePIDF();
            }

            tubeOfDespairSubsystem.nextPocket(); // Advances tube forward to launch position
            ElapsedTime pocketTimer = new ElapsedTime();
            while (opModeIsActive() && pocketTimer.seconds() < perPocketDelay) {
                follower.update();
                cornerGuideSubsystem.update();
                launcherSubsystem.updatePIDF(); // Maintain closed-loop RPM under ball load
            }
        }

        // Brief settling delay so the 4th ball clears the flywheel before rewinding
        sleep(500);

        // 3. Keep launcher running at default speed, rewind tube
        tubeOfDespairSubsystem.rewind();
        launcherSubsystem.setRPM(LauncherSubsystem.BallTargetSpeed.YELLOW.rpm);
    }
}
