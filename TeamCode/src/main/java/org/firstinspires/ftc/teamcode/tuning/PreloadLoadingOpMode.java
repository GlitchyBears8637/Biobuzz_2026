package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.RobotHdw.ColorSensorSubsystem;
import org.firstinspires.ftc.teamcode.RobotHdw.RobotHdw;
import org.firstinspires.ftc.teamcode.RobotHdw.TubeOfDespairSubsystem;

/**
 * PreloadLoadingOpMode
 * 
 * Standalone Utility OpMode to preload 4 balls before an autonomous match.
 *
 * Sequence:
 * - Starts at the end of the last shot: Step 7.
 * - Load Ball 1, tap Dpad Down -> steps back to Step 6.
 * - Load Ball 2, tap Dpad Down -> steps back to Step 5.
 * - Load Ball 3, tap Dpad Down -> steps back to Step 4.
 * - Load Ball 4, tap Dpad Down -> steps back to Step 3.
 * - Fully loaded at Step 3 (all 4 pockets loaded, ready just before launch)!
 *   When autonomous runs:
 *   - Index 1 (Step 4): Shoots Ball 1
 *   - Index 2 (Step 5): Shoots Ball 2
 *   - Index 3 (Step 6): Shoots Ball 3
 *   - Index 4 (Step 7): Shoots Ball 4
 *
 * Controls:
 * - Dpad Down: Step backward down toward Step 3 (Step 7 -> 6 -> 5 -> 4 -> 3).
 * - Dpad Up: Step forward (undo / re-advance toward Step 7).
 * - Dpad Right: Fine nudge offset forward (+0.002).
 * - Dpad Left: Fine nudge offset backward (-0.002).
 * - Button X: Jump straight to Step 7 (End of last shot, ready to load).
 * - Button Y: Jump straight to Step 3 (Fully loaded / primed for match).
 */
@TeleOp(name = "Utility: Preload Ball Loader", group = "Tuning")
public class PreloadLoadingOpMode extends LinearOpMode {

    private final RobotHdw robot = new RobotHdw();
    private ColorSensorSubsystem colorSensorSubsystem;

    // Starts at Step 7 (the end of the 4th shot)
    private int currentStep = 7;
    private double liveOffset = TubeOfDespairSubsystem.STARTING_OFFSET;

    // Edge detection flags
    private boolean dpadDownWasPressed = false;
    private boolean dpadUpWasPressed = false;
    private boolean dpadRightWasPressed = false;
    private boolean dpadLeftWasPressed = false;
    private boolean xWasPressed = false;
    private boolean yWasPressed = false;

    private double getTargetPosition(int step) {
        if (step <= 0) return liveOffset;
        return liveOffset + (0.05 * step);
    }

    private void applyStep(Servo servoTubeWheel, int step) {
        currentStep = Math.max(0, Math.min(7, step));
        if (servoTubeWheel != null) {
            servoTubeWheel.setPosition(getTargetPosition(currentStep));
        }
    }

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry.addData("Status", "Initializing Preload Loader...");
        telemetry.update();

        robot.init(hardwareMap);
        colorSensorSubsystem = new ColorSensorSubsystem(robot);

        // Ensure motors are completely off during preload
        if (robot.motorIntake != null) robot.motorIntake.setPower(0);
        if (robot.motorLauncher != null) robot.motorLauncher.setPower(0);

        // Prime the tube at Step 7 upon init (end of the last shot)
        applyStep(robot.servoTubeWheel, 7);

        telemetry.addData("Status", "Ready. Press START to load balls.");
        telemetry.addData("Initial Tube Position", "Step 7 (Pos: %.3f)", getTargetPosition(7));
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Read color sensors
            colorSensorSubsystem.updateSensorReadings();

            // Accept inputs from EITHER Gamepad 1 OR Gamepad 2
            boolean dpadDown  = gamepad1.dpad_down  || gamepad2.dpad_down;
            boolean dpadUp    = gamepad1.dpad_up    || gamepad2.dpad_up;
            boolean dpadRight = gamepad1.dpad_right || gamepad2.dpad_right;
            boolean dpadLeft  = gamepad1.dpad_left  || gamepad2.dpad_left;
            boolean btnX      = gamepad1.x          || gamepad2.x;
            boolean btnY      = gamepad1.y          || gamepad2.y;

            // --- Controls ---
            // Dpad Down: Step backward down towards Step 3 (7 -> 6 -> 5 -> 4 -> 3)
            if (dpadDown && !dpadDownWasPressed) {
                applyStep(robot.servoTubeWheel, currentStep - 1);
            }
            dpadDownWasPressed = dpadDown;

            // Dpad Up: Step forward (3 -> 4 -> 5 -> 6 -> 7)
            if (dpadUp && !dpadUpWasPressed) {
                applyStep(robot.servoTubeWheel, currentStep + 1);
            }
            dpadUpWasPressed = dpadUp;

            // Dpad Right: Fine nudge offset forward (+0.002)
            if (dpadRight && !dpadRightWasPressed) {
                liveOffset += 0.002;
                applyStep(robot.servoTubeWheel, currentStep);
            }
            dpadRightWasPressed = dpadRight;

            // Dpad Left: Fine nudge offset backward (-0.002)
            if (dpadLeft && !dpadLeftWasPressed) {
                liveOffset = Math.max(0.0, liveOffset - 0.002);
                applyStep(robot.servoTubeWheel, currentStep);
            }
            dpadLeftWasPressed = dpadLeft;

            // Button X: Jump straight to Step 7 (end of last shot, ready to start loading)
            if (btnX && !xWasPressed) {
                applyStep(robot.servoTubeWheel, 7);
            }
            xWasPressed = btnX;

            // Button Y: Jump straight to Step 3 (fully loaded / primed for match)
            if (btnY && !yWasPressed) {
                applyStep(robot.servoTubeWheel, 3);
            }
            yWasPressed = btnY;

            // --- Telemetry Display ---
            telemetry.addData("=== PRELOAD LOADER ===", "");
            telemetry.addData("Current Slot/Step", "Step %d / Pos: %.4f", currentStep, getTargetPosition(currentStep));
            telemetry.addData("Live Baseline Offset", "%.4f (Dpad Left/Rt to trim)", liveOffset);
            if (currentStep == 3) {
                telemetry.addData("LOAD STATUS", ">>> FULLY LOADED & PRIMED (Step 3) <<<");
            } else if (currentStep == 7) {
                telemetry.addData("LOAD STATUS", "At Step 7 (Insert Ball 1, then Dpad Down)");
            } else {
                telemetry.addData("LOAD STATUS", "Loading in progress (Step %d)", currentStep);
            }

            if (robot.servoTubeWheel != null) {
                telemetry.addData("Actual Servo Pos", "%.4f", robot.servoTubeWheel.getPosition());
            } else {
                telemetry.addData("Servo Status", "NULL (servoTubeWheel NOT FOUND in config!)");
            }
            telemetry.addLine();
            telemetry.addData("=== SENSOR STATUS ===", "");
            colorSensorSubsystem.addTelemetry(telemetry);
            telemetry.addLine();
            telemetry.addLine("Controls (Gamepad 1 or 2):");
            telemetry.addLine("  Dpad DOWN   : Step BACKWARD (Step 7 -> 6 -> 5 -> 4 -> 3)");
            telemetry.addLine("  Dpad UP     : Step FORWARD");
            telemetry.addLine("  Dpad RT/LFT : Fine trim offset (+/- 0.002)");
            telemetry.addLine("  [X]       : Jump to Step 7 (Start of loading)");
            telemetry.addLine("  [Y]       : Jump to Step 3 (Fully loaded)");
            telemetry.update();
        }

        // Safety shutdown
        if (robot.motorIntake != null) robot.motorIntake.setPower(0);
        if (robot.motorLauncher != null) robot.motorLauncher.setPower(0);
    }
}
