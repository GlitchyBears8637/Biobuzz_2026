package org.firstinspires.ftc.teamcode.RobotHdw;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * TubeOfDespairSubsystem
 * 
 * EDUCATIONAL OVERVIEW FOR ROOKIE PROGRAMMERS:
 * This subsystem manages the 4-section flighted rotary ball holder (the "Tube of Despair") 
 * driven by a 5-turn servo, mapped so that all 4 pockets span 1 full rotation (360° total = 0.00 to 0.20 position).
 * 
 * Key features:
 * 1. 4-Step Forward Indexing & 5th Press Rewind:
 *    - Starting State (0): Home (STARTING_OFFSET + 0.00)
 *    - Press 1 (Step 1): Moves forward to Pocket 2 (STARTING_OFFSET + 0.05)
 *    - Press 2 (Step 2): Moves forward to Pocket 3 (STARTING_OFFSET + 0.10)
 *    - Press 3 (Step 3): Moves forward to Pocket 4 (STARTING_OFFSET + 0.15)
 *    - Press 4 (Step 4): Moves forward to End of 4th Position (STARTING_OFFSET + 0.20)
 *    - Press 5 (Step 5): Rewinds back to Home (STARTING_OFFSET + 0.00) and resets count.
 * 2. Manual & Automatic Pocket Indexing: Supports both Gamepad 2 manual button steps (`dpad_up`) and auto-loading.
 * 3. Ball Presence & Count Tracking: Uses the 4 color sensors to track ball occupancy.
 */
public class TubeOfDespairSubsystem {

    private final RobotHdw robot;
    private final LauncherSubsystem launcherSubsystem;
    private final ColorSensorSubsystem colorSensorSubsystem;

    // --- Configurable Starting Position Offset ---
    public static double STARTING_OFFSET = 0.0460; // Baseline offset for physical alignment

    // --- 5-Turn Servo Pocket Step (90° = 0.05 on 5-turn scale) ---
    private static final double POCKET_STEP = 0.05;

    // --- Launch Timing Configuration ---
    public static double LAUNCH_STEP_INTERVAL = 0.4; // Time (seconds) between launch index steps

    // Hold duration threshold (seconds) on Dpad Down to trigger a full reset/rewind
    public static double DPAD_DOWN_HOLD_THRESHOLD = 0.5;

    // Time (seconds) the ball must sit in pocket 1 before auto-indexing if the player doesn't index
    public static double AUTO_INDEX_DELAY = 0.4;

    private int stepCount = 0; // Tracks manual/automatic step count (0 through 8)
    private boolean dpadUpWasPressed = false;
    private boolean dpadDownWasPressed = false;
    private boolean dpadDownHandledAsHold = false;
    private final ElapsedTime dpadDownTimer = new ElapsedTime();
    private boolean queueIsFull = false;
    private final ElapsedTime queueFullTimer = new ElapsedTime();
    private final ElapsedTime launchStepTimer = new ElapsedTime();
    private final ElapsedTime autoIndexTimer = new ElapsedTime();
    private boolean ballWaitingAutoIndex = false;
    private boolean lastBallDetectedState = false;

    public TubeOfDespairSubsystem(RobotHdw robot, LauncherSubsystem launcherSubsystem, ColorSensorSubsystem colorSensorSubsystem) {
        this.robot = robot;
        this.launcherSubsystem = launcherSubsystem;
        this.colorSensorSubsystem = colorSensorSubsystem;
        queueFullTimer.reset();
        launchStepTimer.reset();

        // Initialize servo to home position (starting offset)
        if (robot.servoTubeWheel != null) {
            robot.servoTubeWheel.setPosition(STARTING_OFFSET);
        }
    }

    /**
     * Calculates the target position for a given step (0 to 8) built on top of the starting offset.
     * Steps 1-4: Intake loading (0.05, 0.10, 0.15, 0.20)
     * Steps 5-8: Launch feeding (0.25, 0.30, 0.35, 0.40)
     *
     * @param step Step index (0 to 8)
     * @return Target servo position
     */
    public static double getStepPosition(int step) {
        if (step <= 0) return STARTING_OFFSET;
        return STARTING_OFFSET + (POCKET_STEP * step);
    }

    /**
     * Returns the exact number of balls currently detected in the 4-section tube (0 to 4).
     */
    public int getBallCount() {
        int ballCount = 0;
        for (int i = 1; i <= 4; i++) {
            if (hasBallAt(i)) {
                ballCount++;
            }
        }
        return ballCount;
    }

    /**
     * Checks if a specific position/slot (1 through 4) currently has a ball.
     */
    public boolean hasBallAt(int slot) {
        if (slot < 1 || slot > 4) return false;
        return colorSensorSubsystem.getDetectedColor(slot) != ColorSensorSubsystem.DetectedColor.NONE;
    }

    /**
     * Returns true if all 4 slots in the tube are occupied.
     */
    public boolean isQueueFull() {
        return queueIsFull;
    }

    /**
     * Returns true if the tube is completely empty (0 balls).
     */
    public boolean isQueueEmpty() {
        return getBallCount() == 0;
    }

    /**
     * Rewinds the multi-turn servo back to home position (STARTING_OFFSET) and resets step count.
     */
    public void rewind() {
        stepCount = 0;
        ballWaitingAutoIndex = false;
        if (robot.servoTubeWheel != null) {
            robot.servoTubeWheel.setPosition(STARTING_OFFSET);
        }
    }

    /**
     * Initializes the subsystem state when 4 preloaded balls are already sitting in the pockets.
     * Sets step count to 3 so that the 4th index shoots the first ball, followed by steps 5, 6, and 7.
     */
    public void setPreloaded() {
        stepCount = 3;
        ballWaitingAutoIndex = false;
        if (robot.servoTubeWheel != null) {
            robot.servoTubeWheel.setPosition(getStepPosition(3));
        }
    }

    /**
     * Reverses the tube wheel by one pocket/slot (moves backward by 1 step).
     * If already at home (step 0), it stays at home.
     */
    public void previousPocket() {
        if (stepCount > 0) {
            stepCount--;
            if (robot.servoTubeWheel != null) {
                robot.servoTubeWheel.setPosition(getStepPosition(stepCount));
            }
        } else {
            rewind();
        }
    }

    /**
     * Advances to the next step in sequence.
     * Steps 1 through 3: Intake indexing (preloading / intake pockets).
     * Step 4: Shoots 1st ball.
     * Step 5: Shoots 2nd ball.
     * Step 6: Shoots 3rd ball.
     * Step 7: Shoots 4th ball.
     * On the 8th call (stepCount > 7), it rewinds back to home (STARTING_OFFSET) and resets count to 0.
     */
    public void nextPocket() {
        ballWaitingAutoIndex = false; // Player or auto manually indexed; reset wait state
        stepCount++;
        if (stepCount > 7) {
            rewind(); // Rewind after 4th shot (Step 7)
        } else {
            double targetPosition = getStepPosition(stepCount);
            if (robot.servoTubeWheel != null) {
                robot.servoTubeWheel.setPosition(targetPosition);
            }
        }
    }

    /**
     * LOADING ROUTINE: Monitors Sensor 1 (intake entry).
     * If Sensor 1 sees a ball, it starts an auto-index timer.
     * If the player does not manually index with Dpad Up within AUTO_INDEX_DELAY (0.4s),
     * it automatically calls nextPocket() to advance the tube.
     */
    public void updateLoading() {
        int ballCount = getBallCount();
        boolean allSensorsDetecting = (ballCount == 4);

        if (allSensorsDetecting) {
            if (queueFullTimer.seconds() > 0.5) {
                queueIsFull = true;
            }
        } else {
            queueFullTimer.reset();
            queueIsFull = false;
        }

        if (queueIsFull || stepCount >= 4) {
            ballWaitingAutoIndex = false;
            return;
        }

        boolean isIntakeRunning = (robot.motorIntake != null && robot.motorIntake.getPower() != 0);
        boolean currentBallAt1 = hasBallAt(1);

        // When a ball first arrives at sensor 1
        if (isIntakeRunning && currentBallAt1 && !lastBallDetectedState) {
            ballWaitingAutoIndex = true;
            autoIndexTimer.reset();
        }

        // If the ball remains at sensor 1 and the player hasn't indexed yet
        if (ballWaitingAutoIndex && currentBallAt1) {
            if (autoIndexTimer.seconds() >= AUTO_INDEX_DELAY) {
                nextPocket(); // Auto-index since player hasn't pressed Dpad Up
                ballWaitingAutoIndex = false;
            }
        } else if (!currentBallAt1) {
            ballWaitingAutoIndex = false;
        }

        lastBallDetectedState = currentBallAt1;
    }

    /**
     * FIRING / UNLOADING ROUTINE: Steps through pockets (steps 5 through 8) at timed intervals
     * to launch balls when the launcher is up to speed. Once step 8 completes its interval, it rewinds.
     */
    public void updateUnloading() {
        if (launcherSubsystem.isRpmWithinTolerance()) {
            if (launchStepTimer.seconds() >= LAUNCH_STEP_INTERVAL) {
                launchStepTimer.reset();

                // If we haven't started launching yet, start at step 5
                if (stepCount < 4) {
                    stepCount = 4;
                }

                if (stepCount < 8) {
                    nextPocket(); // Advances through steps 5, 6, 7, 8
                } else {
                    rewind(); // Done firing all 4 balls, rewind back to home
                }
            }
        } else {
            // Keep timer primed so the first shot fires as soon as RPM is reached
            launchStepTimer.reset();
        }
    }

    /**
     * Main update loop called every cycle.
     */
    public void update() {
        if (launcherSubsystem.isRpmWithinTolerance() && (stepCount >= 4 || !isQueueEmpty())) {
            updateUnloading();
        } else {
            updateLoading();
        }
    }

    /**
     * Overloaded update method taking Gamepad 2 input for manual pocket stepping.
     * - Dpad Up (Tap): Steps forward (+1 pocket).
     * - Dpad Down (Tap): Steps backward (-1 pocket) to clear jams.
     * - Dpad Down (Hold > 0.5s): Full reset / rewind back to home (0.015).
     */
    public void update(Gamepad gamepad) {
        if (gamepad != null) {
            // Dpad Up: Advances forward to next step (+1 pocket)
            if (gamepad.dpad_up && !dpadUpWasPressed) {
                nextPocket();
            }
            dpadUpWasPressed = gamepad.dpad_up;

            // Dpad Down: Tap moves back 1 slot; Hold > 0.5s triggers full reset/rewind
            if (gamepad.dpad_down) {
                if (!dpadDownWasPressed) {
                    dpadDownTimer.reset();
                    dpadDownHandledAsHold = false;
                } else if (!dpadDownHandledAsHold && dpadDownTimer.seconds() >= DPAD_DOWN_HOLD_THRESHOLD) {
                    rewind(); // Held down > 0.5s -> Full reset
                    dpadDownHandledAsHold = true;
                }
            } else if (dpadDownWasPressed) {
                // Button was just released: if it was a quick tap, step backward 1 slot
                if (!dpadDownHandledAsHold && dpadDownTimer.seconds() < DPAD_DOWN_HOLD_THRESHOLD) {
                    previousPocket();
                }
            }
            dpadDownWasPressed = gamepad.dpad_down;
        }

        update();
    }
}
