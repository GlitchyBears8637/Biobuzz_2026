package org.firstinspires.ftc.teamcode.RobotHdw;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * CornerGuideSubsystem
 * 
 * Controls two drop-down corner guide servos (servoLeftCorner, servoRightCorner)
 * that deploy to direct balls into the intake, and retract when not in use.
 * 
 * To prevent servo motor burnout when pushed against balls, the floor, or walls,
 * PWM power is automatically disabled 0.4 seconds after deploying so the servos
 * relax and carry zero stall current while down.
 */
public class CornerGuideSubsystem {

    // --- Tunable Servo Positions ---
    public static double LEFT_RETRACTED  = 0.7;
    public static double LEFT_DEPLOYED   = 0.98;

    public static double RIGHT_RETRACTED = 0.7;
    public static double RIGHT_DEPLOYED  = 0.97;

    // Time (seconds) allowed for the servo to travel down before cutting power
    public static double DEPLOY_POWER_DURATION = 0.4;

    private final Servo servoLeftCorner;
    private final Servo servoRightCorner;

    private boolean isDeployed = false;
    private boolean buttonWasPressed = false;
    private boolean isPwmDisabled = false;
    private final ElapsedTime deployTimer = new ElapsedTime();

    public CornerGuideSubsystem(RobotHdw robot) {
        this.servoLeftCorner = robot.servoLeftCorner;
        this.servoRightCorner = robot.servoRightCorner;

        // Initialize to retracted position
        retract();
    }

    private void enablePwm() {
        if (servoLeftCorner instanceof ServoImplEx) {
            ((ServoImplEx) servoLeftCorner).setPwmEnable();
        }
        if (servoRightCorner instanceof ServoImplEx) {
            ((ServoImplEx) servoRightCorner).setPwmEnable();
        }
        isPwmDisabled = false;
    }

    private void disablePwm() {
        if (servoLeftCorner instanceof ServoImplEx) {
            ((ServoImplEx) servoLeftCorner).setPwmDisable();
        }
        if (servoRightCorner instanceof ServoImplEx) {
            ((ServoImplEx) servoRightCorner).setPwmDisable();
        }
        isPwmDisabled = true;
    }

    /**
     * Deploys both corner guides DOWN to guide balls into the intake.
     * Re-enables PWM power and starts the timer to relax them once in position.
     */
    public void deploy() {
        isDeployed = true;
        enablePwm();
        deployTimer.reset();

        if (servoLeftCorner != null) {
            servoLeftCorner.setPosition(LEFT_DEPLOYED);
        }
        if (servoRightCorner != null) {
            servoRightCorner.setPosition(RIGHT_DEPLOYED);
        }
    }

    /**
     * Retracts both corner guides UP into the robot.
     * Re-enables PWM power so the servos actively hold themselves tucked away.
     */
    public void retract() {
        isDeployed = false;
        enablePwm();

        if (servoLeftCorner != null) {
            servoLeftCorner.setPosition(LEFT_RETRACTED);
        }
        if (servoRightCorner != null) {
            servoRightCorner.setPosition(RIGHT_RETRACTED);
        }
    }

    /**
     * Toggles the deployment state between UP (retracted) and DOWN (deployed).
     */
    public void toggle() {
        if (isDeployed) {
            retract();
        } else {
            deploy();
        }
    }

    /**
     * Returns true if corner guides are currently deployed DOWN.
     */
    public boolean isDeployed() {
        return isDeployed;
    }

    /**
     * Periodic check that automatically cuts PWM power after the deploy motion finishes.
     */
    public void update() {
        if (isDeployed && !isPwmDisabled) {
            if (deployTimer.seconds() >= DEPLOY_POWER_DURATION) {
                disablePwm(); // Relax servos to 0 stall current
            }
        }
    }

    /**
     * TeleOp update loop that listens to a gamepad button toggle.
     */
    public void update(Gamepad gamepad) {
        if (gamepad != null) {
            // Uses Gamepad X with rising-edge detection to toggle
            if (gamepad.x && !buttonWasPressed) {
                toggle();
            }
            buttonWasPressed = gamepad.x;
        }

        update();
    }
}
