package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Flower Collector Subsystem
 * Works for both TeleOp and Autonomous.
 */
public class FlowerSubsystem {

    private final Servo flowerLeft;
    private final Servo flowerRight;

    // Positions (tune these if needed)
    public static final double DOWN = 0.525;
    public static final double UP   = 0.285;

    private boolean isDown = false;

    public FlowerSubsystem(HardwareMap hardwareMap) {
        flowerLeft  = hardwareMap.get(Servo.class, "flowerLeft");
        flowerRight = hardwareMap.get(Servo.class, "flowerRight");

        flowerRight.setDirection(Servo.Direction.REVERSE);

        // Start raised
        setUp();
    }

    /** Lower the flower (collect position) */
    public void setDown() {
        isDown = true;
        setPosition(DOWN);
    }

    /** Raise the flower (stowed position) */
    public void setUp() {
        isDown = false;
        setPosition(UP);
    }

    /** Toggle between up and down */
    public void toggle() {
        if (isDown) setUp();
        else setDown();
    }

    /** Direct position control */
    public void setPosition(double position) {
        flowerLeft.setPosition(position);
        flowerRight.setPosition(position);
    }

    public boolean isDown() {
        return isDown;
    }

    public boolean isUp() {
        return !isDown;
    }

    public String getState() {
        return isDown ? "DOWN" : "UP";
    }
}
