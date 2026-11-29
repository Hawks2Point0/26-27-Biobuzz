package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/** Shoots while the flywheel is at speed, then shuts everything off. Call update() every loop. */
public class ShooterSystem {

    private static final double FLYSPEED = 1650;
    private static final double HOOD_POS = 0.35;
    private static final double SPEED_TOLERANCE = 75;
    private static final long FEED_MS = 2500;
    private static final long MAX_SHOOT_MS = 1000;

    private final DcMotorEx shooter, intake, transfur;
    private final Servo hood;
    private final ElapsedTime timer = new ElapsedTime();
    private boolean shooting = false;
    private double feedTimeMs = 0;
    private long lastUpdateNanos;

    public ShooterSystem(OpMode opMode) {
        shooter = opMode.hardwareMap.get(DcMotorEx.class, "shooter");
        intake = opMode.hardwareMap.get(DcMotorEx.class, "intake");
        transfur = opMode.hardwareMap.get(DcMotorEx.class, "transfur");
        hood = opMode.hardwareMap.get(Servo.class, "hood");
        shooter.setVelocityPIDFCoefficients(81.8, 0.2, 0, 11.9588);
        intake.setDirection(DcMotor.Direction.REVERSE);
    }

    public void startShoot() {
        hood.setPosition(HOOD_POS);
        shooter.setVelocity(FLYSPEED);
        timer.reset();
        feedTimeMs = 0;
        lastUpdateNanos = System.nanoTime();
        shooting = true;
    }

    public boolean isShooting() {
        return shooting;
    }

    public void update() {
        if (!shooting) return;

        long now = System.nanoTime();
        double elapsedMs = (now - lastUpdateNanos) / 1_000_000.0;
        lastUpdateNanos = now;

        if (timer.milliseconds() > MAX_SHOOT_MS) {
            stop();
        } else if (Math.abs(shooter.getVelocity()) >= FLYSPEED - SPEED_TOLERANCE) {
            transfur.setVelocity(2600);
            intake.setVelocity(2400);
            feedTimeMs += elapsedMs;
            if (feedTimeMs >= FEED_MS) {
                stop();
            }
        } else {
            transfur.setVelocity(0);
            intake.setVelocity(0);
        }
    }

    public void stop() {
        shooting = false;
        shooter.setVelocity(0);
        transfur.setVelocity(0);
        intake.setVelocity(0);
    }
}
