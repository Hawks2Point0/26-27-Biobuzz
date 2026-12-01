package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import com.qualcomm.robotcore.util.ElapsedTime;

public class ShooterSystem {

    // =========================
    // SHOOTER SETTINGS
    // =========================

    private static final double FLYSPEED = 1475;
    private static final double HOOD_POS = 0.275;

    private static final double SPEED_TOLERANCE = 75;

    private static final long FEED_MS = 3000;
    private static final long MAX_SHOOT_MS = 3500;

    // =========================
    // HARDWARE
    // =========================

    private final DcMotorEx shooter;
    private final DcMotorEx intake;
    private final DcMotorEx transfur;

    private final Servo hood;

    // =========================
    // TIMERS
    // =========================

    private final ElapsedTime timer = new ElapsedTime();

    private boolean shooting = false;
    private boolean spunUp = false;

    private double feedTimeMs = 0;

    private long lastUpdateNanos;

    // =========================
    // CONSTRUCTOR
    // =========================

    public ShooterSystem(OpMode opMode) {

        shooter = opMode.hardwareMap.get(
                DcMotorEx.class, "shooter");

        intake = opMode.hardwareMap.get(
                DcMotorEx.class, "intake");

        transfur = opMode.hardwareMap.get(
                DcMotorEx.class, "transfur");

        hood = opMode.hardwareMap.get(
                Servo.class, "hood");

        shooter.setVelocityPIDFCoefficients(
                81.8, 0.2, 0, 11.9588
        );

        intake.setDirection(DcMotor.Direction.REVERSE);

        shooter.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        intake.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        transfur.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );
    }

    // =========================
    // SPIN UP
    // =========================

    public void spinUp() {

        hood.setPosition(HOOD_POS);

        shooter.setVelocity(FLYSPEED);

        spunUp = true;
    }

    // =========================
    // START SHOOTING
    // =========================

    public void startShoot() {

        if (!spunUp) {
            spinUp();
        }

        timer.reset();

        feedTimeMs = 0;

        lastUpdateNanos = System.nanoTime();

        shooting = true;
    }

    // =========================
    // STATUS
    // =========================

    public boolean isShooting() {
        return shooting;
    }

    public boolean isSpunUp() {
        return spunUp;
    }

    public boolean isReady() {

        return Math.abs(shooter.getVelocity())
                >= FLYSPEED - SPEED_TOLERANCE;
    }

    public double getShooterVelocity() {
        return shooter.getVelocity();
    }

    // =========================
    // UPDATE
    // =========================

    public void update() {

        // Nothing running
        if (!spunUp && !shooting) {
            return;
        }

        // Keep flywheel spinning
        if (spunUp) {
            shooter.setVelocity(FLYSPEED);
        }

        // Spin up without feeding
        if (!shooting) {
            intake.setVelocity(0);
            transfur.setVelocity(0);
            return;
        }

        // Calculate elapsed time
        long now = System.nanoTime();

        double elapsedMs =
                (now - lastUpdateNanos) / 1_000_000.0;

        lastUpdateNanos = now;

        // Shoot timeout
        if (timer.milliseconds() >= MAX_SHOOT_MS) {
            stop();
            return;
        }

        // Wait for flywheel speed before feeding
        if (isReady()) {

            intake.setVelocity(2400);

            transfur.setVelocity(2600);

            feedTimeMs += elapsedMs;

            // Finish feeding
            if (feedTimeMs >= FEED_MS) {
                stop();
            }

        } else {

            intake.setVelocity(0);

            transfur.setVelocity(0);
        }
    }

    // =========================
    // STOP
    // =========================

    public void stop() {

        shooting = false;
        spunUp = false;

        shooter.setVelocity(0);

        intake.setVelocity(0);

        transfur.setVelocity(0);
    }
}