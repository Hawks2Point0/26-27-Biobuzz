/*
 * =============================================================
 *                 Turtle Tracer — Auto-Generated
 *
 *  Version: 2.7.1.
 *  Copyright (c) 2026 Matthew Allen
 *
 *  THIS FILE IS AUTO-GENERATED — DO NOT EDIT MANUALLY.
 * =============================================================
 */

package org.firstinspires.ftc.teamcode.Commands.AutoCommands;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.turtletracerlib.auto.Alliance;
import com.turtletracerlib.auto.AutoConfig;
import com.turtletracerlib.auto.AutoContext;
import com.turtletracerlib.auto.AutoRegistry;
import com.turtletracerlib.auto.AutoSelector;
import com.turtletracerlib.auto.MirrorAxes;
import com.turtletracerlib.auto.MirrorPolicy;

import org.firstinspires.ftc.teamcode.Subsystems.ShooterSystem;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.qualcomm.robotcore.hardware.Servo;

@Autonomous(name = "shoot_park(from park)", group = "Autonomous")
public class shoot_park_park_zone extends OpMode {

    // =========================
    // PEDRO PATHING
    // =========================

    public Follower follower;

    private final PoseFactory p = PoseFactory.degrees();

    private int pathState = 0;

    private ElapsedTime pathTimer;

    private Paths paths;

    // =========================
    // ALLIANCE SELECTOR
    // =========================

    private AutoSelector<AutoContext> selector;

    private AutoContext ctx;

    // =========================
    // SHOOTER
    // =========================

    private ShooterSystem shooterSystem;

    // =========================
    // FLOWER COLLECTOR (two servos, opposite sides)
    // =========================
    // Same setup as the teleops: right servo is reversed so both use the
    // same position numbers. The collector is sent UP when PLAY is pressed
    // (nothing is sent during init).

    private Servo flowerLeft;
    private Servo flowerRight;

    private static final double FLOWER_DOWN = 0.525;
    private static final double FLOWER_UP = 0.28;

    // =========================
    // INIT
    // =========================

    @Override
    public void init() {
        pathTimer = new ElapsedTime();
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        follower = Constants.create(hardwareMap);

        shooterSystem = new ShooterSystem(this);

        // Flower collector servos (no position command here, only setup)
        flowerLeft = hardwareMap.get(Servo.class, "flowerLeft");
        flowerRight = hardwareMap.get(Servo.class, "flowerRight");
        flowerRight.setDirection(Servo.Direction.REVERSE);

        // Alliance menu
        selector = new AutoSelector<>(
                new AutoRegistry<AutoContext>()
                        .add("shoot_park", c -> c),

                AutoConfig.builder()
                        .baseAlliance(Alliance.RED)
                        .mirrorPolicy(MirrorPolicy.FOLLOW_ALLIANCE)
                        .mirrorAxes(MirrorAxes.BOTH)
                        .build()
        );
    }

    // =========================
    // INIT LOOP
    // =========================

    @Override
    public void init_loop() {

        selector.update(gamepad1, telemetry);
    }

    // =========================
    // START
    // =========================

    @Override
    public void start() {

        ctx = selector.buildSelected();

        follower.setPose(
                p.of(8.000, 136.000, 0.000)
        );

        paths = new Paths(follower);

        // FLOWER COLLECTOR UP
        setFlower(false);

        // SPIN UP SHOOTER IMMEDIATELY
        shooterSystem.spinUp();

        // Start at path state 0
        pathState = 0;
    }

    // =========================
    // LOOP
    // =========================

    @Override
    public void loop() {

        // Update Pedro
        follower.update();

        // Update shooter
        shooterSystem.update();

        // Update autonomous state machine
        pathState = autonomousPathUpdate();

        // =========================
        // TELEMETRY
        // =========================

        telemetry.addData("Path State", pathState);

        telemetry.addData(
                "X",
                follower.pose().x()
        );

        telemetry.addData(
                "Y",
                follower.pose().y()
        );

        telemetry.addData(
                "Heading",
                follower.pose().heading()
        );

        telemetry.addData(
                "Shooter Velocity",
                shooterSystem.getShooterVelocity()
        );

        telemetry.addData(
                "Shooter Ready",
                shooterSystem.isReady()
        );

        telemetry.addData(
                "Shooting",
                shooterSystem.isShooting()
        );

        telemetry.update();
    }

    // =========================
    // FLOWER COLLECTOR
    // =========================

    private void setFlower(boolean down) {

        double pos = down ? FLOWER_DOWN : FLOWER_UP;

        flowerLeft.setPosition(pos);
        flowerRight.setPosition(pos);
    }

    // =========================
    // PATHS
    // =========================

    public static class Paths {

        private static final PoseFactory p = PoseFactory.degrees();
        public Path DriveToShoot;
        public Path PARK;

        public Paths(Follower follower) {
            DriveToShoot = curve(
                    p.of(8.000, 136.000, 0.0),
                    p.of(33.100, 115.730, 0.0),
                    p.of(60.019, 107.183, 0.0),
                    p.of(62.246, 132.003, 0.0)
            ).linear(Math.toRadians(0), Math.toRadians(90));

            PARK = curve(
                    p.of(62.246, 132.003, 0.0),
                    p.of(48.000, 104.000, 0.0),
                    p.of(12.042, 118.604, 0.0)
            ).linear(Math.toRadians(90), Math.toRadians(0));
        }
    }



    // =========================
    // AUTONOMOUS STATE MACHINE
    // =========================

    public int autonomousPathUpdate() {

        switch (pathState) {

            // =========================
            // STATE 0
            // DRIVE TO SHOOTING POSITION
            // =========================

            case 0:

                follower.follow(paths.DriveToShoot);

                setPathState(1);

                break;

            // =========================
            // STATE 1
            // WAIT UNTIL DRIVE FINISHES
            // =========================

            case 1:

                if (!follower.isBusy()) {

                    setPathState(2);
                }

                break;

            // =========================
            // STATE 2
            // WAIT 15 SECONDS, THEN START SHOOTING
            // =========================

            case 2:
                if (pathTimer.milliseconds() > 9000) {
                    shooterSystem.startShoot();
                    setPathState(3);
                }
                break;

            // =========================
            // STATE 3
            // WAIT FOR SHOOTING TO FINISH
            // =========================

            case 3:
                if (!shooterSystem.isShooting()) {
                    setPathState(4);
                }
                break;


            // =========================
            // STATE 4
            // DRIVE TO PARK
            // =========================

            case 4:

                follower.follow(paths.PARK);

                setPathState(5);

                break;

            // =========================
            // STATE 5
            // WAIT FOR PARK
            // =========================

            case 5:

                if (!follower.isBusy()) {

                    setPathState(6);
                }

                break;

            // =========================
            // STATE 6
            // FINISH
            // =========================

            case 6:

                shooterSystem.stop();

                requestOpModeStop();

                pathState = -1;

                break;
        }

        return pathState;
    }

    // =========================
    // STATE SETTER
    // =========================

    public void setPathState(int pState) {

        pathState = pState;
        pathTimer.reset();
    }

    // =========================
    // STOP
    // =========================

    @Override
    public void stop() {

        if (shooterSystem != null) {
            shooterSystem.stop();
        }
    }
}