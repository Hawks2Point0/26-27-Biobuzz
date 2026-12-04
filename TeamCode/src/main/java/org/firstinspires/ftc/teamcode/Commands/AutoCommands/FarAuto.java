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

@Autonomous(name = "FarAuto", group = "Autonomous")
public class FarAuto extends OpMode {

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

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        follower = Constants.create(hardwareMap);

        pathTimer = new ElapsedTime();

        shooterSystem = new ShooterSystem(this);

        // Flower collector servos (no position command here, only setup)
        flowerLeft = hardwareMap.get(Servo.class, "flowerLeft");
        flowerRight = hardwareMap.get(Servo.class, "flowerRight");
        flowerRight.setDirection(Servo.Direction.REVERSE);

        // Alliance menu
        selector = new AutoSelector<>(
                new AutoRegistry<AutoContext>()
                        .add("FarAuto", c -> c),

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
                ctx.pose(p.of(58.843, 9.761, -90.000))
        );

        paths = new Paths(follower, ctx);

        // FLOWER COLLECTOR UP
        setFlower(false);

        // SPIN UP SHOOTER IMMEDIATELY
        shooterSystem.spinUp();

        // Start at path state 0
        pathState = 0;
        pathTimer.reset();
    }

    // =========================
    // LOOP
    // =========================

    @Override
    public void loop() {
  //wqj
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
        public Path line1;
        public Path line2;

        public Paths(Follower follower, AutoContext ctx) {
            line1 = line(
                    ctx.pose(p.of(58.843, 9.761, 0.0)),
                    ctx.pose(p.of(58.843, 11.000, 0.0))
            ).constant(ctx.heading(Math.toRadians(-90)));

            line2 = curve(
                    ctx.pose(p.of(58.843, 11.000, 0.0)),
                    ctx.pose(p.of(17.259, 47.806, 0.0)),
                    ctx.pose(p.of(11.953, 97.243, 0.0))
            ).linear(
                    ctx.heading(Math.toRadians(-90)),
                    ctx.heading(Math.toRadians(-90))
            );
        }
    }

    // =========================
    // AUTONOMOUS STATE MACHINE
    // =========================

    public int autonomousPathUpdate() {

        switch (pathState) {

            // =========================
            // STATE 0
            // START
            // =========================

            case 0:

                setPathState(1);

                break;

            // =========================
            // STATE 1
            // WAIT 750 MS
            // =========================

            case 1:

                if (pathTimer.milliseconds() > 750) {

                    setPathState(2);
                }

                break;

            // =========================
            // STATE 2
            // START SHOOTING
            // =========================

            case 2:

                shooterSystem.startShoot();

                setPathState(3);

                break;

            // =========================
            // STATE 3
            // WAIT FOR SHOOTING
            // =========================

            case 3:

                if (!shooterSystem.isShooting()) {

                    setPathState(4);
                }

                break;

            // =========================
            // STATE 4
            // DRIVE LINE 1
            // =========================

            case 4:

                follower.follow(paths.line1);

                setPathState(5);

                break;

            // =========================
            // STATE 5
            // WAIT UNTIL LINE 1 FINISHES
            // =========================

            case 5:

                if (!follower.isBusy()) {

                    setPathState(6);
                }

                break;

            // =========================
            // STATE 6
            // DRIVE LINE 2
            // =========================

            case 6:

                follower.follow(paths.line2);

                setPathState(7);

                break;

            // =========================
            // STATE 7
            // WAIT UNTIL LINE 2 FINISHES
            // =========================

            case 7:

                if (!follower.isBusy()) {

                    setPathState(8);
                }

                break;

            // =========================
            // STATE 8
            // FINISH
            // =========================

            case 8:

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