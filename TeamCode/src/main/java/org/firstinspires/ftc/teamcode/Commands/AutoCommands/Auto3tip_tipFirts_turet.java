/* ============================================================= *
 *   Based on a Turtle Tracer auto-generated file (v2.7.1),      *
 *   then edited by hand to add the shooter and flower collector *
 *   from shoot_park_park_zone.                                  *
 *                                                               *
 *   NOTE: if you re-export this auto from Turtle Tracer it will *
 *   overwrite these changes. Keep a copy, or rename the class.  *
 * ============================================================= */

package org.firstinspires.ftc.teamcode.Commands.AutoCommands;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;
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

@Autonomous(name = "3tip_tipFirts_turet", group = "Autonomous")
public class Auto3tip_tipFirts_turet extends OpMode {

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

    /** Safety: if the shooter never reports "done", move on after this long. */
    private static final double SHOOT_TIMEOUT_MS = 4000;

    // =========================
    // FLOWER COLLECTOR (two servos, opposite sides)
    // =========================

    private Servo flowerLeft;
    private Servo flowerRight;

    private static final double FLOWER_DOWN = 0.525;
    private static final double FLOWER_UP = 0.28;

    /** How long to sit still and collect at the end of an intake path. */
    private static final double COLLECT_WAIT_MS = 1000;

    // =========================
    // INIT
    // =========================

    @Override
    public void init() {
        pathTimer = new ElapsedTime();

        follower = Constants.create(hardwareMap);

        shooterSystem = new ShooterSystem(this);

        // Flower collector servos (no position command during init)
        flowerLeft = hardwareMap.get(Servo.class, "flowerLeft");
        flowerRight = hardwareMap.get(Servo.class, "flowerRight");
        flowerRight.setDirection(Servo.Direction.REVERSE);

        // Alliance menu: D-pad left/right picks the alliance before Start.
        selector = new AutoSelector<>(
                new AutoRegistry<AutoContext>().add("3tip_tipFirts_turet", c -> c),
                AutoConfig.builder()
                        .baseAlliance(Alliance.RED)                  // side these paths are drawn for
                        .mirrorPolicy(MirrorPolicy.FOLLOW_ALLIANCE)  // mirror for the other alliance
                        .mirrorAxes(MirrorAxes.BOTH)
                        .build()
        );

        telemetry.addData("Status", "Initialized");
        telemetry.update();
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

        follower.setPose(ctx.pose(p.of(62.521, 133.000, 90.000)));

        paths = new Paths(follower, ctx);

        setFlower(false);          // collector UP
        shooterSystem.spinUp();    // spin up right away

        setPathState(0);
    }

    // =========================
    // LOOP
    // =========================

    @Override
    public void loop() {
        follower.update();
        shooterSystem.update();

        pathState = autonomousPathUpdate();

        telemetry.addData("Path State", pathState);
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", follower.pose().heading());
        telemetry.addData("Shooter Velocity", shooterSystem.getShooterVelocity());
        telemetry.addData("Shooter Ready", shooterSystem.isReady());
        telemetry.addData("Shooting", shooterSystem.isShooting());
        telemetry.update();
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

    // =========================
    // HELPERS
    // =========================

    private void setFlower(boolean down) {
        double pos = down ? FLOWER_DOWN : FLOWER_UP;
        flowerLeft.setPosition(pos);
        flowerRight.setPosition(pos);
    }

    /** Start a path and go to the next state. */
    private void startPath(Path path, int nextState) {
        follower.follow(path);
        setPathState(nextState);
    }

    /** Go to nextState once the follower has finished its path. */
    private void whenPathDone(int nextState) {
        if (!follower.isBusy()) {
            setPathState(nextState);
        }
    }

    /** Go to nextState once shooting is finished (or timed out). */
    private void whenShootDone(int nextState) {
        if (!shooterSystem.isShooting() || pathTimer.milliseconds() > SHOOT_TIMEOUT_MS) {
            setPathState(nextState);
        }
    }

    public void setPathState(int pState) {
        pathState = pState;
        pathTimer.reset();
    }

    // =========================
    // PATHS
    // =========================

    public static class Paths {

        private static final PoseFactory p = PoseFactory.degrees();
        public Path DriveToShoot1;
        public Path Flower1move2;
        public Path Movefoward3;
        public Path Shoot35;
        public Path Flowermove6;
        public Path moverotate7;
        public Path Shoot75;
        public Path Garden;
        public Path Runflowerintake4;
        public Path Shootsetup7;
        public Path Shootcode75;
        public Path Park;

        public Paths(Follower follower, AutoContext ctx) {
            DriveToShoot1 = line(
                    ctx.pose(p.of(62.521, 133.000, 0.0)),
                    ctx.pose(p.of(62.521, 131.166, 0.0))
            ).linear(
                    ctx.heading(Math.toRadians(90)),
                    ctx.heading(Math.toRadians(90))
            );

            // Slowed to 22 in/s. If the build fails with "cannot find symbol
            // foresightConfig", delete the .with(...) line.
            Flower1move2 = curve(
                    ctx.pose(p.of(62.521, 131.166, 0.0)),
                    ctx.pose(p.of(59.591, 78.993, 0.0)),
                    ctx.pose(p.of(49.000, 128.490, 0.0))
            )
                    .linear(
                            ctx.heading(Math.toRadians(90)),
                            ctx.heading(Math.toRadians(90))
                    )
                    .with(Constants.foresightConfig.maxVelocityConstraint.at(22.0));

            Movefoward3 = curve(
                    ctx.pose(p.of(49.000, 128.490, 0.0)),
                    ctx.pose(p.of(53.489, 123.766, 0.0)),
                    ctx.pose(p.of(36.943, 128.490, 0.0))
            ).linear(
                    ctx.heading(Math.toRadians(90)),
                    ctx.heading(Math.toRadians(90))
            );

            Shoot35 = line(
                    ctx.pose(p.of(36.943, 128.490, 0.0)),
                    ctx.pose(p.of(36.943, 126.925, 0.0))
            ).linear(
                    ctx.heading(Math.toRadians(90)),
                    ctx.heading(Math.toRadians(90))
            );

            Flowermove6 = curve(
                    ctx.pose(p.of(36.943, 126.925, 0.0)),
                    ctx.pose(p.of(20.205, 92.000, 0.0)),
                    ctx.pose(p.of(46.500, 48.864, 0.0)),
                    ctx.pose(p.of(11.000, 50.341, 0.0))
            ).linear(
                    ctx.heading(Math.toRadians(90)),
                    ctx.heading(Math.toRadians(-1))
            );

            moverotate7 = line(
                    ctx.pose(p.of(11.000, 50.341, 0.0)),
                    ctx.pose(p.of(39.325, 15.467, 0.0))
            ).linear(
                    ctx.heading(Math.toRadians(-1)),
                    ctx.heading(Math.toRadians(-90))
            );

            Shoot75 = line(
                    ctx.pose(p.of(39.325, 15.467, 0.0)),
                    ctx.pose(p.of(39.325, 17.204, 0.0))
            ).linear(
                    ctx.heading(Math.toRadians(-90)),
                    ctx.heading(Math.toRadians(-90))
            );

            Garden = line(
                    ctx.pose(p.of(39.325, 17.204, 0.0)),
                    ctx.pose(p.of(11.000, 13.688, 0.0))
            ).linear(
                    ctx.heading(Math.toRadians(-90)),
                    ctx.heading(Math.toRadians(-90))
            );

            Runflowerintake4 = line(
                    ctx.pose(p.of(11.000, 13.688, 0.0)),
                    ctx.pose(p.of(11.000, 11.000, 0.0))
            ).linear(
                    ctx.heading(Math.toRadians(-90)),
                    ctx.heading(Math.toRadians(-90))
            );

            Shootsetup7 = line(
                    ctx.pose(p.of(11.000, 11.000, 0.0)),
                    ctx.pose(p.of(39.325, 15.467, 0.0))
            ).linear(
                    ctx.heading(Math.toRadians(-90)),
                    ctx.heading(Math.toRadians(-90))
            );

            Shootcode75 = line(
                    ctx.pose(p.of(39.325, 15.467, 0.0)),
                    ctx.pose(p.of(39.325, 17.204, 0.0))
            ).linear(
                    ctx.heading(Math.toRadians(-90)),
                    ctx.heading(Math.toRadians(-90))
            );

            Park = curve(
                    ctx.pose(p.of(39.325, 17.204, 0.0)),
                    ctx.pose(p.of(23.239, 44.320, 0.0)),
                    ctx.pose(p.of(39.325, 120.226, 0.0)),
                    ctx.pose(p.of(11.000, 120.226, 0.0))
            ).linear(
                    ctx.heading(Math.toRadians(-90)),
                    ctx.heading(Math.toRadians(0))
            );
        }
    }

    // =========================
    // AUTONOMOUS STATE MACHINE
    // =========================

    public int autonomousPathUpdate() {
        switch (pathState) {

            // ---------- Preload: drive up and shoot ----------
            case 0: // let the shooter spin up for 1 s
                if (pathTimer.milliseconds() > 1000) setPathState(1);
                break;
            case 1:
                startPath(paths.DriveToShoot1, 2);
                break;
            case 2:
                whenPathDone(3);
                break;
            case 3:
                shooterSystem.startShoot();
                setPathState(4);
                break;
            case 4:
                whenShootDone(5);
                break;

            // ---------- Cycle 1: collect, then shoot ----------
            case 5:
                setFlower(true);
                startPath(paths.Flower1move2, 6);
                break;
            case 6:
                whenPathDone(7);
                break;
            case 7:
                startPath(paths.Movefoward3, 8);
                break;
            case 8:
                whenPathDone(9);
                break;
            case 9:
                setFlower(false);
                startPath(paths.Shoot35, 10);
                break;
            case 10:
                whenPathDone(11);
                break;
            case 11:
                shooterSystem.startShoot();
                setPathState(12);
                break;
            case 12:
                whenShootDone(13);
                break;

            // ---------- Cycle 2: collect, then shoot ----------
            case 13:
                setFlower(true);
                startPath(paths.Flowermove6, 14);
                break;
            case 14:
                whenPathDone(15);
                break;
            case 15: // sit still and collect
                if (pathTimer.milliseconds() > COLLECT_WAIT_MS) setPathState(16);
                break;
            case 16:
                setFlower(false);
                startPath(paths.moverotate7, 17);
                break;
            case 17:
                whenPathDone(18);
                break;
            case 18:
                startPath(paths.Shoot75, 19);
                break;
            case 19:
                whenPathDone(20);
                break;
            case 20:
                shooterSystem.startShoot();
                setPathState(21);
                break;
            case 21:
                whenShootDone(22);
                break;

            // ---------- Cycle 3: garden collect, then shoot ----------
            case 22:
                setFlower(true);
                startPath(paths.Garden, 23);
                break;
            case 23:
                whenPathDone(24);
                break;
            case 24:
                startPath(paths.Runflowerintake4, 25);
                break;
            case 25:
                whenPathDone(26);
                break;
            case 26: // sit still and collect
                if (pathTimer.milliseconds() > COLLECT_WAIT_MS) setPathState(27);
                break;
            case 27:
                setFlower(false);
                startPath(paths.Shootsetup7, 28);
                break;
            case 28:
                whenPathDone(29);
                break;
            case 29:
                startPath(paths.Shootcode75, 30);
                break;
            case 30:
                whenPathDone(31);
                break;
            case 31:
                shooterSystem.startShoot();
                setPathState(32);
                break;
            case 32:
                whenShootDone(33);
                break;

            // ---------- Park ----------
            case 33:
                shooterSystem.stop();
                startPath(paths.Park, 34);
                break;
            case 34:
                whenPathDone(35);
                break;
            case 35:
                requestOpModeStop();
                pathState = -1;
                break;
        }
        return pathState;
    }
}
