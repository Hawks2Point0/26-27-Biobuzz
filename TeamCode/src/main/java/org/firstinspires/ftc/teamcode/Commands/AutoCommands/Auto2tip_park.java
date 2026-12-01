/* ============================================================= *
 *                 Turtle Tracer — Auto-Generated                *
 *                                                               *
 *  Version: 2.7.1.                                              *
 *  Copyright (c) 2026 Matthew Allen                             *
 *                                                               *
 *  THIS FILE IS AUTO-GENERATED — DO NOT EDIT MANUALLY.          *
 *  Changes will be overwritten when regenerated.                *
 * ============================================================= */

package org.firstinspires.ftc.teamcode.Commands.AutoCommands;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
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
import org.firstinspires.ftc.teamcode.Subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterSystem;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "2tip_park", group = "Autonomous")
public class Auto2tip_park extends OpMode {

    public Follower follower; // Pathing follower instance
    private final PoseFactory p = PoseFactory.degrees();
    private int pathState; // Current autonomous path state (state machine)
    private ElapsedTime pathTimer; // Timer for path state machine
    private Paths paths; // Paths defined in the Paths class
    private AutoSelector<AutoContext> selector; // Alliance menu shown during init
    private AutoContext ctx; // The alliance picked, to mirror the paths for
    private ShooterSystem shooterSystem;
    private IntakeSubsystem intake;

    @Override
    public void init() {
        // ...
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        follower = Constants.create(hardwareMap);
        shooterSystem = new ShooterSystem(this);
        intake = new IntakeSubsystem(this);

        pathTimer = new ElapsedTime();
        // Alliance menu: D-pad left/right picks the alliance before Start.
        selector = new AutoSelector<>(
                new AutoRegistry<AutoContext>().add("2tip_park", c -> c),
                AutoConfig.builder()
                        .baseAlliance(Alliance.RED) // The side these paths are drawn for
                        .mirrorPolicy(MirrorPolicy.FOLLOW_ALLIANCE) // Mirrored when the driver picks the other one
                        .mirrorAxes(MirrorAxes.BOTH)
                        .build()
        );
    }

    @Override
    public void init_loop() {
        selector.update(gamepad1, telemetry); // Draw the alliance menu
    }

    @Override
    public void start() {
        ctx = selector.buildSelected(); // The alliance picked, and whether to mirror
        follower.setPose(ctx.pose(p.of(9.000, 25.000, 0.000)));
        paths = new Paths(follower, ctx); // Build paths for that alliance
    }

    @Override
    public void loop() {
        follower.update(); // Update follower
        shooterSystem.update(); // Run the shooter timing sequence
        pathState = autonomousPathUpdate(); // Update autonomous state machine

        // Log values to Driver Station
        telemetry.addData("Path State", pathState);
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", follower.pose().heading());
        telemetry.update();
    }

    /* ============================================================= *
     *                 Turtle Tracer — Auto-Generated                *
     *                                                               *
     *  Version: 2.7.1.                                              *
     *  Copyright (c) 2026 Matthew Allen                             *
     *                                                               *
     *  THIS FILE IS AUTO-GENERATED — DO NOT EDIT MANUALLY.          *
     *  Changes will be overwritten when regenerated.                *
     * ============================================================= */

    public static class Paths {

        private static final PoseFactory p = PoseFactory.degrees();
        public Path DriveToShoot;
        public Path intake;
        public Path moveshoot;
        public Path line4;
        public Path line5;
        public Path line6;
        public Path park;

        public Paths(Follower follower, AutoContext ctx) {
            // Max speeds are set through Constants.foresightConfig (Pedro's "Modifying Constants").
            // If the build fails with "cannot find symbol ... foresightConfig", your Constants class needs a public static ForesightConfig foresightConfig that your Follower is built from.
            DriveToShoot = line(
                    ctx.pose(p.of(60.000, 8.000, 0.0)),
                    ctx.pose(p.of(60.000, 11.000, 0.0))
            ).linear(
                    ctx.heading(Math.toRadians(-90)),
                    ctx.heading(Math.toRadians(-90))
            );

            intake = curve(
                    ctx.pose(p.of(60.000, 11.000, 0.0)),
                    ctx.pose(p.of(33.169, 18.056, 0.0)),
                    ctx.pose(p.of(30.790, 17.862, 0.0)),
                    ctx.pose(p.of(11.000, 11.000, 0.0))
            ).linear(
                    ctx.heading(Math.toRadians(-90)),
                    ctx.heading(Math.toRadians(180))
            );

            moveshoot = curve(
                    ctx.pose(p.of(11.000, 11.000, 0.0)),
                    ctx.pose(p.of(95.878, 40.642, 0.0)),
                    ctx.pose(p.of(62.528, 133.000, 0.0))
            ).linear(
                    ctx.heading(Math.toRadians(180)),
                    ctx.heading(Math.toRadians(-90))
            );

            line4 = curve(
                    ctx.pose(p.of(62.528, 133.000, 0.0)),
                    ctx.pose(p.of(60.000, 119.018, 0.0)),
                    ctx.pose(p.of(49.000, 117.908, 0.0))
            ).linear(ctx.heading(Math.toRadians(-90)), ctx.heading(Math.toRadians(90)));

            line5 = line(
                    ctx.pose(p.of(49.000, 117.908, 0.0)),
                    ctx.pose(p.of(49.000, 128.942, 0.0))
            ).linear(ctx.heading(Math.toRadians(90)), ctx.heading(Math.toRadians(90)));

            line6 = curve(
                    ctx.pose(p.of(49.000, 128.942, 0.0)),
                    ctx.pose(p.of(58.729, 117.908, 0.0)),
                    ctx.pose(p.of(62.528, 133.000, 0.0))
            )
                    .linear(ctx.heading(Math.toRadians(90)), ctx.heading(Math.toRadians(90)))
                    .with(Constants.foresightConfig.maxVelocityConstraint.at(25.0));

            park = curve(
                    ctx.pose(p.of(62.528, 133.000, 0.0)),
                    ctx.pose(p.of(46.500, 115.480, 0.0)),
                    ctx.pose(p.of(11.000, 117.908, 0.0))
            ).linear(ctx.heading(Math.toRadians(90)), ctx.heading(Math.toRadians(90)));
        }
    }


    public int autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                follower.follow(paths.DriveToShoot);
                setPathState(1);
                break;
            case 1:
                if (!follower.isBusy()) {
                    setPathState(2);
                }
                break;
            case 2:
                shooterSystem.startShoot();
                setPathState(3);
                break;
            case 3:
                if (!shooterSystem.isShooting()) {
                    setPathState(4);
                }
                break;
            case 4:
                intake.run();
                follower.follow(paths.line2);
                setPathState(5);
                break;
            case 5:
                if (!follower.isBusy()) {
                    setPathState(6);
                }
                break;
            case 6:
                follower.follow(paths.line3);
                setPathState(7);
                break;
            case 7:
                if (!follower.isBusy()) {
                    setPathState(8);
                }
                break;
            case 8:
                intake.stop();
                setPathState(9);
                break;
            case 9:
                if (pathTimer.milliseconds() > 250) {
                    setPathState(10);
                }
                break;
            case 10:
                follower.follow(paths.line4);
                setPathState(11);
                break;
            case 11:
                if (!follower.isBusy()) {
                    setPathState(12);
                }
                break;
            case 12:
                shooterSystem.startShoot();
                setPathState(13);
                break;
            case 13:
                if (!shooterSystem.isShooting()) {
                    setPathState(14);
                }
                break;
            case 14:
                follower.follow(paths.line5);
                setPathState(15);
                break;
            case 15:
                if (!follower.isBusy()) {
                    setPathState(16);
                }
                break;
            case 16:
                follower.follow(paths.line6);
                setPathState(17);
                break;
            case 17:
                if (!follower.isBusy()) {
                    setPathState(18);
                }
                break;
            case 18:
                follower.follow(paths.line7);
                setPathState(19);
                break;
            case 19:
                if (!follower.isBusy()) {
                    setPathState(20);
                }
                break;
            case 20:
                setPathState(21);
                break;
            case 21:
                if (pathTimer.milliseconds() > 500) {
                    setPathState(22);
                }
                break;
            case 22:
                follower.follow(paths.line8);
                setPathState(23);
                break;
            case 23:
                if (!follower.isBusy()) {
                    setPathState(24);
                }
                break;
            case 24:
                requestOpModeStop();
                pathState = -1;
                break;
        }
        return pathState;
    }

    public void setPathState(int pState) {
        pathState = pState;
        pathTimer.reset();
    }
}
