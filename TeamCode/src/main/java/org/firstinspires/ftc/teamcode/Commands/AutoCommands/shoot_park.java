//
//        package org.firstinspires.ftc.teamcode.Commands.AutoCommands;
//
//import static com.pedropathing.api.Paths.curve;
//
//import com.pedropathing.api.PoseFactory;
//import com.pedropathing.follower.Follower;
//import com.pedropathing.paths.Path;
//
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.util.ElapsedTime;
//
//import com.turtletracerlib.auto.Alliance;
//import com.turtletracerlib.auto.AutoConfig;
//import com.turtletracerlib.auto.AutoContext;
//import com.turtletracerlib.auto.AutoRegistry;
//import com.turtletracerlib.auto.AutoSelector;
//import com.turtletracerlib.auto.MirrorAxes;
//import com.turtletracerlib.auto.MirrorPolicy;
//
//import org.firstinspires.ftc.teamcode.pedro.Constants;
//import org.firstinspires.ftc.teamcode.Subsystems.ShooterSystem;
//
//@Autonomous(name = "shoot_park", group = "Autonomous")
//public class shoot_park extends OpMode {
//
//    public Follower follower;
//
//    private ShooterSystem shooterSystem;
//
//    private final PoseFactory p = PoseFactory.degrees();
//
//    private int pathState;
//
//    private ElapsedTime pathTimer;
//
//    private Paths paths;
//
//    private AutoSelector<AutoContext> selector;
//
//    private AutoContext ctx;
//
//    @Override
//    public void init() {
//
//        follower = Constants.create(hardwareMap);
//
//        shooterSystem = new ShooterSystem(this);
//
//        pathTimer = new ElapsedTime();
//
//        selector = new AutoSelector<>(
//                new AutoRegistry<AutoContext>()
//                        .add("shoot_park", c -> c),
//
//                AutoConfig.builder()
//                        .baseAlliance(Alliance.RED)
//                        .mirrorPolicy(MirrorPolicy.FOLLOW_ALLIANCE)
//                        .mirrorAxes(MirrorAxes.BOTH)
//                        .build()
//        );
//
//        telemetry.addLine("Shoot Park Initialized");
//        telemetry.update();
//    }
//
//    @Override
//    public void init_loop() {
//
//        selector.update(gamepad1, telemetry);
//
//        telemetry.update();
//    }
//
//    @Override
//    public void start() {
//
//        ctx = selector.buildSelected();
//
//        follower.setPose(
//                ctx.pose(p.of(9.000, 12.994, 0.000))
//        );
//
//        paths = new Paths(follower, ctx);
//
//        pathState = 0;
//    }
//
//    @Override
//    public void loop() {
//
//        follower.update();
//
//        shooterSystem.update();
//
//        pathState = autonomousPathUpdate();
//
//        // Standard FTC telemetry
//
//        telemetry.addData("Path State", pathState);
//
//        telemetry.addData("X", follower.pose().x());
//
//        telemetry.addData("Y", follower.pose().y());
//
//        telemetry.addData(
//                "Heading",
//                follower.pose().heading()
//        );
//
//        telemetry.addData(
//                "Shooter Velocity",
//                shooterSystem.getShooterVelocity()
//        );
//
//        telemetry.addData(
//                "Shooter Ready",
//                shooterSystem.isReady()
//        );
//
//        telemetry.addData(
//                "Shooting",
//                shooterSystem.isShooting()
//        );
//
//        telemetry.update();
//    }
//
//    public static class Paths {
//
//        private static final PoseFactory p = PoseFactory.degrees();
//
//        public Path DriveToShoot;
//
//        public Path PARK;
//
//        public Paths(Follower follower, AutoContext ctx) {
//
//            DriveToShoot = curve(
//                    ctx.pose(p.of(9.000, 12.994, 0.0)),
//                    ctx.pose(p.of(37.518, 24.839, 0.0)),
//                    ctx.pose(p.of(60.250, 11.000, 0.0))
//            ).linear(
//                    ctx.heading(Math.toRadians(0)),
//                    ctx.heading(Math.toRadians(90))
//            );
//
//            PARK = curve(
//                    ctx.pose(p.of(60.250, 11.000, 0.0)),
//                    ctx.pose(p.of(12.042, 52.000, 0.0)),
//                    ctx.pose(p.of(12.791, 96.888, 0.0))
//            ).linear(
//                    ctx.heading(Math.toRadians(90)),
//                    ctx.heading(Math.toRadians(0))
//            );
//        }
//    }
//
//    public int autonomousPathUpdate() {
//
//        switch (pathState) {
//
//            case 0:
//
//                follower.follow(paths.DriveToShoot);
//
//                setPathState(1);
//
//                break;
//
//            case 1:
//
//                if (!follower.isBusy()) {
//
//                    setPathState(2);
//                }
//
//                break;
//
//            case 2:
//
//                follower.hold(
//                        follower.pose().withHeading(
//                                ctx.heading(1.571)
//                        )
//                );
//
//                follower.algorithm().reset();
//
//                setPathState(3);
//
//                break;
//
//            case 3:
//
//                if (
//                        Math.abs(
//                                com.pedropathing.utils.Angle.error(
//                                        follower.pose().heading(),
//                                        ctx.heading(1.571)
//                                )
//                        ) < 0.01
//                ) {
//
//                    setPathState(4);
//                }
//
//                break;
//
//            case 4:
//
//                shooterSystem.spinUp();
//
//                setPathState(5);
//
//                break;
//
//            case 5:
//
//                if (shooterSystem.isReady()) {
//
//                    shooterSystem.startShoot();
//
//                    setPathState(6);
//                }
//
//                break;
//
//            case 6:
//
//                if (!shooterSystem.isShooting()) {
//
//                    setPathState(7);
//                }
//
//                break;
//
//            case 7:
//
//                follower.follow(paths.PARK);
//
//                setPathState(8);
//
//                break;
//
//            case 8:
//
//                if (!follower.isBusy()) {
//
//                    setPathState(9);
//                }
//
//                break;
//
//            case 9:
//
//                shooterSystem.stop();
//
//
//                requestOpModeStop();
//
//                pathState = -1;
//
//                break;
//        }
//
//        return pathState;
//    }
//
//    public void setPathState(int pState) {
//
//        pathState = pState;
//
//        pathTimer.reset();
//    }
//
//    @Override
//    public void stop() {
//
//        if (shooterSystem != null) {
//
//            shooterSystem.stop();
//        }
//    }
//}
