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

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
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
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "2tip_park", group = "Autonomous")
@Configurable // Panels
public class Auto2tip_park extends OpMode {

  private TelemetryManager panelsTelemetry; // Panels Telemetry instance
  public Follower follower; // Pathing follower instance
  private final PoseFactory p = PoseFactory.degrees();
  private int pathState; // Current autonomous path state (state machine)
  private ElapsedTime pathTimer; // Timer for path state machine
  private Paths paths; // Paths defined in the Paths class
  private AutoSelector<AutoContext> selector; // Alliance menu shown during init
  private AutoContext ctx; // The alliance picked, to mirror the paths for

  @Override
  public void init() {
    panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
    // ...
    panelsTelemetry.debug("Status", "Initialized");
    panelsTelemetry.update(telemetry);

    follower = Constants.create(hardwareMap);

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
    follower.setPose(
      ctx.pose(p.of(cmToInches(152.400), cmToInches(28.195), -90.000))
    );
    paths = new Paths(follower, ctx); // Build paths for that alliance
  }

  @Override
  public void loop() {
    follower.update(); // Update follower
    pathState = autonomousPathUpdate(); // Update autonomous state machine

    // Log values to Panels and Driver Station
    panelsTelemetry.debug("Path State", pathState);
    panelsTelemetry.debug("X", follower.pose().x());
    panelsTelemetry.debug("Y", follower.pose().y());
    panelsTelemetry.debug("Heading", follower.pose().heading());
    panelsTelemetry.update(telemetry);
  }

  public static class Paths {

    private static final PoseFactory p = PoseFactory.degrees();
    public Path shoot1;
    public Path line2;
    public Path intake;
    public Path shoot2;
    public Path line5;
    public Path flowerintake;
    public Path shoot4;
    public Path line8;
    public Path line9;
    public Path line10;

    public Paths(Follower follower, AutoContext ctx) {
      shoot1 = line(
        ctx.pose(p.of(cmToInches(152.400), cmToInches(28.195), 0.0)),
        ctx.pose(p.of(cmToInches(152.400), cmToInches(29.845), 0.0))
      ).constant(ctx.heading(Math.toRadians(-90)));

      line2 = curve(
        ctx.pose(p.of(cmToInches(152.400), cmToInches(29.845), 0.0)),
        ctx.pose(p.of(cmToInches(153.478), cmToInches(75.521), 0.0)),
        ctx.pose(p.of(cmToInches(66.413), cmToInches(27.940), 0.0))
      ).linear(
        ctx.heading(Math.toRadians(-90)),
        ctx.heading(Math.toRadians(180))
      );

      intake = line(
        ctx.pose(p.of(cmToInches(66.413), cmToInches(27.940), 0.0)),
        ctx.pose(p.of(cmToInches(27.940), cmToInches(27.940), 0.0))
      ).linear(
        ctx.heading(Math.toRadians(180)),
        ctx.heading(Math.toRadians(180))
      );

      shoot2 = curve(
        ctx.pose(p.of(cmToInches(27.940), cmToInches(27.940), 0.0)),
        ctx.pose(p.of(cmToInches(81.564), cmToInches(293.249), 0.0)),
        ctx.pose(p.of(cmToInches(87.031), cmToInches(259.913), 0.0)),
        ctx.pose(p.of(cmToInches(161.969), cmToInches(331.918), 0.0))
      ).linear(
        ctx.heading(Math.toRadians(180)),
        ctx.heading(Math.toRadians(90))
      );

      line5 = line(
        ctx.pose(p.of(cmToInches(161.969), cmToInches(331.918), 0.0)),
        ctx.pose(p.of(cmToInches(124.460), cmToInches(284.264), 0.0))
      ).linear(
        ctx.heading(Math.toRadians(90)),
        ctx.heading(Math.toRadians(90))
      );

      flowerintake = line(
        ctx.pose(p.of(cmToInches(124.460), cmToInches(284.264), 0.0)),
        ctx.pose(p.of(cmToInches(124.460), cmToInches(320.040), 0.0))
      ).linear(
        ctx.heading(Math.toRadians(90)),
        ctx.heading(Math.toRadians(90))
      );

      shoot4 = curve(
        ctx.pose(p.of(cmToInches(124.460), cmToInches(320.040), 0.0)),
        ctx.pose(p.of(cmToInches(137.209), cmToInches(297.435), 0.0)),
        ctx.pose(p.of(cmToInches(161.969), cmToInches(331.918), 0.0))
      ).linear(
        ctx.heading(Math.toRadians(90)),
        ctx.heading(Math.toRadians(90))
      );

      line8 = curve(
        ctx.pose(p.of(cmToInches(161.969), cmToInches(331.918), 0.0)),
        ctx.pose(p.of(cmToInches(59.769), cmToInches(274.608), 0.0)),
        ctx.pose(p.of(cmToInches(51.114), cmToInches(123.420), 0.0))
      ).linear(
        ctx.heading(Math.toRadians(90)),
        ctx.heading(Math.toRadians(180))
      );

      line9 = line(
        ctx.pose(p.of(cmToInches(51.114), cmToInches(123.420), 0.0)),
        ctx.pose(p.of(cmToInches(41.670), cmToInches(123.420), 0.0))
      ).constant(ctx.heading(Math.toRadians(180)));

      line10 = curve(
        ctx.pose(p.of(cmToInches(41.670), cmToInches(123.420), 0.0)),
        ctx.pose(p.of(cmToInches(84.790), cmToInches(141.681), 0.0)),
        ctx.pose(p.of(cmToInches(32.265), cmToInches(246.154), 0.0))
      ).linear(
        ctx.heading(Math.toRadians(180)),
        ctx.heading(Math.toRadians(0))
      );
    }

    public static double cmToInches(double cm) {
      return cm / 2.54;
    }
  }

  private double cmToInches(double cm) {
    return Paths.cmToInches(cm);
  }

  public int autonomousPathUpdate() {
    switch (pathState) {
      case 0:
        setPathState(1);
        break;
      case 1:
        if (pathTimer.milliseconds() > 850) {
          setPathState(2);
        }
        break;
      case 2:
        follower.follow(paths.shoot1);
        setPathState(3);
        break;
      case 3:
        if (!follower.isBusy()) {
          setPathState(4);
        }
        break;
      case 4:
        setPathState(5);
        break;
      case 5:
        if (pathTimer.milliseconds() > 500) {
          setPathState(6);
        }
        break;
      case 6:
        follower.follow(paths.line2);
        setPathState(7);
        break;
      case 7:
        if (!follower.isBusy()) {
          setPathState(8);
        }
        break;
      case 8:
        follower.follow(paths.intake);
        setPathState(9);
        break;
      case 9:
        if (!follower.isBusy()) {
          setPathState(10);
        }
        break;
      case 10:
        follower.follow(paths.shoot2);
        setPathState(11);
        break;
      case 11:
        if (!follower.isBusy()) {
          setPathState(12);
        }
        break;
      case 12:
        setPathState(13);
        break;
      case 13:
        if (pathTimer.milliseconds() > 1000) {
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
        follower.follow(paths.flowerintake);
        setPathState(17);
        break;
      case 17:
        if (!follower.isBusy()) {
          setPathState(18);
        }
        break;
      case 18:
        setPathState(19);
        break;
      case 19:
        if (pathTimer.milliseconds() > 250) {
          setPathState(20);
        }
        break;
      case 20:
        follower.follow(paths.shoot4);
        setPathState(21);
        break;
      case 21:
        if (!follower.isBusy()) {
          setPathState(22);
        }
        break;
      case 22:
        setPathState(23);
        break;
      case 23:
        if (pathTimer.milliseconds() > 1000) {
          setPathState(24);
        }
        break;
      case 24:
        follower.follow(paths.line8);
        setPathState(25);
        break;
      case 25:
        if (!follower.isBusy()) {
          setPathState(26);
        }
        break;
      case 26:
        follower.follow(paths.line9);
        setPathState(27);
        break;
      case 27:
        if (!follower.isBusy()) {
          setPathState(28);
        }
        break;
      case 28:
        follower.follow(paths.line10);
        setPathState(29);
        break;
      case 29:
        if (!follower.isBusy()) {
          setPathState(30);
        }
        break;
      case 30:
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
