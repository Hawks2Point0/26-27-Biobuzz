package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.sparkfun.SparkFunLEDStick;

import android.graphics.Color;

import java.util.Arrays;
import java.util.Locale;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Teleop Manual Intake", group = "Robot")
public class TeleopManualIntake extends LinearOpMode {

    // =========================
    // HARDWARE
    // =========================

    // Drivetrain motors and heading are owned by Pedro (see Constants).
    private DcMotorEx intake, transfur, shooter;

    private Servo hood;
    private Servo flowerLeft, flowerRight;

    private Limelight3A limelight;

    // =========================
    // PEDRO PATHING
    // =========================

    private Follower follower;

    // START POSE, Pedro coordinates (inches, heading in degrees, CCW+).
    // Enter the RED start only. BLUE is mirrored across the middle of the
    // field automatically: x = 144 - x, same y, heading = 180 - heading.
    private static final double FIELD_SIZE_IN = 144.0;
    private static final double RED_START_X_IN = 8.25;
    private static final double RED_START_Y_IN = 135.75;
    private static final double RED_START_HEADING_DEG = 0.0;

    // Auto-aim no longer position-locks the robot. Pedro manual drive keeps
    // translation under driver control while auto-aim controls rotation.
    // Pedro's odometry is the DEFAULT for aiming and shot distance; the
    // Limelight corrects where the goal is whenever it sees the tags.

    // =========================
    // ALLIANCE SELECTION
    // =========================

    private static final int RED_PIPELINE = 1;
    private static final int BLUE_PIPELINE = 0;

    private boolean redAlliance = false;
    private int selectedPipeline = BLUE_PIPELINE;

    private boolean previousAllianceLeft = false;
    private boolean previousAllianceRight = false;

    // =========================
    // HOOD SERVO
    // =========================

    private double hoodPosition = 0.16;

    private static final double HOOD_STEP = 0.025;
    private static final double HOOD_MIN = 0.0;
    private static final double HOOD_MAX = 0.5;

    private static final double CLOSE_FLYSPEED = 1450;
    private static final double CLOSE_HOOD = 0.2;

    private static final double FAR_FLYSPEED = 1490;
    private static final double FAR_HOOD = 0.3;

    private boolean previousHoodUp = false;
    private boolean previousHoodDown = false;
    private boolean previousCross = false;
    private boolean previousTriangle = false;

    // =========================
    // FLOWER COLLECTOR
    // =========================

    private static final double FLOWER_DOWN = 0.525;
    private static final double FLOWER_UP = 0.285;

    private boolean flowerDown = false;
    private boolean previousSquare = false;

    // =========================
    // FLYWHEEL
    // =========================

    private double flyspeed = 1450;

    private static final double MIN_FLYSPEED = 0;
    private static final double MAX_FLYSPEED = 2600;
    private static final double SPEED_STEP = 25;

    // FUNCTION KEY: click the LEFT STICK to switch AUTO / MANUAL.
    //   AUTO:   flywheel and hood both follow the shot distance.
    //   MANUAL: DPAD UP/DOWN = flywheel, DPAD LEFT/RIGHT = hood.
    // It works the same whether or not auto-aim (LEFT BUMPER) is held.
    private boolean autoShot = true;
    private boolean previousModeButton = false;

    private boolean previousUp = false;
    private boolean previousDown = false;

    // =========================
    // SHOOTER PIDF
    // =========================

    private static final double SHOOTER_P = 85.8;
    private static final double SHOOTER_I = 0.205;
    private static final double SHOOTER_D = 0;
    private static final double SHOOTER_F = 11.9588;

    // =========================
    // SPIN-UP TIMER
    // =========================

    private boolean spinUpTiming = false;
    private long spinUpStartNs = 0;
    private double spinUpSeconds = 0;
    private double lastSpinUpSeconds = 0;

    // =========================
    // LIMELIGHT BIOBUZZ HIVE AUTO AIM
    // =========================

    private boolean isAutoAiming = false;
    private boolean aimed = false;
    private boolean limelightHasTarget = false;
    private boolean newLimelightFrame = false;

    // Finds the UP cell of our HIVE from the individual AprilTags. Both
    // pipelines must be AprilTag (36h11) pipelines that allow our tag IDs:
    //   RED pipeline: 30-37     BLUE pipeline: 38-45
    private final HiveTracker hive =
            new HiveTracker(CAMERA_HEIGHT_IN, CAMERA_MOUNT_ANGLE_DEG);

    // Angle from the SHOOTER's direction to the middle of the UP cell's tag
    // row, degrees, positive = RIGHT. Already corrected for the camera tilt.
    private double limelightTx = 0;
    private double filteredTx = 0;
    private double txRate = 0;

    private double lastLlTimestamp = -1;
    private long lastTxUpdateNs = 0;
    private long aimStableSinceNs = 0;
    private boolean hasFilteredTx = false;

    private int limelightTagCount = 0;
    private int limelightReportedPipeline = -1;
    private long limelightAgeMs = -1;

    private static final long MAX_STALENESS_MS = 100;

    // PD controller. These are starting values; tune on the actual robot.
    private static final double AIM_KP = 0.025;
    private static final double AIM_KD = 0.001;
    private static final double AIM_KS = 0.08;
    private static final double AIM_MAX_POWER = 0.55;
    private static final double AIM_DEADBAND_DEG = 0.7;

    // Hysteresis + settle timer prevent a flickering AIMED state.
    private static final double AIM_ENTER_DEG = 1.0;
    private static final double AIM_EXIT_DEG = 2.5;
    private static final double AIM_MAX_RATE_DEG_PER_SEC = 8.0;
    private static final long AIM_SETTLE_TIME_MS = 180;

    private static final double TX_FILTER_ALPHA = 0.35;
    private static final double MANUAL_TURN_DEADBAND = 0.15;

    // The aim controller outputs counter-clockwise (turn LEFT) as positive,
    // the same as Pedro. If auto-aim turns AWAY from the goal, change this to
    // -1.0; it flips Limelight and odometry aim together.
    private static final double AIM_TURN_SIGN = 1.0;

    // AIM OFFSET in degrees: + aims farther LEFT, - aims farther RIGHT
    // (looking from the robot toward the goal).
    // To find it: hold LEFT BUMPER and press DPAD LEFT / RIGHT until shots go
    // in (AUTO mode only), read "AIM OFFSET" on telemetry, and type that number in here.
    private static final double RED_AIM_OFFSET_DEG = 11.0;
    private static final double BLUE_AIM_OFFSET_DEG = 11.0;
    private static final double AIM_OFFSET_STEP_DEG = 1.0;

    private double aimOffsetDeg = 0;
    private boolean previousOffsetLeft = false;
    private boolean previousOffsetRight = false;

    // =========================
    // ODOMETRY AUTO AIM (DEFAULT)
    // =========================

    // The goal starts at the UP cell's real field position, so aiming works
    // before any tag is seen. Every time the Limelight sees the UP cell, the
    // goal is corrected, which also cancels odometry drift. If it sees that
    // the HIVE tipped, the goal moves to the other cell.

    // Tag row of each cell when it is UP, from the official field CAD.
    // Pedro coordinates: red wall at X = 0, audience wall at Y = 0.
    private static final double RED_HIVE_X_IN = 59.25;
    private static final double BLUE_HIVE_X_IN = 84.75;
    private static final double AUDIENCE_CELL_Y_IN = 59.1;
    private static final double SCORING_CELL_Y_IN = 84.9;

    // Cell that is UP at the start of a match (Event Field Setup Guide).
    private static final int RED_START_UP_CLUSTER = 34;    // audience side
    private static final int BLUE_START_UP_CLUSTER = 42;   // scoring side

    private enum AimSource { NONE, LIMELIGHT, ODOMETRY }

    private AimSource aimSource = AimSource.NONE;

    // Heading error to the goal in degrees, positive = goal is to the LEFT
    // (counter-clockwise). Shared by the Limelight and odometry controllers.
    private double aimErrorDeg = 0;
    private double aimErrorRateDegPerSec = 0;

    // Odometry aim PD controller. Starting values; tune on the robot.
    private static final double ODO_AIM_KP = 0.025;
    private static final double ODO_AIM_KD = 0.001;
    private static final double ODO_AIM_KS = 0.08;
    private static final double ODO_AIM_DEADBAND_DEG = 0.7;

    // Don't aim by odometry when this close to the goal point (the angle
    // to it becomes unstable).
    private static final double ODO_AIM_MIN_DISTANCE_IN = 15.0;

    // Learning the goal position from the Limelight.
    // The Limelight image is a few tens of ms old; while the robot spins
    // fast that delay would put the goal in the wrong place, so skip it.
    private static final double GOAL_FILTER_ALPHA = 0.25;
    private static final double GOAL_UPDATE_MAX_TURN_DEG_PER_SEC = 45.0;
    private static final double GOAL_UPDATE_MIN_DISTANCE_IN = 6.0;
    private static final double GOAL_UPDATE_MAX_DISTANCE_IN = 180.0;

    private boolean hasGoalEstimate = false;
    private boolean goalFromLimelight = false;
    private double goalX = 0;
    private double goalY = 0;
    private int goalSamples = 0;

    // Which cell the goal is (30, 34, 38 or 42).
    private int goalCluster = -1;

    private double headingRateDegPerSec = 0;
    private double lastHeadingRad = 0;
    private long lastOdoUpdateNs = 0;

    // =========================
    // LIMELIGHT DISTANCE
    // =========================

    // MEASURE THESE ON THE ROBOT. UP/DOWN detection and distance need them.
    // Height is lens to tiles. Angle is tilt up from level (0 = level).
    private static final double CAMERA_HEIGHT_IN = 10.0;
    private static final double CAMERA_MOUNT_ANGLE_DEG = 45.0;

    // Which way the shooter and camera point, in degrees from the robot's
    // FRONT (the direction that increases Pose X when the heading is 0):
    //   0 = front, 180 = back
    private static final double SHOOTER_DIRECTION_DEG = 180.0;
    private static final double CAMERA_DIRECTION_DEG = 180.0;

    // Camera position relative to the robot's center (inches), measured
    // toward the robot's FRONT and LEFT. A camera at the back has a
    // NEGATIVE forward offset.
    private static final double CAMERA_FORWARD_OFFSET_IN = 0.0;
    private static final double CAMERA_LEFT_OFFSET_IN = 0.0;
    private static final double DISTANCE_FILTER_ALPHA = 0.3;

    private double cameraDistanceInches = 0;
    private double distanceInches = 0;
    private double filteredDistanceInches = 0;
    private boolean hasDistance = false;

    // =========================
    // SHOT DISTANCE (LIMELIGHT OR ODOMETRY)
    // =========================

    // Distance from the robot's center to the goal, used to calculate the
    // flywheel speed and hood position.
    //   ODOMETRY:  the default, from the robot's position to the goal.
    //   LIMELIGHT: backup, straight from the camera.
    //   NONE:      no goal at all; flywheel holds its speed.
    private enum DistanceSource { NONE, LIMELIGHT, ODOMETRY }

    private DistanceSource distanceSource = DistanceSource.NONE;
    private boolean hasShotDistance = false;
    private double shotDistanceInches = 0;

    // Values calculated from the shot distance (see SHOT_TABLE).
    private double calculatedFlyspeed = CLOSE_FLYSPEED;
    private double calculatedHood = CLOSE_HOOD;

    // =========================
    // DISTANCE -> FLYWHEEL SPEED / HOOD TABLE
    // =========================

    // One row per measured shooting spot:
    //   { distance to goal (inches), flywheel speed (ticks/s), hood position }
    // Keep the rows in order from closest to farthest. Between two rows the
    // speed and hood are worked out in a straight line. Closer than the first
    // row uses the first row; farther than the last row uses the last row.
    //
    // RETUNE FOR BIOBUZZ: these are the old rows. Distance is now measured to
    // the tag row under the UP cell, so the old distances no longer match.
    //
    // HOW TO TUNE:
    //   1. Drive to a spot and read "Shot Distance" on telemetry.
    //   2. Click LEFT STICK for MANUAL, then press DPAD UP/DOWN (flywheel)
    //      and DPAD LEFT/RIGHT (hood) until the shots go in.
    //   3. Write the distance, "Target Speed" and "Hood Position" as a row.
    //   4. Repeat at 4-6 distances. Click LEFT STICK to go back to AUTO.
    // You can add or remove rows; you need at least one.
    private static final double[][] SHOT_TABLE = {
            //  distance   flyspeed   hood
            {     24.0,     1450,     0.200 },
            {     48.0,     1460,     0.225 },
            {     72.0,     1470,     0.250 },
            {     96.0,     1480,     0.275 },
            {    120.0,     1490,     0.300 },
    };

    private static final int SHOT_TABLE_FLYSPEED = 1;
    private static final int SHOT_TABLE_HOOD = 2;

    // =========================
    // INTAKE PROTECTION
    // =========================

    // MANUAL INTAKE: hold RIGHT TRIGGER = in, hold LEFT TRIGGER = out.
    private static final double TRIGGER_THRESHOLD = 0.2;
    private static final double INTAKE_IN_VELOCITY = 2350;
    private static final double INTAKE_OUT_VELOCITY = -2000;

    // true: the intake also runs in while shooting (RIGHT BUMPER), to feed
    // balls to the transfer. false: only the triggers run it.
    private static final boolean INTAKE_RUNS_WHILE_SHOOTING = true;

    // "Full" only turns the lights green here. It never stops the intake.
    private boolean my_4_balls = false;

    // Current must stay above the threshold this long before the robot
    // counts as full. Filters the short spin-up / ball-entry current spikes.
    private static final long INTAKE_FULL_DEBOUNCE_MS = 80;
    private long intakeOverCurrentSinceNs = 0;

    private static final double INTAKE_STOP_AMPS_AT_NOMINAL = 4.85;
    private static final double VOLTAGE_COMP_GAIN = 1.0;
    private static final double NOMINAL_VOLTAGE = 11.75;
    private static final double MIN_VOLTAGE_CLAMP = 9.0;
    private static final double MAX_VOLTAGE_CLAMP = 14.0;

    private VoltageSensor voltageSensor;

    private double batteryVoltage = NOMINAL_VOLTAGE;
    private double intakeStopAmps = INTAKE_STOP_AMPS_AT_NOMINAL;

    // =========================
    // LED STICK
    // =========================

    private SparkFunLEDStick led;

    private static final int LED_BRIGHTNESS = 10;

    private static final int LED_COLOR_INTAKING =
            Color.rgb(255, 120, 0);

    private static final int LED_COLOR_IDLE = Color.BLUE;
    private static final int LED_COLOR_FULL = Color.GREEN;
    private static final int LED_COLOR_REVERSE = Color.RED;
    private static final int LED_COLOR_SHOOTING = Color.MAGENTA;

    private static final long LED_OFF_DELAY_MS = 500;

    private int lastLedColor = -1;
    private int lastControllerLedColor = -1;

    private boolean ledOk = false;

    // =========================
    // RUN OP MODE
    // =========================

    @Override
    public void runOpMode() {
        // BULK CACHING

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(
                    LynxModule.BulkCachingMode.AUTO
            );
        }

        // PEDRO (owns drivetrain motors + Pinpoint heading)

        follower = Constants.create(hardwareMap);
        setStartPose();
        follower.update();

        // HARDWARE MAPPING

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfur = hardwareMap.get(DcMotorEx.class, "transfur");

        hood = hardwareMap.get(Servo.class, "hood");

        flowerLeft = hardwareMap.get(Servo.class, "flowerLeft");
        flowerRight = hardwareMap.get(Servo.class, "flowerRight");

        // LED SETUP

        try {
            led = hardwareMap.get(SparkFunLEDStick.class, "led");
            led.setBrightness(LED_BRIGHTNESS);
            led.setColor(Color.BLUE);
            ledOk = true;
        } catch (Exception e) {
            ledOk = false;
            telemetry.addLine("LED stick NOT found");
        }

        // LIMELIGHT SETUP

        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        limelight.setPollRateHz(45);
        limelight.pipelineSwitch(BLUE_PIPELINE);
        limelight.start();

        // FLYWHEEL PIDF

        shooter.setVelocityPIDFCoefficients(
                SHOOTER_P,
                SHOOTER_I,
                SHOOTER_D,
                SHOOTER_F
        );

        // MOTOR DIRECTIONS

        intake.setDirection(DcMotor.Direction.REVERSE);

        flowerRight.setDirection(Servo.Direction.REVERSE);

        // MOTOR MODES

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transfur.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // ZERO POWER BEHAVIOR

        transfur.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT);

        shooter.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT);

        // BATTERY

        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        updateBattery();

        telemetry.addLine("Robot Initialized");
        telemetry.update();

        // =========================
        // ALLIANCE INIT MENU
        // =========================

        while (!isStarted() && !isStopRequested()) {

            allianceSelection();

            sleep(20);
        }

        if (isStopRequested()) {
            ledOff();
            sleep(250);
            limelight.stop();
            return;
        }

        // Set it again in case the robot was moved or bumped during init.
        setStartPose();
        startGoal();
        aimOffsetDeg = redAlliance ? RED_AIM_OFFSET_DEG : BLUE_AIM_OFFSET_DEG;

        // FLOWER START POSITION
        setFlower(false);

        // =========================
        // MAIN LOOP
        // =========================

        try {
            hood.setPosition(hoodPosition);
            while (opModeIsActive()) {

                follower.update();

                updateBattery();
                updateOdometry();
                updateLimelight();

                // Distance to the goal (odometry by default) ->
                // calculated flywheel speed and hood.
                updateShotDistance();

                shotModeControl();
                hoodControl();
                flowerControl();

                intake2();
                shooter2();

                updateLeds();
                drivetrain();

                telemetryUpdate();
            }

        } finally {

            // Drive motors are stopped by the SDK when the OpMode ends.
            shooter.setVelocity(0);
            intake.setVelocity(0);
            transfur.setVelocity(0);

            limelight.stop();
            ledOff();
        }
    }

    // =========================
    // ALLIANCE SELECTION
    // =========================

    private void allianceSelection() {

        boolean left = gamepad1.dpad_left;
        boolean right = gamepad1.dpad_right;

        if (left && !previousAllianceLeft) {

            redAlliance = true;
            selectedPipeline = RED_PIPELINE;

            limelight.pipelineSwitch(RED_PIPELINE);
            setStartPose();
        }

        if (right && !previousAllianceRight) {

            redAlliance = false;
            selectedPipeline = BLUE_PIPELINE;

            limelight.pipelineSwitch(BLUE_PIPELINE);
            setStartPose();
        }

        previousAllianceLeft = left;
        previousAllianceRight = right;

        telemetry.addLine("===== ALLIANCE SELECTION =====");
        telemetry.addLine("DPAD LEFT  = RED");
        telemetry.addLine("DPAD RIGHT = BLUE");

        telemetry.addData(
                "Selected Alliance",
                redAlliance ? "RED" : "BLUE"
        );

        telemetry.addData(
                "Limelight Pipeline",
                selectedPipeline
        );

        Pose start = startPose();
        telemetry.addData("Start Pose", "X %.2f  Y %.2f  Heading %.0f",
                start.x(), start.y(), Math.toDegrees(start.heading()));

        telemetry.addLine("Press PLAY when ready");
        telemetry.update();
    }

    // =========================
    // START POSE
    // =========================

    private Pose startPose() {

        double heading = Math.toRadians(RED_START_HEADING_DEG);

        if (redAlliance) {
            return new Pose(RED_START_X_IN, RED_START_Y_IN, heading);
        }

        return new Pose(
                FIELD_SIZE_IN - RED_START_X_IN,
                RED_START_Y_IN,
                Math.PI - heading
        );
    }

    private void setStartPose() {
        follower.setPose(startPose());
    }

    // Field heading that points straight away from our driver: red drivers
    // look toward +X, blue drivers look toward -X.
    private double driverForwardHeading() {
        return redAlliance ? 0 : Math.PI;
    }

    // =========================
    // HOOD CONTROL
    // =========================

    // FUNCTION KEY: LEFT STICK click switches flywheel + hood AUTO / MANUAL.
    private void shotModeControl() {

        boolean modeButton = gamepad1.left_stick_button;

        if (modeButton && !previousModeButton) {
            autoShot = !autoShot;
        }

        previousModeButton = modeButton;
    }

    private void hoodControl() {

        boolean hoodUp = gamepad1.dpad_right;
        boolean hoodDown = gamepad1.dpad_left;
        boolean cross = gamepad1.cross;
        boolean triangle = gamepad1.triangle;

        // Presets switch to MANUAL so the distance doesn't change them back.
        if (cross && !previousCross) {
            autoShot = false;
            flyspeed = CLOSE_FLYSPEED;
            hoodPosition = CLOSE_HOOD;
        }

        if (triangle && !previousTriangle) {
            autoShot = false;
            flyspeed = FAR_FLYSPEED;
            hoodPosition = FAR_HOOD;
        }

        if (autoShot) {
            // If there is no distance, keep the last hood position.
            if (hasShotDistance) {
                hoodPosition = calculatedHood;
            }
        } else {
            if (hoodUp && !previousHoodUp) {
                hoodPosition += HOOD_STEP;
            }

            if (hoodDown && !previousHoodDown) {
                hoodPosition -= HOOD_STEP;
            }
        }

        previousHoodUp = hoodUp;
        previousHoodDown = hoodDown;
        previousCross = cross;
        previousTriangle = triangle;

        hoodPosition = Math.max(
                HOOD_MIN,
                Math.min(HOOD_MAX, hoodPosition)
        );

        hood.setPosition(hoodPosition);

        telemetry.addData("Hood Position", "%.3f", hoodPosition);
        telemetry.addData(
                "Hood Mode",
                autoShot
                        ? (hasShotDistance
                        ? "AUTO (" + distanceSource + " distance)"
                        : "AUTO (waiting for target)")
                        : "MANUAL"
        );
    }

    // =========================
    // FLOWER COLLECTOR
    // =========================

    private void flowerControl() {

        boolean square = gamepad1.square;

        if (square && !previousSquare) {
            flowerDown = !flowerDown;
        }

        previousSquare = square;

        setFlower(flowerDown);

        telemetry.addData(
                "Flower Collector",
                flowerDown ? "DOWN" : "UP"
        );
    }

    private void setFlower(boolean down) {

        double pos = down ? FLOWER_DOWN : FLOWER_UP;

        flowerLeft.setPosition(pos);
        flowerRight.setPosition(pos);
    }

    // =========================
    // LIMELIGHT HIVE UPDATE
    // =========================

    private void updateLimelight() {

        newLimelightFrame = false;

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            clearLimelightTarget();
            limelightTagCount = 0;
            return;
        }

        limelightAgeMs = result.getStaleness();
        limelightReportedPipeline = result.getPipelineIndex();

        // Ignore old frames and frames from the previous alliance pipeline.
        if (limelightAgeMs >= MAX_STALENESS_MS
                || limelightReportedPipeline != selectedPipeline) {
            clearLimelightTarget();
            limelightTagCount = 0;
            return;
        }

        // Diagnostic only: counts every tag, including ones we don't aim at.
        limelightTagCount = result.getFiducialResults().size();

        double timestamp = result.getTimestamp();

        if (timestamp != lastLlTimestamp) {

            lastLlTimestamp = timestamp;
            newLimelightFrame = true;

            // Find the UP cell of our HIVE from the individual tags.
            hive.startFrame(redAlliance);
            for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                hive.addTag(
                        tag.getFiducialId(),
                        tag.getTargetXDegreesNoCrosshair(),
                        tag.getTargetYDegreesNoCrosshair()
                );
            }
            boolean found = hive.solve(System.nanoTime());

            // HIVE tipped: the old cell is DOWN now, so aim at the other one.
            if (hive.upCluster() != -1 && hive.upCluster() != goalCluster) {
                setGoalFromFieldMap(hive.upCluster());
            }

            if (!found) {
                clearLimelightTarget();
                // Keep the timestamp so this frame isn't processed again.
                lastLlTimestamp = timestamp;
                return;
            }

            // Position of the goal from the robot's center, toward the
            // robot's front and left. Turned by the camera's direction.
            double cameraRad = Math.toRadians(CAMERA_DIRECTION_DEG);
            double goalForward = CAMERA_FORWARD_OFFSET_IN
                    + hive.forwardIn() * Math.cos(cameraRad)
                    - hive.leftIn() * Math.sin(cameraRad);
            double goalLeft = CAMERA_LEFT_OFFSET_IN
                    + hive.forwardIn() * Math.sin(cameraRad)
                    + hive.leftIn() * Math.cos(cameraRad);

            // Angle the robot must turn to point the SHOOTER at the goal.
            limelightTx = -wrapDegrees(
                    Math.toDegrees(Math.atan2(goalLeft, goalForward))
                            - SHOOTER_DIRECTION_DEG);

            long now = System.nanoTime();

            if (!hasFilteredTx) {
                filteredTx = limelightTx;
                txRate = 0;
                hasFilteredTx = true;
            } else {
                double dt = (now - lastTxUpdateNs) / 1_000_000_000.0;

                if (dt > 0.001 && dt < 0.2) {
                    double previousFilteredTx = filteredTx;

                    // Wrapped so the filter is right near +/-180 degrees.
                    filteredTx = wrapDegrees(filteredTx + TX_FILTER_ALPHA
                            * wrapDegrees(limelightTx - filteredTx));

                    txRate = wrapDegrees(filteredTx - previousFilteredTx) / dt;
                } else {
                    filteredTx = limelightTx;
                    txRate = 0;
                }
            }

            lastTxUpdateNs = now;
            updateDistance(goalForward, goalLeft);

            // Correct the goal position that odometry aims at.
            updateGoalEstimateFromLimelight(goalForward, goalLeft);

            limelightHasTarget = true;
        }
    }

    private void clearLimelightTarget() {
        limelightHasTarget = false;
        limelightTx = 0;
        filteredTx = 0;
        txRate = 0;
        lastLlTimestamp = -1;
        lastTxUpdateNs = 0;
        hasFilteredTx = false;
        limelightAgeMs = -1;
        // aimStableSinceNs is NOT reset here: when the tag is lost, auto-aim
        // continues on odometry and updateAimState() manages the settle timer.
        hasDistance = false;
        cameraDistanceInches = 0;
        distanceInches = 0;
        filteredDistanceInches = 0;
    }

    // =========================
    // LIMELIGHT DISTANCE
    // =========================

    // Floor distance from the robot's CENTER to the UP cell's tag row. It
    // matches the odometry distance used when the tags are out of view.
    private void updateDistance(double goalForward, double goalLeft) {

        cameraDistanceInches = Math.hypot(hive.forwardIn(), hive.leftIn());
        distanceInches = Math.hypot(goalForward, goalLeft);

        if (!hasDistance) {

            filteredDistanceInches = distanceInches;

        } else {

            filteredDistanceInches =
                    DISTANCE_FILTER_ALPHA * distanceInches
                            + (1.0 - DISTANCE_FILTER_ALPHA)
                            * filteredDistanceInches;
        }

        hasDistance = true;
    }

    // =========================
    // SHOT DISTANCE + CALCULATED FLYWHEEL SPEED
    // =========================

    // Picks the best distance to the goal and calculates the flywheel speed
    // and hood position for it. Runs every loop, so the flywheel is already
    // at the right speed when the driver is ready to shoot.
    private void updateShotDistance() {

        if (hasGoalEstimate) {

            // Default: robot position (Pedro) to the goal position.
            distanceSource = DistanceSource.ODOMETRY;
            shotDistanceInches = odometryGoalDistance();

        } else if (hasDistance) {

            // Backup: measure with the camera.
            distanceSource = DistanceSource.LIMELIGHT;
            shotDistanceInches = filteredDistanceInches;

        } else {

            distanceSource = DistanceSource.NONE;
        }

        hasShotDistance = distanceSource != DistanceSource.NONE;

        if (hasShotDistance) {
            calculatedFlyspeed = lookUpShotTable(
                    shotDistanceInches, SHOT_TABLE_FLYSPEED);
            calculatedHood = lookUpShotTable(
                    shotDistanceInches, SHOT_TABLE_HOOD);
        }
    }

    // Returns one column of SHOT_TABLE for a distance, drawing a straight
    // line between the two rows the distance falls between.
    private static double lookUpShotTable(double distance, int column) {

        int last = SHOT_TABLE.length - 1;

        // Closer than the first row / farther than the last row.
        if (distance <= SHOT_TABLE[0][0]) {
            return SHOT_TABLE[0][column];
        }

        if (distance >= SHOT_TABLE[last][0]) {
            return SHOT_TABLE[last][column];
        }

        for (int i = 0; i < last; i++) {

            double nearDistance = SHOT_TABLE[i][0];
            double farDistance = SHOT_TABLE[i + 1][0];

            if (distance <= farDistance && farDistance > nearDistance) {

                double fraction = (distance - nearDistance)
                        / (farDistance - nearDistance);

                double nearValue = SHOT_TABLE[i][column];
                double farValue = SHOT_TABLE[i + 1][column];

                return nearValue + fraction * (farValue - nearValue);
            }
        }

        return SHOT_TABLE[last][column];
    }

    // =========================
    // ODOMETRY (PEDRO)
    // =========================

    // Measures how fast the robot is turning, from the odometry heading.
    private void updateOdometry() {

        double heading = follower.pose().heading();
        long now = System.nanoTime();

        if (lastOdoUpdateNs != 0) {
            double dt = (now - lastOdoUpdateNs) / 1_000_000_000.0;

            if (dt > 0.001) {
                double rate = Math.toDegrees(
                        wrapAngle(heading - lastHeadingRad)) / dt;

                // Light smoothing to take out loop-time jitter.
                headingRateDegPerSec =
                        0.5 * rate + 0.5 * headingRateDegPerSec;
            }
        }

        lastHeadingRad = heading;
        lastOdoUpdateNs = now;
    }

    // Converts the Limelight's view of the tag into a goal position in
    // Pedro coordinates, and blends it into the remembered goal.
    private void updateGoalEstimateFromLimelight(double forward, double left) {

        if (Math.abs(headingRateDegPerSec) > GOAL_UPDATE_MAX_TURN_DEG_PER_SEC) {
            return;
        }

        if (cameraDistanceInches < GOAL_UPDATE_MIN_DISTANCE_IN
                || cameraDistanceInches > GOAL_UPDATE_MAX_DISTANCE_IN) {
            return;
        }

        Pose pose = follower.pose();
        double heading = pose.heading();
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);

        // Rotate into the field frame and add the robot position.
        double measuredX = pose.x() + forward * cos - left * sin;
        double measuredY = pose.y() + forward * sin + left * cos;

        if (!goalFromLimelight) {
            // First sighting of this cell replaces the field map position.
            goalX = measuredX;
            goalY = measuredY;
        } else {
            goalX = GOAL_FILTER_ALPHA * measuredX
                    + (1.0 - GOAL_FILTER_ALPHA) * goalX;
            goalY = GOAL_FILTER_ALPHA * measuredY
                    + (1.0 - GOAL_FILTER_ALPHA) * goalY;
        }

        hasGoalEstimate = true;
        goalFromLimelight = true;
        goalCluster = hive.upCluster();
        goalSamples++;
    }

    // Aims at the cell that is UP when the match starts.
    private void startGoal() {
        setGoalFromFieldMap(redAlliance
                ? RED_START_UP_CLUSTER : BLUE_START_UP_CLUSTER);
    }

    // Puts the goal at a cell's real field position (30, 34, 38 or 42).
    private void setGoalFromFieldMap(int cluster) {

        goalX = cluster < 38 ? RED_HIVE_X_IN : BLUE_HIVE_X_IN;
        goalY = cluster == 34 || cluster == 38
                ? AUDIENCE_CELL_Y_IN : SCORING_CELL_Y_IN;

        hasGoalEstimate = true;
        goalFromLimelight = false;
        goalCluster = cluster;
        goalSamples = 0;
    }

    // Angle the robot must turn (degrees, CCW positive) to point the SHOOTER
    // at the goal.
    private double odometryHeadingErrorDeg() {

        Pose pose = follower.pose();

        double headingToGoal = Math.atan2(
                goalY - pose.y(),
                goalX - pose.x()
        );

        return wrapDegrees(Math.toDegrees(headingToGoal - pose.heading())
                - SHOOTER_DIRECTION_DEG);
    }

    private double odometryGoalDistance() {

        Pose pose = follower.pose();

        return Math.hypot(goalX - pose.x(), goalY - pose.y());
    }

    // Rotates the remembered goal around the robot. Used when the heading is
    // reset, so the goal stays in the same physical spot.
    private void rotateGoalAboutRobot(double robotX, double robotY, double angleRad) {

        if (!hasGoalEstimate) {
            return;
        }

        double dx = goalX - robotX;
        double dy = goalY - robotY;
        double cos = Math.cos(angleRad);
        double sin = Math.sin(angleRad);

        goalX = robotX + dx * cos - dy * sin;
        goalY = robotY + dx * sin + dy * cos;
    }

    // Wraps an angle to the range -PI..PI.
    private static double wrapAngle(double angleRad) {
        return Math.atan2(Math.sin(angleRad), Math.cos(angleRad));
    }

    // Wraps an angle to the range -180..180.
    private static double wrapDegrees(double angleDeg) {
        return Math.toDegrees(wrapAngle(Math.toRadians(angleDeg)));
    }

    // =========================
    // AUTO AIM PD CONTROLLER
    // =========================

    // AUTO mode only: hold LEFT BUMPER and press DPAD LEFT / RIGHT to move the
    // aim. In MANUAL mode the DPAD controls the hood instead.
    private void aimOffsetControl() {

        boolean left = gamepad1.dpad_left;
        boolean right = gamepad1.dpad_right;

        if (gamepad1.left_bumper && autoShot) {
            if (left && !previousOffsetLeft) {
                aimOffsetDeg += AIM_OFFSET_STEP_DEG;
            }
            if (right && !previousOffsetRight) {
                aimOffsetDeg -= AIM_OFFSET_STEP_DEG;
            }
        }

        previousOffsetLeft = left;
        previousOffsetRight = right;
    }

    private void updateAimState() {

        isAutoAiming = gamepad1.left_bumper;
        aimOffsetControl();

        // Choose the aim source: odometry by default, the Limelight only when
        // odometry can't be used (too close to the goal, or no goal).
        if (hasGoalEstimate
                && odometryGoalDistance() >= ODO_AIM_MIN_DISTANCE_IN) {

            aimSource = AimSource.ODOMETRY;

            aimErrorDeg = odometryHeadingErrorDeg();
            // The goal does not move, so the error changes opposite to
            // how fast the robot turns.
            aimErrorRateDegPerSec = -headingRateDegPerSec;

        } else if (limelightHasTarget) {

            aimSource = AimSource.LIMELIGHT;

            // Positive TX = target right = clockwise, so the CCW-positive
            // heading error is -TX.
            aimErrorDeg = -filteredTx;
            aimErrorRateDegPerSec = -txRate;

        } else {

            aimSource = AimSource.NONE;
            aimErrorDeg = 0;
            aimErrorRateDegPerSec = 0;
        }

        if (!isAutoAiming || aimSource == AimSource.NONE) {
            aimed = false;
            aimStableSinceNs = 0;
            return;
        }

        aimErrorDeg = wrapDegrees(aimErrorDeg + aimOffsetDeg);

        double absError = Math.abs(aimErrorDeg);
        double absRate = Math.abs(aimErrorRateDegPerSec);

        boolean centered = absError <= AIM_ENTER_DEG
                && absRate <= AIM_MAX_RATE_DEG_PER_SEC;

        if (absError > AIM_EXIT_DEG
                || absRate > AIM_MAX_RATE_DEG_PER_SEC) {
            aimed = false;
            aimStableSinceNs = 0;
            return;
        }

        if (centered) {
            if (aimStableSinceNs == 0) {
                aimStableSinceNs = System.nanoTime();
            }

            long stableMs = (System.nanoTime() - aimStableSinceNs)
                    / 1_000_000L;
            aimed = stableMs >= AIM_SETTLE_TIME_MS;

        } else if (!aimed) {
            // Inside the hysteresis band but not yet centered and settled.
            aimStableSinceNs = 0;
        }
    }

    private double calculateAimPower() {

        double kP;
        double kD;
        double kS;
        double deadband;

        if (aimSource == AimSource.LIMELIGHT) {
            kP = AIM_KP;
            kD = AIM_KD;
            kS = AIM_KS;
            deadband = AIM_DEADBAND_DEG;
        } else if (aimSource == AimSource.ODOMETRY) {
            kP = ODO_AIM_KP;
            kD = ODO_AIM_KD;
            kS = ODO_AIM_KS;
            deadband = ODO_AIM_DEADBAND_DEG;
        } else {
            return 0;
        }

        double error = aimErrorDeg;

        if (Math.abs(error) <= deadband) {
            return 0;
        }

        // Positive error = goal is to the left (counter-clockwise).
        double proportional = kP * error;
        double derivative = kD * aimErrorRateDegPerSec;
        double staticPower = Math.signum(error) * kS;

        double output = AIM_TURN_SIGN
                * (proportional + derivative + staticPower);

        return Math.max(-AIM_MAX_POWER,
                Math.min(AIM_MAX_POWER, output));
    }

    // =========================
    // BATTERY COMPENSATION
    // =========================

    private void updateBattery() {

        double v = voltageSensor.getVoltage();

        if (v > 1.0) {
            batteryVoltage = v;
        }

        double clamped = Math.max(
                MIN_VOLTAGE_CLAMP,
                Math.min(MAX_VOLTAGE_CLAMP, batteryVoltage)
        );

        intakeStopAmps =
                INTAKE_STOP_AMPS_AT_NOMINAL
                        * Math.pow(
                        NOMINAL_VOLTAGE / clamped,
                        VOLTAGE_COMP_GAIN
                );
    }

    // =========================
    // INTAKE
    // =========================

    private boolean intakeOutPressed() {
        return gamepad1.left_trigger > TRIGGER_THRESHOLD;
    }

    private boolean intakeInPressed() {
        return gamepad1.right_trigger > TRIGGER_THRESHOLD;
    }

    private void intake2() {

        boolean shooting = gamepad1.right_bumper;

        // Balls are leaving, so the robot isn't full any more.
        if (intakeOutPressed() || shooting) {
            my_4_balls = false;
            intakeOverCurrentSinceNs = 0;
        }

        if (intakeOutPressed()) {

            intake.setVelocity(INTAKE_OUT_VELOCITY);

        } else if (intakeInPressed()
                || (shooting && INTAKE_RUNS_WHILE_SHOOTING)) {

            intake.setVelocity(INTAKE_IN_VELOCITY);

            if (!shooting) {
                checkIfFull();
            }

        } else {

            intake.setVelocity(0);
            intakeOverCurrentSinceNs = 0;
        }
    }

    // High intake current for long enough means the robot is full.
    private void checkIfFull() {

        if (intake.getCurrent(CurrentUnit.AMPS) <= intakeStopAmps) {
            intakeOverCurrentSinceNs = 0;
            return;
        }

        long now = System.nanoTime();

        if (intakeOverCurrentSinceNs == 0) {
            intakeOverCurrentSinceNs = now;
        }

        if (now - intakeOverCurrentSinceNs
                > INTAKE_FULL_DEBOUNCE_MS * 1_000_000L) {
            my_4_balls = true;
        }
    }

    // =========================
    // LED STATUS
    // =========================

    private void updateLeds() {

        int color;

        if (intakeOutPressed()) {

            color = LED_COLOR_REVERSE;

        } else if (my_4_balls) {

            color = LED_COLOR_FULL;

        } else if (gamepad1.right_bumper) {

            color = LED_COLOR_SHOOTING;

        } else if (intakeInPressed()) {

            color = LED_COLOR_INTAKING;

        } else {

            color = LED_COLOR_IDLE;
        }

        updateControllerLeds(color);

        if (ledOk && color != lastLedColor) {

            try {

                led.setColor(color);
                lastLedColor = color;

            } catch (Exception e) {

                ledOk = false;
            }
        }
    }

    private void updateControllerLeds(int color) {

        if (color == lastControllerLedColor) return;

        double red = Color.red(color) / 255.0;
        double green = Color.green(color) / 255.0;
        double blue = Color.blue(color) / 255.0;

        gamepad1.setLedColor(
                red, green, blue,
                Gamepad.LED_DURATION_CONTINUOUS
        );

        gamepad2.setLedColor(
                red, green, blue,
                Gamepad.LED_DURATION_CONTINUOUS
        );

        lastControllerLedColor = color;
    }

    private void ledOff() {

        if (!ledOk) return;

        try {

            led.turnAllOff();

            long end = System.nanoTime()
                    + LED_OFF_DELAY_MS * 1_000_000L;

            while (System.nanoTime() < end) {
                // Wait for I2C write
            }

            led.turnAllOff();

        } catch (Exception ignored) {
        }
    }

    // =========================
    // SHOOTER AND TRANSFER
    // =========================

    private void updateSpinUpTimer(boolean shooterReady) {

        if (flyspeed <= 0) {

            spinUpTiming = false;
            spinUpSeconds = 0;
            return;
        }

        if (!shooterReady) {

            if (!spinUpTiming) {

                spinUpTiming = true;
                spinUpStartNs = System.nanoTime();
            }

            spinUpSeconds =
                    (System.nanoTime() - spinUpStartNs) / 1e9;

        } else if (spinUpTiming) {

            spinUpTiming = false;

            spinUpSeconds =
                    (System.nanoTime() - spinUpStartNs) / 1e9;

            lastSpinUpSeconds = spinUpSeconds;
        }
    }

    private void shooter2() {

        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;

        // The D-pad only changes the flywheel in MANUAL.
        if (!autoShot && up && !previousUp) {
            flyspeed += SPEED_STEP;
        }

        if (!autoShot && down && !previousDown) {
            flyspeed -= SPEED_STEP;
        }

        previousUp = up;
        previousDown = down;

        // AUTO: use the speed calculated from the shot distance. If there is
        // no distance at all, hold the last target speed.
        if (autoShot && hasShotDistance) {
            flyspeed = calculatedFlyspeed;
        }

        flyspeed = Math.max(
                MIN_FLYSPEED,
                Math.min(MAX_FLYSPEED, flyspeed)
        );

        double actualShooterVelocity = shooter.getVelocity();

        shooter.setVelocity(flyspeed);

        boolean shooterReady =
                actualShooterVelocity >= flyspeed - 100;

        updateSpinUpTimer(shooterReady);

        if (gamepad1.right_bumper && shooterReady) {

            transfur.setVelocity(2600);

        } else {

            transfur.setVelocity(0);
        }
    }

    // =========================
    // DRIVETRAIN (PEDRO) - DRIVE WHILE AIMING
    // =========================

    private void drivetrain() {

        // Reset field-centric heading, keeping the current position.
        // Point the robot's FRONT straight away from the driver first.
        if (gamepad1.ps) {
            Pose p = follower.pose();
            follower.setPose(new Pose(p.x(), p.y(), driverForwardHeading()));

            // A goal learned from the Limelight turns with the odometry so it
            // stays in the same physical spot. A field map goal is already
            // in field coordinates, so it stays put.
            if (goalFromLimelight) rotateGoalAboutRobot(p.x(), p.y(),
                    driverForwardHeading() - p.heading());
            lastHeadingRad = driverForwardHeading();
        }

        updateAimState();

        // Driver always controls translation, including while auto-aiming.
        double forward = -gamepad1.left_stick_y;
        double lateral = gamepad1.left_stick_x;

        double turn;

        if (isAutoAiming) {
            // Right stick can override automatic rotation while left bumper
            // remains held. Otherwise odometry (default) or the
            // Limelight (backup) drives the PD loop.
            if (Math.abs(gamepad1.right_stick_x) > MANUAL_TURN_DEADBAND) {
                turn = gamepad1.right_stick_x;
                aimed = false;
                aimStableSinceNs = 0;
            } else {
                turn = calculateAimPower();
            }
        } else {
            turn = gamepad1.right_stick_x;
        }

        if (gamepad1.options) {
            // Robot-centric
            follower.manual(forward, lateral, turn);
        } else {
            // Field-centric: stick up always drives away from our driver.
            DrivePowers powers = ManualDrive.fieldCentric(
                    forward, lateral, turn, follower.pose().heading(),
                    driverForwardHeading());
            follower.manual(powers);
        }
    }

    // =========================
    // TELEMETRY
    // =========================

    private void telemetryUpdate() {

        telemetry.addData("SHOT MODE (click LEFT STICK)", autoShot
                ? "AUTO" : "MANUAL: DPAD up/down = fly, left/right = hood");

        telemetry.addLine("=== ALLIANCE ===");

        telemetry.addData(
                "Alliance",
                redAlliance ? "RED" : "BLUE"
        );

        telemetry.addData(
                "Limelight Pipeline",
                selectedPipeline
        );

        telemetry.addLine("=== SHOT DISTANCE ===");

        telemetry.addData("Distance Source", distanceSource);

        if (hasShotDistance) {

            telemetry.addData(
                    "Shot Distance (in)",
                    "%.1f",
                    shotDistanceInches
            );

            telemetry.addData(
                    "Calculated Speed",
                    "%.0f",
                    calculatedFlyspeed
            );

            telemetry.addData(
                    "Calculated Hood",
                    "%.3f",
                    calculatedHood
            );

        } else {

            telemetry.addData(
                    "Shot Distance",
                    "NONE (look at the tag once)"
            );
        }

        telemetry.addLine("=== FLYWHEEL ===");

        telemetry.addData(
                "Flywheel Mode",
                autoShot
                        ? (hasShotDistance
                        ? "AUTO (" + distanceSource + " distance)"
                        : "AUTO (holding, no distance)")
                        : "MANUAL"
        );
        telemetry.addData("Target Speed", flyspeed);
        telemetry.addData("Actual Speed", shooter.getVelocity());

        telemetry.addData("Shooter Control", "VELOCITY HOLD");
        telemetry.addData("Shooter Power", shooter.getPower());

        telemetry.addData(
                "Shooter Ready",
                shooter.getVelocity() >= flyspeed - 100
                        ? "YES" : "WAITING"
        );

        telemetry.addData(
                "Speed Difference",
                flyspeed - shooter.getVelocity()
        );

        telemetry.addData(
                "Spin-Up Timer",
                spinUpTiming
                        ? String.format(Locale.US,
                        "%.2f s (spinning up...)",
                        spinUpSeconds
                )
                        : "READY"
        );

        telemetry.addData(
                "Last Spin-Up (s)",
                "%.2f",
                lastSpinUpSeconds
        );

        telemetry.addData(
                "Shooter Current",
                shooter.getCurrent(CurrentUnit.AMPS)
        );

        telemetry.addLine("================");

        telemetry.addLine("=== AUTO AIM ===");

        telemetry.addData("Auto Aiming", isAutoAiming);
        telemetry.addData("AIM OFFSET (deg, +left)", "%.1f", aimOffsetDeg);
        telemetry.addData("Aim Source", aimSource);
        telemetry.addData("Aimed", aimed);
        telemetry.addData("Aim Error (deg, +left)", "%.2f", aimErrorDeg);
        telemetry.addData("Aim turn power", "%.3f", calculateAimPower());

        telemetry.addData(
                "Goal Estimate",
                hasGoalEstimate
                        ? String.format(Locale.US, "(%.1f, %.1f) cell %d from %s",
                        goalX, goalY, goalCluster,
                        goalFromLimelight ? "LIMELIGHT" : "FIELD MAP")
                        : "NONE (look at the tags once)"
        );
        telemetry.addData("Goal Samples", goalSamples);

        if (hasGoalEstimate) {
            telemetry.addData("Odo Goal Distance (in)", "%.1f", odometryGoalDistance());
            telemetry.addData("Odo Heading Error (deg)", "%.2f", odometryHeadingErrorDeg());
        }

        telemetry.addData("Turn Rate (deg/s)", "%.1f", headingRateDegPerSec);

        telemetry.addLine("=== LIMELIGHT ===");

        telemetry.addData("Hive Status",
                limelightHasTarget || limelightTagCount > 0
                        ? hive.status() : "NO TAGS");
        telemetry.addData("UP Cell", hive.upCellName());
        telemetry.addData("Tags Used", limelightHasTarget ? hive.tagsUsed() : 0);
        telemetry.addData("Tag Row Height (UP=49.9 DOWN=35.6)",
                "%.1f", hive.measuredHeightIn());
        telemetry.addData("Pipeline Expected/Reported",
                "%d / %d", selectedPipeline, limelightReportedPipeline);
        telemetry.addData("Frame Age (ms)", limelightAgeMs);
        telemetry.addData("Visible Fiducials (diagnostic)", limelightTagCount);

        telemetry.addData("Goal Angle raw", "%.2f", limelightTx);
        telemetry.addData("Goal Angle filtered", "%.2f", filteredTx);
        telemetry.addData("TX rate (deg/s)", "%.2f", txRate);

        telemetry.addLine("--- LIMELIGHT DISTANCE ---");

        if (hasDistance) {

            telemetry.addData(
                    "Distance (in)",
                    "%.1f",
                    filteredDistanceInches
            );

            telemetry.addData(
                    "Distance (cm)",
                    "%.1f",
                    filteredDistanceInches * 2.54
            );

            telemetry.addData(
                    "Distance (ft)",
                    "%.2f",
                    filteredDistanceInches / 12.0
            );

            telemetry.addData(
                    "Distance Raw (in)",
                    "%.1f",
                    distanceInches
            );

            telemetry.addData(
                    "Camera Distance (in)",
                    "%.1f",
                    cameraDistanceInches
            );

        } else {

            telemetry.addData("Distance", "NO TARGET");
        }

        telemetry.addLine("================");

        telemetry.addLine("=== PEDRO ===");

        Pose pose = follower.pose();
        telemetry.addData("Pose X (in)", "%.2f", pose.x());
        telemetry.addData("Pose Y (in)", "%.2f", pose.y());
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        telemetry.addData("Follower Mode", follower.mode());

        telemetry.addData("Intake Velocity", intake.getVelocity());

        telemetry.addData(
                "Intake Amps",
                intake.getCurrent(CurrentUnit.AMPS)
        );

        telemetry.addData("Intake Full (lights only)", my_4_balls);
        telemetry.addData("Battery (V)", "%.2f", batteryVoltage);

        telemetry.addData(
                "Intake Stop Threshold (A)",
                "%.2f",
                intakeStopAmps
        );

        telemetry.addData(
                "Transfer Velocity",
                transfur.getVelocity()
        );

        telemetry.addData("Hood Position", "%.3f", hoodPosition);
        telemetry.addData(
                "Hood Distance Assist",
                autoShot
                        ? (hasShotDistance ? "TRACKING DISTANCE" : "WAITING FOR TARGET")
                        : "OFF"
        );
        telemetry.addData("Hood Close Position", CLOSE_HOOD);
        telemetry.addData("Hood Far Position", FAR_HOOD);

        telemetry.update();
    }

    // =========================
    // HIVE TRACKER (BIOBUZZ APRILTAGS)
    // =========================

    /**
     * BIOBUZZ AprilTag tracking for one alliance's HIVE.
     *
     * The tags are on the UNDERSIDE of the CELLS and move when the HIVE tips:
     *   red  scoring side 30-33    red  audience side 34-37
     *   blue audience side 38-41   blue scoring side  42-45
     *
     * Only the UP cell can be scored in. To find it, this class measures how high
     * each row of tags is from the known spacing between the tags, so it needs at
     * least 2 tags of a row. It then works out where the middle of the UP row is.
     *
     * Plain Java with no SDK code. Use it once per new camera frame:
     *   startFrame(red) -> addTag(...) for every tag -> solve(System.nanoTime())
     */
    static class HiveTracker {

        // Tag centers along the row, inches from the middle (manual Figure 9-15).
        private static final double[] TAG_X_IN = {-6.5, -2.75, 2.75, 6.5};

        // Height of the middle of the tag row above the tiles. Calculated from the
        // field dimensions, so check them on a real field with "Tag Row Height".
        public static final double UP_ROW_HEIGHT_IN = 49.9;
        public static final double DOWN_ROW_HEIGHT_IN = 35.6;

        // Heights this close to halfway mean the HIVE is tipping: don't trust it.
        private static final double TIPPING_BAND_IN = 3.0;

        // Frames in a row that must disagree before the UP cell is changed.
        private static final int FRAMES_TO_FLIP = 3;

        // One visible tag is enough only this soon after 2+ tags confirmed the cell.
        private static final long SINGLE_TAG_MAX_AGE_NS = 1_000_000_000L;

        private final double cameraHeightIn;
        private final double sinPitch;
        private final double cosPitch;

        // [cell of this alliance 0/1][tag 0-3]. Each seen tag is stored as where
        // its line of sight goes per inch of height: {forward, left}.
        private final double[][][] sight = new double[2][4][];

        private boolean allianceSet = false;
        private boolean red = false;

        private int upCell = -1;
        private int flipFrames = 0;
        private long confirmedNs = 0;

        private double forwardIn = 0;
        private double leftIn = 0;
        private double measuredHeightIn = 0;
        private int tagsUsed = 0;
        private String status = "NO TAGS";

        /** Pitch is how far the camera is tilted up: 0 = level, 90 = straight up. */
        public HiveTracker(double cameraHeightIn, double cameraPitchDeg) {
            this.cameraHeightIn = cameraHeightIn;
            sinPitch = Math.sin(Math.toRadians(cameraPitchDeg));
            cosPitch = Math.cos(Math.toRadians(cameraPitchDeg));
        }

        public void startFrame(boolean redAlliance) {
            if (!allianceSet || red != redAlliance) {
                allianceSet = true;
                red = redAlliance;
                upCell = -1;
                flipFrames = 0;
                confirmedNs = 0;
            }
            for (double[][] cell : sight) {
                Arrays.fill(cell, null);
            }
            measuredHeightIn = 0;
            tagsUsed = 0;
        }

        /** Angles are from the camera's center (no crosshair), + right and + up. */
        public void addTag(int id, double txDeg, double tyDeg) {
            int index = id - firstId(0);
            if (index < 0 || index > 7) {
                return;   // other alliance, or not a BIOBUZZ tag
            }

            double right = Math.tan(Math.toRadians(txDeg));
            double up = Math.tan(Math.toRadians(tyDeg));

            // Undo the camera tilt.
            double rayForward = cosPitch - up * sinPitch;
            double rayUp = sinPitch + up * cosPitch;
            if (rayUp < 0.05) {
                return;   // not above the camera, can't be a HIVE tag
            }
            sight[index / 4][index % 4] =
                    new double[]{rayForward / rayUp, -right / rayUp};
        }

        /** Returns true when the UP cell is in view and the robot is in front of it. */
        public boolean solve(long nowNs) {

            // 1. Measure the rows and see which cell they say is UP.
            int claim = -1;
            boolean unclear = false;
            for (int cell = 0; cell < 2; cell++) {
                double height = rowHeight(sight[cell]);
                if (height == 0) {
                    continue;
                }
                double fromMiddle = height - (UP_ROW_HEIGHT_IN + DOWN_ROW_HEIGHT_IN) / 2;
                int says = fromMiddle > 0 ? cell : 1 - cell;
                if (Math.abs(fromMiddle) < TIPPING_BAND_IN
                        || (claim != -1 && claim != says)) {
                    unclear = true;
                }
                claim = says;
                if (measuredHeightIn == 0 || height > measuredHeightIn) {
                    measuredHeightIn = height;
                }
            }

            if (unclear) {
                status = "HIVE TIPPING";
                return false;
            }

            if (claim != -1) {
                if (upCell == -1 || claim == upCell) {
                    upCell = claim;
                    flipFrames = 0;
                } else if (++flipFrames >= FRAMES_TO_FLIP) {
                    upCell = claim;
                    flipFrames = 0;
                    confirmedNs = 0;
                } else {
                    status = "CHECKING IF HIVE TIPPED";
                    return false;
                }
            }

            // 2. Find the middle of the UP row.
            if (upCell == -1) {
                status = "NEED 2+ TAGS OF YOUR HIVE";
                return false;
            }

            double[][] row = sight[upCell];
            int count = count(row);
            if (count == 0) {
                status = claim == -1 ? "NO TAGS" : "ONLY DOWN CELL IN VIEW";
                return false;
            }

            double rise = UP_ROW_HEIGHT_IN - cameraHeightIn;

            if (count == 1) {
                if (confirmedNs == 0 || nowNs - confirmedNs > SINGLE_TAG_MAX_AGE_NS) {
                    status = "NEED 2+ TAGS OF YOUR HIVE";
                    return false;
                }
                useSingleTag(row, rise);
            } else if (!useRow(row, rise)) {
                status = "BEHIND UP CELL: DRIVE TO ITS OPEN SIDE";
                confirmedNs = 0;
                return false;
            } else {
                confirmedNs = nowNs;
            }

            tagsUsed = count;
            status = "TRACKING";
            return true;
        }

        // Height of a row above the tiles, or 0 with fewer than 2 tags. The sight
        // lines spread apart with height; the row is where the spread matches the
        // real tag spacing.
        private double rowHeight(double[][] row) {
            double top = 0;
            double bottom = 0;
            for (int i = 0; i < 4; i++) {
                for (int j = i + 1; j < 4; j++) {
                    if (row[i] == null || row[j] == null) {
                        continue;
                    }
                    double spread = Math.hypot(
                            row[i][0] - row[j][0], row[i][1] - row[j][1]);
                    top += (TAG_X_IN[j] - TAG_X_IN[i]) * spread;
                    bottom += spread * spread;
                }
            }
            return bottom < 1e-9 ? 0 : cameraHeightIn + top / bottom;
        }

        // Fits a line through the tags and reads it at the middle of the row, so
        // hidden tags don't pull the aim to one side. False if seen from behind.
        private boolean useRow(double[][] row, double rise) {
            double n = 0, sx = 0, sxx = 0, sf = 0, sl = 0, sxf = 0, sxl = 0;
            for (int i = 0; i < 4; i++) {
                if (row[i] == null) {
                    continue;
                }
                double x = TAG_X_IN[i];
                double f = row[i][0] * rise;
                double l = row[i][1] * rise;
                n++;
                sx += x;
                sxx += x * x;
                sf += f;
                sl += l;
                sxf += x * f;
                sxl += x * l;
            }
            double slopeF = (n * sxf - sx * sf) / (n * sxx - sx * sx);
            double slopeL = (n * sxl - sx * sl) / (n * sxx - sx * sx);
            double f = (sf - slopeF * sx) / n;
            double l = (sl - slopeL * sx) / n;

            // On the open side of the cell the IDs go up from left to right.
            if (slopeF * l - slopeL * f <= 0) {
                return false;
            }
            forwardIn = f;
            leftIn = l;
            return true;
        }

        // One tag: step sideways to the middle, assuming the row is square to us.
        private void useSingleTag(double[][] row, double rise) {
            for (int i = 0; i < 4; i++) {
                if (row[i] == null) {
                    continue;
                }
                double f = row[i][0] * rise;
                double l = row[i][1] * rise;
                double distance = Math.max(1.0, Math.hypot(f, l));
                forwardIn = f - TAG_X_IN[i] * l / distance;
                leftIn = l + TAG_X_IN[i] * f / distance;
            }
        }

        private static int count(double[][] row) {
            int count = 0;
            for (double[] tag : row) {
                if (tag != null) {
                    count++;
                }
            }
            return count;
        }

        private int firstId(int cell) {
            return (red ? 30 : 38) + 4 * cell;
        }

        /** First tag ID of the UP cell (30, 34, 38 or 42), or -1 if not known yet. */
        public int upCluster() {
            return upCell == -1 ? -1 : firstId(upCell);
        }

        public String upCellName() {
            switch (upCluster()) {
                case 30: return "RED SCORING SIDE (30-33)";
                case 34: return "RED AUDIENCE SIDE (34-37)";
                case 38: return "BLUE AUDIENCE SIDE (38-41)";
                case 42: return "BLUE SCORING SIDE (42-45)";
                default: return "UNKNOWN";
            }
        }

        /** Floor distance from the camera to the middle of the UP row. */
        public double forwardIn() {
            return forwardIn;
        }

        public double leftIn() {
            return leftIn;
        }

        /** Highest measured row, inches above the tiles. 0 = not measured. */
        public double measuredHeightIn() {
            return measuredHeightIn;
        }

        public int tagsUsed() {
            return tagsUsed;
        }

        public String status() {
            return status;
        }
    }
}
