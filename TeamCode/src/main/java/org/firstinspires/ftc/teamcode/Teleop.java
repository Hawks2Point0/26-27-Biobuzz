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
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.sparkfun.SparkFunLEDStick;

import android.graphics.Color;

import java.util.Locale;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Teleop", group = "Robot")
public class Teleop extends LinearOpMode {

    // =========================
    // HARDWARE
    // =========================

    // Drivetrain motors and heading are owned by Pedro (see Constants).
    private DcMotorEx intake, transfur;

    // Two flywheel motors driving the same shooter wheel.
    // Config names: "shooter" (motor 1) and "shooter2" (motor 2).
    private DcMotorEx shooter1, shooter2;

    private Servo hood;
    private Servo flowerLeft, flowerRight;

    private Limelight3A limelight;

    // =========================
    // PEDRO PATHING
    // =========================

    private Follower follower;

    // Auto-aim no longer position-locks the robot. Pedro manual drive keeps
    // translation under driver control while auto-aim controls rotation:
    // the Limelight when the AprilTag is in view, odometry when it is not.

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

    // Automatic distance-based flywheel control starts enabled.
    // Press LEFT STICK to toggle AUTO/MANUAL mode.
    private boolean autoFlywheel = true;
    private boolean previousAutoFlywheelButton = false;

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
    // DOUBLE SHOOTER MOTORS
    // =========================

    // Motors on opposite sides of the flywheel usually spin opposite ways,
    // so one of them is reversed. CHECK THIS AT LOW SPEED FIRST: if the two
    // motors fight each other the wheel won't spin and the motors get hot.
    private static final boolean SHOOTER1_REVERSED = false;
    private static final boolean SHOOTER2_REVERSED = true;

    // Set false if only motor 1 has an encoder cable plugged in. Then the
    // speed reading comes from motor 1 only and motor 2 copies its power.
    private static final boolean SHOOTER2_HAS_ENCODER = true;

    // =========================
    // SPIN-UP TIMER
    // =========================

    private boolean spinUpTiming = false;
    private long spinUpStartNs = 0;
    private double spinUpSeconds = 0;
    private double lastSpinUpSeconds = 0;

    // =========================
    // LIMELIGHT SMART GROUP AUTO AIM
    // =========================

    private boolean isAutoAiming = false;
    private boolean aimed = false;
    private boolean limelightHasTarget = false;
    private boolean newLimelightFrame = false;

    // Read the Limelight's primary targeting output. With the Smart Group
    // pipeline selected, these are the TX/TY values provided by that pipeline.
    private double limelightTx = 0;
    private double limelightTy = 0;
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

    // Which way a positive aim command turns the robot. +1.0 keeps the
    // original Limelight behavior. If auto-aim turns AWAY from the goal,
    // change this to -1.0; it flips Limelight and odometry aim together.
    private static final double AIM_TURN_SIGN = 1.0;

    // =========================
    // ODOMETRY AUTO AIM (used when the AprilTag is NOT in view)
    // =========================

    // Every time the Limelight sees the goal tag, the goal's position is
    // computed in Pedro coordinates (robot pose + Limelight TX + distance)
    // and remembered. When the tag leaves the camera's view, the robot keeps
    // turning toward that remembered point using Pinpoint odometry. As soon
    // as the tag is back in view, the Limelight takes over again.
    //
    // Because the goal is learned in the odometry frame, this works even if
    // the start pose is not the real field position.

    private enum AimSource { NONE, LIMELIGHT, ODOMETRY }

    private AimSource aimSource = AimSource.NONE;

    // Heading error to the goal in degrees, positive = goal is to the LEFT
    // (counter-clockwise). Shared by the Limelight and odometry controllers.
    private double aimErrorDeg = 0;
    private double aimErrorRateDegPerSec = 0;

    // Odometry aim PD controller. Starting values; tune on the robot.
    private static final double ODO_AIM_KP = 0.02;
    private static final double ODO_AIM_KD = 0.001;
    private static final double ODO_AIM_KS = 0.08;
    private static final double ODO_AIM_DEADBAND_DEG = 1.0;

    // Don't aim by odometry when this close to the goal point (the angle
    // to it becomes unstable).
    private static final double ODO_AIM_MIN_DISTANCE_IN = 6.0;

    // Learning the goal position from the Limelight.
    // The Limelight image is a few tens of ms old; while the robot spins
    // fast that delay would put the goal in the wrong place, so skip it.
    private static final double GOAL_FILTER_ALPHA = 0.25;
    private static final double GOAL_UPDATE_MAX_TURN_DEG_PER_SEC = 90.0;
    private static final double GOAL_UPDATE_MIN_DISTANCE_IN = 6.0;
    private static final double GOAL_UPDATE_MAX_DISTANCE_IN = 180.0;

    // Start pose in Pedro coordinates (inches, heading in degrees, CCW+).
    private static final double START_X_IN = 0;
    private static final double START_Y_IN = 0;
    private static final double START_HEADING_DEG = 0;

    // Optional: aim by odometry before the tag has been seen at all.
    // Only turn this on if the start pose above (or a pose carried over from
    // auto) is the robot's REAL field position. Measure the goal positions
    // for your field coordinates; these values are placeholders.
    private static final boolean SEED_GOAL_FROM_FIELD_MAP = false;
    private static final double BLUE_GOAL_X_IN = 16.4;
    private static final double BLUE_GOAL_Y_IN = 130.4;
    private static final double RED_GOAL_X_IN  = 127.6;
    private static final double RED_GOAL_Y_IN  = 130.4;

    private boolean hasGoalEstimate = false;
    private boolean goalFromLimelight = false;
    private double goalX = 0;
    private double goalY = 0;
    private int goalSamples = 0;

    private double headingRateDegPerSec = 0;
    private double lastHeadingRad = 0;
    private long lastOdoUpdateNs = 0;

    // =========================
    // LIMELIGHT DISTANCE
    // =========================

    private static final double CAMERA_HEIGHT_IN = 10.0;
    private static final double TARGET_HEIGHT_IN = 29.5;
    private static final double CAMERA_MOUNT_ANGLE_DEG = 45.0;

    // Camera position relative to the robot's center (inches).
    // Forward is toward the shooter; left is positive.
    private static final double CAMERA_FORWARD_OFFSET_IN = 0.0;
    private static final double CAMERA_LEFT_OFFSET_IN = 0.0;
    private static final double DISTANCE_FILTER_ALPHA = 0.3;

    // Distance-to-speed calibration points. Tune these on the actual robot.
    // At/below the near distance, use CLOSE_FLYSPEED.
    // At/above the far distance, use FAR_FLYSPEED.
    private static final double AUTO_SPEED_NEAR_DISTANCE_IN = 24.0;
    private static final double AUTO_SPEED_FAR_DISTANCE_IN = 120.0;

    private double cameraDistanceInches = 0;
    private double distanceInches = 0;
    private double filteredDistanceInches = 0;
    private boolean hasDistance = false;

    // =========================
    // INTAKE PROTECTION
    // =========================

    private boolean my_4_balls = false;

    // Current must stay above the threshold this long before the intake
    // locks out. Filters the short spin-up / ball-entry current spikes.
    private static final long INTAKE_FULL_DEBOUNCE_MS = 80;
    private long intakeOverCurrentSinceNs = 0;

    private static final double INTAKE_STOP_AMPS_AT_NOMINAL = 4.5;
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
        telemetry.setMsTransmissionInterval(0);
        // BULK CACHING

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(
                    LynxModule.BulkCachingMode.AUTO
            );
        }

        // PEDRO (owns drivetrain motors + Pinpoint heading)

        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(
                START_X_IN,
                START_Y_IN,
                Math.toRadians(START_HEADING_DEG)
        ));
        follower.update();

        // HARDWARE MAPPING

        shooter1 = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");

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

        limelight.setPollRateHz(49);
        limelight.pipelineSwitch(BLUE_PIPELINE);
        limelight.start();

        // FLYWHEEL PIDF

        shooter1.setVelocityPIDFCoefficients(
                SHOOTER_P,
                SHOOTER_I,
                SHOOTER_D,
                SHOOTER_F
        );

        if (SHOOTER2_HAS_ENCODER) {
            shooter2.setVelocityPIDFCoefficients(
                    SHOOTER_P,
                    SHOOTER_I,
                    SHOOTER_D,
                    SHOOTER_F
            );
        }

        // MOTOR DIRECTIONS

        shooter1.setDirection(SHOOTER1_REVERSED
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        shooter2.setDirection(SHOOTER2_REVERSED
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);

        intake.setDirection(DcMotor.Direction.REVERSE);

        flowerRight.setDirection(Servo.Direction.REVERSE);

        // MOTOR MODES

        shooter1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter2.setMode(SHOOTER2_HAS_ENCODER
                ? DcMotor.RunMode.RUN_USING_ENCODER
                : DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transfur.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // ZERO POWER BEHAVIOR

        transfur.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT);

        shooter1.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT);

        shooter2.setZeroPowerBehavior(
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

        // ODOMETRY GOAL (optional, needs a real start pose)
        seedGoalFromFieldMap();

        // FLOWER START POSITION
        setFlower(false);

        // =========================
        // MAIN LOOP
        // =========================

        try {
            hood.setPosition(hoodPosition);
            while (opModeIsActive()) {

                follower.update();
                updateOdometry();

                updateBattery();
                updateLimelight();

                hoodControl();
                flowerControl();

                intake2();
                shooterControl();

                updateLeds();
                drivetrain();

                telemetryUpdate();
            }

        } finally {

            // Drive motors are stopped by the SDK when the OpMode ends.
            shooter1.setVelocity(0);
            shooter2.setPower(0);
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
        }

        if (right && !previousAllianceRight) {

            redAlliance = false;
            selectedPipeline = BLUE_PIPELINE;

            limelight.pipelineSwitch(BLUE_PIPELINE);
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

        telemetry.addLine("Press PLAY when ready");
        telemetry.update();
    }

    // =========================
    // HOOD CONTROL
    // =========================

    private void hoodControl() {

        boolean hoodUp = gamepad1.dpad_right;
        boolean hoodDown = gamepad1.dpad_left;
        boolean cross = gamepad1.cross;
        boolean triangle = gamepad1.triangle;

        // Hold LEFT BUMPER for auto-aim. While it is held and the Limelight
        // has a valid distance, automatically adjust the hood for that range.
        // If the target is lost, keep the last hood position until it returns.
        boolean autoHoodRequested = gamepad1.left_bumper;

        if (autoHoodRequested) {
            if (hasDistance) {
                hoodPosition = calculateAutoHoodPosition(filteredDistanceInches);
            }
        } else {
            // Manual hood controls are used when auto-aim is not held.
            if (hoodUp && !previousHoodUp) {
                hoodPosition += HOOD_STEP;
            }

            if (hoodDown && !previousHoodDown) {
                hoodPosition -= HOOD_STEP;
            }

            if (cross && !previousCross) {
                // Close preset is a manual override of distance-based speed.
                autoFlywheel = false;
                flyspeed = CLOSE_FLYSPEED;
                hoodPosition = CLOSE_HOOD;
            }

            if (triangle && !previousTriangle) {
                // Far preset is a manual override of distance-based speed.
                autoFlywheel = false;
                flyspeed = FAR_FLYSPEED;
                hoodPosition = FAR_HOOD;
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
                autoHoodRequested
                        ? (hasDistance ? "AUTO (distance)" : "AUTO (waiting for target)")
                        : "MANUAL"
        );
    }

    // Interpolate hood servo position between the close and far presets
    // using the same calibrated distance range as automatic flywheel speed.
    private double calculateAutoHoodPosition(double distanceInches) {

        if (AUTO_SPEED_FAR_DISTANCE_IN <= AUTO_SPEED_NEAR_DISTANCE_IN) {
            return CLOSE_HOOD;
        }

        double clampedDistance = Math.max(
                AUTO_SPEED_NEAR_DISTANCE_IN,
                Math.min(AUTO_SPEED_FAR_DISTANCE_IN, distanceInches)
        );

        double distanceFraction =
                (clampedDistance - AUTO_SPEED_NEAR_DISTANCE_IN)
                        / (AUTO_SPEED_FAR_DISTANCE_IN - AUTO_SPEED_NEAR_DISTANCE_IN);

        return CLOSE_HOOD + distanceFraction * (FAR_HOOD - CLOSE_HOOD);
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
    // LIMELIGHT SMART GROUP UPDATE
    // =========================

    private void updateLimelight() {

        newLimelightFrame = false;

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            clearLimelightTarget();
            return;
        }

        limelightAgeMs = result.getStaleness();
        limelightReportedPipeline = result.getPipelineIndex();

        // Ignore old frames and frames from the previous alliance pipeline.
        if (limelightAgeMs >= MAX_STALENESS_MS
                || limelightReportedPipeline != selectedPipeline) {
            clearLimelightTarget();
            return;
        }

        // Diagnostic only: this count does NOT choose the aiming target.
        limelightTagCount = result.getFiducialResults().size();

        double timestamp = result.getTimestamp();

        if (timestamp != lastLlTimestamp) {

            lastLlTimestamp = timestamp;
            newLimelightFrame = true;

            // Use the Smart Group pipeline's primary target offsets directly.
            limelightTx = result.getTx();
            limelightTy = result.getTy();

            long now = System.nanoTime();

            if (!hasFilteredTx) {
                filteredTx = limelightTx;
                txRate = 0;
                hasFilteredTx = true;
            } else {
                double dt = (now - lastTxUpdateNs) / 1_000_000_000.0;

                if (dt > 0.001 && dt < 0.2) {
                    double previousFilteredTx = filteredTx;

                    filteredTx = TX_FILTER_ALPHA * limelightTx
                            + (1.0 - TX_FILTER_ALPHA) * filteredTx;

                    txRate = (filteredTx - previousFilteredTx) / dt;
                } else {
                    filteredTx = limelightTx;
                    txRate = 0;
                }
            }

            lastTxUpdateNs = now;
            updateDistance(limelightTy);

            // Remember where the goal is so odometry can aim at it
            // after the tag leaves the camera's view.
            if (hasDistance) {
                updateGoalEstimateFromLimelight();
            }
        }

        limelightHasTarget = true;
    }

    private void clearLimelightTarget() {
        limelightHasTarget = false;
        limelightTx = 0;
        limelightTy = 0;
        filteredTx = 0;
        txRate = 0;
        lastLlTimestamp = -1;
        lastTxUpdateNs = 0;
        hasFilteredTx = false;
        limelightTagCount = 0;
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

    private void updateDistance(double ty) {

        double totalAngleRad = Math.toRadians(
                CAMERA_MOUNT_ANGLE_DEG + ty
        );

        double tanAngle = Math.tan(totalAngleRad);

        if (tanAngle <= 0.01) {
            hasDistance = false;
            return;
        }

        // Horizontal distance from the camera lens to the tag.
        cameraDistanceInches =
                (TARGET_HEIGHT_IN - CAMERA_HEIGHT_IN) / tanAngle;

        distanceInches = cameraDistanceInches + CAMERA_FORWARD_OFFSET_IN;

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
    // ODOMETRY (PEDRO / PINPOINT)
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
    private void updateGoalEstimateFromLimelight() {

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

        // Goal position relative to the robot center (robot frame:
        // forward along the shooter, left positive). Positive TX means the
        // tag is to the RIGHT of the crosshair, so it is a negative "left".
        double forward = CAMERA_FORWARD_OFFSET_IN + cameraDistanceInches;
        double left = CAMERA_LEFT_OFFSET_IN
                - cameraDistanceInches * Math.tan(Math.toRadians(limelightTx));

        // Rotate into the field frame and add the robot position.
        double measuredX = pose.x() + forward * cos - left * sin;
        double measuredY = pose.y() + forward * sin + left * cos;

        if (!goalFromLimelight) {
            // First real sighting replaces any field-map seed.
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
        goalSamples++;
    }

    private void seedGoalFromFieldMap() {

        if (!SEED_GOAL_FROM_FIELD_MAP) {
            return;
        }

        goalX = redAlliance ? RED_GOAL_X_IN : BLUE_GOAL_X_IN;
        goalY = redAlliance ? RED_GOAL_Y_IN : BLUE_GOAL_Y_IN;

        hasGoalEstimate = true;
        goalFromLimelight = false;
    }

    // Angle the robot must turn (degrees, CCW positive) to face the goal.
    private double odometryHeadingErrorDeg() {

        Pose pose = follower.pose();

        double headingToGoal = Math.atan2(
                goalY - pose.y(),
                goalX - pose.x()
        );

        return Math.toDegrees(wrapAngle(headingToGoal - pose.heading()));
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

    // =========================
    // AUTO AIM PD CONTROLLER
    // =========================

    private void updateAimState() {

        isAutoAiming = gamepad1.left_bumper;

        // Choose the aim source: Limelight when the tag is in view,
        // otherwise odometry toward the remembered goal position.
        if (limelightHasTarget) {

            aimSource = AimSource.LIMELIGHT;

            // Positive TX = target right of crosshair = clockwise, so the
            // CCW-positive heading error is -TX.
            aimErrorDeg = -filteredTx;
            aimErrorRateDegPerSec = -txRate;

        } else if (hasGoalEstimate
                && odometryGoalDistance() >= ODO_AIM_MIN_DISTANCE_IN) {

            aimSource = AimSource.ODOMETRY;

            aimErrorDeg = odometryHeadingErrorDeg();
            // The goal does not move, so the error changes opposite to
            // how fast the robot turns.
            aimErrorRateDegPerSec = -headingRateDegPerSec;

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
        // With AIM_TURN_SIGN = +1 this is the same output the original
        // Limelight-only controller produced: -(kP*tx + kD*txRate + kS*sign(tx)).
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

    private void intake2() {

        if (gamepad1.circle) {
            my_4_balls = false;
        }

        if (gamepad1.share) {
            intake.setVelocity(-2000);
            return;
        }

        if (gamepad1.right_bumper) {

            my_4_balls = false;
            intakeOverCurrentSinceNs = 0;

        } else if (intake.getCurrent(CurrentUnit.AMPS) > intakeStopAmps) {

            long now = System.nanoTime();

            if (intakeOverCurrentSinceNs == 0) {
                intakeOverCurrentSinceNs = now;
            }

            if (now - intakeOverCurrentSinceNs
                    > INTAKE_FULL_DEBOUNCE_MS * 1_000_000L) {
                my_4_balls = true;
            }

        } else {

            intakeOverCurrentSinceNs = 0;
        }

        if (my_4_balls) {

            intake.setVelocity(0);

        } else {

            intake.setVelocity(2350);
        }
    }

    // =========================
    // LED STATUS
    // =========================

    private void updateLeds() {

        int color;

        if (gamepad1.share) {

            color = LED_COLOR_REVERSE;

        } else if (my_4_balls) {

            color = LED_COLOR_FULL;

        } else if (gamepad1.right_bumper) {

            color = LED_COLOR_SHOOTING;

        } else {

            color = LED_COLOR_INTAKING;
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

    private double calculateAutoFlywheelSpeed(double distanceInches) {

        // Clamp distance to the calibrated interval.
        double clampedDistance = Math.max(
                AUTO_SPEED_NEAR_DISTANCE_IN,
                Math.min(AUTO_SPEED_FAR_DISTANCE_IN, distanceInches)
        );

        // Linear interpolation between the close and far shooter presets.
        double distanceFraction =
                (clampedDistance - AUTO_SPEED_NEAR_DISTANCE_IN)
                        / (AUTO_SPEED_FAR_DISTANCE_IN
                        - AUTO_SPEED_NEAR_DISTANCE_IN);

        return CLOSE_FLYSPEED
                + distanceFraction * (FAR_FLYSPEED - CLOSE_FLYSPEED);
    }

    // Flywheel speed. With two encoders, the average of both motors.
    private double getShooterVelocity() {
        if (SHOOTER2_HAS_ENCODER) {
            return (shooter1.getVelocity() + shooter2.getVelocity()) / 2.0;
        }
        return shooter1.getVelocity();
    }

    // Sends the same target to both flywheel motors.
    private void setShooterVelocity(double velocity) {
        shooter1.setVelocity(velocity);

        if (SHOOTER2_HAS_ENCODER) {
            shooter2.setVelocity(velocity);
        } else {
            // No encoder on motor 2: copy motor 1's power so they share load.
            shooter2.setPower(velocity == 0 ? 0 : shooter1.getPower());
        }
    }

    private double getShooterCurrent() {
        return shooter1.getCurrent(CurrentUnit.AMPS)
                + shooter2.getCurrent(CurrentUnit.AMPS);
    }

    private void shooterControl() {

        // LEFT STICK button toggles automatic distance-based speed.
        boolean autoButton = gamepad1.left_stick_button;
        if (autoButton && !previousAutoFlywheelButton) {
            autoFlywheel = !autoFlywheel;
        }
        previousAutoFlywheelButton = autoButton;

        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;

        // Manual D-pad adjustment disables AUTO until it is toggled back on.
        if (up && !previousUp) {
            autoFlywheel = false;
            flyspeed += SPEED_STEP;
        }

        if (down && !previousDown) {
            autoFlywheel = false;
            flyspeed -= SPEED_STEP;
        }

        previousUp = up;
        previousDown = down;

        // Update target speed only when AUTO is enabled and distance is valid.
        // If the target is lost, hold the last flywheel target speed.
        if (autoFlywheel && hasDistance) {
            flyspeed = calculateAutoFlywheelSpeed(filteredDistanceInches);
        }

        flyspeed = Math.max(
                MIN_FLYSPEED,
                Math.min(MAX_FLYSPEED, flyspeed)
        );

        double actualShooterVelocity = getShooterVelocity();

        setShooterVelocity(flyspeed);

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
        if (gamepad1.ps) {
            Pose p = follower.pose();
            follower.setPose(new Pose(p.x(), p.y(), 0));

            // The reset rotates the odometry frame around the robot, so
            // rotate the remembered goal the same way to keep it in the
            // same physical spot.
            rotateGoalAboutRobot(p.x(), p.y(), -p.heading());
            lastHeadingRad = 0;
        }

        updateAimState();

        // Driver always controls translation, including while auto-aiming.
        double forward = -gamepad1.left_stick_y;
        double lateral = gamepad1.left_stick_x;

        double turn;

        if (isAutoAiming) {
            // Right stick can override automatic rotation while left bumper
            // remains held. Otherwise the Limelight (tag in view) or odometry
            // (tag out of view) drives the PD loop.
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
            // Field-centric
            DrivePowers powers = ManualDrive.fieldCentric(
                    forward, lateral, turn, follower.pose().heading());
            follower.manual(powers);
        }
    }

    // =========================
    // TELEMETRY
    // =========================

    private void telemetryUpdate() {

        telemetry.addLine("=== ALLIANCE ===");

        telemetry.addData(
                "Alliance",
                redAlliance ? "RED" : "BLUE"
        );

        telemetry.addData(
                "Limelight Pipeline",
                selectedPipeline
        );

        telemetry.addLine("=== FLYWHEEL ===");

        telemetry.addData(
                "Flywheel Mode",
                autoFlywheel ? "AUTO (distance)" : "MANUAL"
        );
        telemetry.addData("Auto Speed Near (in)", AUTO_SPEED_NEAR_DISTANCE_IN);
        telemetry.addData("Auto Speed Far (in)", AUTO_SPEED_FAR_DISTANCE_IN);
        telemetry.addData("Target Speed", flyspeed);
        double shooterVelocity = getShooterVelocity();

        telemetry.addData("Actual Speed (avg)", shooterVelocity);
        telemetry.addData("Shooter 1 Speed", shooter1.getVelocity());
        telemetry.addData("Shooter 2 Speed",
                SHOOTER2_HAS_ENCODER ? shooter2.getVelocity() : "NO ENCODER");

        telemetry.addData("Shooter Control", "VELOCITY HOLD (2 MOTORS)");
        telemetry.addData("Shooter 1 Power", shooter1.getPower());
        telemetry.addData("Shooter 2 Power", shooter2.getPower());

        telemetry.addData(
                "Shooter Ready",
                shooterVelocity >= flyspeed - 100
                        ? "YES" : "WAITING"
        );

        telemetry.addData(
                "Speed Difference",
                flyspeed - shooterVelocity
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
                "Shooter Current (total)",
                "%.2f",
                getShooterCurrent()
        );

        telemetry.addLine("================");

        telemetry.addLine("=== AUTO AIM ===");

        telemetry.addData("Auto Aiming", isAutoAiming);
        telemetry.addData("Aim Source", aimSource);
        telemetry.addData("Aimed", aimed);
        telemetry.addData("Aim Error (deg, +left)", "%.2f", aimErrorDeg);
        telemetry.addData("Aim turn power", "%.3f", calculateAimPower());

        telemetry.addData(
                "Goal Estimate",
                hasGoalEstimate
                        ? String.format(Locale.US, "(%.1f, %.1f) from %s",
                        goalX, goalY,
                        goalFromLimelight ? "LIMELIGHT" : "FIELD MAP")
                        : "NONE (look at the tag once)"
        );
        telemetry.addData("Goal Samples", goalSamples);

        if (hasGoalEstimate) {
            telemetry.addData("Odo Goal Distance (in)", "%.1f", odometryGoalDistance());
            telemetry.addData("Odo Heading Error (deg)", "%.2f", odometryHeadingErrorDeg());
        }

        telemetry.addData("Turn Rate (deg/s)", "%.1f", headingRateDegPerSec);

        telemetry.addLine("=== LIMELIGHT ===");

        telemetry.addData("Smart Group Target", limelightHasTarget);
        telemetry.addData("Pipeline Expected/Reported",
                "%d / %d", selectedPipeline, limelightReportedPipeline);
        telemetry.addData("Frame Age (ms)", limelightAgeMs);
        telemetry.addData("Visible Fiducials (diagnostic)", limelightTagCount);

        telemetry.addData("Group TX raw", "%.2f", limelightTx);
        telemetry.addData("Group TX filtered", "%.2f", filteredTx);
        telemetry.addData("Group TY", "%.2f", limelightTy);
        telemetry.addData("TX rate (deg/s)", "%.2f", txRate);

        telemetry.addLine("--- DISTANCE ---");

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

        telemetry.addData("Intake Current Lockout", my_4_balls);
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
                gamepad1.left_bumper
                        ? (hasDistance ? "TRACKING DISTANCE" : "WAITING FOR TARGET")
                        : "OFF"
        );
        telemetry.addData("Hood Close Position", CLOSE_HOOD);
        telemetry.addData("Hood Far Position", FAR_HOOD);

        telemetry.update();
    }
}
