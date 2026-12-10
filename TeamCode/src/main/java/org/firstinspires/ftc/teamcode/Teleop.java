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
    private DcMotorEx intake, transfur, shooter;

    private Servo hood;
    private Servo flowerLeft, flowerRight;

    private Limelight3A limelight;

    // =========================
    // PEDRO PATHING
    // =========================

    private Follower follower;

    // Auto-aim no longer position-locks the robot. Pedro manual drive keeps
    // translation under driver control while the Limelight controls rotation.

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

    // =========================
    // LIMELIGHT DISTANCE
    // =========================

    private static final double CAMERA_HEIGHT_IN = 10.0;
    private static final double TARGET_HEIGHT_IN = 29.5;
    private static final double CAMERA_MOUNT_ANGLE_DEG = 45.0;

    private static final double CAMERA_FORWARD_OFFSET_IN = 0.0;
    private static final double DISTANCE_FILTER_ALPHA = 0.3;

    // Distance-to-speed calibration points. Tune these on the actual robot.
    // At/below the near distance, use CLOSE_FLYSPEED.
    // At/above the far distance, use FAR_FLYSPEED.
    private static final double AUTO_SPEED_NEAR_DISTANCE_IN = 24.0;
    private static final double AUTO_SPEED_FAR_DISTANCE_IN = 120.0;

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
        follower.setPose(new Pose(0, 0, 0)); // use your real start pose (radians)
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
                updateLimelight();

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
        aimStableSinceNs = 0;
        hasDistance = false;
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

        distanceInches =
                (TARGET_HEIGHT_IN - CAMERA_HEIGHT_IN) / tanAngle
                        + CAMERA_FORWARD_OFFSET_IN;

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
    // AUTO AIM PD CONTROLLER
    // =========================

    private void updateAimState() {

        isAutoAiming = gamepad1.left_bumper;

        if (!isAutoAiming || !limelightHasTarget) {
            aimed = false;
            aimStableSinceNs = 0;
            return;
        }

        double absTx = Math.abs(filteredTx);
        boolean centered = absTx <= AIM_ENTER_DEG
                && Math.abs(txRate) <= AIM_MAX_RATE_DEG_PER_SEC;

        if (absTx > AIM_EXIT_DEG
                || Math.abs(txRate) > AIM_MAX_RATE_DEG_PER_SEC) {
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

        if (!limelightHasTarget) {
            return 0;
        }

        double error = filteredTx;

        if (Math.abs(error) <= AIM_DEADBAND_DEG) {
            return 0;
        }

        // Positive TX means the target is right of the crosshair.
        // The negative sign commands the opposite robot rotation to center it.
        double proportional = AIM_KP * error;
        double derivative = AIM_KD * txRate;
        double staticPower = Math.signum(error) * AIM_KS;

        double output = -(proportional + derivative + staticPower);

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

    private void shooter2() {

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
        if (gamepad1.ps) {
            Pose p = follower.pose();
            follower.setPose(new Pose(p.x(), p.y(), 0));
        }

        updateAimState();

        // Driver always controls translation, including while auto-aiming.
        double forward = -gamepad1.left_stick_y;
        double lateral = gamepad1.left_stick_x;

        double turn;

        if (isAutoAiming) {
            // Right stick can override automatic rotation while left bumper
            // remains held. Otherwise the Smart Group TX drives the PD loop.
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

        telemetry.addLine("=== LIMELIGHT ===");

        telemetry.addData("Auto Aiming", isAutoAiming);
        telemetry.addData("Aimed", aimed);
        telemetry.addData("Smart Group Target", limelightHasTarget);
        telemetry.addData("Pipeline Expected/Reported",
                "%d / %d", selectedPipeline, limelightReportedPipeline);
        telemetry.addData("Frame Age (ms)", limelightAgeMs);
        telemetry.addData("Visible Fiducials (diagnostic)", limelightTagCount);

        telemetry.addData("Group TX raw", "%.2f", limelightTx);
        telemetry.addData("Group TX filtered", "%.2f", filteredTx);
        telemetry.addData("Group TY", "%.2f", limelightTy);
        telemetry.addData("TX rate (deg/s)", "%.2f", txRate);
        telemetry.addData("Aim turn power", "%.3f", calculateAimPower());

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
