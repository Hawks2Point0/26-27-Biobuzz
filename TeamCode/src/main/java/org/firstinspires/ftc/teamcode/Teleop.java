package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.sparkfun.SparkFunLEDStick;

import android.graphics.Color;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@TeleOp(name = "Teleop", group = "Robot")
public class Teleop extends LinearOpMode {

    // =========================
    // HARDWARE
    // =========================

    private DcMotorEx br, fr, fl, bl;
    private DcMotorEx intake, transfur, shooter;

    private Servo hood;
    private Servo flowerLeft, flowerRight;

    private Limelight3A limelight;
    private IMU imu;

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
    private static final double CLOSE_HOOD = 0.275;

    private static final double FAR_FLYSPEED = 1490;
    private static final double FAR_HOOD = 0.35;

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
    // LIMELIGHT AUTO AIM
    // =========================

    private boolean IsAutoAming = false;
    private boolean aimed = false;
    private boolean limelightHasTarget = false;

    private double limelightTx = 0;
    private double AutoPower = 0;

    private double txRate = 0;
    private double lastTx = 0;
    private double lastLlTimestamp = -1;

    private static final long MAX_STALENESS_MS = 100;

    private static final double AIM_KP = 0.025;
    private static final double AIM_KD = 0.001;
    private static final double AIM_KS = 0.12;

    private static final double AIM_ENTER_DEG = 1.5;
    private static final double AIM_EXIT_DEG = 3.0;
    private static final double AIM_MAX_POWER = 0.75;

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

    private double limelightTy = 0;
    private double distanceInches = 0;
    private double filteredDistanceInches = 0;
    private boolean hasDistance = false;

    // =========================
    // INTAKE PROTECTION
    // =========================

    private boolean my_4_balls = false;

    private static final double INTAKE_STOP_AMPS_AT_NOMINAL = 3.85;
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
        hoodPosition = 0.16;
        // BULK CACHING

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(
                    LynxModule.BulkCachingMode.AUTO
            );
        }

        // HARDWARE MAPPING

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        br = hardwareMap.get(DcMotorEx.class, "br");
        fr = hardwareMap.get(DcMotorEx.class, "fr");
        fl = hardwareMap.get(DcMotorEx.class, "fl");
        bl = hardwareMap.get(DcMotorEx.class, "bl");

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfur = hardwareMap.get(DcMotorEx.class, "transfur");

        hood = hardwareMap.get(Servo.class, "hood");

        // Reset ONLY the hood servo as soon as INIT hardware mapping begins.
        hood.setPosition(hoodPosition);

        flowerLeft = hardwareMap.get(Servo.class, "flowerLeft");
        flowerRight = hardwareMap.get(Servo.class, "flowerRight");

        imu = hardwareMap.get(IMU.class, "imu");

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

        limelight.setPollRateHz(125);
        limelight.pipelineSwitch(BLUE_PIPELINE);
        limelight.start();

        // DRIVETRAIN PIDF

        br.setVelocityPIDFCoefficients(
                1.0708, 0.1071, 0, 10.7087);

        fr.setVelocityPIDFCoefficients(
                1.0435, 0.1044, 0, 10.4254);

        fl.setVelocityPIDFCoefficients(
                1.785, 0.1078, 0, 10.70882);

        bl.setVelocityPIDFCoefficients(
                0.9999, 0.0999, 0, 9.999);

        // FLYWHEEL PIDF

        shooter.setVelocityPIDFCoefficients(
                SHOOTER_P,
                SHOOTER_I,
                SHOOTER_D,
                SHOOTER_F
        );

        // MOTOR DIRECTIONS

        bl.setDirection(DcMotor.Direction.REVERSE);
        fl.setDirection(DcMotor.Direction.REVERSE);

        intake.setDirection(DcMotor.Direction.REVERSE);

        flowerRight.setDirection(Servo.Direction.REVERSE);

        // MOTOR MODES

        fl.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        fr.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        bl.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        br.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transfur.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // ZERO POWER BEHAVIOR

        bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        transfur.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT);

        shooter.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT);

        // BATTERY

        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        updateBattery();

        // IMU

        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )
        ));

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

        imu.resetYaw();

        // FLOWER START POSITION (hood was already reset during INIT)
        setFlower(false);

        // =========================
        // MAIN LOOP
        // =========================

        try {

            while (opModeIsActive()) {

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

            fl.setPower(0);
            fr.setPower(0);
            bl.setPower(0);
            br.setPower(0);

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
    // LIMELIGHT UPDATE
    // NO TAG ID FILTER
    // =========================

    private void updateLimelight() {

        LLResult result = limelight.getLatestResult();

        boolean good = false;

        double tx = 0;
        double ty = 0;

        if (result != null &&
                result.isValid() &&
                result.getStaleness() < MAX_STALENESS_MS) {

            if (!result.getFiducialResults().isEmpty()) {

                LLResultTypes.FiducialResult target =
                        result.getFiducialResults().get(0);

                tx = target.getTargetXDegrees();
                ty = target.getTargetYDegrees();

                good = true;
            }
        }

        if (good) {

            double ts = result.getTimestamp();

            if (ts != lastLlTimestamp) {

                if (lastLlTimestamp > 0 && ts > lastLlTimestamp) {

                    txRate = (tx - lastTx) /
                            ((ts - lastLlTimestamp) / 1000.0);

                } else {

                    txRate = 0;
                }

                lastTx = tx;
                lastLlTimestamp = ts;

                updateDistance(ty);
            }

            limelightTx = tx;
            limelightTy = ty;
            limelightHasTarget = true;

        } else {

            limelightTx = 0;
            limelightTy = 0;
            limelightHasTarget = false;

            txRate = 0;
            lastLlTimestamp = -1;

            hasDistance = false;
            distanceInches = 0;
            filteredDistanceInches = 0;
        }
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
    // AUTO AIM
    // =========================

    private void auto_aim() {

        if (gamepad1.left_bumper) {

            if (!IsAutoAming) {
                aimed = false;
            }

            IsAutoAming = true;

            if (limelightHasTarget) {

                double tx = limelightTx;

                if (Math.abs(tx) < AIM_ENTER_DEG) {

                    aimed = true;

                } else if (Math.abs(tx) > AIM_EXIT_DEG) {

                    aimed = false;
                }

                if (aimed) {

                    AutoPower = 0;

                } else {

                    double out =
                            AIM_KP * tx
                                    + AIM_KD * txRate
                                    + AIM_KS * Math.signum(tx);

                    AutoPower = Math.max(
                            -AIM_MAX_POWER,
                            Math.min(AIM_MAX_POWER, out)
                    );
                }

                telemetry.addData(
                        "Auto Aim",
                        aimed ? "AIMED" : "Turning"
                );

            } else {

                aimed = false;
                AutoPower = 0;

                telemetry.addData("Auto Aim", "No Target");
            }

        } else {

            IsAutoAming = false;
            aimed = false;
            AutoPower = 0;
        }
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
            intake.setVelocity(-2450);
            return;
        }

        if (gamepad1.right_bumper) {

            my_4_balls = false;

        } else if (intake.getCurrent(CurrentUnit.AMPS) >
                intakeStopAmps) {

            my_4_balls = true;
        }

        if (my_4_balls) {

            intake.setVelocity(0);

        } else {

            intake.setVelocity(2400);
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
    // DRIVETRAIN
    // =========================

    private void drivetrain() {

        if (gamepad1.ps) {
            imu.resetYaw();
        }

        double forward = -gamepad1.left_stick_y;
        double right = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;

        auto_aim();

        if (IsAutoAming && limelightHasTarget) {
            rotate = AutoPower;
        }

        if (gamepad1.options) {

            drive(forward, right, rotate);

        } else {

            drive_relative(forward, right, rotate);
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
                        ? String.format(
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

        telemetry.addData("Auto Aiming", IsAutoAming);
        telemetry.addData("Aimed", aimed);
        telemetry.addData("Limelight Target", limelightHasTarget);

        telemetry.addData("TX", "%.2f", limelightTx);
        telemetry.addData("TX Rate (deg/s)", "%.1f", txRate);
        telemetry.addData("TY", "%.2f", limelightTy);
        telemetry.addData("Auto Power", "%.3f", AutoPower);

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

        telemetry.addData("FR Velocity", fr.getVelocity());
        telemetry.addData("FL Velocity", fl.getVelocity());
        telemetry.addData("BR Velocity", br.getVelocity());
        telemetry.addData("BL Velocity", bl.getVelocity());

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
                "Hood Auto-Aim",
                gamepad1.left_bumper
                        ? (hasDistance ? "TRACKING DISTANCE" : "WAITING FOR TARGET")
                        : "OFF"
        );
        telemetry.addData("Hood Close Position", CLOSE_HOOD);
        telemetry.addData("Hood Far Position", FAR_HOOD);

        telemetry.addData(
                "Yaw",
                imu.getRobotYawPitchRollAngles()
                        .getYaw(AngleUnit.DEGREES)
        );

        telemetry.update();
    }

    // =========================
    // FIELD CENTRIC
    // =========================

    private void drive_relative(
            double forward_relative,
            double right_relative,
            double rotate_relative) {

        double theta = Math.atan2(
                forward_relative,
                right_relative
        ) / Math.PI * 180;

        double r = Math.sqrt(
                forward_relative * forward_relative
                        + right_relative * right_relative
        );

        theta = AngleUnit.DEGREES.normalize(
                theta - imu.getRobotYawPitchRollAngles()
                        .getYaw(AngleUnit.DEGREES)
        );

        drive(
                r * Math.sin(theta / 180 * Math.PI),
                r * Math.cos(theta / 180 * Math.PI),
                rotate_relative
        );
    }

    // =========================
    // MECANUM DRIVE
    // =========================

    private void drive(
            double forward,
            double right,
            double rotate) {

        double frontLeftPower;
        double frontRightPower;
        double backRightPower;
        double backLeftPower;

        frontLeftPower = forward + right + rotate;
        frontRightPower = forward - right - rotate;
        backRightPower = forward + right - rotate;
        backLeftPower = forward - right + rotate;

        double maxPower = Math.max(
                1.0,
                Math.max(
                        Math.max(
                                Math.abs(frontLeftPower),
                                Math.abs(frontRightPower)
                        ),
                        Math.max(
                                Math.abs(backLeftPower),
                                Math.abs(backRightPower)
                        )
                )
        );

        fl.setPower(frontLeftPower / maxPower);
        fr.setPower(frontRightPower / maxPower);
        bl.setPower(backLeftPower / maxPower);
        br.setPower(backRightPower / maxPower);
    }
}

