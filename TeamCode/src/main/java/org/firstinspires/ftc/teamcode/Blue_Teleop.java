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

@TeleOp(name = "blue Teleop", group = "Robot")
public class Blue_Teleop extends LinearOpMode {

    // =========================
    // HARDWARE
    // =========================

    private DcMotorEx br;
    private DcMotorEx fr;
    private DcMotorEx fl;
    private DcMotorEx bl;

    private DcMotorEx intake;
    private DcMotorEx transfur;
    private DcMotorEx shooter;

    private Servo hood;

    private Servo flowerLeft;
    private Servo flowerRight;

    private Limelight3A limelight;
    private IMU imu;

    // =========================
    // HOOD SERVO
    // =========================

    private double hoodPosition = 0.26;

    private static final double HOOD_STEP = 0.025;
    private static final double HOOD_MIN = 0.0;
    private static final double HOOD_MAX = 0.5;

    // Shot presets (Cross = CLOSE, Triangle = FAR)
    // Each preset sets BOTH the flywheel speed and the hood angle
    private static final double CLOSE_FLYSPEED = 1450;
    private static final double CLOSE_HOOD = 0.275;

    private static final double FAR_FLYSPEED = 1490;
    private static final double FAR_HOOD = 0.35;

    private boolean previousHoodUp = false;
    private boolean previousHoodDown = false;
    private boolean previousCross = false;
    private boolean previousTriangle = false;

    // =========================
    // FLOWER COLLECTOR (two servos, opposite sides)
    // =========================
    // Square toggles the collector between DOWN and UP.
    // The right servo is reversed in code, so both servos use the SAME position
    // numbers and move as mirror images. If they move the wrong way together,
    // swap which one is reversed. Tune DOWN / UP for your mechanism.

    private static final double FLOWER_DOWN = 0.525;
    private static final double FLOWER_UP = 0.28;

    private boolean flowerDown = false;
    private boolean previousSquare = false;

    // =========================
    // FLYWHEEL SETTINGS
    // =========================

    private double flyspeed = 1650;

    private static final double MIN_FLYSPEED = 0;
    private static final double MAX_FLYSPEED = 2600;
    private static final double SPEED_STEP = 25;

    private boolean previousUp = false;
    private boolean previousDown = false;

    // =========================
    // SHOOTER PIDF
    // =========================

    private static final double SHOOTER_P = 81.8;
    private static final double SHOOTER_I = 0.2;
    private static final double SHOOTER_D = 0;
    private static final double SHOOTER_F = 11.9588;

    // =========================
    // SPIN-UP TIMER
    // =========================
    // Times how long the flywheel takes to get "ready" (within 100 ticks/sec of target).
    // Starts whenever the shooter is NOT ready (start-up, speed change, dip after a shot)
    // and stops the moment it becomes ready.

    private boolean spinUpTiming = false;
    private long spinUpStartNs = 0;
    private double spinUpSeconds = 0;      // live while spinning up, final once ready
    private double lastSpinUpSeconds = 0;  // most recent completed spin-up

    // =========================
    // LIMELIGHT AUTO AIM
    // =========================

    private boolean IsAutoAming = false;   // true while left bumper is held
    private boolean aimed = false;         // inside the deadband (with hysteresis)
    private boolean limelightHasTarget = false;

    private double limelightTx = 0;
    private double AutoPower = 0;          // signed turn power

    // tx rate (deg/s), measured between NEW camera frames, used as the D term
    private double txRate = 0;
    private double lastTx = 0;
    private double lastLlTimestamp = -1;

    // Only aim at this AprilTag. Blue goal = 20 in DECODE (obelisk tags are 21-23, so
    // without this filter the robot can aim at the wrong thing).
    // Set to -1 to accept anything the pipeline reports. VERIFY on your field.
    private static final int TARGET_TAG_ID = 20;

    // Ignore Limelight results older than this
    private static final long MAX_STALENESS_MS = 100;

    // turn = KP * tx + KD * txRate + KS * sign(tx)
    //   AIM_KP:        power per degree of error. Too high = oscillation
    //   AIM_KD:        damping. Raise if it overshoots / wobbles
    //   AIM_KS:        friction boost so the robot actually moves near the target.
    //                  Raise if it stalls a few degrees short
    //   AIM_ENTER_DEG: counted as "aimed" inside this
    //   AIM_EXIT_DEG:  starts moving again outside this (hysteresis, stops hunting)
    //   AIM_MAX_POWER: cap on turn power
    private static final double AIM_KP = 0.03;
    private static final double AIM_KD = 0.001;
    private static final double AIM_KS = 0.12;
    private static final double AIM_ENTER_DEG = 1.5;
    private static final double AIM_EXIT_DEG = 3.0;
    private static final double AIM_MAX_POWER = 0.6;

    // =========================
    // LIMELIGHT DISTANCE
    // =========================
    // TUNE THESE THREE VALUES FOR YOUR ROBOT (all in inches / degrees):
    //  - CAMERA_HEIGHT_IN:       floor to the center of the Limelight lens
    //  - TARGET_HEIGHT_IN:       floor to the center of the AprilTag / target
    //  - CAMERA_MOUNT_ANGLE_DEG: how far the camera is tilted UP from horizontal
    private static final double CAMERA_HEIGHT_IN = 10.0;
    private static final double TARGET_HEIGHT_IN = 29.5;
    private static final double CAMERA_MOUNT_ANGLE_DEG = 45.0;

    // Distance from the camera to the shooter / robot center (forward = positive).
    // Set to 0 if you just want camera-to-target distance.
    private static final double CAMERA_FORWARD_OFFSET_IN = 0.0;

    // Smoothing: 1.0 = no smoothing, lower = smoother but slower to react
    private static final double DISTANCE_FILTER_ALPHA = 0.3;

    // Limelight pipeline for the BLUE goal tag. Change this to match your blue pipeline index.
    private static final int LIMELIGHT_PIPELINE = 1;

    private double limelightTy = 0;
    private double distanceInches = 0;          // raw
    private double filteredDistanceInches = 0;  // smoothed
    private boolean hasDistance = false;

    // =========================
    // INTAKE PROTECTION
    // =========================

    private boolean my_4_balls = false;

    // Intake-full threshold is adjusted for battery voltage:
    //   threshold = base * (NOMINAL_VOLTAGE / battery) ^ VOLTAGE_COMP_GAIN
    //   gain  1.0 = threshold goes UP as the battery drops (current rises on a weak battery)
    //   gain  0.0 = no compensation (fixed threshold)
    //   gain -1.0 = threshold goes DOWN as the battery drops
    // Watch "Intake Amps" with a full load on a fresh and a worn battery, then tune.
    private static final double INTAKE_STOP_AMPS_AT_NOMINAL = 3.65;  // tune at ~12V battery
    private static final double VOLTAGE_COMP_GAIN = 1.0;
    private static final double NOMINAL_VOLTAGE = 11.75;
    private static final double MIN_VOLTAGE_CLAMP = 9.0;
    private static final double MAX_VOLTAGE_CLAMP = 14.0;

    private VoltageSensor voltageSensor;
    private double batteryVoltage = NOMINAL_VOLTAGE;
    private double intakeStopAmps = INTAKE_STOP_AMPS_AT_NOMINAL;

    // =========================
    // LED STICK (SparkFun Qwiic)
    // =========================

    private SparkFunLEDStick led;

    private static final int LED_BRIGHTNESS = 10;  // 0-31, keep low to save battery

    private static final int LED_COLOR_INTAKING = Color.rgb(255, 120, 0);  // orange
    private static final int LED_COLOR_FULL = Color.GREEN;
    private static final int LED_COLOR_REVERSE = Color.RED;
    private static final int LED_COLOR_SHOOTING = Color.MAGENTA;

    // Wait after sending "off" so the I2C write actually goes out before the opmode ends
    private static final long LED_OFF_DELAY_MS = 500;

    private int lastLedColor = -1;  // so we only write to I2C when the color changes
    private int lastControllerLedColor = -1;
    private boolean ledOk = false;   // false = LED missing/failed, opmode keeps running without it

    @Override
    public void runOpMode() {

        // =========================
        // BULK CACHING
        // =========================
        // Without this every getVelocity()/getCurrent()/IMU read is its own hub
        // transaction and the loop gets slow, which makes auto-aim sluggish and wobbly.

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // =========================
        // HARDWARE MAPPING
        // =========================

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        br = hardwareMap.get(DcMotorEx.class, "br");
        fr = hardwareMap.get(DcMotorEx.class, "fr");
        fl = hardwareMap.get(DcMotorEx.class, "fl");
        bl = hardwareMap.get(DcMotorEx.class, "bl");

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfur = hardwareMap.get(DcMotorEx.class, "transfur");

        hood = hardwareMap.get(Servo.class, "hood");

        flowerLeft = hardwareMap.get(Servo.class, "flowerLeft");
        flowerRight = hardwareMap.get(Servo.class, "flowerRight");

        imu = hardwareMap.get(IMU.class, "imu");

        // =========================
        // LED STICK SETUP
        // =========================

        try {
            led = hardwareMap.get(SparkFunLEDStick.class, "led");
            led.setBrightness(LED_BRIGHTNESS);
            led.setColor(Color.BLUE);
            ledOk = true;
        } catch (Exception e) {
            ledOk = false;
            telemetry.addLine("LED stick NOT found - check config name 'led'");
        }

        // =========================
        // LIMELIGHT SETUP
        // =========================

        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
        limelight.start();

        // =========================
        // DRIVETRAIN PIDF
        // =========================

        br.setVelocityPIDFCoefficients(
                1.0708, 0.1071, 0, 10.7087);

        fr.setVelocityPIDFCoefficients(
                1.0435, 0.1044, 0, 10.4254);

        fl.setVelocityPIDFCoefficients(
                1.785, 0.1078, 0, 10.70882);

        bl.setVelocityPIDFCoefficients(
                0.9999, 0.0999, 0, 9.999);

        // =========================
        // FLYWHEEL PIDF
        // =========================

        shooter.setVelocityPIDFCoefficients(
                SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F);

        // =========================
        // MOTOR DIRECTIONS
        // =========================

        bl.setDirection(DcMotor.Direction.REVERSE);
        fl.setDirection(DcMotor.Direction.REVERSE);

        intake.setDirection(DcMotor.Direction.REVERSE);

        // Servos face opposite directions, so reverse one
        flowerRight.setDirection(Servo.Direction.REVERSE);

        // =========================
        // MOTOR MODES
        // =========================

        fl.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        fr.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        bl.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        br.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transfur.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // =========================
        // ZERO POWER BEHAVIOR
        // =========================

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

        // =========================
        // BATTERY VOLTAGE SENSOR
        // =========================
        // (intake-full threshold is computed each loop in updateBattery())

        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        updateBattery();

        // =========================
        // IMU INITIALIZATION
        // =========================

        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )
        ));

        telemetry.addLine("Robot Initialized");
        telemetry.addLine("Limelight starting...");
        telemetry.addLine("Hood Servo Ready");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            ledOff();
            sleep(250);
            limelight.stop();
            return;
        }

        imu.resetYaw();

        // =========================
        // SERVO START POSITIONS
        // =========================
        // Servos only move once PLAY is pressed (nothing is sent during init)

        hood.setPosition(hoodPosition);
        setFlower(false);   // flower collector UP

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
            // Stop motors FIRST. ledOff() has a 500 ms blocking wait, so doing it
            // first left the robot driving for half a second after STOP.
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
    // HOOD CONTROL (+ SHOT PRESETS)
    // =========================

    private void hoodControl() {

        boolean hoodUp = gamepad1.dpad_right;
        boolean hoodDown = gamepad1.dpad_left;
        boolean cross = gamepad1.cross;
        boolean triangle = gamepad1.triangle;

        // Manual fine adjustment: raise hood
        if (hoodUp && !previousHoodUp) {
            hoodPosition += HOOD_STEP;
        }

        // Manual fine adjustment: lower hood
        if (hoodDown && !previousHoodDown) {
            hoodPosition -= HOOD_STEP;
        }

        // Preset: Cross = CLOSE shot
        if (cross && !previousCross) {
            flyspeed = CLOSE_FLYSPEED;
            hoodPosition = CLOSE_HOOD;
        }

        // Preset: Triangle = FAR shot
        if (triangle && !previousTriangle) {
            flyspeed = FAR_FLYSPEED;
            hoodPosition = FAR_HOOD;
        }

        previousHoodUp = hoodUp;
        previousHoodDown = hoodDown;
        previousCross = cross;
        previousTriangle = triangle;

        // Servo limits
        hoodPosition = Math.max(
                HOOD_MIN,
                Math.min(HOOD_MAX, hoodPosition)
        );

        hood.setPosition(hoodPosition);

        telemetry.addData("Hood Position", "%.2f", hoodPosition);
    }

    // =========================
    // FLOWER COLLECTOR CONTROL
    // =========================

    private void flowerControl() {

        boolean square = gamepad1.square;

        if (square && !previousSquare) {
            flowerDown = !flowerDown;
        }

        previousSquare = square;

        setFlower(flowerDown);

        telemetry.addData("Flower Collector", flowerDown ? "DOWN" : "UP");
    }

    private void setFlower(boolean down) {
        double pos = down ? FLOWER_DOWN : FLOWER_UP;
        flowerLeft.setPosition(pos);
        flowerRight.setPosition(pos);
    }

    // =========================
    // LIMELIGHT UPDATE
    // =========================

    private void updateLimelight() {

        LLResult result = limelight.getLatestResult();

        boolean good = false;
        double tx = 0, ty = 0;

        // Reject missing, invalid, or stale results
        if (result != null && result.isValid() && result.getStaleness() < MAX_STALENESS_MS) {

            if (TARGET_TAG_ID < 0) {

                tx = result.getTx();
                ty = result.getTy();
                good = true;

            } else {

                for (LLResultTypes.FiducialResult f : result.getFiducialResults()) {
                    if (f.getFiducialId() == TARGET_TAG_ID) {
                        tx = f.getTargetXDegrees();
                        ty = f.getTargetYDegrees();
                        good = true;
                        break;
                    }
                }
            }
        }

        if (good) {

            double ts = result.getTimestamp();

            // Only do rate / distance math on NEW camera frames
            if (ts != lastLlTimestamp) {

                if (lastLlTimestamp > 0 && ts > lastLlTimestamp) {
                    txRate = (tx - lastTx) / ((ts - lastLlTimestamp) / 1000.0);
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

            // No target -> no valid distance. Reset filter so the next
            // reading doesn't blend with a stale value.
            hasDistance = false;
            distanceInches = 0;
            filteredDistanceInches = 0;
        }
    }

    // =========================
    // LIMELIGHT DISTANCE
    // =========================
    // distance = (targetHeight - cameraHeight) / tan(cameraMountAngle + ty)

    private void updateDistance(double ty) {

        double totalAngleRad = Math.toRadians(CAMERA_MOUNT_ANGLE_DEG + ty);
        double tanAngle = Math.tan(totalAngleRad);

        // Guard against divide-by-zero / negative angles (bad geometry or bad reading)
        if (tanAngle <= 0.01) {
            hasDistance = false;
            return;
        }

        distanceInches =
                (TARGET_HEIGHT_IN - CAMERA_HEIGHT_IN) / tanAngle
                        + CAMERA_FORWARD_OFFSET_IN;

        if (!hasDistance) {
            // First valid reading: start the filter here
            filteredDistanceInches = distanceInches;
        } else {
            filteredDistanceInches =
                    DISTANCE_FILTER_ALPHA * distanceInches
                            + (1.0 - DISTANCE_FILTER_ALPHA) * filteredDistanceInches;
        }

        hasDistance = true;
    }

    // =========================
    // HORIZONTAL AUTO AIM
    // =========================
    // Positive tx = target to the right -> rotate right (positive rotate).

    private void auto_aim() {

        if (gamepad1.left_bumper) {

            if (!IsAutoAming) aimed = false;   // fresh engage
            IsAutoAming = true;

            if (limelightHasTarget) {

                double tx = limelightTx;

                // Hysteresis: "aimed" inside ENTER, stay aimed until outside EXIT
                if (Math.abs(tx) < AIM_ENTER_DEG) {
                    aimed = true;
                } else if (Math.abs(tx) > AIM_EXIT_DEG) {
                    aimed = false;
                }

                if (aimed) {

                    AutoPower = 0;

                } else {

                    double out = AIM_KP * tx
                            + AIM_KD * txRate
                            + AIM_KS * Math.signum(tx);

                    AutoPower = Math.max(-AIM_MAX_POWER,
                            Math.min(AIM_MAX_POWER, out));
                }

                telemetry.addData("Auto Aim", aimed ? "AIMED" : "Turning");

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
    // BATTERY VOLTAGE COMPENSATION
    // =========================

    private void updateBattery() {

        double v = voltageSensor.getVoltage();

        // Ignore bad readings, keep the last good value
        if (v > 1.0) {
            batteryVoltage = v;
        }

        double clamped = Math.max(
                MIN_VOLTAGE_CLAMP,
                Math.min(MAX_VOLTAGE_CLAMP, batteryVoltage)
        );

        intakeStopAmps =
                INTAKE_STOP_AMPS_AT_NOMINAL
                        * Math.pow(NOMINAL_VOLTAGE / clamped, VOLTAGE_COMP_GAIN);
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

        } else if (intake.getCurrent(CurrentUnit.AMPS) > intakeStopAmps) {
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
            color = LED_COLOR_REVERSE;      // spitting balls out

        } else if (my_4_balls) {
            color = LED_COLOR_FULL;         // intake full / locked out

        } else if (gamepad1.right_bumper) {
            color = LED_COLOR_SHOOTING;     // feeding the shooter

        } else {
            color = LED_COLOR_INTAKING;     // intaking, not full yet
        }

        updateControllerLeds(color);

        // Only talk to the LED stick when something actually changed
        if (ledOk && color != lastLedColor) {
            try {
                led.setColor(color);
                lastLedColor = color;
            } catch (Exception e) {
                ledOk = false;  // give up on the LED, never crash the opmode
            }
        }
    }

    private void updateControllerLeds(int color) {
        if (color == lastControllerLedColor) return;

        double red = Color.red(color) / 255.0;
        double green = Color.green(color) / 255.0;
        double blue = Color.blue(color) / 255.0;
        gamepad1.setLedColor(red, green, blue, Gamepad.LED_DURATION_CONTINUOUS);
        gamepad2.setLedColor(red, green, blue, Gamepad.LED_DURATION_CONTINUOUS);
        lastControllerLedColor = color;
    }

    private void ledOff() {
        if (!ledOk) return;
        try {
            led.turnAllOff();

            // Wait for the I2C write to go out. Uses a timer instead of sleep()
            // because sleep() can return instantly once a stop has been requested.
            long end = System.nanoTime() + LED_OFF_DELAY_MS * 1_000_000L;
            while (System.nanoTime() < end) {
                // wait
            }

            // Send it again in case the first write was dropped
            led.turnAllOff();
        } catch (Exception ignored) {
        }
    }

    // =========================
    // SHOOTER AND TRANSFER
    // =========================

    // Spin-up timer: runs while the shooter is not ready, stops when it becomes ready
    private void updateSpinUpTimer(boolean shooterReady) {

        // Shooter off -> nothing to time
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

            spinUpSeconds = (System.nanoTime() - spinUpStartNs) / 1e9;

        } else if (spinUpTiming) {

            spinUpTiming = false;
            spinUpSeconds = (System.nanoTime() - spinUpStartNs) / 1e9;
            lastSpinUpSeconds = spinUpSeconds;
        }
    }

    private void shooter2() {

        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;

        if (up && !previousUp) {
            flyspeed += SPEED_STEP;
        }

        if (down && !previousDown) {
            flyspeed -= SPEED_STEP;
        }

        previousUp = up;
        previousDown = down;

        flyspeed = Math.max(
                MIN_FLYSPEED,
                Math.min(MAX_FLYSPEED, flyspeed)
        );

        double actualShooterVelocity = shooter.getVelocity();

        shooter.setVelocity(flyspeed);

        boolean shooterReady = actualShooterVelocity >= flyspeed - 100;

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

            rotate = AutoPower;   // already signed and deadbanded
        }

        if (gamepad1.options) {

            drive(
                    forward,
                    right,
                    rotate
            );

        } else {

            drive_relative(
                    forward,
                    right,
                    rotate
            );
        }
    }

    // =========================
    // TELEMETRY
    // =========================

    private void telemetryUpdate() {

        telemetry.addLine("=== FLYWHEEL ===");

        telemetry.addData("Target Speed", flyspeed);
        telemetry.addData("Actual Speed", shooter.getVelocity());

        telemetry.addData(
                "Shooter Control",
                "VELOCITY HOLD"
        );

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
                        ? String.format("%.2f s (spinning up...)", spinUpSeconds)
                        : "READY");

        telemetry.addData("Last Spin-Up (s)", "%.2f", lastSpinUpSeconds);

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
            telemetry.addData("Distance (in)", "%.1f", filteredDistanceInches);
            telemetry.addData("Distance (cm)", "%.1f", filteredDistanceInches * 2.54);
            telemetry.addData("Distance (ft)", "%.2f", filteredDistanceInches / 12.0);
            telemetry.addData("Distance Raw (in)", "%.1f", distanceInches);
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
        telemetry.addData("Intake Stop Threshold (A)", "%.2f", intakeStopAmps);

        telemetry.addData(
                "Transfer Velocity",
                transfur.getVelocity()
        );

        telemetry.addData(
                "Hood Position",
                hoodPosition
        );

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