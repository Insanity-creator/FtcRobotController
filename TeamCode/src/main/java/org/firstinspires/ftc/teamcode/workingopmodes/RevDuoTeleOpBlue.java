package org.firstinspires.ftc.teamcode.workingopmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.codeinprogress.AprilTagWebcam;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

@TeleOp(name = "REVDuo TeleOp - BLUE", group = "TeleOp")
public class RevDuoTeleOpBlue extends LinearOpMode {

    AprilTagWebcam aprilTagWebcam = new AprilTagWebcam();

    private DcMotor flywheel;
    private Servo flyGate;
    private DcMotor intakeMotor;
    private DcMotor rightDrive;
    private Servo pollenServo;
    private VoltageSensor ControlHub_VoltageSensor;
    private DcMotor leftDrive;

    private boolean isFiring = false; // Latch to keep the gate open and prevent servo jitter

    // Variables for PD control & smoothing to prevent overshooting/wiggling
    private double smoothedTurnPower = 0.0;
    private double lastBearing = 0.0;

    /**
     * Calculates dynamic flywheel velocity based on distance (range in cm) to prevent overshooting.
     */
    private double calculateFlywheelVelocity(double distanceCm) {
        double minVelocity = 900.0; // Flywheel speed when right next to the basket
        double velocityPerCm = 1.5;  // How much speed increases per cm of distance away

        double calculatedVelocity = minVelocity + (distanceCm * velocityPerCm);
        return Range.clip(calculatedVelocity, 900.0, 1400.0); // Safety limits
    }

    /**
     * Manual flywheel and shoot controls (bypasses camera when using Left Trigger)
     */
    private void flywheelControls() {
        if (gamepad1.left_trigger > 0.5) {
            // Manual Shoot via Left Trigger (uses default 1160)
            ((DcMotorEx) flywheel).setVelocity(1160.0);
            flyGate.setPosition(0.8);
        } else if (gamepad1.dpad_up) {
            flyGate.setPosition(0.8);
        } else if (gamepad1.dpad_down) {
            flyGate.setPosition(0.8);
        } else if (!gamepad1.left_bumper) {
            flywheel.setPower(0);
            flyGate.setPosition(0);
        }
    }

    /**
     * Intake controls
     */
    private void intakeControls() {
        if (gamepad1.right_bumper) {
            intakeMotor.setPower(1);
        } else if (gamepad1.right_trigger_pressed) {
            intakeMotor.setPower(-1);
        } else {
            intakeMotor.setPower(0);
        }
    }

    /**
     * Pollen poker servo controls (One-time press via Square for out, Cross for in)
     */
    private void pollenPoker() {
        if (gamepad1.squareWasPressed()) {
            pollenServo.setPosition(0.32); // Out
        } else if (gamepad1.crossWasPressed()) {
            pollenServo.setPosition(1);    // In
        }
    }

    /**
     * Arcade drive controls with Electric Brake mapped to Circle (B)
     */
    private void arcadeDrive() {
        float x;
        float y;
        double driveSpeed;
        double targetDriveSpeed;
        double rawLeft;
        double rawRight;
        double maxPower;

        x = gamepad1.left_stick_x;
        y = -gamepad1.left_stick_y;
        if (gamepad1.left_stick_button) {
            driveSpeed = 5;
        } else {
            driveSpeed = 12.5;
        }

        // Circle (B) button for Electric Brake
        if (gamepad1.circle) {
            leftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            rightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            leftDrive.setPower(0);
            rightDrive.setPower(0);
        } else {
            leftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            rightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            targetDriveSpeed = 1 * (driveSpeed / ControlHub_VoltageSensor.getVoltage());
            x = x * x * x;
            y = y * y * y;
            rawLeft = (y + x) * targetDriveSpeed;
            rawRight = (y - x) * targetDriveSpeed;
            maxPower = Math.max(Math.abs(rawLeft), Math.abs(rawRight));
            if (maxPower > 1) {
                leftDrive.setPower(rawLeft / maxPower);
                rightDrive.setPower(rawRight / maxPower);
            } else {
                leftDrive.setPower(rawLeft);
                rightDrive.setPower(rawRight);
            }
        }
    }

    /**
     * Auto-aim + Drive Forward/Backward function:
     * Accepts either Cluster or Single Tag detection via AprilTagDetection base class.
     */
    private void aimAndDrive(AprilTagDetection targetDetection) {
        if (targetDetection == null || targetDetection.ftcPose == null) {
            arcadeDrive();
            smoothedTurnPower = 0.0;
            lastBearing = 0.0;
            return;
        }

        // Set motors to BRAKE mode
        leftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Negate bearing because the camera and shooter are mounted facing BACKWARD
        double bearing = -targetDetection.ftcPose.bearing;

        // Deadband: within 2.0 degrees, stop turning completely to freeze dead on target
        if (Math.abs(bearing) < 2.0) {
            smoothedTurnPower = 0.0;
            lastBearing = bearing;
            float forwardPower = -gamepad1.left_stick_y;
            forwardPower = forwardPower * forwardPower * forwardPower;
            double targetDriveSpeed = 12.5 / ControlHub_VoltageSensor.getVoltage();
            double rawLeft = forwardPower * targetDriveSpeed;
            double rawRight = forwardPower * targetDriveSpeed;
            leftDrive.setPower(rawLeft);
            rightDrive.setPower(rawRight);
            return;
        }

        // PD Controller: Proportional (kp) for speed + Derivative (kd) for automatic damping/braking
        double kp = 0.04;
        double kd = 0.012; // Damping term acts as an auto-brake when approaching 0°
        double derivative = bearing - lastBearing;
        lastBearing = bearing;

        double rawTurnPower = (bearing * kp) + (derivative * kd);

        // Smooth slightly to prevent jerky motor jumps
        smoothedTurnPower = (0.4 * smoothedTurnPower) + (0.6 * rawTurnPower);

        // Controlled max turn power (0.45) for fast, snappy alignment without overshooting
        double turnPower = Range.clip(smoothedTurnPower, -0.45, 0.45);

        float forwardPower = -gamepad1.left_stick_y;
        forwardPower = forwardPower * forwardPower * forwardPower;

        double targetDriveSpeed = 12.5 / ControlHub_VoltageSensor.getVoltage();
        double rawLeft = (forwardPower + turnPower) * targetDriveSpeed;
        double rawRight = (forwardPower - turnPower) * targetDriveSpeed;

        double maxPower = Math.max(Math.abs(rawLeft), Math.abs(rawRight));
        if (maxPower > 1) {
            leftDrive.setPower(rawLeft / maxPower);
            rightDrive.setPower(rawRight / maxPower);
        } else {
            leftDrive.setPower(rawLeft);
            rightDrive.setPower(rawRight);
        }
    }

    @Override
    public void runOpMode() {
        double kF;
        double batteryPercentage;

        flywheel = hardwareMap.get(DcMotor.class, "flywheel");
        flyGate = hardwareMap.get(Servo.class, "flyGate");
        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        rightDrive = hardwareMap.get(DcMotor.class, "rightDrive");
        pollenServo = hardwareMap.get(Servo.class, "pollenServo");
        ControlHub_VoltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");
        leftDrive = hardwareMap.get(DcMotor.class, "leftDrive");

        rightDrive.setDirection(DcMotor.Direction.REVERSE);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setDirection(DcMotor.Direction.REVERSE);

        aprilTagWebcam.init(hardwareMap, telemetry);

        telemetry.addData("Status", "Initialized. Alliance: BLUE");
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {
            pollenServo.setPosition(1);

            while (opModeIsActive()) {
                aprilTagWebcam.updateVision();

                // Uses cluster detection with single-tag fallback if the support pipe blocks tags at sharp angles
                AprilTagDetection targetCluster = aprilTagWebcam.getNearestScorableBlueScoringWithFallback();

                // HOLD LEFT BUMPER: Vision Auto-Aim rotation + drive forward/backward + dynamic flywheel speed + auto-open gate!
                if (gamepad1.left_bumper) {
                    aimAndDrive(targetCluster);

                    // Calculate dynamic flywheel velocity based on camera distance (range in cm)
                    double distanceCm = (targetCluster != null && targetCluster.ftcPose != null) ? targetCluster.ftcPose.range : 150.0;
                    double dynamicVelocity = calculateFlywheelVelocity(distanceCm);

                    // Spin flywheel to dynamic velocity
                    ((DcMotorEx) flywheel).setVelocity(dynamicVelocity);

                    // Auto open gate if flywheel is up to speed and target is aimed (bearing < 3 degrees)
                    boolean isAimed = (targetCluster != null && targetCluster.ftcPose != null && Math.abs(targetCluster.ftcPose.bearing) < 3.0);
                    boolean isSpeedReady = (((DcMotorEx) flywheel).getVelocity() >= dynamicVelocity - 30);

                    // Once conditions are met, latch isFiring to true so the gate stays firmly open without jittering
                    if (isAimed && isSpeedReady) {
                        isFiring = true;
                    }

                    if (isFiring) {
                        flyGate.setPosition(0.8);
                        telemetry.addData("Shooting Status", "LOCKED, SPED UP & FIRING!");
                        telemetry.addData("Target Velocity", "%.1f RPM", dynamicVelocity);
                    } else {
                        flyGate.setPosition(0.0);
                        telemetry.addData("Shooting Status", "Aiming & Spun Up (Waiting for alignment)...");
                    }
                } else {
                    isFiring = false; // Reset latch when button is released

                    // Manual shoot via Left Trigger (uses dynamic distance if target visible, or default 1160)
                    if (gamepad1.left_trigger > 0.5) {
                        double distanceCm = (targetCluster != null && targetCluster.ftcPose != null) ? targetCluster.ftcPose.range : 150.0;
                        double dynamicVelocity = calculateFlywheelVelocity(distanceCm);
                        ((DcMotorEx) flywheel).setVelocity(dynamicVelocity);
                        flyGate.setPosition(0.8);
                    } else {
                        arcadeDrive();
                        flywheelControls();
                    }
                }

                kF = 19.2 * (12 / ControlHub_VoltageSensor.getVoltage());
                ((DcMotorEx) flywheel).setVelocityPIDFCoefficients(80, 0, 0, kF);
                intakeControls();
                pollenPoker();

                if (targetCluster != null) {
                    aprilTagWebcam.displayTelemetry(targetCluster);
                    if (targetCluster.ftcPose != null) {
                        telemetry.addData("Auto-Aim Bearing", "%.1f°", targetCluster.ftcPose.bearing);
                    }
                } else {
                    telemetry.addData("Vision", "No valid scorable target detected");
                }

                batteryPercentage = ((ControlHub_VoltageSensor.getVoltage() - 11.5) / 2) * 100;
                telemetry.addData("Flywheel Velocity", ((DcMotorEx) flywheel).getVelocity());
                telemetry.addData("Battery", Math.round(batteryPercentage));
                telemetry.update();
            }
        }
        aprilTagWebcam.stop();
    }
}
