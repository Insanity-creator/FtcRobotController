package org.firstinspires.ftc.teamcode.codeinprogress;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

@TeleOp(name = "AprilTag TeleOp & Auto-Aim", group = "Vision")
public class AprilTagWebcamExample extends LinearOpMode {

    AprilTagWebcam aprilTagWebcam = new AprilTagWebcam();

    private DcMotor flywheel;
    private Servo flyGate;
    private DcMotor intakeMotor;
    private DcMotor rightDrive;
    private Servo pollenServo;
    private VoltageSensor ControlHub_VoltageSensor;
    private DcMotor leftDrive;

    int targetVelocity;
    private boolean isBlueAlliance = true; // Set to false for Red Alliance
    private boolean isFiring = false; // Latch to keep the gate open and prevent servo jitter

    /**
     * Flywheel controls from RevDuoSolo
     */
    private void flywheelControls() {
        if (gamepad1.triangle) {
            ((DcMotorEx) flywheel).setVelocity(targetVelocity);
        } else if (gamepad1.square) {
            flywheel.setPower(-1);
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
     * Intake controls from RevDuoSolo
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
     * Pollen poker servo controls from RevDuoSolo
     */
    private void pollenPoker() {
        if (gamepad1.crossWasPressed()) {
            pollenServo.setPosition(0.32);
        } else if (gamepad1.circleWasPressed()) {
            pollenServo.setPosition(1);
        }
    }

    /**
     * Arcade drive controls from RevDuoSolo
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
        if (gamepad1.left_trigger_pressed) {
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

    // Variables for PD control & smoothing to prevent overshooting/wiggling
    private double smoothedTurnPower = 0.0;
    private double lastBearing = 0.0;

    /**
     * Auto-aim + Drive Forward/Backward function:
     * Uses a PD (Proportional-Derivative) controller to turn quickly and brake smoothly without overshooting or wiggling.
     */
    private void aimAndDrive(AprilTagClusterDetection targetCluster) {
        if (targetCluster == null || targetCluster.ftcPose == null) {
            arcadeDrive();
            smoothedTurnPower = 0.0;
            lastBearing = 0.0;
            return;
        }

        // Set motors to BRAKE mode
        leftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Negate bearing because the camera and shooter are mounted facing BACKWARD
        double bearing = -targetCluster.ftcPose.bearing;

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

        // Allow driver to still move forward/backward with left stick Y
        float forwardPower = -gamepad1.left_stick_y;
        forwardPower = forwardPower * forwardPower * forwardPower; // cubic sensitivity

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
        targetVelocity = 1160;

        aprilTagWebcam.init(hardwareMap, telemetry);

        telemetry.addData("Status", "Initialized. Alliance: " + (isBlueAlliance ? "BLUE" : "RED"));
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {
            pollenServo.setPosition(1);

            while (opModeIsActive()) {
                aprilTagWebcam.updateVision();

                AprilTagClusterDetection targetCluster = isBlueAlliance ?
                        aprilTagWebcam.getNearestScorableBlueCluster() :
                        aprilTagWebcam.getNearestScorableRedCluster();

                // HOLD LEFT BUMPER: Auto-aim rotation + drive forward/backward + spin flywheel + auto-open gate!
                if (gamepad1.left_bumper) {
                    aimAndDrive(targetCluster);

                    // Spin flywheel to target velocity
                    ((DcMotorEx) flywheel).setVelocity(targetVelocity);

                    // Auto open gate if flywheel is up to speed and target is aimed (bearing < 3 degrees)
                    boolean isAimed = (targetCluster != null && targetCluster.ftcPose != null && Math.abs(targetCluster.ftcPose.bearing) < 3.0);
                    boolean isSpeedReady = (((DcMotorEx) flywheel).getVelocity() >= targetVelocity - 30);

                    // Once conditions are met, latch isFiring to true so the gate stays firmly open without jittering
                    if (isAimed && isSpeedReady) {
                        isFiring = true;
                    }

                    if (isFiring) {
                        flyGate.setPosition(0.8);
                        telemetry.addData("Shooting Status", "LOCKED, SPED UP & FIRING!");
                    } else {
                        flyGate.setPosition(0.0);
                        telemetry.addData("Shooting Status", "Aiming & Spun Up (Waiting for alignment)...");
                    }
                } else {
                    isFiring = false; // Reset latch when button is released
                    // Normal driving & manual mechanism controls when left bumper is NOT held
                    arcadeDrive();
                    flywheelControls();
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
                    telemetry.addData("Raw Tags Seen", aprilTagWebcam.getDetectedTags().size());
                    telemetry.addData("Clusters Seen", aprilTagWebcam.getDetectedClusters().size());
                    
                    // Show debug info for any detected clusters to see why they were filtered out
                    for (AprilTagClusterDetection c : aprilTagWebcam.getDetectedClusters()) {
                        telemetry.addData("Debug Name", aprilTagWebcam.getCorrectedClusterName(c));
                        telemetry.addData("Debug Pitch", c.ftcPose != null ? c.ftcPose.pitch : 0.0);
                        telemetry.addData("Is Scorable?", aprilTagWebcam.isClusterScorable(c));
                    }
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
