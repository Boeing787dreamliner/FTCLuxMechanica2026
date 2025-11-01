package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp
public class TeleOPv3 extends LinearOpMode {

    private DcMotorEx LFMotor, LBMotor, RFMotor, RBMotor, IntakeMotor, PinionMotor, TransferMotor, TurretMotor;
    private IMU imu;

    // Example for 435 RPM motors
    private static final double MAX_TICKS_PER_SECOND = 3900;
    private double SlowModeCOefficient = 0.5;
    private boolean slowmode = false;

    //Drive straight assist
    double headingSum = 0;
    int headingSamples = 0;
    double targetHeading = 0;
    boolean headingLockActive = false;
    //Timer
    ElapsedTime timer = new ElapsedTime();
    boolean shooterActive = false;  // class-level variable



    @Override
    public void runOpMode() throws InterruptedException {

        // Initialize hardware
        LFMotor = hardwareMap.get(DcMotorEx.class, "LFMotor");
        LBMotor = hardwareMap.get(DcMotorEx.class, "LBMotor");
        RFMotor = hardwareMap.get(DcMotorEx.class, "RFMotor");
        RBMotor = hardwareMap.get(DcMotorEx.class, "RBMotor");
        IntakeMotor = hardwareMap.get(DcMotorEx.class, "IntakeMotor");
        PinionMotor = hardwareMap.get(DcMotorEx.class, "PinionMotor");
        TransferMotor = hardwareMap.get(DcMotorEx.class, "TransferMotor");
        TurretMotor = hardwareMap.get(DcMotorEx.class, "TurretMotor");


        // Reverse left side for correct direction
        LFMotor.setDirection(DcMotorEx.Direction.REVERSE);
        LBMotor.setDirection(DcMotorEx.Direction.REVERSE);
        TransferMotor.setDirection(DcMotorEx.Direction.REVERSE);

        // Initialize IMU
        imu = hardwareMap.get(IMU.class, "IMU");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP));
        imu.initialize(parameters);

        telemetry.addLine("Field Centric Drive Ready");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        // Main control loop
        while (opModeIsActive()) {
            moveDrivetrain();
            intake();
            adjustslowmode();
            shooter();
            turret();
            telemetry.update();
        }
    }

    private void moveDrivetrain() {
        // --- Joystick input ---
        double y = -scaleInput((double) gamepad1.left_stick_y);
        double x = scaleInput((double) (gamepad1.left_stick_x * 1.1));
        double rx = scaleInput((double) gamepad1.right_stick_x);

        // --- Reset heading if requested ---
        if (gamepad1.start) imu.resetYaw();

        // --- Get current heading ---
        double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);

        // --- D-Pad handling ---
        if (gamepad1.dpad_up) {
            if (!headingLockActive) {
                targetHeading = 0;   // Face forward
                headingLockActive = true;
            }
            y = 1.0; x = 0.0;
        } else if (gamepad1.dpad_right) {
            if (!headingLockActive) {
                targetHeading = 90;  // Face right
                headingLockActive = true;
            }
            x = 1.0; y = 0.0;
        } else if (gamepad1.dpad_down) {
            if (!headingLockActive) {
                targetHeading = 180; // Face backward
                headingLockActive = true;
            }
            y = -1.0; x = 0.0;
        } else if (gamepad1.dpad_left) {
            if (!headingLockActive) {
                targetHeading = 270; // Face left
                headingLockActive = true;
            }
            x = -1.0; y = 0.0;
        } else {
            headingLockActive = false; // Reset lock when D-pad released
        }

        // --- Field-centric transform ---
        double headingRad = Math.toRadians(botHeading);
        double rotX = x * Math.cos(-headingRad) - y * Math.sin(-headingRad);
        double rotY = x * Math.sin(-headingRad) + y * Math.cos(-headingRad);

        // --- Heading correction (only active if D-pad held) ---
        if (headingLockActive) {
            double error = Math.atan2(Math.sin(Math.toRadians(targetHeading - botHeading)),
                    Math.cos(Math.toRadians(targetHeading - botHeading)));
            double kP_heading = 0.03;  // tune between 0.02–0.05
            rx = error * kP_heading;
        }

        // --- Normalize motor powers ---
        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);

        double frontLeftPower  = (rotY + rotX + rx) / denominator * SlowModeCOefficient;
        double backLeftPower   = (rotY - rotX + rx) / denominator * SlowModeCOefficient;
        double frontRightPower = (rotY - rotX - rx) / denominator * SlowModeCOefficient;
        double backRightPower  = (rotY + rotX - rx) / denominator * SlowModeCOefficient;

        // --- Apply motor power ---
        LFMotor.setPower(frontLeftPower);
        LBMotor.setPower(backLeftPower);
        RFMotor.setPower(frontRightPower);
        RBMotor.setPower(backRightPower);

        // --- Telemetry ---
        telemetry.addData("Current Heading", botHeading);
        telemetry.addData("Target Heading", targetHeading);
        telemetry.addData("Heading Error", (targetHeading - botHeading));
        telemetry.addData("Lock Active", headingLockActive);
        telemetry.update();
    }

    // --- Scaling function ---
    private double scaleInput(double dVal) {
        double[] scaleArray = { 0.0, 0.05, 0.09, 0.10, 0.12, 0.15, 0.18, 0.24,
                0.30, 0.36, 0.43, 0.50, 0.60, 0.72, 0.85, 1.00, 1.00 };

        int index = (int) (Math.abs(dVal) * 16.0);
        if (index > 16) index = 16;

        double dScale = scaleArray[index];
        return Math.copySign(dScale, dVal);
    }

    private void intake() {
        if (gamepad2.right_trigger > 0) {
            IntakeMotor.setPower(1);
            SlowModeCOefficient = 0.5;
        } else {
            IntakeMotor.setPower(0);
            SlowModeCOefficient = 1;
        }
    }

    private void shooter() {
        // When trigger is first pressed
        if (gamepad2.left_trigger > 0) {
            if (!shooterActive) {
                shooterActive = true;
                timer.reset(); // start timing once
            }

            // Start spinning pinion immediately
            PinionMotor.setPower(1);

            // After 2 seconds of spin-up, start transfer
            if (timer.seconds() > 2.0) {
                TransferMotor.setPower(1);
                IntakeMotor.setPower(1);
            } else {
                TransferMotor.setPower(0);
                IntakeMotor.setPower(0);
            }
        } else {
            // Stop everything when trigger released
            shooterActive = false;
            PinionMotor.setPower(0);
            TransferMotor.setPower(0);
            IntakeMotor.setPower(0);
        }
    }

    private void turret() {
        if (gamepad2.dpad_right) {
            TurretMotor.setPower(0.5);
        } else {
            TurretMotor.setPower(0);
        }
    }

    private void adjustslowmode() {
        if (gamepad1.right_bumper) {
            SlowModeCOefficient += 0.01;

        } else if (gamepad1.left_bumper) {
            SlowModeCOefficient -= 0.01;
        }
        telemetry.addData("SlowmodeCoefficient:", SlowModeCOefficient);

    }
}
