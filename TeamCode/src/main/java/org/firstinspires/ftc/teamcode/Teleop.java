package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "Main TeleOp")
public class Teleop extends LinearOpMode {

    private DcMotorEx frontLeft, frontRight;
    private DcMotorEx backLeft, backRight;

    @Override
    public void runOpMode() {

        // Initialize motors
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");

        // Configure motor directions
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);

        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        // Configure all four motors
        DcMotorEx[] motors = {
                frontLeft, frontRight, backLeft, backRight
        };

        for (DcMotorEx motor : motors) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        telemetry.addLine("Robot initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // Read left joystick
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;

            // Calculate individual motor powers
            double fl = y + x;
            double fr = y - x;
            double bl = y - x;
            double br = y + x;

            // Normalize motor powers
            double max = Math.max(1.0, Math.abs(y) + Math.abs(x));

            // Apply motor powers
            frontLeft.setPower(fl / max);
            frontRight.setPower(fr / max);
            backLeft.setPower(bl / max);
            backRight.setPower(br / max);

            // Display joystick values
//            telemetry.addData("Forward", y);
//            telemetry.addData("Strafe", x);
//            telemetry.update();
        }
    }
}