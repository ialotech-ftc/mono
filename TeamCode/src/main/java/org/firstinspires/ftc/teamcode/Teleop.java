package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@TeleOp(name = "Safe Drive Test")
public class Teleop extends LinearOpMode {
    // Initial bench-test settings. Verify against your motor and hub.
    private static final double MAX_POWER = 0.70;
    private static final double DEADZONE = 0.0;
    private static final double TRIP_AMPS = 2.0;
    private static final long TRIP_NS = 250_000_000L;

    @Override
    public void runOpMode() {
        DcMotorEx frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        DcMotorEx frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        DcMotorEx backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        DcMotorEx backRight = hardwareMap.get(DcMotorEx.class, "backRight");
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "intake");
        DcMotorEx storage = hardwareMap.get(DcMotorEx.class, "storage");
        DcMotorEx outtake = hardwareMap.get(DcMotorEx.class, "outtake");

        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        CurrentGuard frontLeftGuard = new CurrentGuard();
        CurrentGuard frontRightGuard = new CurrentGuard();
        CurrentGuard backLeftGuard = new CurrentGuard();
        CurrentGuard backRightGuard = new CurrentGuard();
        waitForStart();

        try {
            while (opModeIsActive()) {
                if (frontLeftGuard.tripped(frontLeft, "frontLeft")
                        || frontRightGuard.tripped(frontRight, "frontRight")
                        || backLeftGuard.tripped(backLeft, "backLeft")
                        || backRightGuard.tripped(backRight, "backRight")) {
                    break;
                }
                if (isStopRequested()) break;

                double x = gamepad1.left_stick_x;
                double y = -gamepad1.left_stick_y;
                double turn = gamepad1.right_stick_x;

                // Filter translation and rotation independently.
                if (Math.hypot(x, y) <= DEADZONE) {
                    x = 0;
                    y = 0;
                }
                if (Math.abs(turn) <= DEADZONE) turn = 0;

                // Scale all wheels equally to preserve the requested mix.
                double divisor = Math.max(1.0, Math.abs(y) + Math.abs(x) + Math.abs(turn));
                double scale =MAX_POWER / divisor;

                frontLeft.setPower((y + x + turn) * scale);
                frontRight.setPower((y - x - turn) * scale);
                backLeft.setPower((y - x + turn) * scale);
                backRight.setPower((y + x - turn) * scale);
                telemetry.update();

                if(gamepad1.x)
                {
                    intake.setPower(0.8);
                    storage.setPower(0.8);
                    outtake.setPower(-0.3);
                }

                if(gamepad1.left_trigger_pressed)
                {
                    outtake.setPower(Math.min(gamepad1.left_trigger, 0.7));
                }

                if(gamepad1.right_trigger_pressed)
                {
                    storage.setPower(0.7);
                }
            }

        } finally {
            frontLeft.setPower(0);
            frontRight.setPower(0);
            backLeft.setPower(0);
            backRight.setPower(0);
        }
        if (opModeIsActive()) {
            telemetry.addLine("Drive disabled. Press STOP and check drivetrain before restarting.");
            telemetry.update();
            while (opModeIsActive()) sleep(50);
        }
    }
    private class CurrentGuard {
            private long highSince;

            boolean tripped(DcMotorEx motor, String name) {
                double amps = motor.getCurrent(CurrentUnit.AMPS);
                telemetry.addData(name, "%.2f A", amps);
                if (!(amps >= 0) || Double.isInfinite(amps)) {
                    telemetry.addData("Invalid current", name);
                    return true;
                }
                long now = System.nanoTime();
                if (amps < TRIP_AMPS) {
                    highSince = 0;
                } else if (highSince == 0) {
                    highSince = now;
                } else if (now - highSince >= TRIP_NS) {
                    telemetry.addData("Overcurrent", name);
                    return true;
                }
                return false;
            }
        }
    }
