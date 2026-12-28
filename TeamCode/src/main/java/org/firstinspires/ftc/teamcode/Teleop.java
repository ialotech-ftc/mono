package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Salut, aici ai motoarele mapped
 * CH - Control HUB | EH - Expansion hub
 *
 * Numele de pe conroller
 * CH_motor_<nume> si EH_motor_<nume>
 * CH_servo_<nume>
 *
 * Control Hub:   0 - gooooooooooooooool    1 - frontright (enc)  2 - backright (enc)  3 - outtake (enc)
 * Expansion Hub: 0 - storage  1 - backleft (enc)    2 - frontleft (enc)  3 - intake
 *
 * Servo-uri:
 *
 */
@TeleOp(name = "Safe Drive Test")
public class Teleop extends LinearOpMode {
    // Initial bench-test settings. Verify against your motor and hub.
    private static final double MAX_POWER = 0.80;
    private static final double DEADZONE = 0.0;
    private static final double TRIGGER_DEADZONE = 0.05;

    // SeCURity type shiiiiiiiit. Ne folosim de encodere sa ne asiguram ca nu tidimtidim brainenginekaput
    private static final double DRIVE_LIMIT_AMPS = 5.0;
    private static final double MECHANISM_LIMIT_AMPS = 3.5;
    private static final double MIN_POWER_SCALE = 0.1;
    private static final double RECOVERY_PER_SEC = 2.0;

    // LE DIRECTION! Astea nu trebuiesc atinse doar in cazuri extreme. (Cand dima e prost si schimba motoarele cu locu)
    private static final double INTAKE_POWER = -0.8;
    private static final double STORAGE_POWER = 0.6;
    private static final double OUTTAKE_BUTTON_POWER = 0.3;
    private static final double OUTTAKE_TRIGGER_POWER = -0.8;

    // 500-2500us = 300 degrees, 0 = center.
    private static final String SERVO_NAME = "EH_servo_floare";
    private static final double SERVO_RANGE_DEG = 300.0;
    // Where the servo rests before the routine. It cannot report its position, so this is set by hand.
    private static final double SERVO_HOME_DEG = -95.0;
    private static final double SERVO_TURN_DEG = SERVO_HOME_DEG + 90.0;
    // Wiggle is centered on the turned position. Set the center to SERVO_HOME_DEG to wiggle around home instead.
    private static final double WIGGLE_CENTER_DEG = SERVO_TURN_DEG;
    private static final double WIGGLE_DEG = 70.0;
    // The servo reports no position, so allow a fixed time for the 90 degree turn.
    private static final double SERVO_TURN_SEC = 0.7;
    private static final double WIGGLE_SEC = 5.0;
    private static final double WIGGLE_STEP_SEC = 0.25;

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        DcMotorEx frontLeft = getMotor("EH_motor_frontleft", false, 2);
        DcMotorEx frontRight = getMotor("CH_motor_frontright", true, 1);
        DcMotorEx backLeft = getMotor("EH_motor_backleft", false, 1);
        DcMotorEx backRight = getMotor("CH_motor_backright", true, 2);
        DcMotorEx intake = getMotor("EH_motor_intake", false, 3);
        DcMotorEx storage = getMotor("EH_motor_storage", false, 0);
        DcMotorEx outtake = getMotor("CH_motor_outtake", true, 3);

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

        ServoImplEx servo = hardwareMap.get(ServoImplEx.class, SERVO_NAME);
        servo.setPwmRange(new PwmControl.PwmRange(500, 2500));
        ServoRoutine servoRoutine = new ServoRoutine(servo);

        CurrentLimiter driveLimiter = new CurrentLimiter(DRIVE_LIMIT_AMPS);
        CurrentLimiter intakeLimiter = new CurrentLimiter(MECHANISM_LIMIT_AMPS);
        CurrentLimiter storageLimiter = new CurrentLimiter(MECHANISM_LIMIT_AMPS);
        CurrentLimiter outtakeLimiter = new CurrentLimiter(MECHANISM_LIMIT_AMPS);
        boolean mechanismsOn = false;
        boolean squareWasPressed = false;
        waitForStart();

        try {
            while (opModeIsActive()) {
                double x = -gamepad1.left_stick_x;
                double y = gamepad1.left_stick_y;
                double turn = -gamepad1.right_stick_x;

                if (Math.hypot(x, y) <= DEADZONE) {
                    x = 0;
                    y = 0;
                }
                if (Math.abs(turn) <= DEADZONE) turn = 0;

                double divisor = Math.max(1.0, Math.abs(y) + Math.abs(x) + Math.abs(turn));
                double driveScale = driveLimiter.update("Drive", frontLeft, frontRight, backLeft, backRight);
                double scale = MAX_POWER * driveScale / divisor;

                frontLeft.setPower((y + x + turn) * scale);
                frontRight.setPower((y - x - turn) * scale);
                backLeft.setPower((y - x + turn) * scale);
                backRight.setPower((y + x - turn) * scale);

                // KAND BUTON APASAT = FUNCTIONAT (Cred, sper)
                double intakePower = 0;
                double storagePower = 0;
                double outtakePower = 0;
                // Square toggles the mechanisms, cross runs them while held.
                boolean squarePressed = gamepad1.square;
                if (squarePressed && !squareWasPressed) mechanismsOn = !mechanismsOn;
                squareWasPressed = squarePressed;
                // L2 switches the toggle off. It stays off until square is pressed again.
                if (gamepad1.left_trigger > TRIGGER_DEADZONE) mechanismsOn = false;
                if (mechanismsOn || gamepad1.a) {
                    intakePower = INTAKE_POWER;
                    storagePower = STORAGE_POWER;
                    outtakePower = OUTTAKE_BUTTON_POWER;
                }
                // L2 overrides the outtake while held, even when cross is held.
                if (gamepad1.left_trigger > TRIGGER_DEADZONE) {
                    outtakePower = gamepad1.left_trigger * OUTTAKE_TRIGGER_POWER;
                }
                if (gamepad1.right_trigger > TRIGGER_DEADZONE) {
                    storagePower = gamepad1.right_trigger * STORAGE_POWER;
                }
                intake.setPower(intakePower * intakeLimiter.update("Intake", intake));
                storage.setPower(storagePower * storageLimiter.update("Storage", storage));
                double outtakeScale = outtakeLimiter.update("Outtake", outtake);
                // L2 Power cap removed. Daca se intampla cv cu motorul, Dima e vinovat
                if (gamepad1.left_trigger > TRIGGER_DEADZONE) {
                    outtakeScale = 1.0;
                    telemetry.addData("Outtake limit", "OFF (L2) TIDIMTIDIM BRAIN ENGINE KAPUT");
                }
                outtake.setPower(outtakePower * outtakeScale);

                servoRoutine.update(gamepad1.circle);

                telemetry.addData("Square toggle", mechanismsOn ? "ON" : "OFF");
                telemetry.addData("Drive ticks/s", "FL %.0f  FR %.0f  BL %.0f  BR %.0f",
                        frontLeft.getVelocity(), frontRight.getVelocity(),
                        backLeft.getVelocity(), backRight.getVelocity());
                telemetry.update();
            }

        } finally {
            frontLeft.setPower(0);
            frontRight.setPower(0);
            backLeft.setPower(0);
            backRight.setPower(0);
            intake.setPower(0);
            storage.setPower(0);
            outtake.setPower(0);
        }
    }

    private DcMotorEx getMotor(String name, boolean onControlHub, int port) {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, name);
        String connection = motor.getController().getConnectionInfo();
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            if (hub.getConnectionInfo().equals(connection)
                    && hub.isParent() == onControlHub
                    && motor.getPortNumber() == port) {
                return motor;
            }
        }
        throw new IllegalStateException("REPARA NAH ROBOTU: \"" + name + "\" TREBUIE SA FIE PE "
                + (onControlHub ? "Control Hub" : "Expansion Hub") + " CU PORTU LA MOTOR " + port);
    }

    /** Button pentru floareeee. */
    private static class ServoRoutine {
        private final ServoImplEx servo;
        private boolean running = false;
        private boolean activated = false;
        private boolean wasPressed = false;
        private long startTime;

        ServoRoutine(ServoImplEx servo) {
            this.servo = servo;
        }

        void update(boolean pressed) {
            if (pressed && !wasPressed && !running) {
                running = true;
                activated = true;
                startTime = System.nanoTime();
            }
            wasPressed = pressed;

            // Send no position before the first press, so the servo does not move on START.
            if (!activated) return;

            double target = SERVO_HOME_DEG;
            if (running) {
                double wiggleTime = (System.nanoTime() - startTime) / 1e9 - SERVO_TURN_SEC;
                if (wiggleTime < 0) {
                    target = SERVO_TURN_DEG;
                } else if (wiggleTime < WIGGLE_SEC) {
                    boolean right = (int) (wiggleTime / WIGGLE_STEP_SEC) % 2 == 0;
                    target = WIGGLE_CENTER_DEG + (right ? WIGGLE_DEG : -WIGGLE_DEG);
                } else {
                    running = false;
                }
            }
            servo.setPosition(0.5 + target / SERVO_RANGE_DEG);
        }
    }

    /** Scales power down while motors draw too much current and back up once they recover. */
    private class CurrentLimiter {
        private final double limitAmps;
        private double scale = 1.0;
        private long lastUpdate = System.nanoTime();

        CurrentLimiter(double limitAmps) {
            this.limitAmps = limitAmps;
        }

        /** Power multiplier, cu cat trage mai mult <3 */
        double update(String name, DcMotorEx... motors) {
            double amps = 0;
            for (DcMotorEx motor : motors) {
                amps = Math.max(amps, motor.getCurrent(CurrentUnit.AMPS));
            }
            long now = System.nanoTime();
            double seconds = (now - lastUpdate) / 1e9;
            lastUpdate = now;

            if (Double.isNaN(amps)) {
                scale = MIN_POWER_SCALE;
            } else if (amps > limitAmps) {
                scale = Math.max(MIN_POWER_SCALE, scale * limitAmps / amps);
            } else {
                scale = Math.min(1.0, scale + RECOVERY_PER_SEC * seconds);
            }
            telemetry.addData(name, "%.2f A, power limit %.0f%%", amps, scale * 100);
            return scale;
        }
    }
}
