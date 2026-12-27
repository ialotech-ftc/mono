package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Salut, aici ai motoarele mapped
 * CH - Control HUB | EH - Expansion hub
 *
 * Numele de pe conroller
 * CH_motor_<nume> si EH_motor_<nume>
 *
 * Control Hub:   0 - gooooooooooooooool    1 - frontright (enc)  2 - backright (enc)  3 - outtake (enc)
 * Expansion Hub: 0 - storage  1 - backleft (enc)    2 - frontleft (enc)  3 - intake
 */
@TeleOp(name = "Safe Drive Test")
public class Teleop extends LinearOpMode {
    // Initial bench-test settings. Verify against your motor and hub.
    private static final double MAX_POWER = 0.70;
    private static final double DEADZONE = 0.0;
    private static final double TRIGGER_DEADZONE = 0.05;

    // SeCURity type shiiiiiiiit. Ne folosim de encodere sa ne asiguram ca nu tidimtidim brainenginekaput
    private static final double DRIVE_LIMIT_AMPS = 5.0;
    private static final double MECHANISM_LIMIT_AMPS = 3.0;
    private static final double MIN_POWER_SCALE = 0.2;
    private static final double RECOVERY_PER_SEC = 2.0;

    // LE DIRECTION! Astea nu trebuiesc atinse doar in cazuri extreme. (Cand dima e prost si schimba motoarele cu locu)
    private static final double INTAKE_POWER = -0.6;
    private static final double STORAGE_POWER = 0.6;
    private static final double OUTTAKE_BUTTON_POWER = 0.3;
    private static final double OUTTAKE_TRIGGER_POWER = -0.7;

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

        CurrentLimiter driveLimiter = new CurrentLimiter(DRIVE_LIMIT_AMPS);
        CurrentLimiter intakeLimiter = new CurrentLimiter(MECHANISM_LIMIT_AMPS);
        CurrentLimiter storageLimiter = new CurrentLimiter(MECHANISM_LIMIT_AMPS);
        CurrentLimiter outtakeLimiter = new CurrentLimiter(MECHANISM_LIMIT_AMPS);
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
                if (gamepad1.a) {
                    intakePower = INTAKE_POWER;
                    storagePower = STORAGE_POWER;
                    outtakePower = OUTTAKE_BUTTON_POWER;
                }
                if (gamepad1.left_trigger > TRIGGER_DEADZONE) {
                    outtakePower = gamepad1.left_trigger * OUTTAKE_TRIGGER_POWER;
                }
                if (gamepad1.right_trigger > TRIGGER_DEADZONE) {
                    storagePower = gamepad1.right_trigger * STORAGE_POWER;
                }
                intake.setPower(intakePower * intakeLimiter.update("Intake", intake));
                storage.setPower(storagePower * storageLimiter.update("Storage", storage));
                outtake.setPower(outtakePower * outtakeLimiter.update("Outtake", outtake));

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
