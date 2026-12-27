package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

/**
 * Salut, aici ai motoarele mapped
 * CH - Control HUB | EH - Expansion hub
 *
 * Numele de pe conroller
 * CH_motor_<nume> si EH_motor_<nume>
 *
 * Control Hub:   0 - gooooooooooooooool    1 - frontright (enc)  2 - backright (enc)  3 - outtake (enc)
 * Expansion Hub: 0 - storage  1 - backleft (enc)    2 - frontleft (enc)  3 - intake
 *
 * Bomba Raketa Autonomie sigma 67, merge in fata pt 1000ms sau cv de genu
 * Orice pt puncte extra cum ar veni :sob:
 */

@Autonomous(name = "Forward Auto", preselectTeleOp = "Safe Drive Test")
public class ForwardAuto extends LinearOpMode {
    private static final double FORWARD_POWER = -0.4;
    private static final long DRIVE_MS = 1000;

    @Override
    public void runOpMode() {
        DcMotor[] motors = {
                hardwareMap.get(DcMotor.class, "EH_motor_frontleft"),
                hardwareMap.get(DcMotor.class, "EH_motor_backleft"),
                hardwareMap.get(DcMotor.class, "CH_motor_frontright"),
                hardwareMap.get(DcMotor.class, "CH_motor_backright")
        };
        motors[0].setDirection(DcMotor.Direction.REVERSE);
        motors[1].setDirection(DcMotor.Direction.REVERSE);
        motors[2].setDirection(DcMotor.Direction.FORWARD);
        motors[3].setDirection(DcMotor.Direction.FORWARD);
        for (DcMotor motor : motors) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        waitForStart();
        if (!opModeIsActive()) return;

        for (DcMotor motor : motors) motor.setPower(FORWARD_POWER);
        sleep(DRIVE_MS);
        for (DcMotor motor : motors) motor.setPower(0);
    }
}
