package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.Robot;

/*
 * Robot-centric: pushing the left stick up always drives toward the robot's front.
 *
 * gamepad1
 *   left stick      drive / strafe
 *   right stick X   turn
 *   right trigger   intake (expansion port 0, hold)
 *   left trigger    transfer (expansion port 1) + turret (expansion port 2) (hold)
 */
@TeleOp(name = "Main TeleOp3", group = "BIOBUZZ")
public class MainTeleOp3 extends LinearOpMode {

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap);

        // Expansion port 0: intake (handled by robot.intake)
        // Expansion port 1: transfer (handled by robot.launcher via feed())
        // Expansion port 2: turret — not a full subsystem yet, grabbed directly
        DcMotor turret = hardwareMap.tryGet(DcMotor.class, "turret");
        if (turret != null) {
            turret.setDirection(DcMotorSimple.Direction.FORWARD);
            turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        telemetry.addData("Alliance", Robot.alliance);
        telemetry.addData("Intake",   robot.intake  == null ? "not in config" : "ready (port 0)");
        telemetry.addData("Transfer", "ready (port 1)");
        telemetry.addData("Turret",   turret        == null ? "not in config" : "ready (port 2)");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Drive — robot-centric, same as Main TeleOp
            robot.drivetrain.drive(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x,
                    false);

            boolean rt = gamepad1.right_trigger > 0.5;
            boolean lt = gamepad1.left_trigger > 0.5;

            // RT: intake in
            robot.intake.set(rt ? 1 : 0);

            // LT: transfer (feed launcher) + turret
            robot.launcher.feed(lt);
            if (turret != null) {
                turret.setPower(lt ? 1.0 : 0.0);
            }

            robot.update();
            robot.addTelemetry(telemetry);
            telemetry.addData("Turret", turret == null ? "not in config" : lt ? "running" : "off");
            telemetry.update();
        }

        if (turret != null) turret.setPower(0.0);
        robot.stop();
    }
}
