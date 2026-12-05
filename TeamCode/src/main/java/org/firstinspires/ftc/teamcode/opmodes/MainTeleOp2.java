package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Vision;

/*
 * Robot-centric: pushing the left stick up always drives toward the robot's front.
 *
 * gamepad1
 *   left stick      drive / strafe
 *   right stick X   turn
 *   left trigger    slow mode (hold)
 *   right bumper    intake (motor 0) + transfer (motor 1) together (hold)
 *   left bumper     turret (motor 3) (hold)
 *   A               feed the rear launcher (hold)
 *   Y               show the HIVE target from the camera (hold)
 */
@TeleOp(name = "Main TeleOp2", group = "BIOBUZZ")
public class MainTeleOp2 extends LinearOpMode {

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap);

        // Turret is not yet a full subsystem — grab it directly.
        DcMotor turret = hardwareMap.tryGet(DcMotor.class, "turret");
        if (turret != null) {
            turret.setDirection(DcMotorSimple.Direction.REVERSE);
            turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        telemetry.addData("Alliance", Robot.alliance);
        telemetry.addData("Camera", robot.vision == null ? "not in config" : "ready, hold Y to aim");
        telemetry.addData("Turret", turret == null ? "not in config" : "ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            robot.drivetrain.drive(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x,
                    gamepad1.left_trigger > 0.5);

            // RB: intake + transfer together
            robot.intake.set(gamepad1.right_bumper ? 1 : 0);
            robot.launcher.feed(gamepad1.right_bumper || gamepad1.a);

            // LB: turret
            if (turret != null) {
                turret.setPower(gamepad1.left_bumper ? 1.0 : 0.0);
            }

            if (robot.vision != null) {
                robot.vision.setActive(gamepad1.y);
                Vision.Target target = robot.vision.target(Robot.alliance);
                if (target != null) {
                    telemetry.addData("HIVE", "%s  %.0f in  %.0f°  %s", target.name, target.range, target.bearing,
                            target.inScoringRange() ? "IN RANGE" : "");
                }
            }

            robot.update();
            robot.addTelemetry(telemetry);
            telemetry.addData("Turret", turret == null ? "not in config" : gamepad1.left_bumper ? "on" : "off");
            telemetry.update();
        }

        if (turret != null) turret.setPower(0.0);
        robot.stop();
    }
}
