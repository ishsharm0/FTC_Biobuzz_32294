package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;

/*
 * Main TeleOp without the camera: the webcam stays off. Pairs with Move Forward Auto.
 * Robot-centric: pushing the left stick up always drives toward the robot's front.
 *
 * gamepad1
 *   left stick      drive / strafe
 *   right stick X   turn
 *   right trigger   intake in (hold)
 *   left bumper     intake out, to clear a jam (hold)
 *   left trigger    shoot: transfer + turret (hold)
 *   right bumper    slow mode (hold)
 */
@TeleOp(name = "Dec5 TeleOp", group = "BIOBUZZ")
public class Dec5TeleOp extends LinearOpMode {

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap, false);

        telemetry.addLine("Ready");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            robot.drivetrain.driveSticks(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x,
                    gamepad1.right_bumper);

            boolean shooting = gamepad1.left_trigger > 0.5;
            robot.intake.set(gamepad1.right_trigger > 0.5 ? 1 : gamepad1.left_bumper ? -1 : 0);
            robot.launcher.feed(shooting);
            robot.turret.set(shooting);

            robot.update();
            robot.addTelemetry(telemetry);
            telemetry.update();
        }

        robot.stop();
    }
}
