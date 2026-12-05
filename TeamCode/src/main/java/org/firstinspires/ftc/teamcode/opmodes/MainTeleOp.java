package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Field;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Vision;

/*
 * Robot-centric: pushing the left stick up always drives toward the robot's front.
 *
 * gamepad1
 *   left stick      drive / strafe
 *   right stick X   turn
 *   right trigger   intake in (hold)
 *   left bumper     intake out, to clear a jam (hold)
 *   left trigger    shoot: transfer + turret (hold)
 *   right bumper    slow mode (hold)
 *   Y               show the HIVE target from the camera (hold); rumbles when in scoring range
 *
 * During INIT: X / B picks blue / red, so the camera aims at the right HIVE. An auto run
 * before this sets it already.
 */
@TeleOp(name = "Main TeleOp", group = "BIOBUZZ")
public class MainTeleOp extends LinearOpMode {

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap);

        while (opModeInInit()) {
            if (gamepad1.xWasPressed()) {
                Robot.alliance = Field.Alliance.BLUE;
            }
            if (gamepad1.bWasPressed()) {
                Robot.alliance = Field.Alliance.RED;
            }
            telemetry.addData("Alliance (X blue, B red)", Robot.alliance);
            telemetry.addData("Camera", robot.vision == null ? "not in config" : "ready, hold Y to aim");
            telemetry.update();
        }
        boolean wasInRange = false;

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

            if (robot.vision != null) {
                robot.vision.setActive(gamepad1.y);
                Vision.Target target = robot.vision.target(Robot.alliance);
                boolean inRange = target != null && target.inScoringRange();
                if (inRange && !wasInRange) {
                    gamepad1.rumble(300);
                }
                wasInRange = inRange;
                if (target != null) {
                    telemetry.addData("HIVE", "%s  %.0f in  %.0f°  %s", target.name, target.range, target.bearing,
                            target.inScoringRange() ? "IN RANGE" : "");
                }
            }

            robot.update();
            robot.addTelemetry(telemetry);
            telemetry.update();
        }

        robot.stop();
    }
}
