package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Robot;

/*
 * Drives straight forward slowly for a long distance to park the robot.
 * Point the robot's front toward the parking zone, then run this.
 * Tune DRIVE_SECONDS and POWER on the field until it reliably reaches the zone.
 */
@Autonomous(name = "Move Forward Auto", group = "BIOBUZZ", preselectTeleOp = "Main TeleOp")
public class MoveForwardAuto extends LinearOpMode {

    public static double POWER = 0.3;
    public static double DRIVE_SECONDS = 4.0;

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap);
        telemetry.addData("Drives forward", "%.1f s at %.0f%% power", DRIVE_SECONDS, POWER * 100);
        telemetry.update();

        waitForStart();
        resetRuntime();

        while (opModeIsActive() && getRuntime() < DRIVE_SECONDS) {
            robot.drivetrain.drive(POWER, 0, 0, false);
            robot.update();
        }

        robot.stop();
    }
}
