package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/*
 * Finds out how the drive motors are really wired, so the drive code can match.
 * Put the robot on a stand with the wheels off the ground.
 *
 * Each drive motor spins on its own. For each one, answer on gamepad1:
 *   which wheel is spinning   LB front-left, RB front-right, LT back-left, RT back-right
 *   which way it would push   A forward (toward the robot's front), B backward
 *
 * Then the screen shows the lines for pedroPathing/Constants.java, and the sticks drive
 * with that setup so you can check it before changing any code.
 */
@TeleOp(name = "Drive Setup", group = "BIOBUZZ")
public class DriveSetup extends LinearOpMode {

    public static double TEST_POWER = 0.25;

    private static final String[] CORNERS = {"front left", "front right", "back left", "back right"};
    private static final String[] FIELDS = {"frontLeft", "frontRight", "backLeft", "backRight"};

    private boolean leftTriggerWasDown, rightTriggerWasDown;

    @Override
    public void runOpMode() {
        MecanumConfig config = Constants.drivetrainConfig;
        String[] names = {config.frontLeftName.get(), config.frontRightName.get(),
                config.backLeftName.get(), config.backRightName.get()};
        DcMotor[] motors = new DcMotor[4];
        for (int i = 0; i < 4; i++) {
            motors[i] = hardwareMap.get(DcMotor.class, names[i]);
            motors[i].setDirection(Direction.FORWARD);
            motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        telemetry.addLine("Put the robot on a stand, wheels off the ground, then press START.");
        telemetry.addLine("Front means the end you want to drive toward when you push the stick up.");
        telemetry.addLine("Each motor spins in turn; you say which wheel and which way.");
        telemetry.update();
        waitForStart();

        // Index by corner (FL, FR, BL, BR): which motor is there and which direction makes it push forward.
        DcMotor[] atCorner = new DcMotor[4];
        String[] nameAt = new String[4];
        Direction[] directionAt = new Direction[4];

        for (int i = 0; i < 4 && opModeIsActive(); i++) {
            int corner = -1;
            Boolean forward = null;
            String note = "";
            clearPresses();
            while (opModeIsActive() && forward == null) {
                motors[i].setPower(TEST_POWER);
                if (corner < 0) {
                    int pressed = cornerPressed();
                    if (pressed >= 0 && atCorner[pressed] != null) {
                        note = CORNERS[pressed] + " is already '" + nameAt[pressed] + "'. Pick again.";
                    } else if (pressed >= 0) {
                        corner = pressed;
                        clearPresses();
                    }
                    telemetry.addLine(String.format("Motor %d of 4 ('%s') is spinning.", i + 1, names[i]));
                    telemetry.addLine("Which wheel? LB front-left, RB front-right, LT back-left, RT back-right");
                    telemetry.addLine(note);
                } else {
                    telemetry.addLine(String.format("'%s' is the %s wheel.", names[i], CORNERS[corner]));
                    telemetry.addLine("Would it push the robot forward (A) or backward (B)?");
                    telemetry.addLine("Forward = the top of the wheel rolls toward the robot's front.");
                    if (gamepad1.aWasPressed()) {
                        forward = true;
                    } else if (gamepad1.bWasPressed()) {
                        forward = false;
                    }
                }
                telemetry.update();
            }
            motors[i].setPower(0);
            if (forward == null) {
                return;
            }
            atCorner[corner] = motors[i];
            nameAt[corner] = names[i];
            directionAt[corner] = forward ? Direction.FORWARD : Direction.REVERSE;
        }

        for (int corner = 0; corner < 4; corner++) {
            atCorner[corner].setDirection(directionAt[corner]);
        }

        while (opModeIsActive()) {
            double f = -gamepad1.left_stick_y;
            double s = -gamepad1.left_stick_x;
            double t = -gamepad1.right_stick_x;
            double[] power = {f - s - t, f + s + t, f + s - t, f - s + t};
            double max = 1.0;
            for (double p : power) {
                max = Math.max(max, Math.abs(p));
            }
            for (int corner = 0; corner < 4; corner++) {
                atCorner[corner].setPower(power[corner] / max * 0.5);
            }

            telemetry.addLine("Put these in pedroPathing/Constants.java:");
            for (int corner = 0; corner < 4; corner++) {
                telemetry.addLine(String.format("c.%sName.set(\"%s\");", FIELDS[corner], nameAt[corner]));
            }
            for (int corner = 0; corner < 4; corner++) {
                telemetry.addLine(String.format("c.%sDirection.set(DcMotorSimple.Direction.%s);",
                        FIELDS[corner], directionAt[corner]));
            }
            telemetry.addLine("");
            telemetry.addLine("Sticks drive with this setup at half power: check forward, strafe and turn.");
            telemetry.update();
        }
    }

    /** Forgets presses made before the current question. */
    private void clearPresses() {
        gamepad1.leftBumperWasPressed();
        gamepad1.rightBumperWasPressed();
        gamepad1.aWasPressed();
        gamepad1.bWasPressed();
        leftTriggerWasDown = gamepad1.left_trigger > 0.5;
        rightTriggerWasDown = gamepad1.right_trigger > 0.5;
    }

    /** The corner whose button was just pressed, or -1. */
    private int cornerPressed() {
        boolean leftTrigger = gamepad1.left_trigger > 0.5;
        boolean rightTrigger = gamepad1.right_trigger > 0.5;
        boolean leftTriggerPressed = leftTrigger && !leftTriggerWasDown;
        boolean rightTriggerPressed = rightTrigger && !rightTriggerWasDown;
        leftTriggerWasDown = leftTrigger;
        rightTriggerWasDown = rightTrigger;

        if (gamepad1.leftBumperWasPressed()) return 0;
        if (gamepad1.rightBumperWasPressed()) return 1;
        if (leftTriggerPressed) return 2;
        if (rightTriggerPressed) return 3;
        return -1;
    }
}
