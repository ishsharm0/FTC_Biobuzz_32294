package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/*
 * Checks the Pinpoint settings in pedroPathing/Constants.java. If odometry is wrong, every
 * Pedro auto drives wrong, however good the paths are. The motors stay off: push the robot by hand.
 *
 * Three moves, each started from rest. On gamepad1, A records the move and B starts it over.
 *   1. push the robot straight forward about 24 in.
 *   2. push it straight left about 24 in.
 *   3. turn it counter-clockwise half a turn, about its center.
 * Then the screen says what to change.
 *
 * Pedro's frame: x is forward, y is left, heading counter-clockwise.
 */
@TeleOp(name = "Odometry Check", group = "BIOBUZZ")
public class OdometryCheck extends LinearOpMode {

    public static double PUSH_INCHES = 24.0;
    // After a half turn in place, the pose should come back within this.
    public static double MAX_TURN_DRIFT_INCHES = 1.0;

    private static final String[] MOVES = {
            "Push the robot straight FORWARD about %.0f in.",
            "Push the robot straight LEFT about %.0f in.",
            "Turn the robot COUNTER-CLOCKWISE half a turn, about its center.",
    };

    @Override
    public void runOpMode() {
        PinpointConfig config = Constants.localizerConfig;
        PinpointLocalizer localizer = Constants.createLocalizer(hardwareMap);

        telemetry.addLine("Motors stay off. Push the robot by hand.");
        telemetry.addLine("Press START, then follow the screen.");
        telemetry.update();
        waitForStart();

        Pose[] moved = new Pose[MOVES.length];
        int move = 0;
        localizer.setPose(new Pose(0, 0, 0));

        while (opModeIsActive() && move < MOVES.length) {
            localizer.update();
            Pose pose = localizer.state().pose();

            if (gamepad1.aWasPressed()) {
                moved[move++] = pose;
                localizer.setPose(new Pose(0, 0, 0));
                continue;
            }
            if (gamepad1.bWasPressed()) {
                localizer.setPose(new Pose(0, 0, 0));
            }

            telemetry.addLine(String.format("Move %d of %d", move + 1, MOVES.length));
            telemetry.addLine(String.format(MOVES[move], PUSH_INCHES));
            telemetry.addLine("A when done, B to start this move over.");
            telemetry.addLine("");
            telemetry.addData("x (forward)", "%.1f in", pose.x());
            telemetry.addData("y (left)", "%.1f in", pose.y());
            telemetry.addData("heading", "%.0f°", Math.toDegrees(pose.heading()));
            telemetry.update();
        }
        if (move < MOVES.length) {
            return;
        }

        Pose forward = moved[0], left = moved[1], turn = moved[2];
        boolean swapped = Math.abs(forward.y()) > Math.abs(forward.x())
                || Math.abs(left.x()) > Math.abs(left.y());
        EncoderDirection xDirection = config.xPodDirection.get();
        EncoderDirection yDirection = config.yPodDirection.get();
        boolean xReversed = !swapped && forward.x() < 0;
        boolean yReversed = !swapped && left.y() < 0;
        double turnDrift = Math.hypot(turn.x(), turn.y());

        while (opModeIsActive()) {
            telemetry.addData("Forward push", "x %.1f  y %.1f", forward.x(), forward.y());
            telemetry.addData("Left push", "x %.1f  y %.1f", left.x(), left.y());
            telemetry.addData("Half turn", "%.0f°, drifted %.1f in", Math.toDegrees(turn.heading()), turnDrift);
            telemetry.addLine("");

            if (swapped) {
                telemetry.addLine("The pods are in each other's ports: pushing forward moved y, or pushing left moved x.");
                telemetry.addLine("Swap the X and Y cables on the Pinpoint (X is the pod that rolls when the robot drives forward), then run this again.");
            } else if (xReversed || yReversed) {
                telemetry.addLine("Change these in pedroPathing/Constants.java, deploy, and run this again:");
                if (xReversed) {
                    telemetry.addLine("c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection." + flip(xDirection) + ");");
                }
                if (yReversed) {
                    telemetry.addLine("c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection." + flip(yDirection) + ");");
                }
            } else {
                telemetry.addLine("Pod ports and directions are right.");
            }

            if (!swapped) {
                telemetry.addLine(String.format(
                        "Distances should be close to %.0f in. If they're off by a fixed factor, podType is wrong.",
                        PUSH_INCHES));
            }
            if (turn.heading() < 0) {
                telemetry.addLine("Heading went down on a counter-clockwise turn: is the Pinpoint mounted upside down?");
            } else if (turnDrift > MAX_TURN_DRIFT_INCHES) {
                telemetry.addLine(String.format("Turning in place moved the pose %.1f in. Re-measure the pod offsets:", turnDrift));
                telemetry.addLine("xPodOffset = how far LEFT of center the X pod is (right is negative).");
                telemetry.addLine("yPodOffset = how far FORWARD of center the Y pod is (back is negative).");
            }
            telemetry.update();
        }
    }

    private static EncoderDirection flip(EncoderDirection direction) {
        return direction == EncoderDirection.FORWARD ? EncoderDirection.REVERSED : EncoderDirection.FORWARD;
    }
}
