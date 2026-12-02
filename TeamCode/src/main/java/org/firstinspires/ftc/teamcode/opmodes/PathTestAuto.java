package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * Anay's Pedro1 curve, for checking the Pedro constants. Run Odometry Check first.
 * Watch how far the robot strays from the path and whether it ends square at the end pose:
 * big wobble or overshoot means the Foresight controllers in Constants need tuning.
 */
@Autonomous(name = "Path Test", group = "BIOBUZZ")
public class PathTestAuto extends BiobuzzAuto {

    private double worstOffPath;

    @Override
    protected Pose startPose() {
        return paths.testStart;
    }

    @Override
    protected String placement() {
        return "back square on the AUDIENCE wall, facing up the field, center 54 in. from the alliance wall";
    }

    @Override
    protected void run() {
        if (step == 0) {
            follower.follow(paths.test);
            next();
        }
        Pose pose = follower.pose();
        Pose end = paths.test.endPose();
        // Pedro only finds the closest point on the path during update(), so not on the loop that starts it.
        Pose closest = follower.following() ? follower.closestPose() : null;
        if (closest != null) {
            double offPath = Math.hypot(pose.x() - closest.x(), pose.y() - closest.y());
            worstOffPath = Math.max(worstOffPath, offPath);
            telemetry.addData("To go", "%.1f in", follower.remainingDistance());
            telemetry.addData("Off the path", "%.1f in now", offPath);
        }
        telemetry.addData("Worst off the path", "%.1f in", worstOffPath);
        telemetry.addData("From the end", "%.1f in, %.0f°",
                Math.hypot(pose.x() - end.x(), pose.y() - end.y()),
                Math.toDegrees(Math.atan2(Math.sin(pose.heading() - end.heading()),
                        Math.cos(pose.heading() - end.heading()))));
    }
}
