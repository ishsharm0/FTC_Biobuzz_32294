package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import org.firstinspires.ftc.teamcode.Field;
import org.junit.Test;
import static org.junit.Assert.*;

public class AutoPathsTest {
    @Test public void sourceStartsTouchThePhysicalWallsAndRearFacesTheHive() {
        AutoPaths red = new AutoPaths(Field.Alliance.RED);
        assertEquals(Field.WALL_INSET, red.wallStart.x() - Field.ROBOT_LENGTH / 2, 1e-9);
        assertEquals(Field.WALL_INSET, red.audienceStart.y() - Field.ROBOT_LENGTH / 2, 1e-9);
        assertEquals(-1.0, Math.sin(red.launch.heading()), 1e-9);
        assertEquals(20.0, red.launch.y(), 1e-9);
        assertEquals(-0.3237, (red.launch.x() - 72) * 0.0254, 1e-9);
        assertTrue(red.wallStart.y() + Field.ROBOT_WIDTH / 2 < Field.LOADING_ZONE_Y_MIN);
        assertEquals(Field.WALL_INSET, red.testStart.y() - Field.ROBOT_LENGTH / 2, 1e-9);
        // The robot starts facing the way the path sets off, so it doesn't spin on the wall.
        assertEquals(red.testStart.heading(), red.test.get(0).heading(), Math.toRadians(5));
    }

    @Test public void fullRobotFootprintsStayClearOfFrameWallsAndOpposingHalf() {
        AutoPaths red = new AutoPaths(Field.Alliance.RED);
        // The collision check itself. A robot facing the frame's corner at 45° reaches ROBOT_LENGTH / 2
        // toward it: just short of that is clear, just past it touches.
        double diagonal = Field.ROBOT_LENGTH / 2 / Math.sqrt(2);
        assertFalse(touchesFrame(new Pose(Field.FRAME_X_MIN - diagonal - 0.5, Field.FRAME_Y_MIN - diagonal - 0.5, Math.toRadians(45))));
        assertTrue(touchesFrame(new Pose(Field.FRAME_X_MIN - diagonal + 0.5, Field.FRAME_Y_MIN - diagonal + 0.5, Math.toRadians(45))));
        for (Path path : new Path[]{red.wallToPark, red.startToLaunch, red.launchToPark, red.test}) {
            for (int i = 0; i <= 1000; i++) {
                Pose p = path.get(i / 1000.0);
                double halfX = Math.abs(Math.cos(p.heading())) * Field.ROBOT_LENGTH / 2
                        + Math.abs(Math.sin(p.heading())) * Field.ROBOT_WIDTH / 2;
                double halfY = Math.abs(Math.sin(p.heading())) * Field.ROBOT_LENGTH / 2
                        + Math.abs(Math.cos(p.heading())) * Field.ROBOT_WIDTH / 2;
                assertTrue(p.x() - halfX >= Field.WALL_INSET - 1e-6);
                assertTrue(p.y() - halfY >= Field.WALL_INSET - 1e-6);
                assertTrue(p.y() + halfY <= Field.SIZE - Field.WALL_INSET);
                assertTrue(p.x() + halfX < Field.SIZE / 2);
                assertFalse("Frame collision at path fraction " + i, touchesFrame(p));
            }
        }
    }

    /** Whether the robot's footprint at this pose overlaps the hive frame (separating-axis test). */
    private static boolean touchesFrame(Pose p) {
        double cos = Math.cos(p.heading()), sin = Math.sin(p.heading());
        double[][] robot = new double[4][];
        int k = 0;
        for (int forward = -1; forward <= 1; forward += 2) {
            for (int left = -1; left <= 1; left += 2) {
                double f = forward * Field.ROBOT_LENGTH / 2, l = left * Field.ROBOT_WIDTH / 2;
                robot[k++] = new double[]{p.x() + f * cos - l * sin, p.y() + f * sin + l * cos};
            }
        }
        double[][] frame = {{Field.FRAME_X_MIN, Field.FRAME_Y_MIN}, {Field.FRAME_X_MAX, Field.FRAME_Y_MIN},
                {Field.FRAME_X_MIN, Field.FRAME_Y_MAX}, {Field.FRAME_X_MAX, Field.FRAME_Y_MAX}};
        double[][] axes = {{1, 0}, {0, 1}, {cos, sin}, {-sin, cos}};
        for (double[] axis : axes) {
            double robotMin = Double.MAX_VALUE, robotMax = -Double.MAX_VALUE;
            double frameMin = Double.MAX_VALUE, frameMax = -Double.MAX_VALUE;
            for (double[] c : robot) {
                double d = c[0] * axis[0] + c[1] * axis[1];
                robotMin = Math.min(robotMin, d);
                robotMax = Math.max(robotMax, d);
            }
            for (double[] c : frame) {
                double d = c[0] * axis[0] + c[1] * axis[1];
                frameMin = Math.min(frameMin, d);
                frameMax = Math.max(frameMax, d);
            }
            if (robotMax < frameMin || frameMax < robotMin) {
                return false;
            }
        }
        return true;
    }

    @Test public void bluePathsAreAHalfTurnOfRed() {
        AutoPaths red = new AutoPaths(Field.Alliance.RED), blue = new AutoPaths(Field.Alliance.BLUE);
        for (int i = 0; i <= 100; i++) {
            Pose r = red.launchToPark.get(i / 100.0), b = blue.launchToPark.get(i / 100.0);
            assertEquals(Field.SIZE - r.x(), b.x(), 1e-8);
            assertEquals(Field.SIZE - r.y(), b.y(), 1e-8);
            assertEquals(-1.0, Math.cos(b.heading() - r.heading()), 1e-8);
        }
    }
}
