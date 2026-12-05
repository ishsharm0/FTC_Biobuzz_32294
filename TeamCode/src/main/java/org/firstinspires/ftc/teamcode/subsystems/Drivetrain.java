package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/*
 * Mecanum drive. TeleOp drives robot-centric: pushing the stick forward always moves
 * toward the robot's front, wherever it is facing.
 *
 * The Pedro follower (paths and odometry) only exists when the config has a Pinpoint.
 * Without one TeleOp still drives; the Pedro autos need it.
 *
 * Driving with the sticks uses the wheel encoders: each motor holds the speed asked for, so the
 * robot drives the same on a full or tired battery and doesn't pull to one side. Pedro paths use
 * plain power, which is what its tuning measures. If a wheel ever runs away at full speed in
 * TeleOp, its encoder cable is loose or reversed: set VELOCITY_STICKS to false until it's fixed.
 */
public class Drivetrain implements Subsystem {

    public static double SLOW_SCALE = 0.4;
    public static double STICK_DEADZONE = 0.05;
    // Stick curve: 0 is linear, 1 is cubic. Higher gives finer control near the center
    // while full stick is still full power.
    public static double DRIVE_EXPO = 0.5;
    public static double TURN_EXPO = 0.4;
    // Most a command may change per second, so the wheels ramp instead of jumping.
    // 6 means stop to full power in about 1/6 s.
    public static double DRIVE_RAMP_PER_SECOND = 6.0;
    public static double TURN_RAMP_PER_SECOND = 8.0;
    public static boolean VELOCITY_STICKS = true;

    private final Mecanum mecanum;
    private final DcMotorEx[] wheels;
    private boolean velocityMode;
    private double lastForward, lastStrafe, lastTurn;
    private long lastDriveNanos;
    /** Null when the config has no Pinpoint. */
    public final Follower follower;

    public Drivetrain(HardwareMap hardwareMap) {
        mecanum = Constants.createDrivetrain(hardwareMap);
        wheels = new DcMotorEx[]{
                hardwareMap.get(DcMotorEx.class, Constants.drivetrainConfig.frontLeftName.get()),
                hardwareMap.get(DcMotorEx.class, Constants.drivetrainConfig.frontRightName.get()),
                hardwareMap.get(DcMotorEx.class, Constants.drivetrainConfig.backLeftName.get()),
                hardwareMap.get(DcMotorEx.class, Constants.drivetrainConfig.backRightName.get())};
        // The run mode stays on the hub between OpModes, so start every one on plain power.
        for (DcMotorEx wheel : wheels) {
            wheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        follower = hardwareMap.tryGet(GoBildaPinpointDriver.class, Constants.PINPOINT_NAME) == null
                ? null
                : new Follower(Constants.createLocalizer(hardwareMap), mecanum, Constants.createAlgorithm());
    }

    /**
     * Robot-centric drive from the gamepad sticks, each -1..1: deadzone, stick curve, then a short
     * ramp so the wheels never jump. forward: toward the robot's front. strafe: positive is left.
     * turn: positive is counter-clockwise.
     */
    public void driveSticks(double forward, double strafe, double turn, boolean slow) {
        setVelocityMode(VELOCITY_STICKS);
        long now = System.nanoTime();
        // Capped so the first call, or one after a pause, can't jump straight to full power.
        double seconds = lastDriveNanos == 0 ? 0.02 : Math.min((now - lastDriveNanos) / 1e9, 0.05);
        lastDriveNanos = now;

        double scale = slow ? SLOW_SCALE : 1.0;
        lastForward = ramp(lastForward, shape(forward, DRIVE_EXPO) * scale, DRIVE_RAMP_PER_SECOND * seconds);
        lastStrafe = ramp(lastStrafe, shape(strafe, DRIVE_EXPO) * scale, DRIVE_RAMP_PER_SECOND * seconds);
        lastTurn = ramp(lastTurn, shape(turn, TURN_EXPO) * scale, TURN_RAMP_PER_SECOND * seconds);
        drive(lastForward, lastStrafe, lastTurn);
    }

    /** Robot-centric drive at exactly these powers, each -1..1. For autos and controllers. */
    public void drive(double forward, double strafe, double turn) {
        DrivePowers powers = new DrivePowers(forward, strafe, turn);
        if (follower != null) {
            follower.manual(powers);
        } else {
            mecanum.drive(powers, true);
        }
    }

    private void setVelocityMode(boolean on) {
        if (on == velocityMode) {
            return;
        }
        velocityMode = on;
        for (DcMotorEx wheel : wheels) {
            wheel.setMode(on ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    public boolean hasOdometry() {
        return follower != null;
    }

    /** Deadzone, then a blend of linear and cubic. */
    private static double shape(double value, double expo) {
        if (Math.abs(value) < STICK_DEADZONE) {
            return 0.0;
        }
        return (1.0 - expo) * value + expo * value * value * value;
    }

    private static double ramp(double from, double to, double maxStep) {
        return from + Math.max(-maxStep, Math.min(maxStep, to - from));
    }

    @Override
    public void update() {
        if (follower != null) {
            follower.update();
        }
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.stop();
        }
        mecanum.stop();
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        // Encoder speeds, ticks/s. A wheel stuck at 0 while it spins has a bad encoder cable.
        telemetry.addData("Wheels FL FR BL BR", "%.0f %.0f %.0f %.0f  (%s)",
                wheels[0].getVelocity(), wheels[1].getVelocity(), wheels[2].getVelocity(), wheels[3].getVelocity(),
                velocityMode ? "speed control" : "power");
        if (follower == null) {
            telemetry.addData("Pose", "no Pinpoint in config");
            return;
        }
        Pose pose = follower.pose();
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.0f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }
}
