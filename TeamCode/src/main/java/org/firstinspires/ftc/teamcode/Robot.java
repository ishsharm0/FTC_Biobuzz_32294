package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.RearLauncher;
import org.firstinspires.ftc.teamcode.subsystems.Subsystem;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.Vision;

import java.util.ArrayList;
import java.util.List;

/*
 * The whole robot. An OpMode makes one Robot and calls update() once per loop.
 * To add a mechanism, write a Subsystem and register() it in the constructor.
 */
public class Robot {

    // Set by the match autos so TeleOp aims at the right HIVE.
    public static Field.Alliance alliance = Field.Alliance.RED;

    public final Drivetrain drivetrain;
    public final Intake intake;
    public final RearLauncher launcher;
    public final Turret turret;
    /** Null when the config has no camera, or the OpMode asked for none. */
    public final Vision vision;

    private final List<LynxModule> hubs;
    private final VoltageSensor battery;
    private final List<Subsystem> subsystems = new ArrayList<>();
    private long lastUpdateNanos;
    private double loopMs;

    public Robot(HardwareMap hardwareMap) {
        this(hardwareMap, true);
    }

    /** camera false leaves the webcam off, so it costs no CPU in OpModes that don't aim. */
    public Robot(HardwareMap hardwareMap, boolean camera) {
        hubs = hardwareMap.getAll(LynxModule.class);
        battery = hardwareMap.voltageSensor.iterator().next();
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        drivetrain = register(new Drivetrain(hardwareMap));
        intake = register(new Intake(hardwareMap));
        launcher = register(new RearLauncher(hardwareMap));
        turret = register(new Turret(hardwareMap));
        vision = !camera || hardwareMap.tryGet(WebcamName.class, Vision.CAMERA_NAME) == null
                ? null
                : register(new Vision(hardwareMap));
    }

    private <T extends Subsystem> T register(T subsystem) {
        subsystems.add(subsystem);
        return subsystem;
    }

    public void update() {
        long now = System.nanoTime();
        if (lastUpdateNanos != 0) {
            // Smoothed so the readout is steady enough to read.
            loopMs += 0.1 * ((now - lastUpdateNanos) / 1e6 - loopMs);
        }
        lastUpdateNanos = now;
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
        for (Subsystem subsystem : subsystems) {
            subsystem.update();
        }
    }

    public void stop() {
        for (Subsystem subsystem : subsystems) {
            subsystem.stop();
        }
    }

    public void addTelemetry(Telemetry telemetry) {
        // Over about 30 ms the robot reacts late and driving feels rough.
        telemetry.addData("Loop", "%.0f ms", loopMs);
        // Under about 12 V the drive gets weak and the hub can brown out: swap the battery.
        telemetry.addData("Battery", "%.1f V", battery.getVoltage());
        for (Subsystem subsystem : subsystems) {
            subsystem.addTelemetry(telemetry);
        }
    }

}
