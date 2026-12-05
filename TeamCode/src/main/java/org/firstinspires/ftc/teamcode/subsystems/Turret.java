package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/*
 * Turret motor (expansion port 2). Optional: does nothing when the config has no "turret" motor.
 * Runs on its encoder, so it holds its speed under load.
 */
public class Turret implements Subsystem {

    public static double POWER = 1.0;

    private final DcMotorEx motor;
    private boolean on;

    public Turret(HardwareMap hardwareMap) {
        motor = hardwareMap.tryGet(DcMotorEx.class, "turret");
        if (motor != null) {
            motor.setDirection(DcMotorSimple.Direction.REVERSE);
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    public void set(boolean on) {
        this.on = on;
    }

    @Override
    public void update() {
        if (motor != null) {
            motor.setPower(on ? POWER : 0.0);
        }
    }

    @Override
    public void stop() {
        on = false;
        update();
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        if (motor == null) {
            telemetry.addData("Turret", "not in config");
            return;
        }
        telemetry.addData("Turret", "%s, %.0f ticks/s", on ? "on" : "off", motor.getVelocity());
    }
}
