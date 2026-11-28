package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.math.PIDFController;
import org.firstinspires.ftc.teamcode.math.ShooterEquations;

public class Shooter_SS {
    private static final double TICKS_PER_REVOLUTION = 28.0;

    private final DcMotorEx motor1;
    private final Servo servo;
    private final Telemetry telemetry;
    private final ShooterEquations shooterEquations;
    private final PIDFController pidfController;

    private double currentSpeed = 0.0;
    private double targetSpeed = 0.0;
    private double distance = 0.0;
    private double motorPow = 0.0;
    private double servoPos = 0.0;
    private double TOL = 50.0;


    public Shooter_SS(HardwareMap hwm, Telemetry telemetry, String motor1Name, String servoName) {

        this.telemetry = telemetry;
        motor1 = hwm.get(DcMotorEx.class, motor1Name);
        servo = hwm.get(Servo.class, servoName);

        motor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor1.setDirection(DcMotorSimple.Direction.FORWARD);
        motor1.setPower(0.0);
        // The subsystem's PIDF controller supplies motor power directly.
        motor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shooterEquations = new ShooterEquations();
        pidfController = new PIDFController();
    }

    public void read() {
        //TODO add sensor read
        currentSpeed = motor1.getVelocity() * 60.0 / TICKS_PER_REVOLUTION;
    }

    public void write() {
        //TODO add motor writing
        motor1.setPower(motorPow);
        servo.setPosition(servoPos);
    }

    public void update(double x, double y, double heading) {
        //TODO add teleop logic
        updateManual(shooterEquations.targetSpeedLut(distance), servoPos);
    }

    /** Apply a motor RPM target and normalized hood position using the shared PIDF controller. */
    public void updateManual(double targetRPM, double hoodPosition) {
        read();
        targetSpeed = Double.isFinite(targetRPM) ? Math.max(0.0, targetRPM) : 0.0;
        if (Double.isFinite(hoodPosition)) {
            servoPos = Range.clip(hoodPosition, 0.0, 1.0);
        }

        if (targetSpeed == 0.0) {
            motorPow = 0.0;
            pidfController.reset();
        } else {
            motorPow = pidfController.calculate(targetSpeed, currentSpeed);
        }
        write();
    }

    public void stop() {
        targetSpeed = 0.0;
        motorPow = 0.0;
        pidfController.reset();
        motor1.setPower(0.0);
    }

    public double getTargetRPM() {
        return targetSpeed;
    }

    public double getCurrentRPM() {
        return currentSpeed;
    }

    public double getHoodPosition() {
        return servoPos;
    }

    public boolean isAtTarget() {
        return (targetSpeed - TOL) < currentSpeed && (targetSpeed + TOL) > currentSpeed;
    }
}
