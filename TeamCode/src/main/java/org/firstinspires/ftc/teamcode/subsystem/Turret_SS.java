package org.firstinspires.ftc.teamcode.subsystem;

import static org.firstinspires.ftc.teamcode.subsystem.constant.TurretConstant.headingOffsetDeg;
import static org.firstinspires.ftc.teamcode.subsystem.constant.TurretConstant.reverseServo;
import static org.firstinspires.ftc.teamcode.subsystem.constant.TurretConstant.servoDeadband;
import static org.firstinspires.ftc.teamcode.subsystem.constant.TurretConstant.turretOffsetX;
import static org.firstinspires.ftc.teamcode.subsystem.constant.TurretConstant.turretOffsetY;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Turret_SS {
    // Stationary command/write structure and pivot geometry adapted from:
    // https://github.com/Teo28333/Decode-Master-Final/blob/fe2c952c54559c3f96ba2e9fa343a3dc220f4629/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/TurretSS.java

    private static final double MID_FIELD = 70.75;
    private static final double X_HIVE = 84.0;
    private static final double Y_HIVE = 48.7;
    private static final double FIELD_SIZE = 141.5;

    private final ServoImplEx servo;
    private final Telemetry telemetry;
    private double minAngle, maxAngle;
    private double servoAtMin, servoAtMax;
    private boolean calibrated;
    private double lastCommandedAngle = 0.0;
    private double targetAngleRad;
    private double robotRelativeAngleRad;
    private double turretFieldX, turretFieldY;
    private double servoPos = 0.5;
    private boolean hasCommand;
    private boolean targetWithinTravel;
    private String status = "Idle";

    public Turret_SS(HardwareMap hwm, Telemetry telemetry, String servoName) {
        this.telemetry = telemetry;
        servo = hwm.get(ServoImplEx.class, servoName);
        servo.setPwmRange(new PwmControl.PwmRange(500, 2500));
        // Servo shaft travel is +/-160 degrees; gearing gives turret travel of +/-270.
        // Default mounting: servo increases counterclockwise and 0.5 points forward.
        // Change TurretConstant if the mounting direction or centered heading differs.
        configureTravel(Math.toRadians(-270), Math.toRadians(270), 0, 1);
    }

    /** Enable and center the servo when the driver presses START. */
    public void start() {
        commandAngle(Math.max(minAngle, Math.min(maxAngle, 0.0)));
        status = "Centered";
        update();
    }

    /** Direct servo test, limited to the configured mechanical endpoints. */
    public boolean setManualPosition(double position) {
        if (!Double.isFinite(position)) {
            status = "Invalid manual position; holding";
            return false;
        }
        double boundedPosition = Math.max(Math.min(servoAtMin, servoAtMax),
                Math.min(Math.max(servoAtMin, servoAtMax), position));
        double fraction = (boundedPosition - servoAtMin) / (servoAtMax - servoAtMin);
        commandAngle(minAngle + fraction * (maxAngle - minAngle));
        status = "Manual servo test";
        write();
        return true;
    }

    /** Last commanded servo position; this is not a measured turret angle. */
    public double getServoPosition() {
        return servo.getPosition();
    }

    public boolean isPwmEnabled() {
        return servo.isPwmEnabled();
    }

    public String getStatus() {
        return status;
    }

    /**
     * Calibrate mechanical travel in radians in the servo's mounting frame.
     * Mounting heading and direction are set in TurretConstant. Angles must be within
     * [-2*PI, 2*PI]. Supply the servo's safe position at BOTH angular endpoints;
     * descending positions support a mirrored servo. This does not move the turret.
     */
    public void configureTravel(double minAngle, double maxAngle,
                                double servoAtMin, double servoAtMax) {
        if (!Double.isFinite(minAngle) || !Double.isFinite(maxAngle)
                || minAngle < -2 * Math.PI || maxAngle > 2 * Math.PI || minAngle >= maxAngle) {
            throw new IllegalArgumentException("Turret angles must satisfy -2*PI <= min < max <= 2*PI");
        }
        validatePosition(servoAtMin);
        validatePosition(servoAtMax);
        if (servoAtMin == servoAtMax) {
            throw new IllegalArgumentException("Turret servo needs distinct endpoint positions");
        }
        this.minAngle = minAngle;
        this.maxAngle = maxAngle;
        this.servoAtMin = servoAtMin;
        this.servoAtMax = servoAtMax;
        lastCommandedAngle = Math.max(minAngle, Math.min(maxAngle, lastCommandedAngle));
        calibrated = true;
    }

    /** Convenience wrapper for existing callers: aim at the hive, then write. */
    public boolean update(double x, double y, double heading) {
        boolean reachable = aimAtHiveCMD(x, y, heading);
        update();
        return reachable;
    }

    /** Calculate a stationary shot at the hive, mirrored according to robot y. */
    public boolean aimAtHiveCMD(double x, double y, double heading) {
        double targetY = y > MID_FIELD ? FIELD_SIZE - Y_HIVE : Y_HIVE;
        return aimAtTargetCMD(x, y, heading, X_HIVE, targetY);
    }

    /**
     * Calculate the servo command from current pose and target coordinates only.
     * x/y are inches; heading is radians, counterclockwise positive.
     * Call update() after this method to apply the command to the servo.
     * The return value indicates travel reachability, not measured alignment.
     */
    public boolean aimAtTargetCMD(double x, double y, double heading,
                                  double goalX, double goalY) {
        if (!calibrated) {
            throw new IllegalStateException("Configure turret travel before aiming");
        }
        double offsetX = turretOffsetX;
        double offsetY = turretOffsetY;
        double mountingOffset = headingOffsetDeg;
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(heading)
                || !Double.isFinite(goalX) || !Double.isFinite(goalY)
                || !Double.isFinite(offsetX) || !Double.isFinite(offsetY)
                || !Double.isFinite(mountingOffset)) {
            targetWithinTravel = false;
            status = "Invalid pose or mounting calibration; holding";
            return false;
        }

        // Rotate the measured turret pivot offset into field coordinates.
        turretFieldX = x + offsetX * Math.cos(heading) - offsetY * Math.sin(heading);
        turretFieldY = y + offsetX * Math.sin(heading) + offsetY * Math.cos(heading);
        targetAngleRad = Math.atan2(goalY - turretFieldY, goalX - turretFieldX);
        robotRelativeAngleRad = normalizeAngle(
                targetAngleRad - heading + Math.toRadians(mountingOffset));
        double relativeAngle = reverseServo ? -robotRelativeAngleRad : robotRelativeAngleRad;
        double fullTurn = 2.0 * Math.PI;
        double minTurns = Math.ceil((minAngle - relativeAngle) / fullTurn);
        double maxTurns = Math.floor((maxAngle - relativeAngle) / fullTurn);
        boolean reachable = minTurns <= maxTurns;
        double commandedAngle;
        if (reachable) {
            // Select the equivalent angle closest to the previous command, so
            // crossing +/-180 degrees does not make a 540-degree turret reverse.
            double turns = Math.rint((lastCommandedAngle - relativeAngle) / fullTurn);
            turns = Math.max(minTurns, Math.min(maxTurns, turns));
            commandedAngle = relativeAngle + turns * fullTurn;
        } else {
            // Compare circular distances, including targets across the +/-PI seam.
            double distanceToMin = angularDistance(relativeAngle, minAngle);
            double distanceToMax = angularDistance(relativeAngle, maxAngle);
            commandedAngle = distanceToMin <= distanceToMax ? minAngle : maxAngle;
        }
        commandAngle(commandedAngle);
        targetWithinTravel = reachable;
        status = reachable ? "Aiming at target" : "Target outside travel; clamped";
        return reachable;
    }

    public void read() {
        // Positional servo; no turret angle sensor is installed.
    }

    public void write() {
        if (hasCommand) {
            servo.setPwmEnable();
            servo.setPosition(servoPos);
        }
    }

    public void update() {
        read();
        write();
        telemetry();
    }

    public void telemetry() {
        telemetry.addData("Turret", status);
        telemetry.addData("Turret target field (deg)", Math.toDegrees(targetAngleRad));
        telemetry.addData("Turret target robot (deg)", Math.toDegrees(robotRelativeAngleRad));
        telemetry.addData("Turret command (deg)", Math.toDegrees(lastCommandedAngle));
        telemetry.addData("Turret target within travel", targetWithinTravel);
        telemetry.addData("Turret servo command", getServoPosition());
        telemetry.addData("Turret PWM enabled", isPwmEnabled());
    }

    private void commandAngle(double angle) {
        double fraction = (angle - minAngle) / (maxAngle - minAngle);
        double position = servoAtMin + fraction * (servoAtMax - servoAtMin);
        double deadband = Double.isFinite(servoDeadband) ? Math.max(0.0, servoDeadband) : 0.0;
        if (!hasCommand || Math.abs(position - servoPos) > deadband) {
            servoPos = position;
            lastCommandedAngle = angle;
        }
        hasCommand = true;
    }

    private static double normalizeAngle(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    private static double angularDistance(double a, double b) {
        return Math.abs(Math.atan2(Math.sin(a - b), Math.cos(a - b)));
    }

    private static void validatePosition(double position) {
        if (!Double.isFinite(position) || position < 0.0 || position > 1.0) {
            throw new IllegalArgumentException("Turret servo positions must be finite and within [0, 1]");
        }
    }
}
