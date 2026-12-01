package org.firstinspires.ftc.teamcode.subsystem;

import static org.firstinspires.ftc.teamcode.subsystem.constant.TurretConstant.headingOffsetDeg;
import static org.firstinspires.ftc.teamcode.subsystem.constant.TurretConstant.reverseServo;
import static org.firstinspires.ftc.teamcode.subsystem.constant.TurretConstant.servoDeadbandDeg;
import static org.firstinspires.ftc.teamcode.subsystem.constant.TurretConstant.turretOffsetX;
import static org.firstinspires.ftc.teamcode.subsystem.constant.TurretConstant.turretOffsetY;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystem.constant.TurretConstant;

public class Turret_SS {
    // Stationary command/write structure and pivot geometry adapted from:
    // https://github.com/Teo28333/Decode-Master-Final/blob/fe2c952c54559c3f96ba2e9fa343a3dc220f4629/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/TurretSS.java

    private static final double MID_FIELD = 70.75;
    private static final double X_HIVE = 58.0;
    private static final double Y_HIVE = 52.0;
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
    private boolean rangeValid = true;
    private String status = "Idle";
    private double rawAutoAngleRad;
    private double filteredAutoAngleRad;
    private long previousAutoTimeNs;
    private boolean hiveSideInitialized;
    private boolean mirroredHive;

    public Turret_SS(HardwareMap hwm, Telemetry telemetry, String servoName) {
        this.telemetry = telemetry;
        servo = hwm.get(ServoImplEx.class, servoName);
        servo.setPwmRange(new PwmControl.PwmRange(500, 2500));
        configureTravel(Math.toRadians(-270), Math.toRadians(270), 0, 1);
        applyConfiguredTravel();
    }

    /** Enable and center the servo when the driver presses START. */
    public void start() {
        resetAutoSmoothing();
        hiveSideInitialized = false;
        if (applyConfiguredTravel()) {
            commandAngle(Math.max(minAngle, Math.min(maxAngle, 0.0)));
            status = "Centered";
        }
        update();
    }

    /** Queue a normalized servo position using the live Panels range; call update() to apply. */
    public boolean manualPoseCMD(double position) {
        if (!applyConfiguredTravel()) {
            return false;
        }
        return queueManualPosition(position);
    }

    /** Queue automatic hive aiming using current field pose and the live Panels range. */
    public boolean autoPoseCMD(double x, double y, double heading) {
        if (!applyConfiguredTravel()) {
            return false;
        }
        return aimAtHiveCMD(x, y, heading);
    }

    /** Direct servo test using the currently applied calibration; writes immediately. */
    public boolean setManualPosition(double position) {
        boolean accepted = queueManualPosition(position);
        if (accepted) {
            write();
        }
        return accepted;
    }

    private boolean queueManualPosition(double position) {
        if (!Double.isFinite(position)) {
            resetAutoSmoothing();
            status = "Invalid manual position; holding";
            return false;
        }
        double boundedPosition = Math.max(Math.min(servoAtMin, servoAtMax),
                Math.min(Math.max(servoAtMin, servoAtMax), position));
        double fraction = (boundedPosition - servoAtMin) / (servoAtMax - servoAtMin);
        commandAngle(minAngle + fraction * (maxAngle - minAngle));
        resetAutoSmoothing();
        targetWithinTravel = position == boundedPosition;
        status = targetWithinTravel ? "Manual position" : "Manual position clamped to range";
        return true;
    }

    /** Reject invalid live edits and retain the last valid range and servo command. */
    public boolean applyConfiguredTravel() {
        double configuredMin = TurretConstant.minAngleDeg;
        double configuredMax = TurretConstant.maxAngleDeg;
        double configuredServoMin = TurretConstant.servoAtMin;
        double configuredServoMax = TurretConstant.servoAtMax;
        try {
            configureTravel(Math.toRadians(configuredMin), Math.toRadians(configuredMax),
                    configuredServoMin, configuredServoMax);
            rangeValid = true;
            return true;
        } catch (IllegalArgumentException invalidRange) {
            resetAutoSmoothing();
            rangeValid = false;
            status = "Invalid range settings; retaining last valid range";
            return false;
        }
    }

    public boolean isRangeValid() {
        return rangeValid;
    }

    public double getMinAngleDeg() {
        return Math.toDegrees(minAngle);
    }

    public double getMaxAngleDeg() {
        return Math.toDegrees(maxAngle);
    }

    public double getServoAtMin() {
        return servoAtMin;
    }

    public double getServoAtMax() {
        return servoAtMax;
    }

    public double getCommandedAngleDeg() {
        return Math.toDegrees(lastCommandedAngle);
    }

    public double getAutoTargetAngleDeg() {
        return Math.toDegrees(rawAutoAngleRad);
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
        boolean changed = this.minAngle != minAngle || this.maxAngle != maxAngle
                || this.servoAtMin != servoAtMin || this.servoAtMax != servoAtMax;
        this.minAngle = minAngle;
        this.maxAngle = maxAngle;
        this.servoAtMin = servoAtMin;
        this.servoAtMax = servoAtMax;
        if (changed && hasCommand) {
            // Narrowing the safe range must also constrain the queued output,
            // even when the next pose is invalid or the deadband is large.
            servoPos = Math.max(Math.min(servoAtMin, servoAtMax),
                    Math.min(Math.max(servoAtMin, servoAtMax), servoPos));
            double fraction = (servoPos - servoAtMin) / (servoAtMax - servoAtMin);
            lastCommandedAngle = minAngle + fraction * (maxAngle - minAngle);
        } else {
            lastCommandedAngle = Math.max(minAngle, Math.min(maxAngle, lastCommandedAngle));
        }
        if (changed) {
            resetAutoSmoothing();
        }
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
        double configuredHysteresis = TurretConstant.hiveSwitchHysteresisInches;
        double hysteresis = Double.isFinite(configuredHysteresis)
                ? Math.max(0.0, configuredHysteresis) : 0.0;
        if (Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(heading)) {
            if (!hiveSideInitialized) {
                mirroredHive = y > MID_FIELD;
                hiveSideInitialized = true;
            } else if (y > MID_FIELD + hysteresis) {
                mirroredHive = true;
            } else if (y < MID_FIELD - hysteresis) {
                mirroredHive = false;
            }
        }
        double targetY = mirroredHive ? FIELD_SIZE - Y_HIVE : Y_HIVE;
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
            resetAutoSmoothing();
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
        rawAutoAngleRad = commandedAngle;
        commandAngle(smoothAutoAngle(commandedAngle));
        targetWithinTravel = reachable;
        status = reachable ? "Aiming at target" : "Target outside travel; clamped";
        return reachable;
    }

    public void read() {
        // Positional servo; no turret angle sensor is installed.
    }

    public void write() {
        if (hasCommand) {
            // setPosition configures the pulse before the SDK enables PWM.
            // Enabling first can trigger SERVO_NOT_CONFIG_BEFORE_ENABLED on the Hub.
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
        telemetry.addData("Turret raw auto target (deg)", getAutoTargetAngleDeg());
        telemetry.addData("Turret command (deg)", Math.toDegrees(lastCommandedAngle));
        telemetry.addData("Turret target within travel", targetWithinTravel);
        telemetry.addData("Turret range settings valid", rangeValid);
        telemetry.addData("Turret min angle (deg)", getMinAngleDeg());
        telemetry.addData("Turret max angle (deg)", getMaxAngleDeg());
        telemetry.addData("Turret servo at min", servoAtMin);
        telemetry.addData("Turret servo at max", servoAtMax);
        telemetry.addData("Turret servo command", getServoPosition());
        telemetry.addData("Turret PWM enabled", isPwmEnabled());
    }

    private void commandAngle(double angle) {
        double fraction = (angle - minAngle) / (maxAngle - minAngle);
        double position = servoAtMin + fraction * (servoAtMax - servoAtMin);
        double deadband = Double.isFinite(servoDeadbandDeg)
                ? Math.toRadians(Math.max(0.0, servoDeadbandDeg)) : 0.0;
        if (!hasCommand || Math.abs(angle - lastCommandedAngle) > deadband) {
            servoPos = position;
            lastCommandedAngle = angle;
        }
        hasCommand = true;
    }

    private double smoothAutoAngle(double targetAngle) {
        long now = System.nanoTime();
        double dt = previousAutoTimeNs == 0 ? 0.02
                : Math.max(0.0, Math.min(0.1, (now - previousAutoTimeNs) / 1e9));
        if (previousAutoTimeNs == 0) {
            filteredAutoAngleRad = lastCommandedAngle;
        }
        previousAutoTimeNs = now;

        double timeConstant = TurretConstant.autoSmoothingTimeSec;
        if (!Double.isFinite(timeConstant) || timeConstant <= 0.0) {
            filteredAutoAngleRad = targetAngle;
        } else {
            double alpha = 1.0 - Math.exp(-dt / timeConstant);
            // Accumulate even changes smaller than the servo deadband, so
            // smoothing cannot get stuck short of a stationary target.
            filteredAutoAngleRad += alpha * (targetAngle - filteredAutoAngleRad);
        }
        filteredAutoAngleRad = Math.max(minAngle, Math.min(maxAngle, filteredAutoAngleRad));
        return filteredAutoAngleRad;
    }

    private void resetAutoSmoothing() {
        previousAutoTimeNs = 0;
        filteredAutoAngleRad = lastCommandedAngle;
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
