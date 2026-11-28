package org.firstinspires.ftc.teamcode.subsystem.constant;

import com.bylazar.configurables.annotations.Configurable;

/** Mounting calibration for stationary hive aiming; distances are in inches. */
@Configurable
public class TurretConstant {
    public static double turretOffsetX = 1.0;
    public static double turretOffsetY = 0.0;
    /** Add 180 if the centered turret points backward instead of forward. */
    public static double headingOffsetDeg = 0.0;
    /** Set true if increasing servo position rotates the turret clockwise. */
    public static boolean reverseServo = true;
    public static double servoDeadband = 0.000;
}
