package org.firstinspires.ftc.teamcode.subsystem.constant;

import com.bylazar.configurables.annotations.Configurable;

/** Mounting calibration for stationary hive aiming; distances are in inches. */
@Configurable
public class TurretConstant {
    /** Measured turret angles at the two calibrated servo endpoints, in degrees. */
    public static volatile double minAngleDeg = -270.0;
    public static volatile double maxAngleDeg = 270.0;
    /** Normalized servo positions at minAngleDeg and maxAngleDeg, respectively. */
    public static volatile double servoAtMin = 0.0;
    public static volatile double servoAtMax = 1.0;

    public static double turretOffsetX = 1.0;
    public static double turretOffsetY = 0.0;
    /** Add 180 if the centered turret points backward instead of forward. */
    public static double headingOffsetDeg = 0.0;
    /** Set true if increasing servo position rotates the turret clockwise. */
    public static boolean reverseServo = true;
    /** Ignore commanded turret-angle changes smaller than this many degrees. */
    public static double servoDeadbandDeg = 0.05;
    /** Automatic aim smoothing time constant in seconds; 0 disables smoothing. */
    public static double autoSmoothingTimeSec = 0.0;
    /** Prevent noisy y readings from alternating hive targets around midfield. */
    public static double hiveSwitchHysteresisInches = 2.0;
}
