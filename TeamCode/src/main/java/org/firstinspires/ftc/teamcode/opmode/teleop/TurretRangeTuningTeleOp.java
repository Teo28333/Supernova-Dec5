package org.firstinspires.ftc.teamcode.opmode.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystem.Turret_SS;
import org.firstinspires.ftc.teamcode.subsystem.constant.TurretConstant;

/** Tune the turret's angular calibration and servo endpoints without running other mechanisms. */
@Configurable
@TeleOp(name = "Turret Range Tuning", group = "Tuning")
public class TurretRangeTuningTeleOp extends OpMode {
    /** Match the robot configuration before pressing INIT. */
    public static volatile String turretServoName = "tServo";
    /** Normalized servo position, from 0.0 to 1.0. */
    public static volatile double manualPosition = 0.5;

    private Turret_SS turret;
    private TelemetryManager panelsTelemetry;
    private String selection = "Manual position";
    private double requestedPosition;
    private boolean commandAccepted;

    @Override
    public void init() {
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        turret = new Turret_SS(hardwareMap, telemetry, turretServoName);
        requestedPosition = manualPosition;
        init_loop();
    }

    @Override
    public void init_loop() {
        panelsTelemetry.addLine("Press START to apply turret positions.");
        panelsTelemetry.addLine("Panels: TurretConstant minAngleDeg/maxAngleDeg are measured degrees.");
        panelsTelemetry.addLine("TurretConstant servoAtMin/servoAtMax and manualPosition use 0-1.");
        panelsTelemetry.addLine("Hold D-pad left: MIN | Hold right: MAX | Release: manualPosition");
        sendTelemetry();
    }

    @Override
    public void start() {
        applyCommand();
    }

    @Override
    public void loop() {
        applyCommand();
    }

    private void applyCommand() {
        if (gamepad1.dpad_left) {
            selection = "Minimum endpoint";
            requestedPosition = TurretConstant.servoAtMin;
        } else if (gamepad1.dpad_right) {
            selection = "Maximum endpoint";
            requestedPosition = TurretConstant.servoAtMax;
        } else {
            selection = "Manual position";
            requestedPosition = manualPosition;
        }

        commandAccepted = turret.manualPoseCMD(requestedPosition);
        turret.update();
        sendTelemetry();
    }

    private void sendTelemetry() {
        panelsTelemetry.addData("Selection", selection);
        panelsTelemetry.addData("Requested servo position (0-1)", requestedPosition);
        panelsTelemetry.addData("Panels manualPosition (0-1)", manualPosition);
        panelsTelemetry.addData("Servo command (0-1)", turret.getServoPosition());
        panelsTelemetry.addData("Command angle (deg)", turret.getCommandedAngleDeg());
        panelsTelemetry.addData("Applied minimum angle (deg)", turret.getMinAngleDeg());
        panelsTelemetry.addData("Applied maximum angle (deg)", turret.getMaxAngleDeg());
        panelsTelemetry.addData("Applied servoAtMin (0-1)", turret.getServoAtMin());
        panelsTelemetry.addData("Applied servoAtMax (0-1)", turret.getServoAtMax());
        panelsTelemetry.addData("Configured range valid", turret.isRangeValid());
        panelsTelemetry.addData("Command accepted", commandAccepted);
        panelsTelemetry.addData("Turret status", turret.getStatus());
        panelsTelemetry.addData("PWM enabled", turret.isPwmEnabled());
        panelsTelemetry.update(telemetry);
    }
}
