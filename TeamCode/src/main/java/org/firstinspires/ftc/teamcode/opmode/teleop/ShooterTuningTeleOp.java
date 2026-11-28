package org.firstinspires.ftc.teamcode.opmode.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystem.Flower_SS;
import org.firstinspires.ftc.teamcode.subsystem.Intake_SS;
import org.firstinspires.ftc.teamcode.subsystem.Shooter_SS;

/** Select Shooter Tuning, press START, then edit these values in Panels Configurables. */
@Configurable
@TeleOp(name = "Shooter Tuning", group = "Tuning")
public class ShooterTuningTeleOp extends OpMode {
    /** Motor RPM; zero stops the shooter. Matches Shooter_SS's 28 ticks per revolution. */
    public static volatile double targetRPM = 1600;
    /** Normalized servo position, from 0.0 to 1.0 (not degrees). */
    public static volatile double hoodPosition = 0.16;
    /** Match the robot configuration in Panels before pressing INIT. */
    public static volatile String turretServoName = "tServo";
    public static volatile String flowerServoRName = "fServoR";
    public static volatile String flowerServoLName = "fServoL";

    private static final double TURRET_POSITION = 0.5;

    private Shooter_SS shooter;
    private TelemetryManager panelsTelemetry;
    private Follower follower;
    private Intake_SS intake;
    private ServoImplEx turretServo;
    private Flower_SS flower;
    private boolean flowerDown;
    private boolean previousDpadDown;

    @Override
    public void init() {
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        shooter = new Shooter_SS(hardwareMap, telemetry, "sMotor", "hServo");
        shooter.stop();

        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(10.5, 10.5, Math.toRadians(90.0)));
        follower.stop();
        intake = new Intake_SS(hardwareMap, telemetry, "iMotor", "tMotor", "gServo");
        intake.stop();
        intake.write();
        turretServo = hardwareMap.get(ServoImplEx.class, turretServoName);
        turretServo.setPwmRange(new PwmControl.PwmRange(500, 2500));
        lockTurret();
        flower = new Flower_SS(
                hardwareMap.get(Servo.class, flowerServoRName),
                hardwareMap.get(Servo.class, flowerServoLName));
        flowerDown = false;
        flower.upFlower();
        init_loop();
    }

    @Override
    public void init_loop() {
        follower.update();
        panelsTelemetry.addLine("Press START, then edit targetRPM and hoodPosition in Panels.");
        panelsTelemetry.addLine("Shooter PIDF gains: ShooterConstant in Panels.");
        panelsTelemetry.addLine("Drive: sticks | Intake: RB | Outtake: circle | Transfer: LB");
        panelsTelemetry.addLine("D-pad down: toggle flower down/up");
        panelsTelemetry.addLine("Turret locked at 0.5");
        panelsTelemetry.addLine("START button: reset pose to (10.5, 10.5, 90 deg)");
        panelsTelemetry.addData("Target RPM", targetRPM);
        panelsTelemetry.addData("Hood position (0-1)", hoodPosition);
        panelsTelemetry.addData("Flower position", flowerDown ? "Down" : "Up");
        panelsTelemetry.update(telemetry);
    }

    @Override
    public void start() {
        lockTurret();
        flowerDown = false;
        // A button held before START needs a release and another press to toggle.
        previousDpadDown = gamepad1.dpad_down;
        flower.upFlower();
    }

    @Override
    public void loop() {
        if (gamepad1.startWasPressed()) {
            follower.setPose(new Pose(10.5, 10.5, Math.toRadians(90.0)));
        }

        follower.manual(ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading()
        ));
        follower.update();
        Pose pose = follower.pose();
        lockTurret();

        if (gamepad1.right_bumper) {
            intake.intakeCMD();
        } else if (gamepad1.circle) {
            intake.outtakeCMD();
        } else if (gamepad1.left_bumper) {
            intake.transferCMD();
        } else {
            intake.stop();
        }
        intake.update();

        boolean dpadDown = gamepad1.dpad_down;
        if (dpadDown && !previousDpadDown) {
            flowerDown = !flowerDown;
            if (flowerDown) {
                flower.downFlower();
            } else {
                flower.upFlower();
            }
        }
        previousDpadDown = dpadDown;

        shooter.updateManual(targetRPM, hoodPosition);
        panelsTelemetry.addData("Target RPM", shooter.getTargetRPM());
        panelsTelemetry.addData("Measured RPM", shooter.getCurrentRPM());
        panelsTelemetry.addData("RPM error", shooter.getTargetRPM() - shooter.getCurrentRPM());
        panelsTelemetry.addData("Hood position (0-1)", shooter.getHoodPosition());
        panelsTelemetry.addData("Robot X", pose.x());
        panelsTelemetry.addData("Robot Y", pose.y());
        panelsTelemetry.addData("Robot heading (deg)", Math.toDegrees(pose.heading()));
        panelsTelemetry.addData("Turret servo position", turretServo.getPosition());
        panelsTelemetry.addData("Flower position", flowerDown ? "Down" : "Up");
        panelsTelemetry.update(telemetry);
    }

    private void lockTurret() {
        turretServo.setPwmEnable();
        turretServo.setPosition(TURRET_POSITION);
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop();
        }
        if (shooter != null) {
            shooter.stop();
        }
        if (intake != null) {
            intake.stop();
            intake.write();
        }
    }
}
