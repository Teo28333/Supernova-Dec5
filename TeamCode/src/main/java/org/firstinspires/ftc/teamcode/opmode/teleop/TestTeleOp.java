package org.firstinspires.ftc.teamcode.opmode.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.teamcode.subsystem.Intake_SS;
import org.firstinspires.ftc.teamcode.subsystem.Shooter_SS;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp
public class TestTeleOp extends OpMode {
    private static final double TURRET_POSITION = 0.5;

    private Follower follower;
    private DcMotorEx intakeMotor;
    private Intake_SS intake_ss;
    private Shooter_SS shooter_ss;
    private ServoImplEx turretServo;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(10.5, 10.5, Math.toRadians(90)));
        intake_ss = new Intake_SS(hardwareMap, telemetry, "iMotor", "tMotor", "gServo");
        shooter_ss = new Shooter_SS(hardwareMap, telemetry, "sMotor", "hServo");
        turretServo = hardwareMap.get(ServoImplEx.class, "tServo");
        turretServo.setPwmRange(new PwmControl.PwmRange(500, 2500));
        lockTurret();
    }

    @Override
    public void start() {
        lockTurret();
    }

    @Override
    public void loop() {
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading()
        );

        follower.manual(powers);

        // relocalise button
        if (gamepad1.startWasPressed()) {
            Pose cornerPose = new Pose(10.5, 10.5, Math.toRadians(90));
            follower.setPose(cornerPose); // overrides our pose
        }

        if (gamepad1.right_bumper) {
            intake_ss.intakeCMD();
        } else if (gamepad1.circle) {
            intake_ss.outtakeCMD();
        } else if (gamepad1.left_bumper) {
            intake_ss.transferCMD();
        } else {
            intake_ss.stop();
        }
        intake_ss.update();


        follower.update();
        Pose shooterPose = follower.pose();
        lockTurret();
        shooter_ss.update(shooterPose.x(), shooterPose.y(), shooterPose.heading());

        Pose robotPose = follower.pose(); // returns a Pose object
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
        telemetry.update();
    }

    private void lockTurret() {
        turretServo.setPwmEnable();
        turretServo.setPosition(TURRET_POSITION);
    }
}
