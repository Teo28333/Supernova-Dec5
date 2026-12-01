package org.firstinspires.ftc.teamcode.opmode.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.subsystem.Flower_SS;
import org.firstinspires.ftc.teamcode.subsystem.Intake_SS;
import org.firstinspires.ftc.teamcode.subsystem.Shooter_SS;
import org.firstinspires.ftc.teamcode.subsystem.Turret_SS;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.LinkedHashMap;
import java.util.Map;

@TeleOp
public class TestTeleOp extends OpMode {
    private final Map<LynxModule, LynxModule.BulkCachingMode> hubCacheModes = new LinkedHashMap<>();
    private Follower follower;
    private DcMotorEx intakeMotor;
    private Intake_SS intake_ss;
    private Shooter_SS shooter_ss;
    private Turret_SS turret_ss;
    private Flower_SS flower_ss;
    private boolean flowerDown;
    private boolean previousDpadDown;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hubCacheModes.putIfAbsent(hub, hub.getBulkCachingMode());
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(10.5, 10.5, Math.toRadians(0)));
        intake_ss = new Intake_SS(hardwareMap, telemetry, "iMotor", "tMotor", "gServo");
        shooter_ss = new Shooter_SS(hardwareMap, telemetry, "sMotor", "hServo");
        turret_ss = new Turret_SS(hardwareMap, telemetry, "tServo");
        flower_ss = new Flower_SS(
                hardwareMap.get(Servo.class, "fServoR"),
                hardwareMap.get(Servo.class, "fServoL"));
        flowerDown = false;
        flower_ss.upFlower();
    }

    @Override
    public void start() {
        clearBulkCaches();
        turret_ss.start();
        flowerDown = false;
        previousDpadDown = gamepad1.dpad_down;
        flower_ss.upFlower();
    }

    @Override
    public void loop() {
        // One fresh bulk snapshot per Hub for this control loop's motor reads.
        clearBulkCaches();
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

        boolean dpadDown = gamepad1.dpad_down;
        if (dpadDown && !previousDpadDown) {
            flowerDown = !flowerDown;
            if (flowerDown) {
                flower_ss.downFlower();
            } else {
                flower_ss.upFlower();
            }
        }
        previousDpadDown = dpadDown;


        follower.update();
        Pose shooterPose = follower.pose();
        turret_ss.autoPoseCMD(shooterPose.x(), shooterPose.y(), shooterPose.heading());
        turret_ss.update();
        shooter_ss.update(shooterPose.x(), shooterPose.y(), shooterPose.heading());

        Pose robotPose = follower.pose(); // returns a Pose object
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
        telemetry.addData("Flower position", flowerDown ? "Down" : "Up");
        telemetry.update();
    }

    private void clearBulkCaches() {
        for (LynxModule hub : hubCacheModes.keySet()) {
            hub.clearBulkCache();
        }
    }

    @Override
    public void stop() {
        for (Map.Entry<LynxModule, LynxModule.BulkCachingMode> entry : hubCacheModes.entrySet()) {
            entry.getKey().clearBulkCache();
            entry.getKey().setBulkCachingMode(entry.getValue());
        }
        hubCacheModes.clear();
    }

}
