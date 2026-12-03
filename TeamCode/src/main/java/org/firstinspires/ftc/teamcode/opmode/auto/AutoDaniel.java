package org.firstinspires.ftc.teamcode.opmode.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystem.Intake_SS;
import org.firstinspires.ftc.teamcode.subsystem.Shooter_SS;

public abstract class AutoDaniel extends OpMode {

    //cases
    private static final int START = 0;
    private static final int PICKUP_FIRST = 1;
    private static final int MOVE_TO_SHOT = 2;
    private static final int PREPARE_INTAKE = 3;
    private static final int PICKUP_SECOND = 4;
    private static final int PARK_AND_SHOOT = 5;
    private static final int DONE = 6;
    private static final int INITIAL_SHOT = 7;

    //time constants
    private static final double TRANSFER_DURATION_SECONDS = 1.0;

    private Follower follower;
    private Intake_SS intake;
    private Shooter_SS shooter;
    private AutoPath paths;
    private int pathState;
    private boolean stateStarted;
    private boolean pathStarted;
    private boolean parkArrivalTransfer;
    private final ElapsedTime transferTimer = new ElapsedTime();

    /** Select the mirrored field side before FTC calls init(). */
    protected boolean isMirrored() {
        return false;
    }

    @Override
    public void init() {
        paths = new AutoPath(isMirrored());
        follower = Constants.create(hardwareMap);
        intake = new Intake_SS(hardwareMap, telemetry, "intake1", "intake2", "gate");
        shooter = new Shooter_SS(hardwareMap, telemetry, "sMotor", "sServo");
        follower.setPose(paths.start);
        follower.update();
        setPathState(START);
    }

    @Override
    public void start() {
        setPathState(INITIAL_SHOT);
    }

    private void setPathState(int newState) {
        pathState = newState;
        stateStarted = false;
        pathStarted = false;
        parkArrivalTransfer = false;
    }

    private void follow(Path path) {
        follower.follow(path);
        stateStarted = true;
        pathStarted = true;
    }


    private void autonomousPathUpdate() {
        switch (pathState) {
            case INITIAL_SHOT:
                if (!stateStarted && shooter.isAtTarget()) {
                    intake.transferCMD();
                    transferTimer.reset();
                    stateStarted = true;
                } else if (stateStarted && transferTimer.seconds() >= TRANSFER_DURATION_SECONDS) {
                    intake.stop();
                    setPathState(PICKUP_FIRST);
                }
                break;

            case PICKUP_FIRST:
                if (!stateStarted) {
                    intake.intakeCMD();
                    follow(paths.fleur1());
                } else if (!follower.isBusy()) {
                    intake.stop();
                    setPathState(MOVE_TO_SHOT);
                }
                break;

            case MOVE_TO_SHOT:
                if (!stateStarted) {
                    intake.transferCMD();
                    transferTimer.reset();
                    stateStarted = true;
                } else if (!pathStarted && transferTimer.seconds() >= TRANSFER_DURATION_SECONDS) {
                    follow(paths.fleur2Shot());
                } else if (pathStarted && !follower.isBusy()) {
                    intake.stop();
                    setPathState(PREPARE_INTAKE);
                }
                break;

            case PREPARE_INTAKE:
                if (!stateStarted) {
                    follow(paths.intakePrep());
                } else if (!follower.isBusy()) {
                    setPathState(PICKUP_SECOND);
                }
                break;

            case PICKUP_SECOND:
                if (!stateStarted) {
                    intake.intakeCMD();
                    follow(paths.intake());
                } else if (!follower.isBusy()) {
                    intake.stop();
                    setPathState(PARK_AND_SHOOT);
                }
                break;

            case PARK_AND_SHOOT:
                if (!stateStarted) {
                    intake.transferCMD();
                    transferTimer.reset();
                    stateStarted = true;
                } else if (parkArrivalTransfer) {
                    if (transferTimer.seconds() >= TRANSFER_DURATION_SECONDS) {
                        intake.stop();
                        setPathState(DONE);
                    }
                } else if (!pathStarted && transferTimer.seconds() >= TRANSFER_DURATION_SECONDS) {
                    follow(paths.parkShoot());
                } else if (pathStarted && !follower.isBusy()) {
                    intake.transferCMD();
                    transferTimer.reset();
                    parkArrivalTransfer = true;
                }
                break;

            case DONE:
                intake.stop();
                follower.stop();
                break;

            default:
                // START is intentionally idle until the driver presses Start.
                break;
        }
    }

    @Override
    public void loop() {
        follower.update();
        Pose pose = follower.pose();
        shooter.update(pose.x(), pose.y(), pose.heading());
        intake.update();
        autonomousPathUpdate();

        telemetry.addData("Auto state", pathState);
        telemetry.addData("Follower busy", follower.isBusy());
        telemetry.addData("X", pose.x());
        telemetry.addData("Y", pose.y());
        telemetry.addData("Heading (deg)", Math.toDegrees(pose.heading()));
        telemetry.update();
    }

    @Override
    public void stop() {
        intake.stop();
        intake.update();
        follower.stop();
    }
}
