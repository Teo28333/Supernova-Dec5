package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Intake_SS {

    private boolean isIntaking = false;
    private boolean isTransferring = false;
    private boolean isOuttaking = false;

    //naming
    private final DcMotorEx intake1;
    private final DcMotorEx intake2;
    private final Servo gate;
    private final Telemetry telemetry;

    //Intake Speed
    private double firstMotorPow;
    private double secondMotorPow;


   //Gate Pose
    private double closeGatePos = 0.5;
    private double openGatePose = 1.0;

    private double gatePos = closeGatePos;

    //constructor
    public Intake_SS(HardwareMap hwm, Telemetry telemetry,
                     String intake1Name, String intake2Name, String gateName) {
        this.telemetry = telemetry;
        intake1 = hwm.get(DcMotorEx.class, intake1Name);
        intake2 = hwm.get(DcMotorEx.class, intake2Name);
        gate = hwm.get(Servo.class, gateName);

        intake1.setDirection(DcMotorSimple.Direction.REVERSE);
        intake2.setDirection(DcMotorSimple.Direction.FORWARD);
    }



    public void read() {
        //TODO add sensor
    }

    public void write() {
        intake1.setPower(firstMotorPow);
        intake2.setPower(secondMotorPow);
        gate.setPosition(gatePos);
    }

    public void telemetry() {
        telemetry.addData("Gate position", gatePos);
        telemetry.addData("is Intaking",isIntaking);
        telemetry.addData("is Transfering",isTransferring);
    }

    public void update() {
        read();
        write();
        telemetry();
    }

    public void intakeCMD() {
        isIntaking = true;
        isTransferring = false;
        isOuttaking = false;
        gatePos = closeGatePos;
        firstMotorPow = 1.0;
        secondMotorPow = 0.8;
    }

    public void outtakeCMD() {
        isIntaking = false;
        isTransferring = false;
        isOuttaking = true;
        gatePos = openGatePose;
        firstMotorPow = -1.0;
        secondMotorPow = -1.0;
    }

    public void transferCMD() {
        isIntaking = false;
        isTransferring = true;
        isOuttaking = false;
        gatePos = openGatePose;
        firstMotorPow = 0.9;
        secondMotorPow = 0.9;
    }

    public void stop() {
        isIntaking = false;
        isTransferring = false;
        isOuttaking = false;
        firstMotorPow = 0.0;
        secondMotorPow = 0.0;
    }

}
