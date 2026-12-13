package org.firstinspires.ftc.teamcode.Auto_Test;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@Autonomous
public class Locate_Test_1214 extends LinearOpMode {
    //硬體
    DcMotor FL,FR,BL,BR;
    GoBildaPinpointDriver odo;
    //參數
    double target_X,target_Y,target_H;
    double X,Y,Z;
    double kp_drive=1.0 ,kp_turn=1.0;
    double tolerance = 2.0;
    boolean stateFinal = false;
    //初始化
    private void init_hardware(){
       FL=hardwareMap.get(DcMotor.class,"FL");
       FR=hardwareMap.get(DcMotor.class,"FR");
       BL=hardwareMap.get(DcMotor.class,"BL");
       BR=hardwareMap.get(DcMotor.class,"BR");
       FR.setDirection(DcMotor.Direction.REVERSE);
       BR.setDirection(DcMotor.Direction.REVERSE);
       for(DcMotor m :new DcMotor[]{FL,FR,BL,BR}){
           m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
           m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
       }
    }
    private void init_Pinpoint(){
        odo=hardwareMap.get(GoBildaPinpointDriver.class,"odo");
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setOffsets(-84.0,-168.0, DistanceUnit.MM);
        odo.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );
        reset();
    }
    private void reset(){
        odo.resetPosAndIMU();
        sleep(300);
    }
    //運算程式
    private void odo_Math(){
        odo.update();
        Pose2D pose2D = odo.getPosition();
        X=pose2D.getX(DistanceUnit.INCH);
        Y= pose2D.getY(DistanceUnit.INCH);
        Z=pose2D.getHeading(AngleUnit.DEGREES);

    }
    enum step{
        step1,
        step2,
        go_back
    }
    //步驟執行程式
    private void step1(){
        stateFinal = false;
        //目標
        target_X=60;
        target_Y=60;
        target_H=0;
        double dx = (target_X-X),dy=(target_Y-Y),eh = (target_H-Z);
        double distance_to_target = Math.hypot(dx,dy);
        double angle_to_target = Math.atan2(dy,dx);
        double angle_telemetry = Math.toDegrees(angle_to_target)-Z; //目前轉向角
        //計算
        eh = Math.atan2(Math.sin(eh), Math.cos(eh));
        double forward = dx * Math.cos(angle_to_target) + dy * Math.sin(angle_to_target);
        double strafe  = -dx * Math.sin(angle_to_target) + dy * Math.cos(angle_to_target);
        //誤差調整
        double fwdPower = Range.clip(kp_drive * forward, -0.5, 0.5);
        double strPower = Range.clip(kp_drive * strafe, -0.5, 0.5);
        double turnPower = Range.clip(kp_turn * eh, -0.3, 0.3);
        //輸出
        double fl = fwdPower + strPower + turnPower;
        double fr = fwdPower - strPower - turnPower;
        double bl = fwdPower - strPower + turnPower;
        double br = fwdPower + strPower - turnPower;
        BR.setPower(br);
        BL.setPower(bl);
        FR.setPower(fr);
        FL.setPower(fl);
        if(distance_to_target < tolerance){
            telemetry.addLine("第一步結束");
            telemetry.update();
            stateFinal = true ;

        }
    }
    private void step2 (){
        stateFinal = false;
        //目標
        target_X=0;
        target_Y=0;
        target_H=20;
        double dx = (target_X-X),dy=(target_Y-Y),eh = (target_H-Z);
        double distance_to_target = Math.hypot(dx,dy);
        double angle_to_target = Math.atan2(dy,dx);
        double angle_telemetry = Math.toDegrees(angle_to_target)-Z; //目前轉向角
        //計算
        eh = Math.atan2(Math.sin(eh), Math.cos(eh));
        double forward = dx * Math.cos(angle_to_target) + dy * Math.sin(angle_to_target);
        double strafe  = -dx * Math.sin(angle_to_target) + dy * Math.cos(angle_to_target);
        //誤差調整
        double fwdPower = Range.clip(kp_drive * forward, -0.5, 0.5);
        double strPower = Range.clip(kp_drive * strafe, -0.5, 0.5);
        double turnPower = Range.clip(kp_turn * eh, -0.3, 0.3);
        //輸出
        double fl = fwdPower + strPower + turnPower;
        double fr = fwdPower - strPower - turnPower;
        double bl = fwdPower - strPower + turnPower;
        double br = fwdPower + strPower - turnPower;
        BR.setPower(br);
        BL.setPower(bl);
        FR.setPower(fr);
        FL.setPower(fl);
        if(distance_to_target < tolerance){
            telemetry.addLine("第二步結束");
            telemetry.update();
            stateFinal = true ;
        }
    }


    @Override
    public void runOpMode(){
        init_hardware();
        init_Pinpoint();
        step currentStep = step.step1;
        while(opModeIsActive()){
            switch(currentStep) {
                case step1:
                    odo_Math();
                    step1();
                    if(stateFinal){
                        currentStep = step.step2;
                    }
                    break;
                case step2 :
                    odo_Math();
                    step2();
                    if(stateFinal){
                        currentStep = step.go_back;
                    }
                    break;
                case go_back:
                    telemetry.addLine("Your robot has completely done an Autonomus");
                    telemetry.addLine("Just press 'a' to end this program");
                    telemetry.update();
                    if(gamepad1.aWasPressed()) break;
                default:
                    telemetry.addLine("程式結束");
                    telemetry.update();
            }
        }
    }
}
