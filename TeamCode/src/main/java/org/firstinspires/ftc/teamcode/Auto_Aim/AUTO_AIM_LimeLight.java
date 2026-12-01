package org.firstinspires.ftc.teamcode.Auto_Aim;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;

@TeleOp
public class AUTO_AIM_LimeLight extends LinearOpMode {
    DcMotor FL,FR,BL,BR;
    DcMotor turret;
    GoBildaPinpointDriver pinpointDriver;
    Limelight3A Camera ;
    double x=66,y=-42,heading=0; //*場座標制
    private final Position cameraPosition = new Position(DistanceUnit.INCH, 0, 0, 0, 0);
    // ===== 砲台PD參數 (goBILDA 312RPM, 537.7 TPR, 齒輪比 5.0)、場地Hive參數(X=60,Y=60) =====
    final double TicksPerRevolution = 537.7; ///馬達TPR
    final double GearRatio = 5.0; ///齒輪比
    final double TICKS_PER_DEGREE = TicksPerRevolution * GearRatio / 360; ///PID公式解
    final double MIN_ANGLE = -170 ; ///
    final double MAX_ANGLE = 170 ; ///
    // =====場地參數=====
    final double GOAL1_Y= 60.0, GOAL1_X = 60.0; ///hive目標座標
    final double GOAL2_Y= 80.0, GOAL2_X = 60.0; ///
    final double target_Id1 = 40 ,target_Id2 = 44; //***
    double ID_Code = 0 , tx = 0 , ty = 0; //***
    int Aim_Mode =0;
    double kP = 0.025;  ///
    double kI = 0.0; ///
    double kD = 0.0015;///
    double targetTurretAngle = 0.0;///
    double currentTurretAngle = 0.0;///
    double lastError = 0.0;///
    ElapsedTime pidTimer = new ElapsedTime();

    private void init_turret(){
        //TODO:初始化旋轉馬達
        turret = hardwareMap.get(DcMotor.class, "turret");
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);//Using的話會跟內建PID打架
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        //turret.setDirection(DcMotor.Direction.REVERSE);
        pidTimer.reset();
    }
    private void init_LimeLight(){
        Camera=hardwareMap.get(Limelight3A.class,"Camera");
        Camera.setPollRateHz(100);
        Camera.pipelineSwitch(0);

        Camera.start();
    }
    // 假設相機鏡頭距離砲台旋轉中心的半徑為 R 英吋（若幾乎在軸心上可設為 0）
    final double TURRET_CAMERA_RADIUS_INCH = 1.0;

    private void updateOdoWithVision() {
        // 1. 告訴 Limelight 相機目前在場地上的真實朝向（底盤角度 + 砲台角度）
        double cameraFieldYaw = heading + currentTurretAngle;
        Camera.updateRobotOrientation(cameraFieldYaw);

        LLResult result = Camera.getLatestResult();
        // 2. 只要看到 Hive 上四顆 Tag 中的任一顆，result.isValid() 就會是 true
        if (result != null && result.isValid()) {
            Pose3D mt2Pose = result.getBotpose_MT2();
            if (mt2Pose != null && result.getFiducialResults().size() > 0) {
                // Limelight Pose3D 預設單位是「公尺」，乘以 39.3701 轉成你程式用的「英吋」
                double camX = mt2Pose.getPosition().x * 39.3701;
                double camY = mt2Pose.getPosition().y * 39.3701;

                // 若相機有偏離旋轉中心，扣掉偏心向量還原成車體中心座標
                double rad = Math.toRadians(cameraFieldYaw);
                double robotX = camX - TURRET_CAMERA_RADIUS_INCH * Math.cos(rad);
                double robotY = camY - TURRET_CAMERA_RADIUS_INCH * Math.sin(rad);

                // 3. 用視覺絕對座標校正 Pinpoint Odometry（保留 Pinpoint 原本精準的 heading）
                pinpointDriver.setPosition(new Pose2D(DistanceUnit.INCH, robotX, robotY, AngleUnit.DEGREES, heading));
                x = robotX;
                y = robotY;
            }
        }
    }

    public void init (HardwareMap hwM){
        FL=hwM.get(DcMotor.class,"FL");
        FR=hwM.get(DcMotor.class,"FR");
        BL=hwM.get(DcMotor.class,"BL");
        BR=hwM.get(DcMotor.class,"BR");

        FR.setDirection(DcMotorSimple.Direction.REVERSE);
        BR.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public void reset(){
        pinpointDriver.resetPosAndIMU();
        sleep(300);
    }

    public void init_odo(){
        pinpointDriver=hardwareMap.get(GoBildaPinpointDriver.class,"pinpoint");
        pinpointDriver.setOffsets(0,0, DistanceUnit.INCH);
        pinpointDriver.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpointDriver.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );
        reset();
        pinpointDriver.setPosition(new Pose2D(DistanceUnit.INCH,0,0,AngleUnit.DEGREES,0));

    }

    public void Math_Odo(){
        pinpointDriver.update();
        Pose2D pose2D = pinpointDriver.getPosition();
        x=pose2D.getX(DistanceUnit.INCH);
        y=pose2D.getY(DistanceUnit.INCH);
        heading=pose2D.getHeading(AngleUnit.DEGREES);
    }

    public void drive(){
        double y = -gamepad1.left_stick_y; // 前後運動 (搖桿推前為負值，故加負號)
        double x = gamepad1.left_stick_x;  // 左右平移
        double rx = gamepad1.right_stick_x; // 原地旋轉

        // 結合 Math_Odo() 的 heading 做絕對座標轉換
        double botHeading = Math.toRadians(heading);
        double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
        double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

        rotX = rotX * 1.1; // 乘以1.1修正麥克納姆輪側滑損耗

        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1.0);
        double frontLeftPower  = (rotY + rotX + rx) / denominator;
        double backLeftPower   = (rotY - rotX + rx) / denominator;
        double frontRightPower = (rotY - rotX - rx) / denominator;
        double backRightPower  = (rotY + rotX - rx) / denominator;

        FL.setPower(frontLeftPower);
        BL.setPower(backLeftPower);
        FR.setPower(frontRightPower);
        BR.setPower(backRightPower);
    }
    private void turret_PD (double targetDeg){
        // 1. 軟限位保護：防止目標角度超出機構範圍
        targetDeg = Math.max(MIN_ANGLE, Math.min(MAX_ANGLE, targetDeg));

        // 2. 計算目前角度與 dt
        currentTurretAngle = turret.getCurrentPosition() / TICKS_PER_DEGREE; //
        double dt = pidTimer.seconds();
        pidTimer.reset();
        if (dt <= 0) return;

        // 3. PD 運算
        double error = targetDeg - currentTurretAngle;
        double derivative = (error - lastError) / dt;
        lastError = error;

        double power = (kP * error) + (kD * derivative);  //*Output = P + D

        // 4. 限制輸出電力在 [-1.0, 1.0]
        power = Math.max(-1.0, Math.min(1.0, power));
        turret.setPower(power);
    }
    private double calcTurretTarget() {
        if(Aim_Mode == 1) {
            // 場地座標系下，車子指向目標的角度
            double fieldAngle = Math.toDegrees(Math.atan2(GOAL1_Y - y, GOAL1_X - x));
            // 扣掉車頭朝向，得到砲台相對車身的角度
            double rel = fieldAngle - heading;
            // 正規化到 [-180, 180]
            while (rel > 180) rel -= 360;
            while (rel < -180) rel += 360;
            return rel;
        }
        if(Aim_Mode == 2){
            // 場地座標系下，車子指向目標的角度
            double fieldAngle = Math.toDegrees(Math.atan2(GOAL2_Y - y, GOAL2_X - x));
            // 扣掉車頭朝向，得到砲台相對車身的角度
            double rel = fieldAngle - heading;
            // 正規化到 [-180, 180]
            while (rel > 180) rel -= 360;
            while (rel < -180) rel += 360;
            return rel;
        }
        return 0;
    }
    private void AimMode_Logic(){
        if(y>60){
            Aim_Mode = 1; //瞄準靠近Park的Hive
        }
        if(y<60){
            Aim_Mode = 2; //遠離的
        }
    }

    @Override
    public void runOpMode(){
        init(hardwareMap);
        init_odo();
        init_turret();
        init_LimeLight();
        waitForStart();
        pidTimer.reset();
        while(opModeIsActive()){
            Math_Odo();
            updateOdoWithVision();
            drive();
            AimMode_Logic();
            targetTurretAngle = calcTurretTarget();
            turret_PD(targetTurretAngle);

            telemetry.addData("Aim Mode","%.1f", Aim_Mode);
            telemetry.addData("X / Y / H", "%.1f, %.1f, %.1f", x, y, heading);
            telemetry.addData("Target Angle","%.2f",targetTurretAngle);
            telemetry.addData("Current Angle","%.2f",currentTurretAngle);
            telemetry.addData("Error", "%.2f", targetTurretAngle - currentTurretAngle);
            telemetry.update();
        }
    }
}

