package frc.robot.commands;

import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants;
import frc.robot.subsystems.SwerveSubsystem;
import frc.robot.Configs;

public class aimperiodic extends Command{

    private final CommandXboxController mDriverController;
    private final SwerveSubsystem mSwerveDrive;
    private final PhotonCamera camera;
    //private double targetYaw;

    private static final double kYawToleranceDegrees = 2.5; 


    public aimperiodic(SwerveSubsystem pSwerveDrive, CommandXboxController pDriverController){
        //targetYaw = 0;
        mSwerveDrive = pSwerveDrive;
        mDriverController = pDriverController;
        camera = mSwerveDrive.getCamera();
        addRequirements(mSwerveDrive);
    }    
/* 
    public static double calculateNaturalLog(double x) {
        if (x>0){
            return Math.max(0.01, -Math.log(x) + .9);
        } else {
            return Math.max(0.01,  Math.log(-x) - .9);
        }
    }

    @Override
    public void initialize(){
        mSwerveDrive.zeroGyro();
        //System.out.println(initial);
    }*/    

    @Override
    public void execute(){
        // Calculate drivetrain commands from Joystick values   
        double forward = -mDriverController.getLeftY() * Constants.kMaxLinearSpeed;
        double strafe = -mDriverController.getLeftX() * Constants.kMaxLinearSpeed;
        double turn = -mDriverController.getRightX() * Constants.kMaxAngularSpeed;

        // Read in relevant data from the Camera
        boolean targetVisible = false;
        double targetYaw = 0;
        /*
        var results = camera.getLatestResult();
        if (results!= null) {
            // Camera processed a new frame since last
            // Get the last one in the list.
            var result = results.get(results.size() - 1);
            if (result.hasTargets()) {
                // At least one AprilTag was seen by the camera
                for (var target : result.getTargets()) {
                    if (target.getFiducialId() == 7) {
                        // Found Tag 7, record its information
                        targetYaw = target.getYaw();
                        targetVisible = true;
                    }
                }
            }
        }
        */

        PhotonPipelineResult result = camera.getLatestResult();
        if (result != null && result.hasTargets()) {
            for (var target : result.getTargets()) {
                if (target.getFiducialId() == 7) {
                    targetYaw = target.getYaw();
                    targetVisible = true;
                    break;
                }
            }
        }

        // Auto-align when requested
        
            // Driver wants auto-alignment to tag 7
            // And, tag 7 is in sight, so we can turn toward it.
            // Override the driver's turn command with an automatic one that turns toward the tag.
        /* 
        if (targetVisible){
            if (Math.abs(targetYaw) <= kYawToleranceDegrees){
                //forward = 0.0;
                //strafe = 0.0;
                //turn = 0.0;
                System.out.println("This part works");
                //mSwerveDrive.driveRobotOriented(mSwerveDrive.convertOperatorInputToChassisSpeeds(forward, strafe, 0,  0));
            } else {
                turn = calculateNaturalLog(-1.0 * targetYaw * Constants.VISION_TURN_kP * Constants.kMaxAngularSpeed/5);
                mSwerveDrive.driveRobotOriented(mSwerveDrive.convertOperatorInputToChassisSpeeds(forward, strafe, turn,  0));
        
                // Command drivetrain motors based on target speeds
            }
        }*/

                // Aim assist only overrides turn when needed
        if (targetVisible && Math.abs(targetYaw) > kYawToleranceDegrees) {
            turn = -Constants.VISION_TURN_kP * targetYaw;
            double max = Constants.kMaxAngularSpeed/1.5;
            turn = max*turn;
        }

        if (!targetVisible){
            turn = 0;
        }

        // Always drive (this was the missing piece)
        mSwerveDrive.driveRobotOriented(
            forward, strafe, turn
        );

        // Put debug information to   the dashboard 
        SmartDashboard.putBoolean("Vision Target Visible", targetVisible);

        SmartDashboard.putNumber("Vision Target Yaw", targetYaw);

        SmartDashboard.putNumber("Turn", turn);
    }

    @Override
    public void end(boolean interrupted) {
        mSwerveDrive.driveRobotOriented(mSwerveDrive.convertOperatorInputToChassisSpeeds(0, 0, 0, 0)
    );
}
/* 
    @Override
    public boolean isFinished(){
        return Math.abs(targetYaw)>10;
    }*/
}
