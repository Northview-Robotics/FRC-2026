// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Meter;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.trajectory.Trajectory;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Config;
import frc.robot.constants.Constants;
import frc.robot.subsystems.automations.AutoAlign;

//Yagsl
import java.io.File;
import java.util.Arrays;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import swervelib.SwerveController;
import swervelib.SwerveDrive;
import swervelib.SwerveDriveTest;
import swervelib.SwerveModule;
import swervelib.math.SwerveMath;
import swervelib.parser.SwerveControllerConfiguration;
import swervelib.parser.SwerveDriveConfiguration;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;

//Pathplanner
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

public class Drive extends SubsystemBase
{
  private static Drive swerve = null;
  private SwerveDrive swerveDrive;
  private File directory = new File(Filesystem.getDeployDirectory(),"swerve2");
  private RobotConfig config;
  public boolean isRed;
  private Pose2d startingPose;
  private SlewRateLimiter xLim;
  private SlewRateLimiter yLim;
  private double invertDrive = 1;

  public Drive()
  { 
    var alliance = DriverStation.getAlliance();
    //YAGSL config
    setDriverStationPose();
  
    // Configure the Telemetry before creating the SwerveDrive to avoid unnecessary objects being created.
    SwerveDriveTelemetry.verbosity = TelemetryVerbosity.HIGH;
    try
    {
      swerveDrive = new SwerveParser(directory).createSwerveDrive(Constants.maxDriveSpeed, startingPose);
      // Alternative method if you don't want to supply the conversion factor via JSON files.
      // swerveDrive = new SwerveParser(directory).createSwerveDrive(maximumSpeed, angleConversionFactor, driveConversionFactor);
    } catch (Exception e)
    {
      throw new RuntimeException(e);
    }
    swerveDrive.setHeadingCorrection(false); // Heading correction should only be used while controlling the robot via angle.
    swerveDrive.setCosineCompensator(false);//!SwerveDriveTelemetry.isSimulation); // Disables cosine compensation for simulations since it causes discrepancies not seen in real life.
    swerveDrive.setAngularVelocityCompensation(false,
                                               true,
                                               0.1); //Correct for skew that gets worse as angular velocity increases. Start with a coefficient of 0.1.
    swerveDrive.setModuleEncoderAutoSynchronize(true
    , //changed
                                                3); // Enable if you want to resynchronize your absolute encoders and motor encoders periodically when they are not moving.
    swerveDrive.pushOffsetsToEncoders(); // Set the absolute encoder to be used over the internal encoder and push the offsets onto it. Throws warning if not possible
    
    xLim = new SlewRateLimiter(Constants.maxAcceleration);
    yLim = new SlewRateLimiter(Constants.maxAcceleration);

    //Pathplanner config
    try {
            config = RobotConfig.fromGUISettings();
        } catch (Exception e) {
            e.printStackTrace();
        }

        // Configure AutoBuilder last
            AutoBuilder.configure(
            this::getPose, 
            this::resetOdometry, 
            this::getRobotVelocity, 
            (speeds, feedforwards) -> drive(speeds), 
            new PPHolonomicDriveController( 
                    new PIDConstants(5.0, 0.0, 0.0), // Movement PID constants
                    new PIDConstants(5.0, 0.0, 0) // Rotation PID constants
            ),
            config,
            () -> {
              // Boolean supplier that controls when the path will be mirrored for the red alliance
              if (alliance.isPresent()) {
                return alliance.get() == DriverStation.Alliance.Red;
              }
              return false;
            },
            Drive.this// Reference to this subsystem to set requirements
        );
  }

  public Drive(SwerveDriveConfiguration driveCfg, SwerveControllerConfiguration controllerCfg)
  {
    swerveDrive = new SwerveDrive(driveCfg,
                                  controllerCfg,
                                  Constants.maxDriveSpeed,
                                  new Pose2d(new Translation2d(Meter.of(2), Meter.of(0)),
                                             Rotation2d.fromDegrees(0))
    );
  }

  private void setDriverStationPose(){
    Alliance alliance = Alliance.Red;
    int location = 0;
    try {
      alliance = DriverStation.getAlliance().get();
      location = DriverStation.getLocation().getAsInt();
    } catch (Exception e) {
      System.out.println("Failed to get alliance/DS Location. Starting pose will be hella wrong.");
      startingPose = Constants.redStartPose1;
      return;
    }

    if(alliance == DriverStation.Alliance.Blue){
      switch(location){
        case 1:
          startingPose = Constants.redStartPose1;
          break;
        case 2:
          startingPose = Constants.redStartPose2;
          break;
        case 3:
          startingPose = Constants.redStartPose3;
          break;
        default:
          startingPose = Constants.redStartPose1;
          break;
      }
      invertDrive = 1.0;
    }

    else{
      switch(location){
        case 1:
          startingPose = Constants.blueStartPose1;
          break;
        case 2:
          startingPose = Constants.blueStartPose2;
          break;
        case 3:
          startingPose = Constants.blueStartPose3;
          break;
        default:
          startingPose = Constants.blueStartPose1;
          break;
      }
      invertDrive = -1.0;
    }
  }

  public Command sysIdDriveMotorCommand()
  {
    return SwerveDriveTest.generateSysIdCommand(
        SwerveDriveTest.setDriveSysIdRoutine(
            new Config(),
            this, swerveDrive, 12, true),
        3.0, 5.0, 3.0);
  }

  public Command sysIdAngleMotorCommand()
  {
    return SwerveDriveTest.generateSysIdCommand(
        SwerveDriveTest.setAngleSysIdRoutine(
            new Config(),
            this, swerveDrive),
        3.0, 5.0, 3.0);
  }

  public Command centerModulesCommand()
  {
    return run(() -> Arrays.asList(swerveDrive.getModules())
                           .forEach(it -> it.setAngle(0.0)));
  }

  public Command driveForward()
  {
    return run(() -> {
      swerveDrive.drive(new Translation2d(1, 0), 0, false, false);
    }).finallyDo(() -> swerveDrive.drive(new Translation2d(0, 0), 0, false, false));
  }

  
  public void replaceSwerveModuleFeedforward(double kS, double kV, double kA)
  {
    swerveDrive.replaceSwerveModuleFeedforward(new SimpleMotorFeedforward(kS, kV, kA));
  }

  public void driveCommand(DoubleSupplier translationX, DoubleSupplier translationY, DoubleSupplier angularRotationX)
  {
    double xVelocity = MathUtil.applyDeadband(translationX.getAsDouble(), Constants.deadband);
    double yVelocity = MathUtil.applyDeadband(translationY.getAsDouble(), Constants.deadband);
    double angularVelocity = MathUtil.applyDeadband(angularRotationX.getAsDouble(), Constants.deadband);

      // Make the robot move
        swerveDrive.drive(SwerveMath.scaleTranslation(new Translation2d(
                        Math.pow(xVelocity*invertDrive,3) * swerveDrive.getMaximumChassisVelocity(),
                        Math.pow(yVelocity*invertDrive,3) * swerveDrive.getMaximumChassisVelocity()), 0.8),
                        Math.pow(angularVelocity, 3) * swerveDrive.getMaximumChassisAngularVelocity(),
                        true,
                        false);
  }
  
  public void driveAlignedHub(DoubleSupplier translationX, DoubleSupplier translationY)
  {
    AutoAlign align = AutoAlign.getInstance();
    double xVelocity = xLim.calculate(MathUtil.applyDeadband(translationX.getAsDouble(), Constants.deadband));
    double yVelocity = yLim.calculate(MathUtil.applyDeadband(translationY.getAsDouble(), Constants.deadband));

    Rotation2d hubHeading = align.getHubHeading();
    double angularVel = swerveDrive.getSwerveController().headingCalculate(swerveDrive.getOdometryHeading().getRadians(), hubHeading.getRadians());

      // Make the robot move
        swerveDrive.drive(SwerveMath.scaleTranslation(new Translation2d(
                            xVelocity*invertDrive*swerveDrive.getMaximumChassisVelocity(),
                            yVelocity*invertDrive*swerveDrive.getMaximumChassisVelocity()), 0.8),
                        Math.pow(angularVel, 3)*swerveDrive.getMaximumChassisAngularVelocity(),
                        true,
                        false);
  }

  public void invertDrive(boolean input1){
    if(input1){
      invertDrive = -invertDrive;
    }
    SmartDashboard.putBoolean("Inverted", invertDrive < 0);
  }

  public void driveInputHandler(DoubleSupplier x, DoubleSupplier y, DoubleSupplier theta, boolean lock){
    if(lock) driveAlignedHub(x,y);
    else{
      driveCommand(x,y,theta);
    }
  }

  public void drive(Translation2d translation, double rotation, boolean fieldRelative)
  {
    swerveDrive.drive(translation,
                      rotation,
                      fieldRelative,
                      false); // Open loop is disabled since it shouldn't be used most of the time.
  }

  public void driveFieldOriented(ChassisSpeeds velocity)
  {
    swerveDrive.driveFieldOriented(velocity);
  }

  public Command driveFieldOriented(Supplier<ChassisSpeeds> velocity)
  {
    return run(() -> {
      swerveDrive.driveFieldOriented(velocity.get());
    });
  }

  public void drive(ChassisSpeeds velocity)
  {
    swerveDrive.drive(velocity);
  }

  public SwerveDriveKinematics getKinematics()
  {
    return swerveDrive.kinematics;
  }

  public void resetOdometry(Pose2d initialHolonomicPose)
  {
    swerveDrive.resetOdometry(initialHolonomicPose);
  }

  public Pose2d getPose()
  {
    return swerveDrive.getPose();
  }
  
  public void setChassisSpeeds(ChassisSpeeds chassisSpeeds)
  {
    swerveDrive.setChassisSpeeds(chassisSpeeds);
  }

  public void postTrajectory(Trajectory trajectory)
  {
    swerveDrive.postTrajectory(trajectory);
  }

  public void zeroGyro()
  {
    swerveDrive.zeroGyro();
  }

  public void setMotorBrake(boolean brake)
  {
    swerveDrive.setMotorIdleMode(brake);
  }

  public Rotation2d getHeading()
  {
    return getPose().getRotation();
  }

  public ChassisSpeeds getTargetSpeeds(double xInput, double yInput, double headingX, double headingY)
  {
    Translation2d scaledInputs = SwerveMath.cubeTranslation(new Translation2d(xInput, yInput));
    return swerveDrive.swerveController.getTargetSpeeds(scaledInputs.getX(),
                                                        scaledInputs.getY(),
                                                        headingX,
                                                        headingY,
                                                        getHeading().getRadians(),
                                                        Constants.maxDriveSpeed);
  }

  public ChassisSpeeds getTargetSpeeds(double xInput, double yInput, Rotation2d angle)
  {
    Translation2d scaledInputs = SwerveMath.cubeTranslation(new Translation2d(xInput, yInput));

    return swerveDrive.swerveController.getTargetSpeeds(scaledInputs.getX(),
                                                        scaledInputs.getY(),
                                                        angle.getRadians(),
                                                        getHeading().getRadians(),
                                                        Constants.maxDriveSpeed);
  }

  public double getEncoderOffset(int targetModule){
    SwerveModule[] modules = swerveDrive.getModules();
    SwerveModule module = modules[targetModule];
    return module.getAbsolutePosition();
  }

  public double getMotorVel(int targetModule){
    SwerveModule[] modules = swerveDrive.getModules();
    SwerveModule module = modules[targetModule];
    return module.getDriveMotor().getVelocity();
  }

  public ChassisSpeeds getFieldVelocity()
  {
    return swerveDrive.getFieldVelocity();
  }

  public ChassisSpeeds getRobotVelocity()
  {
    return swerveDrive.getRobotVelocity();
  }

  public SwerveController getSwerveController()
  {
    return swerveDrive.swerveController;
  }

  public SwerveDriveConfiguration getSwerveDriveConfiguration()
  {
    return swerveDrive.swerveDriveConfiguration;
  }

  public void lock()
  {
    swerveDrive.lockPose();
  }

  public Rotation2d getPitch()
  {
    return swerveDrive.getPitch();
  }

  public SwerveDrive getSwerveDrive()
  {
    return swerveDrive;
  }

  public static Drive getInstance(){
    if (swerve == null){
      swerve = new Drive();
    }
    return swerve;
  }
}