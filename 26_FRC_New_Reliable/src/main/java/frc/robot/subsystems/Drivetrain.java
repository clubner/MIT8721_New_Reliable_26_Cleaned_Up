// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.RelativeEncoder;
import com.ctre.phoenix6.hardware.Pigeon2;


import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.math.kinematics.DifferentialDriveOdometry;
import edu.wpi.first.math.kinematics.DifferentialDriveWheelSpeeds;
import edu.wpi.first.math.kinematics.DifferentialDriveWheelPositions;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;


import static frc.robot.Constants.DriveConstants.*;



import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPLTVController;
import com.pathplanner.lib.config.PIDConstants;

public class Drivetrain extends SubsystemBase {
  //Motors
  private final SparkMax leftLeader;
  private final SparkMax leftFollower;
  private final SparkMax rightLeader;
  private final SparkMax rightFollower;
  //Encoders
  private final RelativeEncoder leftEncoder; 
  private final RelativeEncoder rightEncoder; 
  //Drivetrain
  private final DifferentialDrive drive;
  //Gyro sensor - Pigeon 2
  private final Pigeon2 pidgeotto = new Pigeon2(PIDGEOTTO);
  //Differential drive odometry
  private final DifferentialDriveOdometry odometry;
  //Differential drive kinematics & wheel speed
  private final DifferentialDriveKinematics kinematics;
  private DifferentialDriveWheelSpeeds wheel_speeds;
  //Chassis Speeds object
  private ChassisSpeeds chassisSpeeds;
  private double vx; //meters per second forward/back
  private double vy; //meteres per second left/right

  //Angular velocity object
  private final double angularVelocity; //radians



  public Drivetrain() {
    // create brushed motors for drive
    leftLeader = new SparkMax(LEFT_LEADER_ID, MotorType.kBrushed);
    leftFollower = new SparkMax(LEFT_FOLLOWER_ID, MotorType.kBrushed);
    rightLeader = new SparkMax(RIGHT_LEADER_ID, MotorType.kBrushed);
    rightFollower = new SparkMax(RIGHT_FOLLOWER_ID, MotorType.kBrushed);
    //Encoder setup
    leftEncoder = leftLeader.getEncoder();
    rightEncoder = rightLeader.getEncoder();
    //Odometry set up
    odometry = new DifferentialDriveOdometry(pidgeotto.getRotation2d(), leftEncoder.getPosition(), rightEncoder.getPosition(), new Pose2d(STARTING_Y_DISTANCE, STARTING_X_DISTANCE, new Rotation2d()));
    //Chassis Speeds set up
    vx = 0;
    vy = 0;
    chassisSpeeds = new ChassisSpeeds(vx, vy, 0);
    // set up differential drive 
    drive = new DifferentialDrive(leftLeader, rightLeader);
    // set up differential drive kinematics & wheel speeds
    kinematics = new DifferentialDriveKinematics(TRACK_WIDTH);
    wheel_speeds = kinematics.toWheelSpeeds(chassisSpeeds);
    // set up angular velocity
    angularVelocity = pidgeotto.getAngularVelocityXWorld().getValueAsDouble() * Math.PI / 180.0;

    // Set can timeout. Because this project only sets parameters once on
    // construction, the timeout can be long without blocking robot operation. Code
    // which sets or gets parameters during operation may need a shorter timeout.
    leftLeader.setCANTimeout(250);
    rightLeader.setCANTimeout(250);
    leftFollower.setCANTimeout(250);
    rightFollower.setCANTimeout(250);

    // Create the configuration to apply to motors. Voltage compensation
    // helps the robot perform more similarly on different
    // battery voltages (at the cost of a little bit of top speed on a fully charged
    // battery). The current limit helps prevent tripping
    // breakers.
    SparkMaxConfig config = new SparkMaxConfig();
    config.voltageCompensation(12);
    config.smartCurrentLimit(DRIVE_MOTOR_CURRENT_LIMIT);

    // Set configuration to follow each leader and then apply it to corresponding
    // follower. Resetting in case a new controller is swapped
    // in and persisting in case of a controller reset due to breaker trip
    config.follow(leftLeader);
    leftFollower.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    config.follow(rightLeader);
    rightFollower.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    // Remove following, then apply config to right leader
    config.disableFollowerMode();
    rightLeader.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    // Set config to inverted and then apply to left leader. Set Left side inverted
    // so that postive values drive both sides forward
    config.inverted(true);
    leftLeader.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    //Auto stuff
    RobotConfig robotConfig;
    try {
      robotConfig = RobotConfig.fromGUISettings();
    }
    catch (Exception e) {
      e.printStackTrace();
      return;
    }
    //Configuring auto builder
    AutoBuilder.configure(
      this::getPose,
      this::resetPose,
      this::getRobotRelativeSpeeds,
      (speeds, feedforwards) -> driveRobotRelativeSpeeds(speeds),
      new PPLTVController(.02),
      robotConfig,
      () -> {
        var alliance = DriverStation.getAlliance();
        if(alliance.isPresent()) {
          return alliance.get() == DriverStation.Alliance.Red;
        }
        return false;
      },
      this);


    


  }



  @Override
  public void periodic() {
    //Pose2d pose = getPose();
  }
  //Method for driving in arcade
  public void driveArcade(double xSpeed, double zRotation) {
    drive.arcadeDrive(xSpeed, zRotation);
  }

  
  //============Requirements for path planner==============
  //Setter for starting pose - zeroes out everything
  //==To do==
  public void resetPose(Pose2d pose) {
    //Might need to update odometry
    odometry.resetPosition(pidgeotto.getRotation2d(), new DifferentialDriveWheelPositions(leftEncoder.getPosition(), rightEncoder.getPosition()), pose);
    
  
  }

  /*
   * Example for swerve - base differential off this
   *  public void resetOdometry(Pose2d pose) {
    odometry.resetPosition(
      pidgeotto.getRotation2d(),
      new SwerveModulePosition[] {
        frontLeftModule.getPosition(),
        frontRightModule.getPosition(),
        backLeftModule.getPosition(),
        backRightModule.getPosition()
      },
      pose);
   */


  //Getter for pose
  public Pose2d getPose() {
    return odometry.update(pidgeotto.getRotation2d(), leftEncoder.getPosition(), rightEncoder.getPosition());
  }
  //Getter for chassis speeds
  public ChassisSpeeds getRobotRelativeSpeeds() {
    vx = kinematics.toChassisSpeeds(wheel_speeds).vxMetersPerSecond;
    chassisSpeeds = new ChassisSpeeds(vx, vy, angularVelocity);
    return chassisSpeeds;
  }
  //Method for driving with relative speeds
  public void driveRobotRelativeSpeeds(ChassisSpeeds speeds) {
    wheel_speeds = kinematics.toWheelSpeeds(speeds);
    leftLeader.set(wheel_speeds.leftMetersPerSecond);
    rightLeader.set(wheel_speeds.rightMetersPerSecond);
  }

}
