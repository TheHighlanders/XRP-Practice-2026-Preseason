// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import frc.robot.subsystems.Drivetrain;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

public class DriveDistanceDoubleController extends Command {
  private final Drivetrain m_drive;
  private final double m_distance;
  private final double m_speed;

  // These default values are used to populate the dashboard
  private final double DRIVE_STEER_KP = 0,
    DRIVE_STEER_FEED_FORWARD = 0,
    DRIVE_THROTTLE_KP = 0,
    DRIVE_THROTTLE_FEED_FORWARD = 0;

  /**
   * Creates a new DriveDistance. This command will drive your your robot for a desired distance at
   * a desired speed.
   *
   * @param speed The speed at which the robot will drive
   * @param inches The number of inches the robot will drive
   * @param drive The drivetrain subsystem on which this command will run
   */
  public DriveDistanceDoubleController(double speed, double inches, Drivetrain drive) {
    m_distance = inches;
    m_speed = speed;
    m_drive = drive;
    addRequirements(drive);

    SmartDashboard.putNumber("DRIVE_STEER_KP", DRIVE_STEER_KP);
    SmartDashboard.putNumber("DRIVE_STEER_FEED_FORWARD", DRIVE_STEER_FEED_FORWARD);
    
    SmartDashboard.putNumber("DRIVE_THROTTLE_KP", DRIVE_THROTTLE_KP);
    SmartDashboard.putNumber("DRIVE_THROTTLE_FEED_FORWARD", DRIVE_THROTTLE_FEED_FORWARD);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    m_drive.arcadeDrive(0, 0);
    m_drive.resetEncoders();
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    // We want to keep the robot driving straight.
    // We are going to measure where the robot is pointing,
    // and then try to adjust if we are too far left or right.
    double steer, error, left, right;
    left = m_drive.getLeftDistanceInch();
    right = m_drive.getRightDistanceInch();
    // We want the wheels to turn the same amount
    // The error amount is the difference between the wheels
    error = left - right;
    // Send fresh measurmenets to the dashboard
    SmartDashboard.putNumber("LEFT_DIST", left);
    SmartDashboard.putNumber("RIGHT_DIST", right);
    SmartDashboard.putNumber("ERROR_DIST", error);

    // Get fresh values from Elastic, or if they were blank a default fallback value
    double kP = SmartDashboard.getNumber("DRIVE_STEER_KP", DRIVE_STEER_KP);
    double feed_forward = SmartDashboard.getNumber("DRIVE_STEER_FEED_FORWARD", DRIVE_STEER_FEED_FORWARD);
    
    // The feed forward is the bias
    steer = error * kP + feed_forward;

    // Let the dashboard know what steer we decided to apply
    SmartDashboard.putNumber("STEER", steer);

    // This is the action part where the motor power is set
    m_drive.arcadeDrive(m_speed, steer);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    m_drive.arcadeDrive(0, 0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    // Compare distance travelled from start to desired distance
    return Math.abs(m_drive.getAverageDistanceInch()) >= m_distance;
  }
}
