// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import frc.robot.subsystems.Drivetrain;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

public class DriveDistanceOnOff extends Command {
  private final Drivetrain m_drive;
  private final double m_distance;
  private final double m_speed;
  private final double m_feed_forward;

  /**
   * Creates a new DriveDistance. This command will drive your your robot for a desired distance at
   * a desired speed.
   *
   * @param speed The speed at which the robot will drive
   * @param inches The number of inches the robot will drive
   * @param drive The drivetrain subsystem on which this command will run
   */
  public DriveDistanceOnOff(double speed, double inches, Drivetrain drive) {
    m_distance = inches;
    m_speed = speed;
    m_drive = drive;
    m_feed_forward = 0;
    addRequirements(drive);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    SmartDashboard.putNumber("feed forward", m_feed_forward);
    m_drive.arcadeDrive(0, 0);
    m_drive.resetEncoders();
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    //m_drive.arcadeDrive(m_speed, 0);
    Double leftDist, rightDist;
    leftDist = m_drive.getLeftDistanceInch();
    rightDist = m_drive.getRightDistanceInch();
    double error = leftDist-rightDist;
    double K_P = 0.01;
    double m_feed_forward = 0;

    //SmartDashboard.putNumber("feed forward", m_feed_forward);

    double steer = (error * K_P) + m_feed_forward;
    m_drive.arcadeDrive(m_speed, steer);


    SmartDashboard.putNumber("error", error);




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
