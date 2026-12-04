// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import frc.robot.subsystems.Drivetrain;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

public class DriveDistanceOnOffTwo extends Command {
  private final Drivetrain m_drive;
  private final double m_distance;
  private final double m_speed;

  /**
   * Creates a new DriveDistance. This command will drive your your robot for a desired distance at
   * a desired speed.
   *
   * @param speed The speed at which the robot will drive
   * @param inches The number of inches the robot will drive
   * @param drive The drivetrain subsystem on which this command will run
   */
  public DriveDistanceOnOffTwo(double speed, double inches, Drivetrain drive) {
    m_distance = inches;
    m_speed = speed;
    m_drive = drive;
    addRequirements(drive);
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
    // We want to measure each wheel distance
    // then calculate the difference
    double leftDist, rightDist;
    leftDist = m_drive.getLeftDistanceInch();
    rightDist = m_drive.getRightDistanceInch();
    double error = leftDist - rightDist;
    SmartDashboard.putNumber("driveError", error);

    // error = -10
    double turn = 0;
    if (error > 1) {
      // error is high. left is too far ahead
      // robot is pointed right
      // what direction should we turn? -> turn left
      turn = 0.7;
    } else if (error < -1 ){
      turn = -0.7;
    }

    SmartDashboard.putNumber("driveTurn", turn);
    m_drive.arcadeDrive(m_speed, turn-0.3); // ignore the -.3 :-)
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    m_drive.arcadeDrive(0, 0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    // THIS LINE VV
    SmartDashboard.putNumber(
      "dirveDist", m_drive.getAverageDistanceInch());
    // bonus line :-)
      SmartDashboard.putNumber(
      "driveAngle", m_drive.getGyroAngleZ());


    // Compare distance travelled from start to desired distance
    return Math.abs(m_drive.getAverageDistanceInch()) 
            >= m_distance;
  }
}
