// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import frc.robot.subsystems.Drivetrain;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

public class TurnDegreesPControllerFF extends Command {
  private final Drivetrain m_drive;
  private final double m_degrees;
  private final double DRIVE_TURN_FEED_FORWARD = 0, DRIVE_TURN_KP = 0; 

  /**
   * Creates a new TurnDegrees. This command will turn your robot for a desired rotation (in
   * degrees) and rotational speed.
   *
   * @param degrees Degrees to turn. Leverages encoders to compare distance.
   * @param drive The drive subsystem on which this command will run
   */
  public TurnDegreesPControllerFF(double degrees, Drivetrain drive) {
    m_degrees = degrees;
    m_drive = drive;
    addRequirements(drive);

    SmartDashboard.putNumber("DRIVE_TURN_FEED_FORWARD", DRIVE_TURN_FEED_FORWARD);
    SmartDashboard.putNumber("DRIVE_TURN_KP", DRIVE_TURN_KP);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    // Set motors to stop, read encoder values for starting point
    m_drive.arcadeDrive(0, 0);
    m_drive.resetEncoders();
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    double kP = SmartDashboard.getNumber("DRIVE_TURN_KP", DRIVE_TURN_KP);
    double ff = SmartDashboard.getNumber("DRIVE_TURN_FEED_FORWARD", DRIVE_TURN_FEED_FORWARD);

    double error = m_degrees - getCurrentDegrees();
    SmartDashboard.putNumber("DRIVE_TURN_ERROR", error);
    
    double output = error * kP + ff;
    SmartDashboard.putNumber("DRIVE_TURN_OUTPUT", output);

    m_drive.arcadeDrive(0, output);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    m_drive.arcadeDrive(0, 0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    /* Need to convert distance travelled to degrees. The Standard
       XRP Chassis found here, https://www.sparkfun.com/products/22230,
       has a wheel placement diameter (163 mm) - width of the wheel (8 mm) = 155 mm
       or 6.102 inches. We then take into consideration the width of the tires.
    */
    double inchPerDegree = Math.PI * 6.102 / 360;
    // Compare distance travelled from start to distance based on degree turn
    return getAverageTurningDistance() >= (inchPerDegree * m_degrees)
     && m_drive.getAverageRateInchPerSec() < 0.1;
  }

  private double getCurrentDegrees() {
    double inchPerDegree = Math.PI * 6.102 / 360;
    return getAverageTurningDistance()  / inchPerDegree;
  }

  private double getAverageTurningDistance() {
    double leftDistance = Math.abs(m_drive.getLeftDistanceInch());
    double rightDistance = Math.abs(m_drive.getRightDistanceInch());
    return (leftDistance + rightDistance) / 2.0;
  }
}
