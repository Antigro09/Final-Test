// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.elevator.Elevator;
import frc.robot.elevator.ElevatorIO;
import frc.robot.elevator.ElevatorIOSim;
import frc.robot.elevator.ElevatorIOSpark;

public class RobotContainer {
  private final Elevator elevator = new Elevator(RobotBase.isReal() ? new ElevatorIOSpark() : Robot.replay ? new ElevatorIO() {} : new ElevatorIOSim());

  private final CommandXboxController driver = new CommandXboxController(0);

  public RobotContainer() {
    configureBindings();
  }

  private void configureBindings() {
    driver.rightBumper().whileTrue(elevator.goTo(1.2)).whileFalse(elevator.stop());
  }

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}
