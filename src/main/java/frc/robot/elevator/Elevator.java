package frc.robot.elevator;

import static frc.robot.elevator.ElevatorConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Elevator extends SubsystemBase {
  private final ElevatorIO io;
  private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();
  @AutoLogOutput private double goal = 0.0;

  public Elevator(ElevatorIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Elevator", inputs);
  }

  @AutoLogOutput
  public boolean atGoal() {
    return Math.abs(inputs.positionMeters - goal) < tolerance;
  }

  public double getHeight() {
    return inputs.positionMeters;
  }

  public Command goTo(double meters) {
    return runOnce(() -> io.setPosition(goal = MathUtil.clamp(meters, minHeight, maxHeight))).andThen(Commands.waitUntil(this::atGoal));
  }

  public Command stop() {
    return runOnce(io::stop);
  }

  public Command zero() {
    return runOnce(() -> io.resetPosition(goal = 0.0));
  }
}
