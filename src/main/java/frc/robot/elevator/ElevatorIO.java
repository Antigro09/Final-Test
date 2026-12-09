package frc.robot.elevator;

import org.littletonrobotics.junction.AutoLog;

public interface ElevatorIO {
  @AutoLog
  class ElevatorIOInputs {
    public double positionMeters, velocityMetersPerSec;
    public double[] appliedVolts = new double[2], currentAmps = new double[2];
  }

  default void updateInputs(ElevatorIOInputs inputs) {}

  default void setPosition(double meters) {}

  default void resetPosition(double meters) {}

  default void stop() {}
}
