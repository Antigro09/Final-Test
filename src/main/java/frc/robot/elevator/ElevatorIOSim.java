package frc.robot.elevator;

import static frc.robot.elevator.ElevatorConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;

public class ElevatorIOSim implements ElevatorIO {
  private final ElevatorSim sim = new ElevatorSim(DCMotor.getNEO(2), gearRatio, carriageMass, pulleyRadius, minHeight, maxHeight, true, minHeight);
  private final PIDController pid = new PIDController(kP, kI, kD);
  private boolean closedLoop = false;
  private double volts = 0.0;

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    if (closedLoop) volts = MathUtil.clamp(pid.calculate(sim.getPositionMeters()) * 12.0 + kG, -12.0, 12.0);
    sim.setInputVoltage(volts);
    sim.update(0.02);
    inputs.positionMeters = sim.getPositionMeters();
    inputs.velocityMetersPerSec = sim.getVelocityMetersPerSecond();
    inputs.appliedVolts = new double[] {volts, volts};
    inputs.currentAmps = new double[] {sim.getCurrentDrawAmps() / 2.0, sim.getCurrentDrawAmps() / 2.0};
  }

  @Override
  public void setPosition(double meters) {
    closedLoop = true;
    pid.setSetpoint(meters);
  }

  @Override
  public void resetPosition(double meters) {
    sim.setState(meters, 0.0);
  }

  @Override
  public void stop() {
    closedLoop = false;
    volts = 0.0;
  }
}
