package frc.robot.elevator;

import static frc.robot.elevator.ElevatorConstants.*;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

public class ElevatorIOSpark implements ElevatorIO {
  private final SparkMax leader = new SparkMax(leaderId, MotorType.kBrushless);
  private final SparkMax follower = new SparkMax(followerId, MotorType.kBrushless);
  private final RelativeEncoder encoder = leader.getEncoder();
  private final SparkClosedLoopController controller = leader.getClosedLoopController();

  public ElevatorIOSpark() {
    var config = new SparkMaxConfig();
    config.idleMode(IdleMode.kBrake).smartCurrentLimit(currentLimit).inverted(leaderInverted);
    config.encoder.positionConversionFactor(metersPerRotation).velocityConversionFactor(metersPerRotation / 60.0);
    config.closedLoop.pid(kP, kI, kD).feedForward.kG(kG);
    config.softLimit.forwardSoftLimit(maxHeight).forwardSoftLimitEnabled(true).reverseSoftLimit(minHeight).reverseSoftLimitEnabled(true);
    leader.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    follower.configure(config.follow(leader, followerOpposed), ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    encoder.setPosition(0.0);
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    inputs.positionMeters = encoder.getPosition();
    inputs.velocityMetersPerSec = encoder.getVelocity();
    inputs.appliedVolts = new double[] {leader.getAppliedOutput() * leader.getBusVoltage(), follower.getAppliedOutput() * follower.getBusVoltage()};
    inputs.currentAmps = new double[] {leader.getOutputCurrent(), follower.getOutputCurrent()};
  }

  @Override
  public void setPosition(double meters) {
    controller.setSetpoint(meters, ControlType.kPosition);
  }

  @Override
  public void resetPosition(double meters) {
    encoder.setPosition(meters);
  }

  @Override
  public void stop() {
    leader.stopMotor();
  }
}
