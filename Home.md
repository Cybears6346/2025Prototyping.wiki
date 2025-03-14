Welcome to the 2025Prototyping wiki!
package frc.robot.subsystems;

import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import java.util.function.DoubleSupplier;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.Constants.OperatorConstants;
import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.SparkMaxAbsoluteEncoder;

public class Elevator extends SubsystemBase {
    public final SparkMax elevatorMotor1;
    public final SparkMax elevatorMotor2;
    private final AbsoluteEncoder encoder;
    private double encoderPosition;

    public Elevator() {
        elevatorMotor1 = new SparkMax(OperatorConstants.elevatorMotor1ID, MotorType.kBrushless);
        elevatorMotor2 = new SparkMax(OperatorConstants.elevatorMotor2ID, MotorType.kBrushless);
        SparkMaxConfig globalElevatorConfig = new SparkMaxConfig();
        SparkMaxConfig elevatorInvertedConfig = new SparkMaxConfig();

        globalElevatorConfig
            .smartCurrentLimit(50)
            .idleMode(IdleMode.kBrake);
        elevatorInvertedConfig
            .apply(globalElevatorConfig)
            .inverted(true)
            .follow(elevatorMotor1);

        elevatorMotor1.configure(globalElevatorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        elevatorMotor2.configure(elevatorInvertedConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        encoder = elevatorMotor1.getAbsoluteEncoder(SparkMaxAbsoluteEncoder.Type.kDutyCycle);
        encoder.setPositionConversionFactor(1.0); // Adjust based on gear ratio
        encoder.setZeroOffset(0.0); // Adjust if needed
    }

    public void setSpeed(DoubleSupplier speed) {
        elevatorMotor1.set(-speed.getAsDouble());
        elevatorMotor2.set(-speed.getAsDouble());
    }
    
    public void setSpeed(double speed) {
        elevatorMotor1.set(-speed);
        elevatorMotor2.set(-speed);
    }

    @Override
    public void periodic() {
        encoderPosition = encoder.getPosition();
    }

    public void moveToPosition(double targetPosition, double speed) {
        while (Math.abs(targetPosition - encoderPosition) > 0.05) { // Allow small error margin
            setSpeed(speed * Math.signum(targetPosition - encoderPosition));
        }
        setSpeed(0); // Stop motor when position reached
    }

    public void runAutonomous() {
        moveToPosition(4.6, 0.5); // Move to 4.6 revolutions at 50% speed
    }
}
