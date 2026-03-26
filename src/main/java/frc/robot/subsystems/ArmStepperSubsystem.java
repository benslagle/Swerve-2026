
package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;


public class ArmStepperSubsystem extends SubsystemBase {
private final SparkMax m_stepperMotor = new SparkMax(9, MotorType.kBrushless);

public void runStepper(double speed) { m_stepperMotor.set(speed); }
public void stopAll() {
    m_stepperMotor.stopMotor();

}
}