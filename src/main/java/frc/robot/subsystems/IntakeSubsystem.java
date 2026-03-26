package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.motorcontrol.PWMVictorSPX;
//import com.revrobotics.spark.SparkMax;
//import com.revrobotics.spark.SparkLowLevel.MotorType;


public class IntakeSubsystem extends SubsystemBase {
private final PWMVictorSPX m_intakeMotor = new PWMVictorSPX(0);
//private final SparkMax m_feederMotor = new SparkMax(9, MotorType.kBrushless);

public void runArm(double speed) { m_intakeMotor.set(speed); }
//public void runWheels(double speed) { m_feederMotor.set(speed); }
public void stopAll() {
    m_intakeMotor.stopMotor();
    //m_feederMotor.stopMotor();

}
}
