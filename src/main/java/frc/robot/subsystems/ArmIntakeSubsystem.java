package frc.robot.subsystems;

import edu.wpi.first.wpilibj.motorcontrol.PWMVictorSPX;
import edu.wpi.first.wpilibj2.command.SubsystemBase;


public class ArmIntakeSubsystem extends SubsystemBase {
private final PWMVictorSPX m_feederMotor = new PWMVictorSPX(3);

public void runWheels(double speed) { m_feederMotor.set(speed); }
public void stopAll() {
    m_feederMotor.stopMotor();

}
}