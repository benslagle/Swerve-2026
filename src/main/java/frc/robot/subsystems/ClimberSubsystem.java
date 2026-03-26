package frc.robot.subsystems;

import edu.wpi.first.wpilibj.motorcontrol.PWMVictorSPX;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class ClimberSubsystem extends SubsystemBase {
    private final PWMVictorSPX m_climbMotor = new PWMVictorSPX(2);
    
    public void runClimb(double speed) { m_climbMotor.set(speed); }

    public void stopAll() {
        m_climbMotor.stopMotor();
    }

}