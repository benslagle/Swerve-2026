package frc.robot.subsystems;

    
import edu.wpi.first.wpilibj.motorcontrol.PWMVictorSPX;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class ShooterSubsystem extends SubsystemBase {
    private final PWMVictorSPX m_shooterMotor = new PWMVictorSPX(1);
    
    public void runShooter(double speed) { m_shooterMotor.set(speed); }

    public void stopAll() {
        m_shooterMotor.stopMotor();
    }

}

