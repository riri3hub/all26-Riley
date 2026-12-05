package frc.robot;
import org.team100.lib.mechanism.RotaryMechanism;

import edu.wpi.first.wpilibj2.command.Command;

public class closeCommand extends Command {
    RotaryMechanism m_rotary1;
    RotaryMechanism m_rotary2;
    double m_closed;
    private final double TORQUE_NM = 3.6;


    public closeCommand(RotaryMechanism rotary1, RotaryMechanism rotary2, double closed) {
        m_rotary1 = rotary1;
        m_rotary2 = rotary2;
        m_closed = closed;
    }
    @Override
    public void execute(){
        System.out.println("executing close");
        m_rotary1.setUnwrappedPosition(m_closed, 0, TORQUE_NM);
        m_rotary2.setUnwrappedPosition(m_closed, 0, TORQUE_NM);
    }

    public boolean done() {
        return true;
    }
}
