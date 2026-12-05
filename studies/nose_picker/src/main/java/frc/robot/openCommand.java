package frc.robot;
import org.team100.lib.mechanism.RotaryMechanism;

import edu.wpi.first.wpilibj2.command.Command;

public class openCommand extends Command {
    RotaryMechanism m_rotary1;
    RotaryMechanism m_rotary2;
    double m_open;
    private final double TORQUE_NM = 3.6;


    public openCommand(RotaryMechanism rotary1, RotaryMechanism rotary2, double open) {
        m_rotary1 = rotary1;
        m_rotary2 = rotary2;
        m_open = open;
    }
    @Override
    public void execute(){
        System.out.println("executing open");
        m_rotary1.setUnwrappedPosition(m_open, 0, TORQUE_NM);
        m_rotary2.setUnwrappedPosition(m_open, 0, TORQUE_NM);
    }

    public boolean done() {
        return true;
    }
}
