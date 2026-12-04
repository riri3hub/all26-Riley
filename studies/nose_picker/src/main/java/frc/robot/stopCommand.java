package frc.robot;
import org.team100.lib.mechanism.RotaryMechanism;

import edu.wpi.first.wpilibj2.command.Command;

public class stopCommand extends Command {
    RotaryMechanism m_rotary1;
    RotaryMechanism m_rotary2;


    public stopCommand(RotaryMechanism rotary1, RotaryMechanism rotary2) {
        m_rotary1 = rotary1;
        m_rotary2 = rotary2;
    }
    @Override
    public void execute(){
        System.out.println("executing stop command");
        m_rotary1.stop();
        m_rotary2.stop();
    }

    public boolean done() {
        return true;
    }
}
