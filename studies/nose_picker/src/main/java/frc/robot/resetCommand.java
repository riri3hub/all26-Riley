package frc.robot;
import org.team100.lib.mechanism.RotaryMechanism;

import edu.wpi.first.wpilibj2.command.Command;

public class resetCommand extends Command {
    RotaryMechanism m_rotary1;
    RotaryMechanism m_rotary2;


    public resetCommand(RotaryMechanism rotary1, RotaryMechanism rotary2) {
        m_rotary1 = rotary1;
        m_rotary2 = rotary2;
    }
    @Override
    public void execute(){
        System.out.println("executing reset command");
        m_rotary1.setUnwrappedEncoderPositionRad(0);
        m_rotary2.setUnwrappedEncoderPositionRad(0);
    }

    public boolean done() {
        return true;
    }
}
