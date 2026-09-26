package org.firstinspires.ftc.teamcode.ivy;

import org.firstinspires.ftc.teamcode.ivy.Chainability;
import org.firstinspires.ftc.teamcode.ivy.Interruptibility;
import org.firstinspires.ftc.teamcode.ivy.MustUseResult;
import org.firstinspires.ftc.teamcode.ivy.commands.Wait;
import org.firstinspires.ftc.teamcode.ivy.groups.Parallel;
import org.firstinspires.ftc.teamcode.ivy.groups.Race;
import org.firstinspires.ftc.teamcode.ivy.groups.Sequential;

import java.util.List;

/**
 * Command Interface that all types implement
 * 
 * @version 1.0
 * @author Baron Henderson
 * @author Kabir Goyal
 */

@MustUseResult("Schedule the command it's not a void!")
public interface ICommand {
    /**
     * @return returns list of requirements for the command
     */
    List<Object> getRequirements();

    /**
     * @return returns chainability of the command
     */
    Chainability getChainability();

    /**
     * @return returns interruptibility of the command
     */
    Interruptibility getInterruptibility();

    /**
     * behavior to be executed when the command begins running
     */
    void start();

    /**
     * @return returns if the command has finished executing
     */
    boolean done();

    /**
     * behavior to be executed repeatedly until the command is completed
     */
    void execute();

    /**
     * @param interrupted whether the command was interrupted or ended normally
     *                    behavior to be executed when the command ends
     */
    void end(boolean interrupted);

    /**
     * @return a copy of the command
     */
    ICommand copy();

    /**
     * @param then command to run after this one
     * @return a Sequential group with this command followed by the given command
     */
    default Sequential then(ICommand then) {
        return new Sequential(this, then);
    }

    /**
     * @param with command to run alongside this one
     * @return a Parallel group with this command running alongside the given
     *         command
     */
    default Parallel with(ICommand with) {
        return new Parallel(this, with);
    }

    /**
     * @param milliseconds time in milliseconds before the command times out
     * @return a new Race group with this command racing against a wait command
     */
    default Race timeoutAfter(int milliseconds) {
        return new Race(
                this,
                new Wait(milliseconds));
    }
}
