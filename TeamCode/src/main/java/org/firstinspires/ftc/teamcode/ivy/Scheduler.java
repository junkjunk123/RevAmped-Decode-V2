package org.firstinspires.ftc.teamcode.ivy;

import org.firstinspires.ftc.teamcode.ivy.Chainability;
import org.firstinspires.ftc.teamcode.ivy.ICommand;
import org.firstinspires.ftc.teamcode.ivy.Interruptibility;
import org.firstinspires.ftc.teamcode.ivy.commands.Instant;
import org.firstinspires.ftc.teamcode.ivy.commands.WaitUntil;
import org.firstinspires.ftc.teamcode.ivy.groups.Sequential;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Iterator;
import java.util.LinkedList;
import java.util.List;
import java.util.Set;
import java.util.concurrent.atomic.AtomicReference;

/**
 * The Scheduler is responsible for managing and executing commands.
 * It ensures that commands are scheduled according to their requirements,
 * interruptibility, and chainability.
 * 
 * @version 1.0
 * @author Baron Henderson
 * @author Kabir Goyal
 */
public class Scheduler {
    private static final Scheduler instance = new Scheduler();
    private final LinkedList<org.firstinspires.ftc.teamcode.ivy.ICommand> commands = new LinkedList<>();
    private final HashMap<Object, org.firstinspires.ftc.teamcode.ivy.ICommand> commandMap = new HashMap<>();

    /**
     * Gets the singleton instance of the Scheduler
     * 
     * @return
     */
    public static Scheduler getInstance() {
        return instance;
    }

    /**
     * Removes a command from the scheduler
     * 
     * @param cmd command to be removed
     */
    private void remove(org.firstinspires.ftc.teamcode.ivy.ICommand cmd) {
        commands.remove(cmd);
        removeRequirements(cmd);
    }

    /**
     * Removes the requirements of a command from the command map
     * 
     * @param cmd command whose requirements are to be removed
     */
    private void removeRequirements(org.firstinspires.ftc.teamcode.ivy.ICommand cmd) {
        for (Object req : cmd.getRequirements()) {
            commandMap.remove(req);
        }
    }

    /**
     * Schedules one or more commands for execution <b>in parallel</b>
     * 
     * @param cmds commands to be scheduled
     */
    public void schedule(org.firstinspires.ftc.teamcode.ivy.ICommand... cmds) {
        for (org.firstinspires.ftc.teamcode.ivy.ICommand cmd : cmds) {
            List<Object> requirements = cmd.getRequirements();
            List<Object> conflictObjects = new ArrayList<>();
            for (Object req : requirements) {
                if (commandMap.containsKey(req)) {
                    conflictObjects.add(req);
                }
            }
            if (!conflictObjects.isEmpty()) {
                Interruptibility interruptibility = Interruptibility.INTERRUPTIBLE;
                Set<org.firstinspires.ftc.teamcode.ivy.ICommand> conflictingInterruptibleCommands = new HashSet<>();
                for (Object conflictObject : conflictObjects) {
                    org.firstinspires.ftc.teamcode.ivy.ICommand conflictingCommand = commandMap.get(conflictObject);
                    if (conflictingCommand.getInterruptibility() == Interruptibility.UNINTERRUPTIBLE) {
                        interruptibility = Interruptibility.UNINTERRUPTIBLE;
                        break;
                    } else if (conflictingCommand.getInterruptibility() == Interruptibility.INTERRUPTIBLE) {
                        conflictingInterruptibleCommands.add(conflictingCommand);
                    }
                }
                if (interruptibility == Interruptibility.INTERRUPTIBLE) {
                    for (org.firstinspires.ftc.teamcode.ivy.ICommand conflictingCommand : conflictingInterruptibleCommands) {
                        conflictingCommand.end(true);
                        remove(conflictingCommand);
                    }
                    commands.add(cmd);
                    cmd.start();
                    for (Object req : cmd.getRequirements()) {
                        commandMap.put(req, cmd);
                    }
                } else if (cmd.getChainability() == Chainability.CHAINABLE) {
                    AtomicReference<Sequential> wrapperRef = new AtomicReference<>();

                    Sequential wrapper = new Sequential(
                            new WaitUntil(() -> {
                                for (Object req : requirements) {
                                    if (commandMap.containsKey(req)) {
                                        org.firstinspires.ftc.teamcode.ivy.ICommand conflictingCommand = commandMap.get(req);
                                        if (conflictingCommand
                                                .getInterruptibility() == Interruptibility.UNINTERRUPTIBLE) {
                                            return false;
                                        }
                                    }
                                }
                                return true;
                            }),
                            new Instant(() -> {
                                Set<org.firstinspires.ftc.teamcode.ivy.ICommand> conflictingCommands = new HashSet<>();
                                for (Object conflictObject : conflictObjects) {
                                    org.firstinspires.ftc.teamcode.ivy.ICommand conflictingCommand = commandMap.get(conflictObject);
                                    if (conflictingCommand != null) {
                                        conflictingCommands.add(conflictingCommand);
                                    }
                                }
                                for (org.firstinspires.ftc.teamcode.ivy.ICommand conflictingCommand : conflictingCommands) {
                                    conflictingCommand.end(true);
                                    remove(conflictingCommand);
                                }

                                for (Object req : cmd.getRequirements()) {
                                    commandMap.put(req, wrapperRef.get());
                                }
                            }),
                            cmd);

                    wrapperRef.set(wrapper);
                    commands.add(wrapper);

                }
            } else {
                commands.add(cmd);
                cmd.start();
                for (Object req : cmd.getRequirements()) {
                    commandMap.put(req, cmd);
                }
            }
        }
    }

    /**
     * Executes all scheduled commands <b>in parallel</b>. This method should be
     * called
     * periodically
     */
    public void execute() {
        if (!commands.isEmpty()) {
            List<org.firstinspires.ftc.teamcode.ivy.ICommand> copy = new ArrayList<>(commands);
            Iterator<org.firstinspires.ftc.teamcode.ivy.ICommand> it = copy.iterator();
            while (it.hasNext()) {
                ICommand command = it.next();
                if (command.done()) {
                    command.end(false);
                    removeRequirements(command);
                    it.remove();
                } else {
                    command.execute();
                }
            }
        }
    }

    /**
     * Resets the scheduler by clearing all scheduled commands
     */
    public void reset() {
        commands.clear();
        commandMap.clear();
    }

}
