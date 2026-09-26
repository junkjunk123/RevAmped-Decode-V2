package org.firstinspires.ftc.teamcode.utils.commands;

import org.firstinspires.ftc.teamcode.ivy.ICommand;
import org.firstinspires.ftc.teamcode.ivy.commands.Instant;
import org.firstinspires.ftc.teamcode.ivy.commands.WaitUntil;
import org.firstinspires.ftc.teamcode.ivy.groups.Race;
import org.firstinspires.ftc.teamcode.ivy.groups.Sequential;

import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.Supplier;

public class SimpleStateMachine<T> extends StateMachine<T> {
    private final AtomicInteger abortCounter = new AtomicInteger();

    public SimpleStateMachine(T initialState) {
        super(initialState);
    }

    public ICommand runTransition(ICommand transition, Supplier<T> newState) {
        return new Sequential(
                new Instant(() -> {if (currentGraphElement instanceof Edge) abortCounter.incrementAndGet();}),
                run(transition, newState)
        );
    }

    private ICommand run(ICommand transition, Supplier<T> newState) {
        AtomicInteger current = new AtomicInteger();
        return new Race(
                new Sequential(
                        new Instant(() -> {
                            currentGraphElement = new Edge(newState.get(), transition);
                            current.set(abortCounter.get());
                        }),
                        transition,
                        new Instant(() -> setCurrentState(newState.get()))
                ),
                new WaitUntil(() -> abortCounter.get() > current.get())
        );
    }

}
