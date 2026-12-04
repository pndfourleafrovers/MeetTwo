package org.firstinspires.ftc.teamcode.Auto;

import java.util.ArrayList;
import java.util.List;

public class AutoStateMachine {
    public interface State {

        //runs at start of each step
        default void start() {}
        
        //runs autocode loop
        boolean run ();

        //runs at the end of each step
        default void end () {}

        //telemetry step names
        default String name() {return getClass().getSimpleName(); }
    }

    //Creates array list, init at step 0, checks to see if done
    private final List<State> states = new ArrayList<>();
    private int index = 0;
    private boolean started = false;

    //links states together in order
    public AutoStateMachine add(State state){
        states.add(state);
        return this;
    }

    //loop until done
    public void update(){
        if (isFinished()) return;

        State current = states.get(index);

        if (!started){
            current.start();
            started = true;
        }

        //ends state and moves to the next step
        if (current.run()) {
            current.end();
            index++;
            started = false;
        }
    }

    //finished when out of steps
    public boolean isFinished() {
        return index >= states.size();
    }

    public String currentName() {
        return isFinished() ? "Done" : states.get(index).name();
    }

    public int currentIndex() { return index; }
    public int size() { return states.size(); }
}