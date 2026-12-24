package org.firstinspires.ftc.teamcode.robots.Catapultabot;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robots.csbot.util.TelemetryProvider;

import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.Map;

public class RRAuton implements TelemetryProvider {

    private Robot robot;


    private enum State {
        LAUNCH,
        TO_HIVE_A,
        TO_HIVE_B,
        GET_GARDEN,
        GET_FLOWER_A,
        GET_FLOWER_B,
        PARK
    }
    private final ElapsedTime autonTimer = new ElapsedTime();
    private State state;
    public static final double AUTON_DURATION_SECONDS = 30.0;

    public RRAuton(Robot robob){
        robot = robob;
    }

    public void start() {
        state = State.TO_HIVE_A;
        autonTimer.reset();

    }

    public void loop() {
        //NEED to add a step processer. EG.
        //tpo go hiveA - launch - garden - hiveb - launch - flowerA - ect
        //Final step shpould be to park.
        switch(state){
            case LAUNCH:
                //activate flywheel for 4 launched balls.
                //maybe call robot.flywheel.launch
                break;
            case TO_HIVE_A:
                //to the desired angle of the OPEN hive at the beggining of the match.
                //maybe use ODO or guess with IMU?
                //aim at hive at an angle if you can
                //go to garden after
                break;
            case TO_HIVE_B:
                //to the desired angle of the OPEN hive AFTER the first tip.
                //same as TO_HIVE_A but opposite side of map, and oposite sign shooting angle
                //then flower A
                break;
            case GET_GARDEN:
                //based off stating position, after hiveA, pick up four balls
                //then go to hive B
                break;
            case GET_FLOWER_A:
                //get all 4 balls in flower, then hiveB, then launch
                break;
            case GET_FLOWER_B:
                //same as A but diff location, launch at hive B again
                break;
            case PARK:
                //go to park and stop all systems, then go to teleOP
                break;
        }
    }
    public double getTimeRemaining() {
        return Math.max(0, AUTON_DURATION_SECONDS - autonTimer.seconds());
    }

    @Override
    public Map<String, Object> getTelemetry(boolean debug) {
        Map<String, Object> telemetry = new LinkedHashMap<>();

        telemetry.put("State", state);
        telemetry.put("Time Remaining", String.format("%.1fs", getTimeRemaining()));
        return telemetry;
    }

    @Override
    public String getTelemetryName() {
        return "RRAuton";
    }
}
