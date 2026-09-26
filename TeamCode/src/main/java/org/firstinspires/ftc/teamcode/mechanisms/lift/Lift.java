package org.firstinspires.ftc.teamcode.mechanisms.lift;

import org.firstinspires.ftc.teamcode.ivy.ICommand;
import org.firstinspires.ftc.teamcode.ivy.commands.Instant;
import org.firstinspires.ftc.teamcode.ivy.commands.Wait;
import org.firstinspires.ftc.teamcode.ivy.groups.Sequential;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.hardware.HwCRServo;

public class Lift extends HwCRServo {
    public static double TIME;

    public Lift(HardwareMap hwMap) {
        super(hwMap, "lift");
    }

    public ICommand lift() {
        return new Sequential(
                new Instant(() -> setPower(1)),
                new Wait(TIME),
                new Instant(() -> setPower(0))
        );
    }
}
