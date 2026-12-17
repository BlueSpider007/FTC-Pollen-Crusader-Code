package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.DriveConstants.Wheel;
import static org.firstinspires.ftc.teamcode.DriveConstants.VelocityMode;

/** Optional CSV in logcat. Use the existing sensor sample, with no extra hub reads. */
final class DriveTrace {
    static final String HEADER = "time_s,dt_s,state,mode,gear,scale,limited,"
            + "left_goal_tps,left_read_tps,right_goal_tps,right_read_tps,"
            + "yaw_goal_rad_s,yaw_cmd_rad_s,yaw_read_rad_s,encoder_rad_s,"
            + "zero_deg,heading_goal_deg,heading_read_deg,phase_deg,"
            + "velocity_mode,left_power,right_power,left_i_power,right_i_power";

    static String row(double time, double dt, DriveController drive, DriversWish wish, double[] measured) {
        try {
            int left = Wheel.BACK_LEFT.ordinal(), right = Wheel.BACK_RIGHT.ordinal();
            CrabDrive crab = drive.crab;
            String angles = drive.mode == DriversWish.Mode.CRAB
                    ? Math.toDegrees(crab.zero) + "," + Math.toDegrees(crab.target) + ","
                        + Math.toDegrees(crab.heading) + "," + Math.toDegrees(crab.phase)
                    : ",,,";
            // Hub velocity targets do not expose the firmware's internal power command.
            String power = ",,,";
            if (drive.velocityMode == VelocityMode.SOFTWARE_PIDF) {
                VelocityPidf l = drive.software[left], r = drive.software[right];
                power = l.power + "," + r.power + "," + l.integral + "," + r.integral;
            }
            return time + "," + dt + "," + drive.state + "," + drive.mode + "," + wish.gear + ","
                    + wish.speedScale() + "," + drive.limited + ","
                    + drive.motorGoalTps(left) + "," + measured[left] + ","
                    + drive.motorGoalTps(right) + "," + measured[right] + ","
                    + drive.targetYaw + "," + drive.commandedYaw + "," + drive.measuredYaw + ","
                    + drive.encoderYaw + "," + angles + "," + drive.velocityMode + "," + power;
        } catch (RuntimeException error) {
            throw new IllegalStateException("Could not format the tuning sample", error);
        }
    }
}
