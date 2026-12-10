// package frc.robot.Gripper.subsystems.commands;

// import edu.wpi.first.math.MathUtil;
// import edu.wpi.first.util.sendable.SendableBuilder;
// import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
// import edu.wpi.first.wpilibj2.command.Command;
// import frc.robot.Gripper.subsystems.subsystems.SubsystemGripper;

// public class Tests extends Command {

//   private final SubsystemGripper gripperSub;

//   // Hard safety limit: motors will NEVER exceed 25% power during testing
//   private static final double MAX_TEST_POWER = 0.25;

//   private double pitchPower = 0.0;
//   private double rollPower = 0.0;

//   public Tests(SubsystemGripper gripperSub) {
//     this.gripperSub = gripperSub;
//     addRequirements(gripperSub);
//     SmartDashboard.putData("Wrist FF Test", this);
//   }

//   @Override
//   public void initSendable(SendableBuilder builder) {
//     super.initSendable(builder);
//     builder.addDoubleProperty(
//         "Pitch Power (-0.25 to 0.25)",
//         () -> pitchPower,
//         // Clamps any input from Elastic so typos cannot exceed MAX_TEST_POWER
//         (val) -> pitchPower = MathUtil.clamp(val, -MAX_TEST_POWER, MAX_TEST_POWER));

//     builder.addDoubleProperty(
//         "Roll Power (-0.25 to 0.25)",
//         () -> rollPower,
//         (val) -> rollPower = MathUtil.clamp(val, -MAX_TEST_POWER, MAX_TEST_POWER));
//   }

//   @Override
//   public void initialize() {
//     pitchPower = 0.0;
//     rollPower = 0.0;
//   }

//   @Override
//   public void execute() {
//     // Clamps final motor outputs as an extra safety layer
//     double leftMotorPower = MathUtil.clamp(pitchPower + rollPower, -MAX_TEST_POWER, MAX_TEST_POWER);
//     double rightMotorPower = MathUtil.clamp(pitchPower - rollPower, -MAX_TEST_POWER, MAX_TEST_POWER);

//     gripperSub.setPowerWrist(leftMotorPower, rightMotorPower);
//   }

//   @Override
//   public void end(boolean interrupted) {
//     gripperSub.stopWristMotors();
//   }

//   @Override
//   public boolean isFinished() {
//     return false;
//   }
// }
