// package frc.robot.Gripper.subsystems.commands;

// import static frc.robot.Gripper.subsystems.constants.ConstantsGripper.*;

// import edu.wpi.first.util.sendable.SendableBuilder;
// import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
// import edu.wpi.first.wpilibj2.command.Command;
// import frc.robot.Gripper.subsystems.subsystems.SubsystemGripper;

// public class Gripper_Command extends Command {

//   // =========================================================================
//   // Subsystem & Target Angles
//   // =========================================================================

//   private final SubsystemGripper gripperSub;
//   private double targetPitch = 0;
//   private double targetRoll = 0;

//   // =========================================================================
//   // Constructor
//   // =========================================================================

//   public Gripper_Command(
//       SubsystemGripper gripperSub) {
//     this.gripperSub = gripperSub;
//     addRequirements(gripperSub);

//     SmartDashboard.putData("Gripper Command", this);
//   }

  
//   @Override
//   public void initSendable(SendableBuilder builder) {
//     super.initSendable(builder);
//     builder.addDoubleProperty(
//         "Target Pitch (Deg)",
//         () -> Math.toDegrees(targetPitch),
//         (deg) -> targetPitch = Math.toRadians(deg));
//     builder.addDoubleProperty(
//         "Target Roll (Deg)",
//         () -> Math.toDegrees(targetRoll),
//         (deg) -> targetRoll = Math.toRadians(deg));
//   }

//   // =========================================================================
//   // Command Lifecycle
//   // =========================================================================

//   @Override
//   public void initialize() {
//   }

//   @Override
//   public void execute() {
//     switch (gripperSub.getState()) {
//       case IDLE:
//         gripperSub.stopClaw();
//         gripperSub.stopWristMotors();
//         break;

//       case POSE1, POSE2:
//         if (gripperSub.SecuringClaw()) {
//           gripperSub.setClawPower(0);
//         } else {
//           gripperSub.setClawPower(POWER_CLAW);
//         }
//         // Pitch: 45°, Roll: 90°
//         gripperSub.setWristPosition(gripperSub.getState().targetPitchRadians,
//             gripperSub.getState().targetRollRadians);

//         break;
//       // case SECURING:
//       //   if (gripperSub.SecuringClaw()) {
//       //     gripperSub.setClawPower(0);
//       //   } else {
//       //     gripperSub.setClawPower(POWER_CLAW);
//       //   }
//       //   break;

//       case MANUAL:
//         // Uses the live Target Pitch (Deg) & Target Roll (Deg) values from Elastic
//         gripperSub.setWristPosition(targetPitch, targetRoll);
//         break;
//     }
//   }

//   @Override
//   public void end(boolean interrupted) {
//     gripperSub.stopClaw();
//     gripperSub.stopWristMotors();
//   }

//   @Override
//   public boolean isFinished() {
//     return false;
//   }
// }
