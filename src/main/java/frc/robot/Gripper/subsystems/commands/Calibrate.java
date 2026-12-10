// package frc.robot.Gripper.subsystems.commands;

// import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
// import edu.wpi.first.wpilibj2.command.Command;
// import frc.robot.Gripper.subsystems.subsystems.SubsystemGripper;
// import frc.robot.Gripper.subsystems.constants.ConstantsGripper.CalibrateSide;

// public class Calibrate extends Command {

//   private final SubsystemGripper gripperSub;
//   private final double calibratePower = 0.1; // Adjust this value as needed

//   boolean atPitch = false;
//   boolean atRoll = false;

//   public Calibrate(SubsystemGripper gripperSub) {
//     this.gripperSub = gripperSub;
//     addRequirements(gripperSub);
//   }

//   @Override
//   public void initialize() {
//   }

//   @Override
//   public void execute() {
//     atPitch = gripperSub.isPitchAtHomeLimit();
//     atRoll = gripperSub.isRollAtHomeLimit();
//     if(!atPitch) {
//         gripperSub.setPowerWrist(calibratePower, calibratePower);
//     } else if(!atRoll) {
//         gripperSub.setPowerWrist(calibratePower, -calibratePower);
//     } else {
//         gripperSub.stopWristMotors();
//         gripperSub.atCalibrationPoint();
//     }
//   }

//   @Override
//   public void end(boolean interrupted) {
//     gripperSub.stopWristMotors();
//   }

//   @Override
//   public boolean isFinished() {
//     return atPitch && atRoll;
//   }
// }
