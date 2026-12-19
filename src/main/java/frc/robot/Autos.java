// package frc.robot;



// import frc.robot.subsystems.Shooter;
// import choreo.auto.AutoChooser;
// import choreo.auto.AutoFactory;
// import edu.wpi.first.wpilibj2.command.Commands;

// public class Autos {

//     private final AutoFactory autoFactory;
//     private AutoChooser autoChooser;

//     Autos(
//         Shooter shooter
//         ){
//             // autoFactory = new AutoFactor;(
//             //     swerve::getEstimatedPosition,
//             //     swerve::setOdometry,
//             //     swerve::followTrajectory,
//             //     true,
//             //     swerve);
//             autoChooser = new AutoChooser();

//             autoChooser.addRoutine("sample auto", () -> sampleAuto(shooter, indexer));
//         }

//     private AutoRoutine sampleAuto(Shooter shooter) {
//         AutoRoutine routine = autoFactory.newRoutine("taxi");
//         AutoTrajectory move = routine.trajectory("sampleAuto");

//         routine.active().onTrue(Commands.sequence(move.resetOdometry(), move.cmd()));


//     }




  
//}
