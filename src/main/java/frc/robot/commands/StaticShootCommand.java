package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.rollerfloor.RollerFloor;
import frc.robot.subsystems.shooter.Shooter;

/**
 * Static shoot command for initial testing. No auto-align or distance interpolation.
 *
 * <p>Sequence:
 *
 * <ol>
 *   <li>Immediately: move hood to position 0, spin shooter at 7 V.
 *   <li>After 1.5 s: start feeder + roller floor, move intake to partial-stow.
 * </ol>
 *
 * On end: stop shooter, feeder, roller floor; redeploy intake and resume intaking.
 */
public class StaticShootCommand extends Command {

  private static final double SHOOTER_VOLTS = 4.5;
  private static final double FEEDER_DELAY_SECONDS = 1.0;
  private static final double INTAKE_RETRACT_SECONDS = 2.0;

  private final Shooter shooter;
  private final Hood hood;
  private final Feeder feeder;
  private final RollerFloor rollerFloor;
  private final Intake intake;

  private final Timer timer = new Timer();
  private boolean feedingStarted = false;

  public StaticShootCommand(
      Shooter shooter, Hood hood, Feeder feeder, RollerFloor rollerFloor, Intake intake) {
    this.shooter = shooter;
    this.hood = hood;
    this.feeder = feeder;
    this.rollerFloor = rollerFloor;
    this.intake = intake;
    addRequirements(shooter, hood, feeder, rollerFloor, intake);
  }

  @Override
  public void initialize() {
    timer.restart();
    feedingStarted = false;
    hood.setAngle(0.25);
    shooter.runVolts(SHOOTER_VOLTS);
  }

  @Override
  public void execute() {
    if (!feedingStarted && timer.hasElapsed(FEEDER_DELAY_SECONDS)) {
      feeder.runForward();
      rollerFloor.runForward();
      feedingStarted = true;
    }

    if (timer.hasElapsed(INTAKE_RETRACT_SECONDS)) {
      intake.partialStow();
    }
  }

  @Override
  public void end(boolean interrupted) {
    shooter.stop();
    feeder.stop();
    rollerFloor.stop();
    intake.deploy();
    timer.stop();
    hood.setAngle(0.0);
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}
