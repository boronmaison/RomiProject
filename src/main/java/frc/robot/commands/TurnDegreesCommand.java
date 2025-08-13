package frc.robot.commands;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.CommandBase;
import frc.robot.subsystems.Drivetrain;

public class TurnDegreesCommand extends CommandBase {
    private final Drivetrain drivetrain;
    private final PIDController pid;
    private final double targetAngle;
    private final double speed;

    public TurnDegreesCommand(double speed, double angle, Drivetrain drivetrain) {
        this.drivetrain = drivetrain;
        this.targetAngle = angle;
        this.speed = speed;

        this.pid = new PIDController(0.015, 0, 0.003);
        this.pid.enableContinuousInput(-180, 180);
        this.pid.setTolerance(1.0);

        addRequirements(drivetrain);
    }

    @Override
    public void initialize() {
        drivetrain.resetGyro();
    }

    @Override
    public void execute() {
        double output = pid.calculate(drivetrain.getHeading(), targetAngle);
        drivetrain.arcadeDrive(0, output * speed);
    }

    @Override
    public boolean isFinished() {
        return pid.atSetpoint();
    }

    @Override
    public void end(boolean interrupted) {
        drivetrain.arcadeDrive(0, 0);
    }
}
