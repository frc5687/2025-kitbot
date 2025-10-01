package org.frc5687.robot.subsystems.elevator;

import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;

import org.frc5687.robot.Constants;
import org.frc5687.robot.RobotMap;
import org.frc5687.robot.util.CTREUtil;
import org.frc5687.robot.util.TunableDouble;

public class HardwareElevatorIO implements ElevatorIO {
    // motors
    private final TalonFX _eastMotor;
    private final TalonFX _westMotor;

    // status signals
    private final StatusSignal<Angle> _eastPosition;
    private final StatusSignal<Angle> _westPosition;
    private final StatusSignal<Current> _eastCurrent;
    private final StatusSignal<Current> _westCurrent;

    // control requests
    private final PositionTorqueCurrentFOC _eastPositionTorqueRequest;
    private final Follower _westFollowerRequest;
    private static final VoltageOut _zeroVolts = new VoltageOut(0);

    // tunable parameters
    private TunableDouble _positionDifferenceThreshold = new TunableDouble("Elevator", "Safety Threshold", 0.05);

    private TunableDouble _kP = new TunableDouble("Elevator", "kP", 13);
    private TunableDouble _kI = new TunableDouble("Elevator", "kI", 0);
    private TunableDouble _kD = new TunableDouble("Elevator", "kD", 1);
    private TunableDouble _kG = new TunableDouble("Elevator", "kG", -1);

    private TunableDouble _motionMagicVelocity = new TunableDouble("Elevator", "Motion Magic Velocity (rot.sec)", 1000);
    private TunableDouble _motionMagicAcceleration = new TunableDouble("Elevator", "Motion Magic Accel (rot.sec^2)", 1000);
    private TunableDouble _motionMagicJerk = new TunableDouble("Elevator", "Motion Magic Jerk (rot.sec^3)", 1000);

    // safety trip
    private boolean _safetyTripped = false;

    public HardwareElevatorIO() {

        _eastMotor = new TalonFX(RobotMap.CAN.TALONFX.EAST_ELEVATOR, Constants.Elevator.CANBUS);
        _westMotor = new TalonFX(RobotMap.CAN.TALONFX.WEST_ELEVATOR, Constants.Elevator.CANBUS);

        // reset elevator zero when code starts
        _eastMotor.setPosition(0);
        _westMotor.setPosition(0);

        _eastPosition = _eastMotor.getPosition();
        _westPosition = _westMotor.getPosition();
        _eastCurrent = _eastMotor.getTorqueCurrent();
        _westCurrent = _westMotor.getTorqueCurrent();
        _eastPositionTorqueRequest = new PositionTorqueCurrentFOC(0).withSlot(0);
        _westFollowerRequest = new Follower(RobotMap.CAN.TALONFX.EAST_ELEVATOR, true);

        configureMotor(_eastMotor, true);
        configureMotor(_westMotor, false);
        //_westMotor.setControl(_westFollowerRequest);
    }

    @Override
    public void updateInputs(ElevatorInputs inputs) {
        StatusSignal.refreshAll(_eastPosition, _westPosition, _eastCurrent, _westCurrent);

        
        double eastPositionMeters =
                Units.rotationsToRadians(_eastPosition.getValueAsDouble())
                        * Constants.Elevator.DRUM_RADIUS
                        / Constants.Elevator.GEAR_RATIO;

        double westPositionMeters =
                Units.rotationsToRadians(_westPosition.getValueAsDouble())
                        * Constants.Elevator.DRUM_RADIUS
                        / Constants.Elevator.GEAR_RATIO;

        inputs.heightMeters = (eastPositionMeters + westPositionMeters) / 2.0;
        if (Math.abs(eastPositionMeters - westPositionMeters) > _positionDifferenceThreshold.get()) {
            _safetyTripped = true;
        }
        inputs.safetyTripped = _safetyTripped;
    }

    @Override
    public void writeOutputs(ElevatorOutputs outputs) {
        if (_safetyTripped) {
            System.err.println("ERROR: ELEVATOR SAFETY TRIPPED - MOTORS DISABLED UNTIL RESET");
            // Stop motors
            _eastMotor.setControl(_zeroVolts);
            _westMotor.setControl(_zeroVolts);
            return;
        }

        if (_kP.hasChanged() || _kI.hasChanged() || _kD.hasChanged()) {
            Slot0Configs config = new Slot0Configs().withKP(_kP.get()).withKI(_kI.get()).withKD(_kD.get());
            _eastMotor.getConfigurator().apply(config);
            _westMotor.getConfigurator().apply(config);
        }

        if (_motionMagicVelocity.hasChanged() || _motionMagicAcceleration.hasChanged()
                || _motionMagicJerk.hasChanged()) {
            // reconfigure motion magic constants
            MotionMagicConfigs configs = new MotionMagicConfigs()
                    .withMotionMagicCruiseVelocity(_motionMagicVelocity.get())
                    .withMotionMagicAcceleration(_motionMagicAcceleration.get())
                    .withMotionMagicJerk(_motionMagicJerk.get());

            _eastMotor.getConfigurator().apply(configs);
            _westMotor.getConfigurator().apply(configs);
        }
        double eastRotations = 
        Units.radiansToRotations(outputs.desiredHeight / Constants.Elevator.DRUM_RADIUS)
                        * Constants.Elevator.GEAR_RATIO;
        _eastMotor.setControl(
                _eastPositionTorqueRequest.withPosition(eastRotations)
                        .withFeedForward(_kG.get()));
        _westMotor.setControl(_westFollowerRequest);
        
    }

    private void configureMotor(TalonFX motor, boolean isInverted) {
        var config = new TalonFXConfiguration();

        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.MotorOutput.Inverted = isInverted ? InvertedValue.Clockwise_Positive
                : InvertedValue.CounterClockwise_Positive;

        config.Voltage.withPeakForwardVoltage(Volts.of(12)).withPeakReverseVoltage(Volts.of(-12));

        config.MotionMagic.MotionMagicCruiseVelocity = _motionMagicVelocity.get();
        config.MotionMagic.MotionMagicAcceleration = _motionMagicAcceleration.get();
        config.MotionMagic.MotionMagicJerk = _motionMagicJerk.get();

        config.Slot0.kP = _kP.get();
        config.Slot0.kI = _kI.get();
        config.Slot0.kD = _kD.get();

        CTREUtil.applyConfiguration(motor, config);
    }

    public void setPID(double kP, double kI, double kD, double kV, double kS, double kA, double kG) {
        Slot0Configs config = new Slot0Configs();
        config.kP = kP;
        config.kI = kI;
        config.kD = kD;
        config.kV = kV;
        config.kA = kA;
        config.kS = kS;
        config.kG = kG;

        CTREUtil.applyConfiguration(_eastMotor, config);
        CTREUtil.applyConfiguration(_westMotor, config);
    }
}
