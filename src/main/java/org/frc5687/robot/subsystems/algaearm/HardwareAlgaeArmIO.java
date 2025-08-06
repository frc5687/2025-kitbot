package org.frc5687.robot.subsystems.algaearm;

import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RevolutionsPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix.motorcontrol.TalonSRXControlMode;
import com.ctre.phoenix.motorcontrol.can.TalonSRX;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.signals.UpdateModeValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;

import org.frc5687.robot.Constants;
import org.frc5687.robot.RobotMap;
import org.frc5687.robot.subsystems.SubsystemIO;
import org.frc5687.robot.util.CTREUtil;
import org.frc5687.robot.util.EpilogueLog;
import org.frc5687.robot.util.TunableDouble;

public class HardwareAlgaeArmIO implements SubsystemIO<AlgaeInputs, AlgaeOutputs>, EpilogueLog {
    private final TalonFX _pivotMotor;
    private final TalonFX _outerWheelMotor;
    private final TalonSRX _innerWheelMotor;

    private final PositionTorqueCurrentFOC _pivotFOC = new PositionTorqueCurrentFOC(0);
    private final VelocityTorqueCurrentFOC _wheelFOC = new VelocityTorqueCurrentFOC(0).withUpdateFreqHz(1000.0);

    private final CANcoder _cancoder;
    private final StatusSignal<Angle> _absoluteAngle;
    private final StatusSignal<AngularVelocity> _wheelRPM;
    private final CANrange _canRange;
    private final StatusSignal<Boolean> _isDetected;
    private final Debouncer _debouncer;

    private final TunableDouble pivot_kP = new TunableDouble("AlgaeArm", "Pivot kP", 300);
    private final TunableDouble pivot_kD = new TunableDouble("AlgaeArm", "Pivot kD", 35.25);
    private final TunableDouble pivot_kG = new TunableDouble("AlgaeArm", "Pivot Gravity Feedforward", 2.8);

    private final TunableDouble wheel_kP = new TunableDouble("AlgaeArm", "Wheel kP", 2);
    private final TunableDouble wheel_kI = new TunableDouble("AlgaeArm", "Wheel kI", 0.0);
    private final TunableDouble wheel_kV = new TunableDouble("AlgaeArm", "Wheel kV", 1.6);
    private final TunableDouble wheel_kS = new TunableDouble("AlgaeArm", "Wheel kS", 0.0);

    private double gravityFeedforward;

    public HardwareAlgaeArmIO() {
        // cancoder
        _cancoder = new CANcoder(RobotMap.CAN.CANCODER.ALGAE_ENCODER, Constants.AlgaeArm.CANBUS);
        configureCancoder();
        _absoluteAngle = _cancoder.getAbsolutePosition();

        _canRange = new CANrange(RobotMap.CAN.CANRANGE.ALGAE_ARM, Constants.AlgaeArm.CANBUS);
        configureCanrange(_canRange);
        _isDetected = _canRange.getIsDetected();

        _debouncer = new Debouncer(0, DebounceType.kBoth);

        _pivotMotor = new TalonFX(RobotMap.CAN.TALONFX.ALGAE_PIVOT, Constants.AlgaeArm.CANBUS);
        configureMotor(_pivotMotor, true, true);
        _pivotMotor.getConfigurator().apply(new Slot0Configs().withKP(pivot_kP.get()).withKD(pivot_kD.get()));

        _outerWheelMotor = new TalonFX(RobotMap.CAN.TALONFX.ALGAE_OUTER_WHEEL, Constants.AlgaeArm.CANBUS);
        configureMotor(_outerWheelMotor, true, false);
        _outerWheelMotor.getConfigurator().apply(new Slot0Configs().withKP(wheel_kP.get()).withKI(wheel_kI.get()).withKV(wheel_kV.get()).withKS(wheel_kS.get()));
        _wheelRPM = _outerWheelMotor.getVelocity();

        _innerWheelMotor = new TalonSRX(RobotMap.CAN.TALONSRX.ALGAE_INNER_WHEEL);
    }


    @Override
    public void updateInputs(AlgaeInputs inputs) {
        StatusSignal.refreshAll(_absoluteAngle, _isDetected, _wheelRPM);
        inputs.angleRads = _absoluteAngle.getValue().in(Radians);
        inputs.algaeDetected = _debouncer.calculate(_isDetected.getValue());
        inputs.outerWheelRPM = _wheelRPM.getValue().in(RevolutionsPerSecond) * 60;
        gravityFeedforward = Math.cos(inputs.angleRads) * pivot_kG.get();
    }

    @Override
    public void writeOutputs(AlgaeOutputs outputs) {
        _pivotMotor.setControl(_pivotFOC.withPosition(Units.radiansToRotations(outputs.setpoint.armAngle)).withFeedForward(gravityFeedforward));
        _outerWheelMotor.setControl(_wheelFOC.withVelocity(outputs.outerWheelRPM / 60));
        _innerWheelMotor.set(TalonSRXControlMode.PercentOutput, outputs.innerWheelVolts / 12);
        if (pivot_kP.hasChanged() || pivot_kD.hasChanged()) {
            // update pivot motor pid
            _pivotMotor.getConfigurator().apply(new Slot0Configs().withKP(pivot_kP.get()).withKD(pivot_kD.get()));
        }
        if (wheel_kP.hasChanged() || wheel_kV.hasChanged() || wheel_kS.hasChanged() || wheel_kI.hasChanged()) {
            // update wheel pid
            _outerWheelMotor.getConfigurator().apply(new Slot0Configs().withKP(wheel_kP.get()).withKI(wheel_kI.get()).withKV(wheel_kV.get()).withKS(wheel_kS.get()));
        }
        log("arm setpoint (rad)", outputs.setpoint.armAngle);
    }

    private void configureCancoder() {
        var _cancoderConfigs = new CANcoderConfiguration();
        _cancoderConfigs.MagnetSensor.withAbsoluteSensorDiscontinuityPoint(Rotations.of(0.5));
        _cancoderConfigs.MagnetSensor.MagnetOffset = Constants.AlgaeArm.ENCODER_OFFSET;
        _cancoderConfigs.MagnetSensor.SensorDirection = SensorDirectionValue.Clockwise_Positive;
        _cancoder.getConfigurator().apply(_cancoderConfigs);
    }

    private void configureCanrange(CANrange range) {
        var canrangeConfigs = new CANrangeConfiguration();
        canrangeConfigs.ToFParams.UpdateMode = UpdateModeValue.ShortRange100Hz;
        canrangeConfigs.FovParams.FOVRangeX = 7;
        canrangeConfigs.FovParams.FOVRangeY = 7;
        canrangeConfigs.ProximityParams.ProximityThreshold = 0.08;
        canrangeConfigs.ProximityParams.ProximityHysteresis = 0.02;
        range.getConfigurator().apply(canrangeConfigs);
    }

    private void configureMotor(TalonFX motor, boolean isInverted, boolean attachCANcoder) {
        var config = new TalonFXConfiguration();

        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        config.MotorOutput.Inverted =
                isInverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;

        config.Voltage.withPeakForwardVoltage(Volts.of(12)).withPeakReverseVoltage(Volts.of(-12));
        if (attachCANcoder) {
            config.Feedback.FeedbackRemoteSensorID = RobotMap.CAN.CANCODER.ALGAE_ENCODER;
            config.Feedback.RotorToSensorRatio = Constants.AlgaeArm.PIVOT_GEAR_RATIO;
            config.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;
        }
        CTREUtil.applyConfiguration(motor, config);
    }


    @Override
    public String getLogBase() {
        return "AlgaeArm";
    }
}
