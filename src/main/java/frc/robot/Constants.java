package frc.robot;

import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.config.MAXMotionConfig.MAXMotionPositionMode;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.AbsoluteEncoderConfig;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DigitalInput;

public class Constants {

    public static final class DriveConstants {
        public static final double STATIC_DEADBAND = 0.10; // 10% Deadband before robot moves
        public static final double ROTATION_DEADBAND = 0.12; // 12% Deadband before robot rotates
        public static final double KINETIC_DEADBAND = 0.01; // 1% Deadband to perpendicular axis while robot is in
                                                            // motion

        public static final double TIME_TO_STOP = 0.5;
        public static final double INITIAL_LIMIT = 11.0;
        public static final double LIMIT_SCALE_PER_INCH = 0.93;
        public static final double LIMIT_SCALE_PER_INCH_AUTO_ALIGN = 0.93;
    }

    public static final class PathPlannerConstants {
        
    }

    public class ElevatorConstants {
        public static final int ELEVATOR_LEADER_LEFT_CAN_ID = 2; // Left (reads external encoder)
        public static final int ELEVATOR_FOLLOWER_RIGHT_CAN_ID = 1; // Right (reads bottom limit switch)
        public static final double ABS_ENC_OFFSET = 0;

        public static final boolean LEADER_INVERTED = false;
        public static final boolean FOLLOWER_INVERTED_FROM_LEADER = true;
        // public static final double RAMP_RATE = 0.001; // Not used.
        public static final int CURRENT_LIMIT = 75;

        public static final double OUTPUT_MAXIMUM = 1.0;
        public static final double OUTPUT_MINIMUM = -1.0;

        /**
         * External rotations are measured from the through-bore encoder seperate from the motor,
         * and internal rotations are measured from the encoder embedded within the motor.
         * 1 external rotation = 4.51772 internal rotations
         * 1 internal rotation = 0.22135 external rotation
         */
        public static final double INCHES_PER_INTERNAL_ROTATION = 22.0 / 9.0 / 4.0;
        // public static final double UPPER_SPROCKET_CIRCUMFERENCE_OLD = 1.7576 * Math.PI; // 22 tooth sprocket
        public static final double UPPER_SPROCKET_CIRCUMFERENCE = 22.0 / 4.0; // 22 tooth sprocket
        public static final double INCHES_PER_EXTERNAL_ROTATION = UPPER_SPROCKET_CIRCUMFERENCE / 2;
        public static final double INTERNAL_ROTS_PER_EXTERNAL_ROT = INCHES_PER_EXTERNAL_ROTATION / INCHES_PER_INTERNAL_ROTATION;
        public static final double INITIAL_HEIGHT_INCHES = 0;
        public static final double TOLERANCE_INCHES = 1.0;

        // Constants for going up
        public static final double P_UP = 0.4; //0.22, 0.25, 0.3
        public static final double I_UP = 0;

        public static final double D_UP = 0;
        public static final double FF_UP = .623;

        // public static final double MAX_VEL_UP = 4000 / INTERNAL_ROTS_PER_EXTERNAL_ROT; // We don't use maxMotion going up.
        // public static final double MAX_ACCEL_UP = 3500 / INTERNAL_ROTS_PER_EXTERNAL_ROT;
        // public static final double ALLOWERD_ERR_UP = 0.08 / INTERNAL_ROTS_PER_EXTERNAL_ROT;

        // Constants for going down
        public static final double P_DOWN = 0.18;
        public static final double I_DOWN = 0;
        public static final double D_DOWN = 0;
        public static final double FF_DOWN = 0.623;

        public static final double MAX_VEL_DOWN = 3500 / INTERNAL_ROTS_PER_EXTERNAL_ROT;
        public static final double MAX_ACCEL_DOWN = 5400 / INTERNAL_ROTS_PER_EXTERNAL_ROT * 1.75;
        public static final double ALLOWERD_ERR_DOWN = 1.0 / INTERNAL_ROTS_PER_EXTERNAL_ROT / 4;

        // Elevator Positions
        public static final double kSTOW = 0.4;
        public static final double kL1 = 2.75;
        public static final double kL2 = 7.04;
        public static final double kL3 = 15.3;
        public static final double kL4 = 26.5; //27
        public static final double kPROCESSOR = 0.5;
        public static final double kNET = 27.75;
        public static final double ALGAE_HIGH = kL3; // 10.53 for tophat
        public static final double ALGAE_LOW = kL2; // 2.75 for tophat
        // public static final double kSTOW = 0.4;
        // public static final double kL1 = 2.75;
        // public static final double kL2 = 7.04;
        // public static final double kL3 = 15.3;
        // public static final double kL4 = 26.4;
        // public static final double AUTO_L4 = 25.5;
        // public static final double kPROCESSOR = 0.2;
        // public static final double kNET = kL4;
        // public static final double ALGAE_HIGH = 15.75;
        // public static final double ALGAE_LOW = 9.8;

        public static final SparkFlexConfig MOTOR_CONFIG = new SparkFlexConfig() {
            {
                idleMode(IdleMode.kBrake);
                smartCurrentLimit(ElevatorConstants.CURRENT_LIMIT);
                inverted(ElevatorConstants.LEADER_INVERTED);
                // closedLoopRampRate(ElevatorConstants.RAMP_RATE); // Not used; negatively impacts deceleration while approaching hardstops.
                limitSwitch.reverseLimitSwitchEnabled(false);
                limitSwitch.forwardLimitSwitchEnabled(false);

                closedLoop.outputRange(-1.0, OUTPUT_MAXIMUM, ClosedLoopSlot.kSlot0) // kslot 0 is up (only kPosition is used)
                        .p(ElevatorConstants.P_UP, ClosedLoopSlot.kSlot0)
                        .i(ElevatorConstants.I_UP, ClosedLoopSlot.kSlot0)
                        .d(ElevatorConstants.D_UP, ClosedLoopSlot.kSlot0)
                        .feedbackSensor(FeedbackSensor.kAlternateOrExternalEncoder);
                // closedLoop.maxMotion.maxVelocity(MAX_VEL_UP, ClosedLoopSlot.kSlot0) // We don't use maxMotion going up due to inconsistent results.
                //         .maxAcceleration(MAX_ACCEL_UP, ClosedLoopSlot.kSlot0)
                //         .allowedClosedLoopError(ALLOWERD_ERR_UP, ClosedLoopSlot.kSlot0)
                //         .positionMode(MAXMotionPositionMode.kMAXMotionTrapezoidal, ClosedLoopSlot.kSlot0);

                closedLoop.outputRange(OUTPUT_MINIMUM, 1, ClosedLoopSlot.kSlot1) // kslot 1 is down (kMAXMotionPositionControl is used)
                        .p(ElevatorConstants.P_DOWN, ClosedLoopSlot.kSlot1)
                        .i(ElevatorConstants.I_DOWN, ClosedLoopSlot.kSlot1)
                        .d(ElevatorConstants.D_DOWN, ClosedLoopSlot.kSlot1)
                        .feedbackSensor(FeedbackSensor.kAlternateOrExternalEncoder);
                closedLoop.maxMotion.maxVelocity(MAX_VEL_DOWN, ClosedLoopSlot.kSlot1)
                        .maxAcceleration(MAX_ACCEL_DOWN, ClosedLoopSlot.kSlot1)
                        .allowedClosedLoopError(ALLOWERD_ERR_DOWN, ClosedLoopSlot.kSlot1);
            }
        };

    }

    public class EndEffectorConstants {
        public static final int EE_MOTOR_ID = 3;
        public static final int INTAKE_CURRENT_LIMIT = 60;
        public static final double INTAKE_RAMP_RATE = 0.1;
        public static final boolean INTAKE_INVERTED = true;

        // Coral Constants
        public static final double CORAL_INTAKE_SPEED = 0.2;
        public static final double CORAL_REVERSE_SPEED = -0.15;
        public static final double CORAL_REVERSE_SPEED2 = -0.25;
        public static final double CORAL_EJECT_SPEED = 0.5;
        public static final double ARM_CORAL_SPEED = 0;
        public static final double L1_CORAL_EJECT_SPEED = 0.25;

        // Algae Constants
        public static final double HAS_ALGAE_CURRENT = 30;
        public static final double ALGAE_INTAKE_SPEED = 0.75;
        public static final double ALGAE_HOLD_SPEED = 0.5;
        public static final double ALGAE_EJECT_SPEED = -1.0;
        
        public static final double ALGAE_TOP_HOLD_SPEED = 0.5;
        public static final double ALGAE_TOP_EJECT_SPEED = -1.0;

        public static final SparkFlexConfig MOTOR_CONFIG = new SparkFlexConfig() {
            {
                idleMode(IdleMode.kBrake);
                smartCurrentLimit(EndEffectorConstants.INTAKE_CURRENT_LIMIT);
                inverted(EndEffectorConstants.INTAKE_INVERTED);
                openLoopRampRate(EndEffectorConstants.INTAKE_RAMP_RATE);
                limitSwitch.reverseLimitSwitchEnabled(false);
                limitSwitch.forwardLimitSwitchEnabled(false);
            }
        };
    }

    public class WristConstants {
        // Wrist Position
        public static final double WRIST_INTAKE = 255.0; // 254
        public static final double WRIST_STOW = WRIST_INTAKE + 12 + 4;
        public static final double GROUND_INTAKE = WRIST_INTAKE + 70.0;
        public static final double GROUND_INTAKE2 = WRIST_INTAKE + 35.0;
        public static final double WRIST_PROCESSOR = WRIST_INTAKE + 23.0;
        public static final double WRIST_L1 = WRIST_INTAKE + 16.0;
        public static final double WRIST_L2 = WRIST_INTAKE + 39.0;
        public static final double WRIST_L3 = WRIST_L2;
        public static final double WRIST_L4 = WRIST_INTAKE + 40.0;  //46
        // public static final double WRIST_DEFAULT = WRIST_L3;
        public static final double WRIST_ALGAE_LOW = WRIST_INTAKE + 34.0;
        public static final double WRIST_ALGAE_HIGH = WRIST_INTAKE + 33.0;
        public static final double WRIST_DUNK_CORAL = WRIST_INTAKE;
        public static final double WRIST_NET_FLICK = (WRIST_INTAKE + 12) + 5;
        // public static final double WRIST_INTAKE = 255.0; // 254
        // public static final double WRIST_STOW = WRIST_INTAKE + 12;
        // public static final double REEF_ACQUIRE_ANGLE = WRIST_INTAKE + 22.0;
        // public static final double GROUND_INTAKE = WRIST_INTAKE + 70.0;
        // public static final double WRIST_PROCESSOR = WRIST_INTAKE + 23.0;
        // public static final double WRIST_HOVER = WRIST_INTAKE + 34.0;
        // public static final double WRIST_HOVER_L2 = WRIST_INTAKE + 39.0;
        // public static final double WRIST_HOVER_L4 = WRIST_INTAKE + 46.0; // +39
        // public static final double WRIST_ALGAE_LOW = WRIST_INTAKE + 41.0;
        // public static final double WRIST_ALGAE_HIGH = WRIST_INTAKE + 34.0;
        // public static final double WRIST_DUNK_CORAL = WRIST_INTAKE;
        // public static final double WRIST_L1 = WRIST_INTAKE;

        public static final int WRIST_CAN_ID = 4;
        public static final int WRIST_CURRENT_LIMIT = 30;
        public static final boolean MOTOR_INVERTED = true;
        public static final double RAMP_RATE = 0.1;
        public static final double WRIST_P = 0.025;
        public static final double WRIST_I = 0;
        public static final double WRIST_D = 0.04;

        public static final SparkMaxConfig MOTOR_CONFIG = new SparkMaxConfig() {
            {
                idleMode(IdleMode.kBrake);
                smartCurrentLimit(WristConstants.WRIST_CURRENT_LIMIT);
                inverted(WristConstants.MOTOR_INVERTED);
                openLoopRampRate(WristConstants.RAMP_RATE);
                closedLoop.p(WristConstants.WRIST_P);
                closedLoop.i(WristConstants.WRIST_I);
                closedLoop.d(WristConstants.WRIST_D);
                // closedLoop.maxMotion.allowedClosedLoopError(3);
                // closedLoop.maxMotion.maxAcceleration(100000);
                // closedLoop.maxMotion.maxVelocity(120000);
                closedLoop.feedbackSensor(FeedbackSensor.kAbsoluteEncoder);
                absoluteEncoder.positionConversionFactor(360);
                // absoluteEncoder.zeroOffset(252/360);
            }
        };

    }

    public class ClimberConstants {
        public static final int CLIMB_ROLLER_CAN_ID = 50;
        public static final int CLIMB_ROLLER_CURRENT_LIMIT = 80;
        public static final boolean CLIMB_ROLLER_MOTOR_INVERTED = true;
        public static final double CLIMB_ROLLER_RAMP_RATE = 0.1;
        public static final double CLIMB_ROLLER_P = 0.025;
        public static final double CLIMB_ROLLER_I = 0;
        public static final double CLIMB_ROLLER_D = 0.04;
        public static final SparkMaxConfig CLIMB_ROLLER_MOTOR_CONFIG = new SparkMaxConfig() {
            {
                idleMode(IdleMode.kBrake);
                smartCurrentLimit(ClimberConstants.CLIMB_ROLLER_CURRENT_LIMIT);
                inverted(ClimberConstants.CLIMB_ROLLER_MOTOR_INVERTED);
                openLoopRampRate(ClimberConstants.CLIMB_ROLLER_RAMP_RATE);
                closedLoop.p(ClimberConstants.CLIMB_ROLLER_P);
                closedLoop.i(ClimberConstants.CLIMB_ROLLER_I);
                closedLoop.d(ClimberConstants.CLIMB_ROLLER_D);
                // closedLoop.maxMotion.allowedClosedLoopError(3);
                // closedLoop.maxMotion.maxAcceleration(100000);
                // closedLoop.maxMotion.maxVelocity(120000);
                closedLoop.feedbackSensor(FeedbackSensor.kAbsoluteEncoder); // TODO: Why is this on rollers? This would be a problem if we used this PID controller.
                absoluteEncoder.positionConversionFactor(360);
            }
        };

        public static final int WINCH_CAN_ID = 60;
        public static final int WINCH_CURRENT_LIMIT = 80;
        public static final boolean WINCH_MOTOR_INVERTED = true;
        public static final double WINCH_RAMP_RATE = 0.1;
        public static final double WINCH_P = 0.025;
        public static final double WINCH_I = 0;
        public static final double WINCH_D = 0.04;

        public static final double WINCH_IN_LIMIT = 299.0;
        public static final double WINCH_OUT_LIMIT = 35.0;
        public static final SparkMaxConfig WINCH_MOTOR_CONFIG = new SparkMaxConfig() {
            {
                idleMode(IdleMode.kBrake);
                smartCurrentLimit(ClimberConstants.WINCH_CURRENT_LIMIT);
                inverted(ClimberConstants.WINCH_MOTOR_INVERTED);
                openLoopRampRate(ClimberConstants.WINCH_RAMP_RATE);
                closedLoop.p(ClimberConstants.WINCH_P);
                closedLoop.i(ClimberConstants.WINCH_I);
                closedLoop.d(ClimberConstants.WINCH_D);
                // closedLoop.maxMotion.allowedClosedLoopError(3);
                // closedLoop.maxMotion.maxAcceleration(100000);
                // closedLoop.maxMotion.maxVelocity(120000);
                closedLoop.feedbackSensor(FeedbackSensor.kAbsoluteEncoder);
                absoluteEncoder.positionConversionFactor(360);
            }
        };
    }

    public class ServoConstants {
        public static final int kFlapServoChannel = 9;
        public static final double kServoUpAngle = 110;
        public static final double kServoDownAngle = 0;
    }

    public class VisionConstants {
        public static final int LEFT_CAMERA_IDX = 0; 
        public static final int RIGHT_CAMERA_IDX = 1; 

        public static final double maximumAmbiguity = 0.25;

        public static final double VISION_FIELD_MARGIN = 0.5;
        public static final double VISION_Z_MARGIN = 0.75;
        public static final double VISION_STD_XY_SCALE = 0.04;
        // Improves jitter at close range at the expense of slower convergence at long range
        // public static final double VISION_STD_XY_SCALE = 0.08;
        public static final double VISION_STD_ROT_SCALE = 0.035;
        public static final double FIELD_LENGTH = 16.5417;
        public static final double FIELD_WIDTH = 8.0136;

        public static final double MAX_STD = 100;

        public static final Transform3d kFrontCameraLocation = new Transform3d(
                    new Translation3d(Units.inchesToMeters(11.007), Units.inchesToMeters(0.1875),
                    Units.inchesToMeters(5.789)),
                new Rotation3d(0.0, Math.toRadians(-20.0), Math.toRadians(0.0)));

        public static final Transform3d kleftCameraLocation = new Transform3d(
            new Translation3d(Units.inchesToMeters(7.8), Units.inchesToMeters(12.45),
                Units.inchesToMeters(7.9)),
            new Rotation3d(0.0, Math.toRadians(-12.0), Math.toRadians(-29.0)));

        public static final Transform3d krightCameraLocation = new Transform3d(
            new Translation3d(Units.inchesToMeters(7.8), Units.inchesToMeters(-12.45),
                Units.inchesToMeters(7.9)),
            new Rotation3d(0.0, Math.toRadians(-12), Math.toRadians(29.0)));
    }

    public class robotInitConstants {
        public static final DigitalInput dIO_port = new DigitalInput(0);
        // .get() returns true if DIO port is unused, and false if DIO port is jumped
        // (with a resistor). Chaz will always be jumped on this channel.
        public static final boolean isCompBot = dIO_port.get();
    }

}
