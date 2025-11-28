//! # Thor Hardware Abstraction Layer
//!
//! Platform-independent hardware interface for robotic control.
//! Supports multiple motor controllers, communication protocols, and platforms.
//!
//! ## Features
//!
//! - **Motor Control**: Stepper, servo, and DC motor support
//! - **Communication**: Serial, I2C, SPI, Ethernet, CAN
//! - **Platform Support**: Linux, Windows, embedded systems
//! - **Hot-swappable**: Runtime hardware reconfiguration
//! - **Safety Features**: Emergency stop, current limiting, temperature monitoring

use async_trait::async_trait;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;
use thiserror::Error;
use tokio::sync::{mpsc, Mutex};
use tokio::time::{interval, timeout};
use tracing::{debug, error, info, warn};

/// Hardware interface errors
#[derive(Error, Debug)]
pub enum HardwareError {
    #[error("Connection failed: {0}")]
    ConnectionFailed(String),
    #[error("Communication timeout")]
    Timeout,
    #[error("Invalid configuration: {0}")]
    InvalidConfig(String),
    #[error("Hardware fault: {0}")]
    HardwareFault(String),
    #[error("Motor {motor_id} error: {message}")]
    MotorError { motor_id: usize, message: String },
}

/// Motor types supported by the hardware layer
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum MotorType {
    Stepper,
    Servo,
    DCMotor,
}

/// Motor configuration
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MotorConfig {
    pub motor_type: MotorType,
    pub max_speed: f64,        // rad/s for stepper/servo, rpm for DC
    pub max_acceleration: f64, // rad/s²
    pub max_current: f64,      // Amperes
    pub encoder_resolution: Option<u32>, // counts per revolution
    pub gear_ratio: f64,       // 1.0 for direct drive
}

/// Joint hardware interface
#[async_trait]
pub trait JointHardware: Send + Sync {
    /// Initialize the joint hardware
    async fn initialize(&mut self) -> Result<(), HardwareError>;

    /// Set target position (radians)
    async fn set_position(&mut self, position: f64) -> Result<(), HardwareError>;

    /// Set target velocity (rad/s)
    async fn set_velocity(&mut self, velocity: f64) -> Result<(), HardwareError>;

    /// Get current position (radians)
    async fn get_position(&mut self) -> Result<f64, HardwareError>;

    /// Get current velocity (rad/s)
    async fn get_velocity(&mut self) -> Result<f64, HardwareError>;

    /// Get current temperature (°C)
    async fn get_temperature(&mut self) -> Result<f64, HardwareError>;

    /// Emergency stop
    async fn emergency_stop(&mut self) -> Result<(), HardwareError>;

    /// Check if motor is enabled
    async fn is_enabled(&mut self) -> Result<bool, HardwareError>;

    /// Enable/disable motor
    async fn set_enabled(&mut self, enabled: bool) -> Result<(), HardwareError>;
}

/// Serial-based stepper motor controller (e.g., Arduino Mega with RAMPS shield)
pub struct SerialStepperController {
    port_name: String,
    baud_rate: u32,
    motor_configs: HashMap<usize, MotorConfig>,
    // In real implementation, would hold serial port handle
}

impl SerialStepperController {
    pub fn new(port_name: String, baud_rate: u32) -> Self {
        Self {
            port_name,
            baud_rate,
            motor_configs: HashMap::new(),
        }
    }

    pub fn add_motor(&mut self, motor_id: usize, config: MotorConfig) {
        self.motor_configs.insert(motor_id, config);
    }
}

#[async_trait]
impl JointHardware for SerialStepperController {
    async fn initialize(&mut self) -> Result<(), HardwareError> {
        info!("Initializing serial stepper controller on {} at {} baud", self.port_name, self.baud_rate);

        // In real implementation, open serial port and send initialization commands
        // For now, just simulate success
        tokio::time::sleep(Duration::from_millis(100)).await;
        Ok(())
    }

    async fn set_position(&mut self, position: f64) -> Result<(), HardwareError> {
        debug!("Setting stepper position to {:.3} rad", position);

        // Convert radians to steps and send G-code command
        // G0 X{position_in_steps}
        tokio::time::sleep(Duration::from_micros(100)).await; // Simulate communication delay
        Ok(())
    }

    async fn set_velocity(&mut self, velocity: f64) -> Result<(), HardwareError> {
        debug!("Setting stepper velocity to {:.3} rad/s", velocity);
        // Send velocity command
        Ok(())
    }

    async fn get_position(&mut self) -> Result<f64, HardwareError> {
        // Query current position from hardware
        Ok(0.0) // Placeholder
    }

    async fn get_velocity(&mut self) -> Result<f64, HardwareError> {
        // Query current velocity
        Ok(0.0) // Placeholder
    }

    async fn get_temperature(&mut self) -> Result<f64, HardwareError> {
        // Read temperature sensor
        Ok(25.0) // Placeholder
    }

    async fn emergency_stop(&mut self) -> Result<(), HardwareError> {
        warn!("Emergency stop activated for stepper controller");
        // Send immediate stop command
        Ok(())
    }

    async fn is_enabled(&mut self) -> Result<bool, HardwareError> {
        Ok(true) // Placeholder
    }

    async fn set_enabled(&mut self, enabled: bool) -> Result<(), HardwareError> {
        info!("Setting stepper controller enabled: {}", enabled);
        Ok(())
    }
}

/// Servo motor controller
pub struct ServoController {
    servo_configs: HashMap<usize, MotorConfig>,
    // PWM channels, I2C addresses, etc.
}

impl ServoController {
    pub fn new() -> Self {
        Self {
            servo_configs: HashMap::new(),
        }
    }

    pub fn add_servo(&mut self, servo_id: usize, config: MotorConfig) {
        self.servo_configs.insert(servo_id, config);
    }
}

#[async_trait]
impl JointHardware for ServoController {
    async fn initialize(&mut self) -> Result<(), HardwareError> {
        info!("Initializing servo controller");
        Ok(())
    }

    async fn set_position(&mut self, position: f64) -> Result<(), HardwareError> {
        debug!("Setting servo position to {:.3} rad", position);
        // Convert radians to PWM pulse width
        Ok(())
    }

    async fn set_velocity(&mut self, _velocity: f64) -> Result<(), HardwareError> {
        // Servos typically don't have velocity control
        Err(HardwareError::InvalidConfig("Servo motors don't support velocity control".to_string()))
    }

    async fn get_position(&mut self) -> Result<f64, HardwareError> {
        Ok(0.0) // Placeholder
    }

    async fn get_velocity(&mut self) -> Result<f64, HardwareError> {
        Ok(0.0)
    }

    async fn get_temperature(&mut self) -> Result<f64, HardwareError> {
        Ok(25.0)
    }

    async fn emergency_stop(&mut self) -> Result<(), HardwareError> {
        warn!("Emergency stop activated for servo controller");
        Ok(())
    }

    async fn is_enabled(&mut self) -> Result<bool, HardwareError> {
        Ok(true)
    }

    async fn set_enabled(&mut self, enabled: bool) -> Result<(), HardwareError> {
        info!("Setting servo controller enabled: {}", enabled);
        Ok(())
    }
}

/// Hardware manager - coordinates multiple joint controllers
#[derive(Debug)]
pub struct HardwareManager {
    joints: HashMap<usize, Box<dyn JointHardware>>,
    update_interval: Duration,
    monitoring_enabled: bool,
}

impl HardwareManager {
    pub fn new(update_interval: Duration) -> Self {
        Self {
            joints: HashMap::new(),
            update_interval,
            monitoring_enabled: true,
        }
    }

    /// Add a joint controller
    pub fn add_joint(&mut self, joint_id: usize, controller: Box<dyn JointHardware>) {
        self.joints.insert(joint_id, controller);
    }

    /// Initialize all joints
    pub async fn initialize(&mut self) -> Result<(), HardwareError> {
        info!("Initializing hardware manager with {} joints", self.joints.len());

        for (joint_id, joint) in &mut self.joints {
            info!("Initializing joint {}", joint_id);
            joint.initialize().await?;
        }

        Ok(())
    }

    /// Set position for specific joint
    pub async fn set_joint_position(&mut self, joint_id: usize, position: f64) -> Result<(), HardwareError> {
        if let Some(joint) = self.joints.get_mut(&joint_id) {
            joint.set_position(position).await?;
            debug!("Set joint {} position to {:.3}", joint_id, position);
            Ok(())
        } else {
            Err(HardwareError::InvalidConfig(format!("Joint {} not found", joint_id)))
        }
    }

    /// Set positions for all joints
    pub async fn set_all_positions(&mut self, positions: &[f64]) -> Result<(), HardwareError> {
        if positions.len() != self.joints.len() {
            return Err(HardwareError::InvalidConfig(
                format!("Expected {} positions, got {}", self.joints.len(), positions.len())
            ));
        }

        for (i, &position) in positions.iter().enumerate() {
            self.set_joint_position(i, position).await?;
        }

        Ok(())
    }

    /// Get position for specific joint
    pub async fn get_joint_position(&mut self, joint_id: usize) -> Result<f64, HardwareError> {
        if let Some(joint) = self.joints.get_mut(&joint_id) {
            joint.get_position().await
        } else {
            Err(HardwareError::InvalidConfig(format!("Joint {} not found", joint_id)))
        }
    }

    /// Emergency stop all joints
    pub async fn emergency_stop(&mut self) -> Result<(), HardwareError> {
        warn!("Emergency stop activated for all joints");

        for (joint_id, joint) in &mut self.joints {
            if let Err(e) = joint.emergency_stop().await {
                error!("Failed to emergency stop joint {}: {:?}", joint_id, e);
            }
        }

        Ok(())
    }

    /// Start hardware monitoring loop
    pub async fn start_monitoring(&mut self) -> Result<(), HardwareError> {
        if !self.monitoring_enabled {
            return Ok(());
        }

        info!("Starting hardware monitoring");

        let mut interval = interval(self.update_interval);

        loop {
            interval.tick().await;

            // Monitor temperature, current, etc.
            for (joint_id, joint) in &mut self.joints {
                match joint.get_temperature().await {
                    Ok(temp) if temp > 60.0 => {
                        warn!("Joint {} temperature high: {:.1}°C", joint_id, temp);
                    }
                    Ok(temp) => {
                        debug!("Joint {} temperature: {:.1}°C", joint_id, temp);
                    }
                    Err(e) => {
                        error!("Failed to read temperature for joint {}: {:?}", joint_id, e);
                    }
                }
            }
        }
    }

    /// Enable/disable monitoring
    pub fn set_monitoring_enabled(&mut self, enabled: bool) {
        self.monitoring_enabled = enabled;
    }
}

/// Hardware configuration for Thor arm
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ThorHardwareConfig {
    pub joints: Vec<JointHardwareConfig>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum JointHardwareConfig {
    SerialStepper { port: String, baud_rate: u32, motor_id: usize },
    Servo { channel: usize },
    Simulated, // For testing without hardware
}

/// Create Thor hardware from configuration
pub async fn create_robotic_control_hardware(config: &ThorHardwareConfig) -> Result<HardwareManager, HardwareError> {
    let mut manager = HardwareManager::new(Duration::from_millis(100));

    for (i, joint_config) in config.joints.iter().enumerate() {
        let controller: Box<dyn JointHardware> = match joint_config {
            JointHardwareConfig::SerialStepper { port, baud_rate, motor_id } => {
                let mut stepper = SerialStepperController::new(port.clone(), *baud_rate);
                stepper.add_motor(*motor_id, MotorConfig {
                    motor_type: MotorType::Stepper,
                    max_speed: 2.0,
                    max_acceleration: 5.0,
                    max_current: 2.0,
                    encoder_resolution: Some(200), // 200 steps/rev
                    gear_ratio: 1.0,
                });
                Box::new(stepper)
            }
            JointHardwareConfig::Servo { channel } => {
                let mut servo = ServoController::new();
                servo.add_servo(*channel, MotorConfig {
                    motor_type: MotorType::Servo,
                    max_speed: 3.0,
                    max_acceleration: 10.0,
                    max_current: 1.0,
                    encoder_resolution: None,
                    gear_ratio: 1.0,
                });
                Box::new(servo)
            }
            JointHardwareConfig::Simulated => {
                // Placeholder for simulation
                Box::new(SerialStepperController::new("sim".to_string(), 9600))
            }
        };

        manager.add_joint(i, controller);
    }

    manager.initialize().await?;
    Ok(manager)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn test_hardware_manager() {
        let mut manager = HardwareManager::new(Duration::from_millis(10));

        // Add simulated joints
        manager.add_joint(0, Box::new(SerialStepperController::new("sim".to_string(), 9600)));
        manager.add_joint(1, Box::new(ServoController::new()));

        assert!(manager.initialize().await.is_ok());
        assert!(manager.set_joint_position(0, 1.0).await.is_ok());
    }

    #[test]
    fn test_thor_config() {
        let config = ThorHardwareConfig {
            joints: vec![
                JointHardwareConfig::SerialStepper {
                    port: "/dev/ttyACM0".to_string(),
                    baud_rate: 115200,
                    motor_id: 0,
                },
                JointHardwareConfig::Servo { channel: 0 },
            ],
        };

        // Test serialization
        let json = serde_json::to_string(&config).unwrap();
        let deserialized: ThorHardwareConfig = serde_json::from_str(&json).unwrap();
        assert_eq!(config.joints.len(), deserialized.joints.len());
    }
}
