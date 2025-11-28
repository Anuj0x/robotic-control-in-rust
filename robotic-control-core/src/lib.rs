//! # Thor Core Runtime
//!
//! Main runtime and orchestration layer for the Thor robotic arm.
//! Provides high-level control interfaces and system coordination.
//!
//! ## Features
//!
//! - **Unified Control**: Single interface for all Thor operations
//! - **State Management**: Real-time state tracking and reporting
//! - **Error Recovery**: Automatic error handling and recovery
//! - **Configuration**: Runtime configuration and calibration
//! - **Safety Systems**: Multi-layer safety and emergency systems

use serde::{Deserialize, Serialize};
use std::path::Path;
use std::sync::Arc;
use std::time::{Duration, Instant};
use thiserror::Error;
use robotic_control_hardware::{HardwareManager, ThorHardwareConfig};
use robotic_control_kinematics::{JointAngles, Pose, ThorKinematics};
use robotic_control_motion::{MotionController, MotionError, MotionProfile};
use tokio::sync::{mpsc, Mutex, RwLock};
use tokio::task::JoinHandle;
use tracing::{debug, error, info, warn, Level};

/// Thor system errors
#[derive(Error, Debug)]
pub enum ThorError {
    #[error("Hardware error: {0}")]
    Hardware(#[from] robotic_control_hardware::HardwareError),
    #[error("Motion error: {0}")]
    Motion(#[from] MotionError),
    #[error("Kinematics error: {0}")]
    Kinematics(#[from] robotic_control_kinematics::KinematicsError),
    #[error("Configuration error: {0}")]
    Config(String),
    #[error("System not initialized")]
    NotInitialized,
    #[error("Operation timeout")]
    Timeout,
}

/// System state
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum SystemState {
    Uninitialized,
    Initializing,
    Ready,
    Moving,
    Error,
    EmergencyStop,
}

/// Thor system status
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SystemStatus {
    pub state: SystemState,
    pub current_angles: Option<JointAngles>,
    pub current_pose: Option<Pose>,
    pub temperature: Option<f64>,
    pub errors: Vec<String>,
    pub uptime: Duration,
}

/// Main Thor robotic arm controller
#[derive(Debug)]
pub struct Thor {
    kinematics: Arc<ThorKinematics>,
    motion_controller: Arc<Mutex<MotionController>>,
    hardware: Arc<Mutex<HardwareManager>>,
    state: Arc<RwLock<SystemStatus>>,
    config: ThorConfig,
    start_time: Instant,
    control_task: Arc<Mutex<Option<JoinHandle<()>>>>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ThorConfig {
    pub hardware: ThorHardwareConfig,
    pub default_motion_profile: MotionProfile,
    pub safety_enabled: bool,
    pub monitoring_enabled: bool,
    pub control_frequency: f64, // Hz
}

impl Default for ThorConfig {
    fn default() -> Self {
        Self {
            hardware: ThorHardwareConfig {
                joints: vec![
                    robotic_control_hardware::JointHardwareConfig::SerialStepper {
                        port: "/dev/ttyACM0".to_string(),
                        baud_rate: 115200,
                        motor_id: 0,
                    };
                    6 // 6 joints
                ],
            },
            default_motion_profile: MotionProfile::default(),
            safety_enabled: true,
            monitoring_enabled: true,
            control_frequency: 100.0, // 100Hz
        }
    }
}

impl Thor {
    /// Create new Thor instance with configuration
    pub async fn new(config: ThorConfig) -> Result<Self, ThorError> {
        info!("Initializing Thor robotic arm");

        let kinematics = Arc::new(ThorKinematics::new());
        let motion_controller = Arc::new(Mutex::new(MotionController::new()));

        // Create hardware manager
        let hardware = Arc::new(Mutex::new(
            robotic_control_hardware::create_robotic_control_hardware(&config.hardware).await?
        ));

        let status = SystemStatus {
            state: SystemState::Uninitialized,
            current_angles: None,
            current_pose: None,
            temperature: None,
            errors: Vec::new(),
            uptime: Duration::ZERO,
        };

        Ok(Self {
            kinematics,
            motion_controller,
            hardware,
            state: Arc::new(RwLock::new(status)),
            config,
            start_time: Instant::now(),
            control_task: Arc::new(Mutex::new(None)),
        })
    }

    /// Initialize the system
    pub async fn initialize(&mut self) -> Result<(), ThorError> {
        info!("Starting Thor system initialization");

        // Update state
        {
            let mut status = self.state.write().await;
            status.state = SystemState::Initializing;
        }

        // Initialize hardware
        {
            let mut hardware = self.hardware.lock().await;
            hardware.initialize().await?;
        }

        // Start control loop
        self.start_control_loop().await?;

        // Start monitoring if enabled
        if self.config.monitoring_enabled {
            self.start_monitoring().await?;
        }

        // Set to ready state
        {
            let mut status = self.state.write().await;
            status.state = SystemState::Ready;
            status.uptime = self.start_time.elapsed();
        }

        info!("Thor system initialized successfully");
        Ok(())
    }

    /// Move to joint angles
    pub async fn move_to_angles(&self, angles: JointAngles) -> Result<(), ThorError> {
        self.check_system_ready().await?;

        // Update state
        {
            let mut status = self.state.write().await;
            status.state = SystemState::Moving;
        }

        // Execute motion
        let motion_controller = self.motion_controller.lock().await;
        motion_controller.move_to(angles.clone(), self.config.default_motion_profile).await?;

        // Wait for completion (simplified - in real implementation, would use proper synchronization)
        tokio::time::sleep(Duration::from_secs(1)).await;

        // Update state and current position
        {
            let mut status = self.state.write().await;
            status.state = SystemState::Ready;
            status.current_angles = Some(angles.clone());

            // Calculate current pose
            if let Ok(pose) = self.kinematics.forward_kinematics(&angles) {
                status.current_pose = Some(pose);
            }
        }

        Ok(())
    }

    /// Move to Cartesian pose
    pub async fn move_to_pose(&self, target_pose: Pose) -> Result<(), ThorError> {
        self.check_system_ready().await?;

        // Get current angles
        let current_angles = {
            let status = self.state.read().await;
            status.current_angles.unwrap_or_else(|| JointAngles::new(0.0, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap())
        };

        // Solve inverse kinematics
        let solutions = self.kinematics.inverse_kinematics(&target_pose, Some(&current_angles))?;

        if solutions.is_empty() {
            return Err(ThorError::Kinematics(robotic_control_kinematics::KinematicsError::NoSolution));
        }

        // Use first solution (in practice, might want to choose best one)
        self.move_to_angles(solutions[0].clone()).await?;

        Ok(())
    }

    /// Get current system status
    pub async fn get_status(&self) -> SystemStatus {
        let mut status = self.state.read().await.clone();
        status.uptime = self.start_time.elapsed();
        status
    }

    /// Emergency stop
    pub async fn emergency_stop(&self) -> Result<(), ThorError> {
        warn!("Emergency stop activated");

        // Stop motion controller
        let motion_controller = self.motion_controller.lock().await;
        motion_controller.emergency_stop().await?;

        // Stop hardware
        let hardware = self.hardware.lock().await;
        hardware.emergency_stop().await?;

        // Update state
        {
            let mut status = self.state.write().await;
            status.state = SystemState::EmergencyStop;
        }

        Ok(())
    }

    /// Home the robot (move to zero position)
    pub async fn home(&self) -> Result<(), ThorError> {
        info!("Homing Thor robotic arm");

        let home_angles = JointAngles::new(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)?;
        self.move_to_angles(home_angles).await?;

        info!("Thor homed successfully");
        Ok(())
    }

    /// Shutdown the system
    pub async fn shutdown(&self) -> Result<(), ThorError> {
        info!("Shutting down Thor system");

        // Stop control loop
        if let Some(task) = self.control_task.lock().await.take() {
            task.abort();
        }

        // Emergency stop
        self.emergency_stop().await?;

        Ok(())
    }

    /// Load configuration from file
    pub fn load_config(path: &Path) -> Result<ThorConfig, ThorError> {
        let content = std::fs::read_to_string(path)
            .map_err(|e| ThorError::Config(format!("Failed to read config file: {}", e)))?;

        serde_json::from_str(&content)
            .map_err(|e| ThorError::Config(format!("Failed to parse config: {}", e)))
    }

    /// Save configuration to file
    pub fn save_config(&self, path: &Path) -> Result<(), ThorError> {
        let content = serde_json::to_string_pretty(&self.config)
            .map_err(|e| ThorError::Config(format!("Failed to serialize config: {}", e)))?;

        std::fs::write(path, content)
            .map_err(|e| ThorError::Config(format!("Failed to write config file: {}", e)))
    }

    async fn check_system_ready(&self) -> Result<(), ThorError> {
        let status = self.state.read().await;
        match status.state {
            SystemState::Ready => Ok(()),
            SystemState::EmergencyStop => Err(ThorError::Config("System in emergency stop".to_string())),
            SystemState::Error => Err(ThorError::Config("System in error state".to_string())),
            _ => Err(ThorError::NotInitialized),
        }
    }

    async fn start_control_loop(&self) -> Result<(), ThorError> {
        let motion_controller = Arc::clone(&self.motion_controller);
        let state = Arc::clone(&self.state);
        let kinematics = Arc::clone(&self.kinematics);

        let task = tokio::spawn(async move {
            let mut interval = tokio::time::interval(Duration::from_secs_f64(1.0 / 100.0)); // 100Hz

            loop {
                interval.tick().await;

                // Run motion controller
                if let Ok(mut controller) = motion_controller.try_lock() {
                    if let Err(e) = controller.run().await {
                        error!("Motion controller error: {:?}", e);
                        let mut status = state.write().await;
                        status.state = SystemState::Error;
                        status.errors.push(format!("Motion error: {:?}", e));
                    }
                }
            }
        });

        *self.control_task.lock().await = Some(task);
        Ok(())
    }

    async fn start_monitoring(&self) -> Result<(), ThorError> {
        let hardware = Arc::clone(&self.hardware);
        let state = Arc::clone(&self.state);

        tokio::spawn(async move {
            let mut hardware_monitor = {
                let mut hw = hardware.lock().await;
                hw.set_monitoring_enabled(true);
                hw
            };

            // This would run monitoring in a separate task
            if let Err(e) = hardware_monitor.start_monitoring().await {
                error!("Hardware monitoring error: {:?}", e);
            }
        });

        Ok(())
    }
}

/// Command-line interface for Thor
#[derive(clap::Parser)]
#[command(name = "thor")]
#[command(about = "Thor Robotic Arm Control System")]
pub struct Cli {
    #[arg(short, long, value_name = "FILE")]
    config: Option<String>,

    #[arg(long)]
    simulate: bool,

    #[command(subcommand)]
    command: Option<Commands>,
}

#[derive(clap::Subcommand)]
pub enum Commands {
    /// Initialize and start Thor
    Start,
    /// Home the robot
    Home,
    /// Move to specific joint angles (degrees)
    MoveJoints {
        #[arg(num_args = 6, value_name = "ANGLE")]
        angles: Vec<f64>,
    },
    /// Move to Cartesian pose (x, y, z, rx, ry, rz)
    MovePose {
        #[arg(num_args = 6, value_name = "COORD")]
        coords: Vec<f64>,
    },
    /// Emergency stop
    Stop,
    /// Show system status
    Status,
}

/// Run Thor CLI
pub async fn run_cli() -> Result<(), Box<dyn std::error::Error>> {
    let cli = Cli::parse();

    // Initialize tracing
    tracing_subscriber::fmt()
        .with_max_level(Level::INFO)
        .init();

    // Load or create default config
    let config = if let Some(config_path) = &cli.config {
        Thor::load_config(Path::new(config_path))?
    } else if cli.simulate {
        // Create simulated config
        let mut config = ThorConfig::default();
        config.hardware.joints = vec![robotic_control_hardware::JointHardwareConfig::Simulated; 6];
        config
    } else {
        ThorConfig::default()
    };

    let mut thor = Thor::new(config).await?;
    thor.initialize().await?;

    match cli.command.unwrap_or(Commands::Status) {
        Commands::Start => {
            info!("Thor started. Press Ctrl+C to exit.");
            tokio::signal::ctrl_c().await?;
        }
        Commands::Home => {
            thor.home().await?;
        }
        Commands::MoveJoints { angles } => {
            if angles.len() != 6 {
                return Err("Exactly 6 joint angles required".into());
            }
            let joint_angles = JointAngles::new(
                angles[0].to_radians(),
                angles[1].to_radians(),
                angles[2].to_radians(),
                angles[3].to_radians(),
                angles[4].to_radians(),
                angles[5].to_radians(),
            )?;
            thor.move_to_angles(joint_angles).await?;
        }
        Commands::MovePose { coords } => {
            if coords.len() != 6 {
                return Err("Exactly 6 coordinates required (x,y,z,rx,ry,rz)".into());
            }
            let pose = Pose::new(
                nalgebra::Vector3::new(coords[0], coords[1], coords[2]),
                nalgebra::UnitQuaternion::from_euler_angles(coords[3], coords[4], coords[5]),
            );
            thor.move_to_pose(pose).await?;
        }
        Commands::Stop => {
            thor.emergency_stop().await?;
        }
        Commands::Status => {
            let status = thor.get_status().await;
            println!("{:#?}", status);
        }
    }

    thor.shutdown().await?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn test_thor_initialization() {
        let config = ThorConfig::default();
        let thor = Thor::new(config).await.unwrap();
        assert_eq!(thor.get_status().await.state, SystemState::Uninitialized);
    }

    #[test]
    fn test_config_serialization() {
        let config = ThorConfig::default();
        let json = serde_json::to_string(&config).unwrap();
        let deserialized: ThorConfig = serde_json::from_str(&json).unwrap();
        assert_eq!(config.hardware.joints.len(), deserialized.hardware.joints.len());
    }
}
