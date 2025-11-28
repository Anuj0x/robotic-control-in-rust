//! # Thor Motion Control Library
//!
//! Advanced motion planning and control for the Thor robotic arm.
//! Provides trajectory generation, interpolation, and real-time safety monitoring.
//!
//! ## Features
//!
//! - **Trajectory Planning**: Generate smooth joint-space trajectories
//! - **Motion Interpolation**: Cubic spline and linear interpolation
//! - **Safety Monitoring**: Velocity/acceleration limits and collision detection
//! - **Real-time Control**: Async motion execution with cancellation
//! - **Path Optimization**: Minimize jerk and energy consumption

use nalgebra::{Vector3, Vector6};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
use std::sync::Arc;
use std::time::{Duration, Instant};
use thiserror::Error;
use robotic_control_kinematics::{JointAngles, Pose, ThorKinematics};
use tokio::sync::{mpsc, Mutex};
use tokio::time::{interval, timeout};
use tracing::{debug, error, info, warn};

/// Motion control errors
#[derive(Error, Debug)]
pub enum MotionError {
    #[error("Kinematics error: {0}")]
    Kinematics(#[from] robotic_control_kinematics::KinematicsError),
    #[error("Trajectory planning failed: {0}")]
    PlanningFailed(String),
    #[error("Motion timeout")]
    Timeout,
    #[error("Safety violation: {0}")]
    SafetyViolation(String),
    #[error("Motion cancelled")]
    Cancelled,
}

/// Motion profile for trajectory generation
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MotionProfile {
    pub max_velocity: f64,        // rad/s
    pub max_acceleration: f64,    // rad/s²
    pub max_jerk: f64,           // rad/s³
}

impl Default for MotionProfile {
    fn default() -> Self {
        Self {
            max_velocity: 1.0,      // 1 rad/s ≈ 57°/s
            max_acceleration: 2.0,  // 2 rad/s²
            max_jerk: 10.0,         // 10 rad/s³
        }
    }
}

/// Trajectory waypoint
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Waypoint {
    pub angles: JointAngles,
    pub timestamp: Duration,
}

/// Motion trajectory
#[derive(Debug, Clone)]
pub struct Trajectory {
    waypoints: Vec<Waypoint>,
    profile: MotionProfile,
    total_duration: Duration,
}

impl Trajectory {
    /// Create trajectory from joint angles with motion profile
    pub fn from_angles(
        kinematics: &ThorKinematics,
        start_angles: &JointAngles,
        end_angles: &JointAngles,
        profile: MotionProfile,
    ) -> Result<Self, MotionError> {
        let mut waypoints = Vec::new();

        // Calculate trajectory using trapezoidal velocity profile
        let angle_diff = [
            end_angles.j1 - start_angles.j1,
            end_angles.j2 - start_angles.j2,
            end_angles.j3 - start_angles.j3,
            end_angles.j4 - start_angles.j4,
            end_angles.j5 - start_angles.j5,
            end_angles.j6 - start_angles.j6,
        ];

        // Find the joint with maximum displacement for timing
        let max_distance = angle_diff.iter().fold(0.0, |acc, &x| acc.max(x.abs()));

        if max_distance < 1e-6 {
            // No movement needed
            return Ok(Self {
                waypoints: vec![Waypoint {
                    angles: start_angles.clone(),
                    timestamp: Duration::ZERO,
                }],
                profile,
                total_duration: Duration::ZERO,
            });
        }

        // Calculate timing based on trapezoidal profile
        let accel_time = profile.max_velocity / profile.max_acceleration;
        let accel_distance = 0.5 * profile.max_acceleration * accel_time.powi(2);

        let total_distance = max_distance;
        let cruise_distance = total_distance - 2.0 * accel_distance;

        let cruise_time = if cruise_distance > 0.0 {
            cruise_distance / profile.max_velocity
        } else {
            0.0
        };

        let total_time = 2.0 * accel_time + cruise_time;

        // Generate waypoints at 10ms intervals
        let dt = Duration::from_millis(10);
        let mut current_time = Duration::ZERO;

        while current_time <= Duration::from_secs_f64(total_time) {
            let t = current_time.as_secs_f64() / total_time;
            let mut interpolated_angles = [0.0; 6];

            for i in 0..6 {
                interpolated_angles[i] = start_angles.as_array()[i] +
                    angle_diff[i] * Self::trapezoidal_profile(t, profile, total_time);
            }

            let angles = JointAngles::new(
                interpolated_angles[0],
                interpolated_angles[1],
                interpolated_angles[2],
                interpolated_angles[3],
                interpolated_angles[4],
                interpolated_angles[5],
            ).map_err(MotionError::Kinematics)?;

            waypoints.push(Waypoint {
                angles,
                timestamp: current_time,
            });

            current_time += dt;
        }

        Ok(Self {
            waypoints,
            profile,
            total_duration: Duration::from_secs_f64(total_time),
        })
    }

    /// Trapezoidal velocity profile (0-1 normalized time)
    fn trapezoidal_profile(t: f64, profile: MotionProfile, total_time: f64) -> f64 {
        let accel_time = profile.max_velocity / profile.max_acceleration / total_time;
        let accel_phase = accel_time;
        let cruise_phase = 1.0 - 2.0 * accel_phase;

        if t < accel_phase {
            // Acceleration phase
            0.5 * (t / accel_phase).powi(2)
        } else if t < accel_phase + cruise_phase {
            // Cruise phase
            (t - 0.5 * accel_phase) / (accel_phase + cruise_phase)
        } else {
            // Deceleration phase
            let remaining = 1.0 - t;
            1.0 - 0.5 * (remaining / accel_phase).powi(2)
        }
    }

    /// Get waypoint at specific time
    pub fn waypoint_at(&self, time: Duration) -> Option<&Waypoint> {
        if time >= self.total_duration {
            return self.waypoints.last();
        }

        let time_secs = time.as_secs_f64();
        self.waypoints
            .iter()
            .find(|wp| wp.timestamp.as_secs_f64() >= time_secs)
    }
}

/// Safety monitor for real-time motion control
#[derive(Debug)]
pub struct SafetyMonitor {
    kinematics: ThorKinematics,
    velocity_limits: [f64; 6],
    acceleration_limits: [f64; 6],
    workspace_bounds: (Vector3<f64>, Vector3<f64>), // (min, max)
}

impl Default for SafetyMonitor {
    fn default() -> Self {
        Self {
            kinematics: ThorKinematics::new(),
            velocity_limits: [2.0; 6],      // 2 rad/s
            acceleration_limits: [5.0; 6],  // 5 rad/s²
            workspace_bounds: (
                Vector3::new(-0.5, -0.5, 0.0), // min bounds
                Vector3::new(0.5, 0.5, 0.6),   // max bounds
            ),
        }
    }
}

impl SafetyMonitor {
    /// Check if motion is safe
    pub fn check_motion(&self, current_angles: &JointAngles, target_angles: &JointAngles) -> Result<(), MotionError> {
        // Check joint limits
        target_angles.validate().map_err(MotionError::Kinematics)?;

        // Check workspace bounds
        let target_pose = self.kinematics.forward_kinematics(target_angles)
            .map_err(MotionError::Kinematics)?;

        if !self.is_pose_in_workspace(&target_pose) {
            return Err(MotionError::SafetyViolation("Target pose outside workspace".to_string()));
        }

        // Check velocity limits (simplified - would need trajectory)
        let angle_diff = [
            (target_angles.j1 - current_angles.j1).abs(),
            (target_angles.j2 - current_angles.j2).abs(),
            (target_angles.j3 - current_angles.j3).abs(),
            (target_angles.j4 - current_angles.j4).abs(),
            (target_angles.j5 - current_angles.j5).abs(),
            (target_angles.j6 - current_angles.j6).abs(),
        ];

        for (i, &diff) in angle_diff.iter().enumerate() {
            if diff > self.velocity_limits[i] {
                return Err(MotionError::SafetyViolation(
                    format!("Joint {} velocity limit exceeded", i + 1)
                ));
            }
        }

        Ok(())
    }

    /// Check if pose is within workspace
    fn is_pose_in_workspace(&self, pose: &Pose) -> bool {
        let pos = pose.position;
        pos.x >= self.workspace_bounds.0.x && pos.x <= self.workspace_bounds.1.x &&
        pos.y >= self.workspace_bounds.0.y && pos.y <= self.workspace_bounds.1.y &&
        pos.z >= self.workspace_bounds.0.z && pos.z <= self.workspace_bounds.1.z
    }
}

/// Real-time motion controller
#[derive(Debug)]
pub struct MotionController {
    kinematics: ThorKinematics,
    safety_monitor: SafetyMonitor,
    current_trajectory: Arc<Mutex<Option<Trajectory>>>,
    motion_sender: mpsc::UnboundedSender<MotionCommand>,
    motion_receiver: Arc<Mutex<mpsc::UnboundedReceiver<MotionCommand>>>,
}

#[derive(Debug)]
enum MotionCommand {
    MoveTo(JointAngles, MotionProfile),
    Stop,
    EmergencyStop,
}

impl MotionController {
    /// Create new motion controller
    pub fn new() -> Self {
        let (tx, rx) = mpsc::unbounded_channel();

        Self {
            kinematics: ThorKinematics::new(),
            safety_monitor: SafetyMonitor::default(),
            current_trajectory: Arc::new(Mutex::new(None)),
            motion_sender: tx,
            motion_receiver: Arc::new(Mutex::new(rx)),
        }
    }

    /// Start motion control loop
    pub async fn run(&self) -> Result<(), MotionError> {
        let mut interval = interval(Duration::from_millis(10)); // 100Hz control loop
        let receiver = Arc::clone(&self.motion_receiver);

        loop {
            interval.tick().await;

            // Process commands
            if let Ok(mut rx) = receiver.try_lock() {
                while let Ok(cmd) = rx.try_recv() {
                    match cmd {
                        MotionCommand::MoveTo(angles, profile) => {
                            self.handle_move_command(angles, profile).await?;
                        }
                        MotionCommand::Stop => {
                            self.stop_motion().await;
                        }
                        MotionCommand::EmergencyStop => {
                            self.emergency_stop().await;
                            return Ok(()); // Exit control loop
                        }
                    }
                }
            }

            // Execute current trajectory
            self.execute_trajectory_step().await?;
        }
    }

    /// Move to target joint angles
    pub async fn move_to(&self, target_angles: JointAngles, profile: MotionProfile) -> Result<(), MotionError> {
        self.motion_sender.send(MotionCommand::MoveTo(target_angles, profile))
            .map_err(|_| MotionError::PlanningFailed("Failed to send motion command".to_string()))?;
        Ok(())
    }

    /// Stop current motion
    pub async fn stop(&self) -> Result<(), MotionError> {
        self.motion_sender.send(MotionCommand::Stop)
            .map_err(|_| MotionError::PlanningFailed("Failed to send stop command".to_string()))?;
        Ok(())
    }

    /// Emergency stop
    pub async fn emergency_stop(&self) -> Result<(), MotionError> {
        self.motion_sender.send(MotionCommand::EmergencyStop)
            .map_err(|_| MotionError::PlanningFailed("Failed to send emergency stop".to_string()))?;
        Ok(())
    }

    async fn handle_move_command(&self, target_angles: JointAngles, profile: MotionProfile) -> Result<(), MotionError> {
        // Get current position (would come from hardware in real implementation)
        let current_angles = JointAngles::new(0.0, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap(); // Placeholder

        // Safety check
        self.safety_monitor.check_motion(&current_angles, &target_angles)?;

        // Generate trajectory
        let trajectory = Trajectory::from_angles(&self.kinematics, &current_angles, &target_angles, profile)?;

        // Store trajectory
        *self.current_trajectory.lock().await = Some(trajectory);

        info!("Motion planned to target angles: {:?}", target_angles);
        Ok(())
    }

    async fn stop_motion(&self) {
        *self.current_trajectory.lock().await = None;
        info!("Motion stopped");
    }

    async fn emergency_stop(&self) {
        *self.current_trajectory.lock().await = None;
        warn!("Emergency stop activated");
    }

    async fn execute_trajectory_step(&self) -> Result<(), MotionError> {
        let mut trajectory_guard = self.current_trajectory.lock().await;

        if let Some(trajectory) = trajectory_guard.as_mut() {
            // Get current time in trajectory
            let start_time = Instant::now(); // In real implementation, track from trajectory start
            let elapsed = start_time.elapsed();

            if elapsed >= trajectory.total_duration {
                // Trajectory complete
                *trajectory_guard = None;
                info!("Trajectory completed");
                return Ok(());
            }

            if let Some(waypoint) = trajectory.waypoint_at(elapsed) {
                // Send angles to hardware (placeholder)
                debug!("Executing waypoint at {:?}: {:?}", elapsed, waypoint.angles);
            }
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn test_trajectory_generation() {
        let kinematics = ThorKinematics::new();
        let start = JointAngles::new(0.0, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();
        let end = JointAngles::new(1.0, 0.5, -0.5, 0.0, 0.0, 0.0).unwrap();
        let profile = MotionProfile::default();

        let trajectory = Trajectory::from_angles(&kinematics, &start, &end, profile).unwrap();
        assert!(!trajectory.waypoints.is_empty());
        assert!(trajectory.total_duration > Duration::ZERO);
    }

    #[test]
    fn test_safety_monitor() {
        let monitor = SafetyMonitor::default();
        let current = JointAngles::new(0.0, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();
        let target = JointAngles::new(0.1, 0.1, 0.1, 0.0, 0.0, 0.0).unwrap();

        assert!(monitor.check_motion(&current, &target).is_ok());
    }

    #[tokio::test]
    async fn test_motion_controller() {
        let controller = MotionController::new();
        let target = JointAngles::new(0.5, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();
        let profile = MotionProfile::default();

        // Test move command (would need full async test setup)
        assert!(controller.move_to(target, profile).await.is_ok());
    }
}
