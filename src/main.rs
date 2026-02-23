use nalgebra::Vector3;
use peng_quad::*;
use std::time::SystemTime;

/// Simple wind disturbance model: constant base wind + sinusoidal gusts
struct WindDisturbance {
    /// Constant wind velocity in world frame [m/s]
    base_wind: Vector3<f32>,
    /// Gust amplitude [m/s]
    gust_amplitude: f32,
    /// Gust frequency [Hz]
    gust_frequency: f32,
}

impl WindDisturbance {
    fn new(base_wind: Vector3<f32>, gust_amplitude: f32, gust_frequency: f32) -> Self {
        Self {
            base_wind,
            gust_amplitude,
            gust_frequency,
        }
    }

    /// Compute wind force on quadrotor at given time
    /// Returns force vector in world frame [N]
    fn force(&self, time: f32, mass: f32) -> Vector3<f32> {
        let gust = Vector3::new(
            self.gust_amplitude * (2.0 * std::f32::consts::PI * self.gust_frequency * time).sin(),
            self.gust_amplitude
                * (2.0 * std::f32::consts::PI * self.gust_frequency * 0.7 * time + 1.0).sin(),
            self.gust_amplitude
                * 0.3
                * (2.0 * std::f32::consts::PI * self.gust_frequency * 0.5 * time + 2.0).sin(),
        );
        // Wind force = drag-like effect proportional to wind velocity
        (self.base_wind + gust) * mass * 0.5
    }
}

/// Check if the config file has been modified since last check.
/// Returns the new modification time if changed, None otherwise.
fn check_config_modified(path: &str, last_modified: &mut SystemTime) -> bool {
    if let Ok(metadata) = std::fs::metadata(path) {
        if let Ok(modified) = metadata.modified() {
            if modified > *last_modified {
                *last_modified = modified;
                return true;
            }
        }
    }
    false
}

/// Hot-reload PID gains from config file.
/// Only updates PID gains, leaving all other state intact.
fn hot_reload_pid_gains(
    config_path: &str,
    controller: &mut PIDController,
) -> Result<bool, Box<dyn std::error::Error>> {
    let config = config::Config::from_yaml(config_path)?;
    let pos = &config.pid_controller.pos_gains;
    let att = &config.pid_controller.att_gains;
    controller.kpid_pos = [
        Vector3::new(pos.kp[0], pos.kp[1], pos.kp[2]),
        Vector3::new(pos.kd[0], pos.kd[1], pos.kd[2]),
        Vector3::new(pos.ki[0], pos.ki[1], pos.ki[2]),
    ];
    controller.kpid_att = [
        Vector3::new(att.kp[0], att.kp[1], att.kp[2]),
        Vector3::new(att.kd[0], att.kd[1], att.kd[2]),
        Vector3::new(att.ki[0], att.ki[1], att.ki[2]),
    ];
    controller.max_integral_pos = Vector3::new(
        config.pid_controller.pos_max_int[0],
        config.pid_controller.pos_max_int[1],
        config.pid_controller.pos_max_int[2],
    );
    controller.max_integral_att = Vector3::new(
        config.pid_controller.att_max_int[0],
        config.pid_controller.att_max_int[1],
        config.pid_controller.att_max_int[2],
    );
    Ok(true)
}

/// Main function for the simulation
fn main() -> Result<(), SimulationError> {
    let mut config_str = "config/quad.yaml";
    let args: Vec<String> = std::env::args().collect();
    if args.len() != 2 {
        println!(
            "[\x1b[33mWARN\x1b[0m peng_quad] Usage: {} <config.yaml>.",
            args[0]
        );
        println!("[\x1b[33mWARN\x1b[0m peng_quad] Loading default configuration: config/quad.yaml");
    } else {
        println!(
            "[\x1b[32mINFO\x1b[0m peng_quad] Loading configuration: {}",
            args[1]
        );
        config_str = &args[1];
    }
    let config_path = config_str.to_string();
    let config = config::Config::from_yaml(config_str).expect("Failed to load configuration.");
    println!(
        "[\x1b[32mINFO\x1b[0m peng_quad]Use rerun.io: {}",
        config.use_rerun
    );
    let mut quad = Quadrotor::new(
        1.0 / config.simulation.simulation_frequency as f32,
        config.quadrotor.mass,
        config.quadrotor.gravity,
        config.quadrotor.drag_coefficient,
        config.quadrotor.inertia_matrix,
    )?;
    let _pos_gains = config.pid_controller.pos_gains;
    let _att_gains = config.pid_controller.att_gains;
    let mut controller = PIDController::new(
        [_pos_gains.kp, _pos_gains.kd, _pos_gains.ki],
        [_att_gains.kp, _att_gains.kd, _att_gains.ki],
        config.pid_controller.pos_max_int,
        config.pid_controller.att_max_int,
        config.quadrotor.mass,
        config.quadrotor.gravity,
    );
    let mut imu = Imu::new(
        config.imu.accel_noise_std,
        config.imu.gyro_noise_std,
        config.imu.accel_bias_std,
        config.imu.gyro_bias_std,
    )?;
    let mut maze = Maze::new(
        config.maze.lower_bounds,
        config.maze.upper_bounds,
        config.maze.num_obstacles,
        config.maze.obstacles_velocity_bounds,
        config.maze.obstacles_radius_bounds,
    );
    let mut camera = Camera::new(
        config.camera.resolution,
        config.camera.fov_vertical.to_radians(),
        config.camera.near,
        config.camera.far,
    );
    if let Some(thread_count) = config.max_render_threads {
        rayon::ThreadPoolBuilder::new()
            .num_threads(thread_count)
            .build_global()
            .unwrap();
    }
    let mut planner_manager = PlannerManager::new(Vector3::zeros(), 0.0);
    let mut trajectory = Trajectory::new(Vector3::new(0.0, 0.0, 0.0));
    let mut previous_thrust = 0.0;
    let mut previous_torque = Vector3::zeros();
    // Wind disturbance: 0.5 m/s base wind in X, gusts of 0.3 m/s at 0.2 Hz
    let wind = WindDisturbance::new(Vector3::new(0.5, 0.0, 0.0), 0.3, 0.2);
    let planner_config: Vec<PlannerStepConfig> = config
        .planner_schedule
        .iter()
        .map(|step| PlannerStepConfig {
            step: step.step,
            planner_type: step.planner_type.clone(),
            params: step.params.clone(),
        })
        .collect();
    if std::env::var("RUST_LOG").is_err() {
        std::env::set_var("RUST_LOG", "info");
    }
    let rec = if config.use_rerun {
        let _rec = rerun::RecordingStreamBuilder::new("Peng").spawn()?;
        rerun::Logger::new(_rec.clone())
            .with_path_prefix("logs")
            .with_filter(rerun::default_log_filter())
            .init()?;
        Some(_rec)
    } else {
        env_logger::builder()
            .parse_env(env_logger::Env::default().default_filter_or("info"))
            .init();
        None
    };
    log::info!("Use rerun.io: {}", config.use_rerun);
    if let Some(rec) = &rec {
        rec.log_file_from_path(config.rerun_blueprint, None, false)?;
        rec.set_duration_secs("timestamp", 0);
        log_maze_tube(rec, &maze)?;
        log_maze_obstacles(rec, &maze)?;
    }
    // Hot-reload setup: track config file modification time
    let mut last_config_modified = std::fs::metadata(&config_path)
        .and_then(|m| m.modified())
        .unwrap_or(SystemTime::UNIX_EPOCH);
    // Check for hot-reload every N simulation steps (every ~0.5s at 1000Hz)
    let hot_reload_check_interval = config.simulation.simulation_frequency / 2;
    log::info!(
        "Starting simulation with PID hot-reload enabled (checking every {}ms)...",
        hot_reload_check_interval
    );
    log::info!(
        "Edit {} to change PID gains during simulation",
        config_path
    );
    let mut i = 0;
    loop {
        let time = quad.time_step * i as f32;
        // Hot-reload PID gains check
        if i % hot_reload_check_interval == 0
            && i > 0
            && check_config_modified(&config_path, &mut last_config_modified)
        {
            match hot_reload_pid_gains(&config_path, &mut controller) {
                Ok(_) => {
                    log::info!(
                        "[HOT-RELOAD] PID gains updated at t={:.2}s | pos_kp={:?} att_kp={:?}",
                        time,
                        controller.kpid_pos[0],
                        controller.kpid_att[0]
                    );
                }
                Err(e) => {
                    log::warn!("[HOT-RELOAD] Failed to reload config: {}", e);
                }
            }
        }
        maze.update_obstacles(quad.time_step);
        update_planner(
            &mut planner_manager,
            i,
            time,
            config.simulation.simulation_frequency,
            &quad,
            &maze.obstacles,
            &planner_config,
        )?;
        let (desired_position, desired_velocity, desired_yaw) = planner_manager.update(
            quad.position,
            quad.orientation,
            quad.velocity,
            time,
            &maze.obstacles,
        )?;
        let (thrust, calculated_desired_orientation) = controller.compute_position_control(
            &desired_position,
            &desired_velocity,
            desired_yaw,
            &quad.position,
            &quad.velocity,
            quad.time_step,
        );
        let torque = controller.compute_attitude_control(
            &calculated_desired_orientation,
            &quad.orientation,
            &quad.angular_velocity,
            quad.time_step,
        );
        if i % (config.simulation.simulation_frequency / config.simulation.control_frequency) == 0 {
            if config.use_rk4_for_dynamics_control {
                quad.update_dynamics_with_controls_rk4(thrust, &torque);
            } else {
                quad.update_dynamics_with_controls_euler(thrust, &torque);
            }
            previous_thrust = thrust;
            previous_torque = torque;
        } else if config.use_rk4_for_dynamics_update {
            quad.update_dynamics_with_controls_rk4(previous_thrust, &previous_torque);
        } else {
            quad.update_dynamics_with_controls_euler(previous_thrust, &previous_torque);
        }
        // Apply wind disturbance as external force (velocity perturbation)
        let wind_force = wind.force(time, quad.mass);
        quad.velocity += wind_force / quad.mass * quad.time_step;
        imu.update(quad.time_step)?;
        let (true_accel, true_gyro) = quad.read_imu()?;
        let (measured_accel, measured_gyro) = imu.read(true_accel, true_gyro)?;
        if i % (config.simulation.simulation_frequency / config.simulation.log_frequency) == 0 {
            if config.render_depth {
                camera.render_depth(
                    &quad.position,
                    &quad.orientation,
                    &maze,
                    config.use_multithreading_depth_rendering,
                )?;
            }
            if let Some(rec) = &rec {
                rec.set_duration_secs("timestamp", time);
                if trajectory.add_point(quad.position) {
                    log_trajectory(rec, &trajectory)?;
                }
                log_data(
                    rec,
                    &quad,
                    &desired_position,
                    &desired_velocity,
                    &measured_accel,
                    &measured_gyro,
                )?;
                if config.render_depth {
                    log_depth_image(rec, &camera, config.use_multithreading_depth_rendering)?;
                    log_pinhole_depth(
                        rec,
                        &camera,
                        quad.position,
                        quad.orientation,
                        config.camera.rotation_transform,
                    )?;
                }
                log_maze_obstacles(rec, &maze)?;
            }
        }
        i += 1;
        if time >= config.simulation.duration {
            log::info!("Complete Simulation");
            break;
        }
    }
    log::logger().flush();
    if let Some(rec) = &rec {
        rec.disconnect();
    }
    Ok(())
}
