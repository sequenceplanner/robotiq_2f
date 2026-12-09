use micro_sp::*;
use serde::{Deserialize, Serialize};
use std::error::Error;

use tokio::io::AsyncWriteExt;
use tokio::net::TcpStream;
use tokio::time::{Duration, interval, timeout};

/// How long to wait for the UR controller to accept a script connection.
const UR_CONNECT_TIMEOUT: Duration = Duration::from_secs(5);

#[derive(Debug, Serialize, Deserialize, Clone)]
pub struct GripperCommand {
    // open, close, move, activate
    pub command_type: String,
    pub velocity: i64,           // 0..100 %
    pub force: i64,              // 0..100 %
    pub ref_pos_percentage: i64, // fully closed: 100, fully open 0, or anything inbetween
    pub host_address: String,
    pub gripper_port: u64,
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn Error>> {
    initialize_env_logger();
    let mut interval = interval(Duration::from_millis(250));
    let templates_dir = std::env::var("TEMPLATES_DIR").expect("TEMPLATES_DIR is not set");
    let ur_address = std::env::var("UR_ADDRESS").expect("UR_ADDRESS is not set");
    let ur_port = std::env::var("UR_PORT")
        .unwrap_or("30002".to_string())
        .parse::<u64>()
        .unwrap_or(30002);
    let gripper_port = std::env::var("GRIPPER_PORT")
        .unwrap_or("63352".to_string())
        .parse::<u64>()
        .unwrap_or(63352);
    let override_host_address =
        std::env::var("OVERRIDE_HOST_ADDRESS").unwrap_or("127.0.0.1".to_string());
    let gripper_id = std::env::var("GRIPPER_ID").expect("GRIPPER_ID is not set");
    let log_target = format!("{}_rq_2f_script_driver", gripper_id);

    let templates: tera::Tera = match tera::Tera::new(&format!("{}/*.script", templates_dir)) {
        Ok(t) => t,
        Err(e) => {
            log::error!(target: &log_target, "UR Script template parsing error(s): {}", e);
            ::std::process::exit(1);
        }
    };

    if templates.get_template_names().next().is_none() {
        log::error!(target: &log_target, "Couldn't find any Tera templates in {}.", templates_dir);
    } else {
        log::info!(target: &log_target, "Found templates.");
    }

    let request_trigger_key = format!("{gripper_id}_request_trigger");
    let request_state_key = format!("{gripper_id}_request_state");
    let command_type_key = format!("{gripper_id}_command_type");
    let velocity_key = format!("{gripper_id}_velocity");
    let force_key = format!("{gripper_id}_force");
    let ref_pos_percentage_key = format!("{gripper_id}_ref_pos_percentage");

    let keys: Vec<String> = vec![
        request_trigger_key.clone(),
        request_state_key.clone(),
        command_type_key.clone(),
        velocity_key.clone(),
        force_key.clone(),
        ref_pos_percentage_key.clone(),
    ];

    // The connection is multiplexed and reconnects on its own, so take one
    // handle up front and reuse it for the lifetime of the driver.
    let connection_manager = ConnectionManager::new().await;
    let mut con = connection_manager.get_connection().await;

    let interface_state = generate_gripper_interface_state(&gripper_id, &log_target);
    StateManager::set_state(&mut con, &interface_state).await;
    log::info!(target: &log_target, "Online.");

    loop {
        interval.tick().await;
        let state = match StateManager::get_state_for_keys(&mut con, &keys, &log_target).await {
            Some(s) => s,
            None => continue,
        };

        let mut request_trigger =
            state.get_bool_or_default_to_false(&request_trigger_key, &log_target);
        let mut request_state =
            state.get_string_or_default_to_unknown(&request_state_key, &log_target);

        if request_trigger {
            request_trigger = false;
            if request_state == ServiceRequestState::Initial.to_string() {
                let gripper_command = GripperCommand {
                    command_type: state
                        .get_string_or_default_to_unknown(&command_type_key, &log_target),
                    velocity: state.get_int_or_value(&velocity_key, 1, &log_target),
                    force: state.get_int_or_value(&force_key, 1, &log_target),
                    ref_pos_percentage: state
                        .get_int_or_default_to_zero(&ref_pos_percentage_key, &log_target),
                    host_address: override_host_address.clone(),
                    gripper_port,
                };

                log::info!(target: &log_target, "Got command: {:?}", gripper_command);

                request_state = match generate_script(&gripper_command, &templates, &log_target) {
                    Ok(script) => match send_gripper_script(&ur_address, ur_port, &script).await {
                        Ok(()) => {
                            log::info!(target: &log_target,
                                "Sent '{}' script to {}:{}.", gripper_command.command_type, ur_address, ur_port);
                            ServiceRequestState::Succeeded.to_string()
                        }
                        Err(e) => {
                            log::error!(target: &log_target,
                                "Failed to send UR Script to {}:{}: {}.", ur_address, ur_port, e);
                            ServiceRequestState::Failed.to_string()
                        }
                    },
                    Err(_) => {
                        log::error!(target: &log_target, "Failed to generate UR Script.");
                        ServiceRequestState::Failed.to_string()
                    }
                };
            }
        }

        let new_state = state
            .update(&request_trigger_key, request_trigger.to_spvalue())
            .update(&request_state_key, request_state.to_spvalue());

        let modified_state = state.get_diff_partial_state(&new_state);
        StateManager::set_state(&mut con, &modified_state).await;
    }
}

fn generate_script(
    gripper_command: &GripperCommand,
    templates: &tera::Tera,
    log_target: &str,
) -> Result<String, Box<dyn std::error::Error>> {
    let context = match tera::Context::from_serialize(gripper_command) {
        Ok(context) => context,
        Err(e) => {
            log::error!(target: &log_target,
                "Creating a Tera Context from a serialized interpretation failed with: {e}.");
            return Err(Box::new(e));
        }
    };
    match templates.render(&format!("{}.script", gripper_command.command_type), &context) {
        Ok(script) => Ok(script),
        Err(e) => {
            log::error!(target: &log_target,
                "Rendering the {}.script Tera Template failed with: {}.",
                gripper_command.command_type,
                e
            );
            Err(Box::new(e))
        }
    }
}

async fn send_gripper_script(
    ur_address: &str,
    ur_port: u64,
    script_content: &str,
) -> std::io::Result<()> {
    log::debug!("{:#}", script_content);
    let server_address = format!("{}:{}", ur_address, ur_port);
    let mut stream = timeout(UR_CONNECT_TIMEOUT, TcpStream::connect(server_address))
        .await
        .map_err(|_| std::io::Error::new(std::io::ErrorKind::TimedOut, "connect timed out"))??;
    stream.write_all(script_content.as_bytes()).await?;
    stream.shutdown().await
}

pub fn generate_gripper_interface_state(gripper_id: &str, log_target: &str) -> State {
    let state = State::new();

    let request_trigger = bv!(&&format!("{}_request_trigger", gripper_id));
    let request_state = v!(&&format!("{}_request_state", gripper_id));
    let command_type = v!(&&format!("{}_command_type", gripper_id));
    let velocity = iv!(&&format!("{}_velocity", gripper_id));
    let force = iv!(&&format!("{}_force", gripper_id));
    let ref_pos_percentage = iv!(&&format!("{}_ref_pos_percentage", gripper_id));

    let state = state.add(assign!(request_trigger, false.to_spvalue()), log_target);
    let state = state.add(
        assign!(request_state, ServiceRequestState::Initial.to_string().to_spvalue()),
        log_target,
    );
    let state = state.add(
        assign!(command_type, SPValue::String(StringOrUnknown::UNKNOWN)),
        log_target,
    );
    let state = state.add(
        assign!(velocity, SPValue::Int64(IntOrUnknown::UNKNOWN)),
        log_target,
    );
    let state = state.add(assign!(force, SPValue::Int64(IntOrUnknown::UNKNOWN)), log_target);
    state.add(
        assign!(ref_pos_percentage, SPValue::Int64(IntOrUnknown::UNKNOWN)),
        log_target,
    )
}
