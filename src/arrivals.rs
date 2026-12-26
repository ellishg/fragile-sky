use alloc::string::{String, ToString};
use alloc::vec::Vec;
use anyhow::{anyhow, bail, Result};
use chrono::DateTime;
use serde_json::Value;

#[derive(Clone)]
pub struct StopState {
    pub name: &'static str,
    pub routes: Vec<RouteState>,
}

#[derive(Clone)]
pub struct RouteState {
    pub name: String,
    pub direction: Option<&'static str>,
    pub arrivals: Vec<u64>,
}

pub fn parse_routes(content: &str, direction: Option<&'static str>) -> Result<Vec<RouteState>> {
    let response: Value = serde_json::from_str(content)?;
    let service = &response["ServiceDelivery"];
    let delivery = &service["StopMonitoringDelivery"];
    if service["Status"].as_bool() != Some(true) || delivery["Status"].as_bool() != Some(true) {
        bail!("511 stop monitoring returned an unsuccessful delivery");
    }

    let timestamp = service["ResponseTimestamp"]
        .as_str()
        .ok_or_else(|| anyhow!("ResponseTimestamp not found in response"))?;
    let now = DateTime::parse_from_rfc3339(timestamp)
        .map_err(|error| anyhow!("Invalid ResponseTimestamp: {}", error))?;
    let visits = match delivery.get("MonitoredStopVisit") {
        None | Some(Value::Null) => return Ok(Vec::new()),
        Some(Value::Array(visits)) => visits,
        Some(_) => bail!("MonitoredStopVisit expected to be an array"),
    };

    let mut routes: Vec<RouteState> = Vec::new();
    for visit in visits {
        let journey = &visit["MonitoredVehicleJourney"];
        let name = journey["LineRef"]
            .as_str()
            .ok_or_else(|| anyhow!("LineRef expected to be a string"))?;
        let timestamp = journey["MonitoredCall"]["ExpectedArrivalTime"]
            .as_str()
            .ok_or_else(|| anyhow!("ExpectedArrivalTime expected to be a string"))?;
        let arrival = DateTime::parse_from_rfc3339(timestamp)
            .map_err(|error| anyhow!("Invalid ExpectedArrivalTime: {}", error))?;
        if arrival < now {
            continue;
        }
        let minutes = arrival.signed_duration_since(now).num_minutes() as u64;
        if let Some(route) = routes.iter_mut().find(|route| route.name == name) {
            route.arrivals.push(minutes);
        } else {
            routes.push(RouteState {
                name: name.to_string(),
                direction,
                arrivals: alloc::vec![minutes],
            });
        }
    }
    for route in &mut routes {
        route.arrivals.sort_unstable();
    }
    Ok(routes)
}
