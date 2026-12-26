use crate::arrivals::{parse_routes, StopState};
use crate::display;
pub(crate) use crate::error::Result;
use alloc::format;
use alloc::vec::Vec;
use anyhow::anyhow;
use embassy_net::{
    dns::DnsSocket,
    tcp::client::{TcpClient, TcpClientState},
    Stack,
};
use embassy_time::Timer;
use reqwless::{
    client::HttpClient,
    request::{Method, RequestBuilder},
};

// TODO: Find good sizes
pub static TCP_CLIENT_STATE: static_cell::StaticCell<TcpClientState<1, 1500, 1500>> =
    static_cell::StaticCell::new();

// TODO: Move to cfg.toml
struct Stop {
    stop_code: u16,
    direction: Option<&'static str>,
}
struct Location<'a> {
    name: &'a str,
    stops: &'a [Stop],
}

static CONFIGS: [Location; 4] = [
    Location {
        name: "Cole & Carl",
        stops: &[
            Stop {
                direction: Some("E"),
                stop_code: 13911,
            },
            Stop {
                direction: Some("W"),
                stop_code: 13909,
            },
        ],
    },
    Location {
        name: "Cole & Haight",
        stops: &[Stop {
            direction: None,
            stop_code: 14095,
        }],
    },
    Location {
        name: "Haight & Clayton",
        stops: &[Stop {
            direction: None,
            stop_code: 14946,
        }],
    },
    Location {
        name: "Haight & Stanyan",
        stops: &[Stop {
            direction: None,
            stop_code: 14962,
        }],
    },
];

pub async fn fetch_arrivals(
    client: &mut TcpClient<'static, 1, 1500, 1500>,
    stack: Stack<'static>,
    api_key: &'static str,
) -> crate::Result<Vec<StopState>> {
    let dns_client = DnsSocket::new(stack);

    let mut client = HttpClient::new(client, &dns_client);
    let mut rx_buf = [0u8; 32 * 1024];

    let mut next_arrivals = Vec::new();
    for location in CONFIGS.iter() {
        let mut routes = Vec::new();
        for stop in location.stops {
            let url = format!(
                "http://api.511.org/transit/StopMonitoring?api_key={}&agency=SF&format=json&stopcode={}",
                api_key, stop.stop_code
            );
            let builder = client.request(Method::GET, &url).await?;
            let mut builder = builder.headers(&[
                ("Host", "api.511.org"),
                ("Accept", "application/json"),
                ("Accept-Encoding", "identity"),
                ("Connection", "close"),
            ]);
            let response = builder.send(&mut rx_buf).await?;
            if !response.status.is_successful() {
                return Err(anyhow!(
                    "511 stop {} returned HTTP {}",
                    stop.stop_code,
                    response.status.0
                )
                .into());
            }
            let data = response.body().read_to_end().await?;
            let body = core::str::from_utf8(data)?;
            routes.extend(parse_routes(body, stop.direction)?);
        }
        if !routes.is_empty() {
            next_arrivals.push(StopState {
                name: location.name,
                routes,
            });
        }
    }

    Ok(next_arrivals)
}

#[embassy_executor::task]
pub async fn update_arrivals_task(
    stack: Stack<'static>,
    api_key: &'static str,
    tcp_client_state: &'static mut TcpClientState<1, 1500, 1500>,
) {
    let mut tcp_client = TcpClient::new(stack, tcp_client_state);
    if let Err(error) = update_arrivals(&mut tcp_client, stack, api_key).await {
        display::send_display_frame(display::FrameState::Error {
            message: format!("Transit task failed: {:?}", error),
        })
        .await;
    }
}

async fn update_arrivals(
    tcp_client: &mut TcpClient<'static, 1, 1500, 1500>,
    stack: Stack<'static>,
    api_key: &'static str,
) -> Result<()> {
    loop {
        // TODO: Configure how often to fetch times from network
        let mut next_arrivals = fetch_arrivals(tcp_client, stack, api_key).await?;
        display::send_display_frame(display::FrameState::Arrivals(next_arrivals.clone())).await;
        for _ in 0..5 {
            Timer::after_secs(60).await;
            for stop in &mut next_arrivals {
                for route in &mut stop.routes {
                    route.arrivals = route
                        .arrivals
                        .iter()
                        .filter_map(|time| time.checked_sub(1))
                        .collect();
                }
                stop.routes.retain(|route| !route.arrivals.is_empty());
            }
            next_arrivals.retain(|stop| !stop.routes.is_empty());
            display::send_display_frame(display::FrameState::Arrivals(next_arrivals.clone())).await;
        }
    }
}
