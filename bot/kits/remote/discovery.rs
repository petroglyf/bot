//! Zeroconf discovery (mDNS / DNS-SD) between `bot` and `meerkat`.
//!
//! Uses the pure-Rust `mdns-sd` crate, so it needs neither Apple's Bonjour API nor
//! Avahi, and behaves the same on macOS and Linux (it interoperates with both).
//!
//! ```no_run
//! use bot::kits::remote::discovery::Discovery;
//! use bot::kits::remote::protocol::MEERKAT_SERVICE;
//!
//! let discovery = Discovery::new().unwrap();
//! let _ad = discovery.advertise("_bot-joints._tcp.local.", "bot", 31338, &[]).unwrap();
//! let browser = discovery.browse(MEERKAT_SERVICE).unwrap();
//! for found in browser.poll() {
//!     println!("{} at {:?}", found.instance, found.endpoint());
//! }
//! ```

use std::collections::HashMap;
use std::net::{IpAddr, Ipv4Addr};

use mdns_sd::{ServiceDaemon, ServiceEvent, ServiceInfo};

/// Why discovery failed.
#[derive(Debug, thiserror::Error)]
pub enum DiscoveryError {
    /// The mDNS daemon could not start, or rejected a request.
    #[error("mDNS error")]
    Mdns(#[from] mdns_sd::Error),
}

/// A running mDNS responder and browser. Create one per process and share it.
#[derive(Clone)]
pub struct Discovery {
    daemon: ServiceDaemon,
    host: String,
}

/// A service this process advertises. Dropping it withdraws the advertisement.
pub struct Advertisement {
    daemon: ServiceDaemon,
    fullname: String,
}

impl Drop for Advertisement {
    fn drop(&mut self) {
        let _ = self.daemon.unregister(&self.fullname);
    }
}

/// A resolved service instance.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Found {
    /// The instance's full DNS-SD name.
    pub instance: String,
    /// The address chosen to reach it (see [`Found::endpoint`]).
    pub addr: Ipv4Addr,
    pub port: u16,
    /// TXT record key/value pairs.
    pub txt: HashMap<String, String>,
}

impl Found {
    /// `tcp://ADDR:PORT`, ready for a `ZeroMQ` `connect`.
    #[must_use]
    pub fn endpoint(&self) -> String {
        format!("tcp://{}:{}", self.addr, self.port)
    }

    /// `tcp://ADDR:PORT` for another port of the same host, such as one from the TXT
    /// record.
    #[must_use]
    pub fn endpoint_on(&self, port: u16) -> String {
        format!("tcp://{}:{port}", self.addr)
    }
}

/// Browses one service type. Poll it from your own loop.
pub struct Browser {
    rx: mdns_sd::Receiver<ServiceEvent>,
}

impl Browser {
    /// Instances resolved since the last poll (never blocks). An instance that changes
    /// address is reported again.
    #[must_use]
    pub fn poll(&self) -> Vec<Found> {
        self.rx
            .try_iter()
            .filter_map(|event| match event {
                ServiceEvent::ServiceResolved(service) => found(&service),
                _ => None,
            })
            .collect()
    }
}

impl Discovery {
    /// Start the mDNS daemon (a background thread).
    ///
    /// # Errors
    ///
    /// [`DiscoveryError::Mdns`] if the daemon can't bind its sockets.
    pub fn new() -> Result<Self, DiscoveryError> {
        let host = gethostname::gethostname()
            .to_string_lossy()
            .trim_end_matches(".local")
            .chars()
            .map(|c| if c.is_ascii_alphanumeric() { c } else { '-' })
            .collect();
        Ok(Self {
            daemon: ServiceDaemon::new()?,
            host,
        })
    }

    /// This machine's name, as used in advertised instance names.
    #[must_use]
    pub fn host(&self) -> &str {
        &self.host
    }

    /// Advertise `service` (for example [`super::protocol::BOT_SERVICE`]) as instance
    /// `"{name} on {host}"`, reachable at `port` on every local address.
    ///
    /// # Errors
    ///
    /// [`DiscoveryError::Mdns`] if the service type or TXT record is invalid.
    pub fn advertise(
        &self,
        service: &str,
        name: &str,
        port: u16,
        txt: &[(&str, String)],
    ) -> Result<Advertisement, DiscoveryError> {
        let instance = format!("{name} on {}", self.host);
        // Our own host label, so we never answer for the OS's hostname record.
        let host_name = format!("{name}-{}.local.", self.host);
        let properties: HashMap<String, String> = txt
            .iter()
            .map(|(k, v)| ((*k).to_string(), v.clone()))
            .collect();
        let info = ServiceInfo::new(service, &instance, &host_name, "", port, properties)?
            .enable_addr_auto();
        let fullname = info.get_fullname().to_string();
        self.daemon.register(info)?;
        Ok(Advertisement {
            daemon: self.daemon.clone(),
            fullname,
        })
    }

    /// Start browsing for `service`.
    ///
    /// # Errors
    ///
    /// [`DiscoveryError::Mdns`] if the service type is invalid.
    pub fn browse(&self, service: &str) -> Result<Browser, DiscoveryError> {
        Ok(Browser {
            rx: self.daemon.browse(service)?,
        })
    }
}

/// Pick an address for a resolved service: a routable IPv4 address if there is one
/// (lowest first, for determinism), else loopback. `ZeroMQ` sockets here are IPv4-only.
fn found(service: &mdns_sd::ResolvedService) -> Option<Found> {
    let mut v4: Vec<Ipv4Addr> = service
        .addresses
        .iter()
        .filter_map(|a| match a.to_ip_addr() {
            IpAddr::V4(ip) => Some(ip),
            IpAddr::V6(_) => None,
        })
        .collect();
    v4.sort_unstable();
    let addr = v4
        .iter()
        .find(|ip| !ip.is_loopback() && !ip.is_link_local())
        .or_else(|| v4.first())
        .copied()?;
    let txt = service
        .txt_properties
        .iter()
        .map(|p| (p.key().to_string(), p.val_str().to_string()))
        .collect();
    Some(Found {
        instance: service.fullname.clone(),
        addr,
        port: service.port,
        txt,
    })
}
