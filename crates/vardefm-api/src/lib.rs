//! VardeFM's read-only monitor API: the parts that need no network.
//!
//! The wire format is version 1, described for clients in `docs/api/`. Its shared messages
//! carry nothing specific to vardeFM, so a client that knows only those can show the waterfall
//! and status. vardeFM's own messages are all named `Vfm...`, and a client that does not know
//! them skips them.
//!
//! - [`loopback`]: the only addresses the API may listen on.
//! - [`wire`]: the messages, their JSON form and the binary row header.
//! - [`waterfall`]: rows of the received spectrum, ten a second.

pub mod loopback;
pub mod waterfall;
pub mod wire;

pub use loopback::{LoopbackAddr, NotLoopback};
