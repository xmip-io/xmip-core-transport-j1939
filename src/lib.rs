#![forbid(unsafe_code)]
// A frame read off a bus is a Party's bytes: every sum and every index on
// them is checked (learn-rust-design.md rule 13).
#![cfg_attr(
    not(test),
    warn(clippy::arithmetic_side_effects, clippy::indexing_slicing)
)]

//! Streams that cross a vehicle's bus as SAE J1939 parameter groups.
//!
//! J1939 is the truck, the tractor and the ship: every engine, gearbox and
//! body controller on a 250 kbit/s CAN, talking in parameter groups under
//! 29-bit identifiers that carry a priority, the group's number and the
//! sending node's address. A group of eight bytes or fewer is one frame. A
//! longer one crosses by the transport protocol of J1939-21: a request to
//! send and a clear to send between two nodes, or a broadcast announce
//! message to everyone, and then the data seven bytes a packet, at most 255
//! packets — 1785 bytes, the ceiling.
//!
//! The carrier is [`can_bus`](can_bus): J1939 reuses its [`Bus`],
//! [`Frame`] rather than knowing a wire of its own. A sender and a receiver
//! are two nodes on one bus — in process, the SDK's simulated one — so they
//! round-trip with no hardware, which is what [`J1939Transport::loopback`]
//! stands up (ADR-0051). On a vehicle the bus is `can0`.
//!
//! **A transfer by RTS/CTS is acknowledged after the whole receive cycle**:
//! the sender waits for the end of message acknowledgement, sent on
//! [`transport::Verdict::Accepted`], or a connection abort
//! ([`RESOURCES_NEEDED`]), sent on [`transport::Verdict::Failed`], after which
//! it sends the group again, or a connection abort for any other reason
//! ([`OTHER_REASON`]), sent on [`transport::Verdict::Refused`], which it
//! does not send again. A single frame and a broadcast announced by BAM
//! are answered by nobody: acceptance is at-most-once there
//! ([`AT_MOST_ONCE`]). Each group arrives whole.
//!
//! The origin URI names the group and the node it came from:
//! `j1939://<bus>/0x<pgn>?from=0x<source>`.
//!
//! **Built with its `declaration` feature alone** the crate is
//! [`declaration`].

#[cfg(feature = "default")]
mod configured;
#[cfg(feature = "declaration")]
pub mod declaration;
#[cfg(feature = "default")]
pub mod identifier;
#[cfg(feature = "default")]
pub mod loopback;
#[cfg(feature = "default")]
mod receiving;
#[cfg(feature = "default")]
pub mod transfer;

#[cfg(feature = "default")]
use std::sync::Arc;
#[cfg(feature = "default")]
use std::time::{Duration, Instant};

#[cfg(feature = "default")]
use can_bus::loopback::Session;
#[cfg(feature = "default")]
use can_bus::{Bus, Frame};
#[cfg(feature = "default")]
use codec::hex::prefixed_number;
#[cfg(feature = "default")]
use net::Target;
#[cfg(feature = "default")]
use transport::error::{Result, TransportError, protocol_error};
#[cfg(feature = "default")]
use transport::standing::Standing;
#[cfg(feature = "default")]
use transport::{Arrived, Configured, Directions, Transport};

#[cfg(feature = "declaration")]
pub use declaration::{DEFAULT_PRIORITY, DEFAULT_TIMEOUT, GLOBAL, PROPRIETARY_B};
#[cfg(feature = "default")]
pub use identifier::{Identifier, PROPRIETARY_A};
#[cfg(feature = "default")]
pub use loopback::{RECEIVER, SENDER};
#[cfg(feature = "default")]
pub use transfer::{CEILING, Control, OTHER_REASON, RESOURCES_NEEDED};

#[cfg(feature = "default")]
use crate::transfer::{PACKET_DATA, SINGLE_FRAME, TP_CM, TP_DT};

/// Why a single frame or a broadcast cannot be acknowledged after the
/// receive cycle.
#[cfg(feature = "default")]
pub const AT_MOST_ONCE: &str = "a J1939 single frame or broadcast (BAM) is answered by nobody: \
                                only a transfer by RTS/CTS is acknowledged";

/// One node on a J1939 bus.
///
/// `outbound` carries what this node transmits, `inbound` what the others
/// do; on a vehicle and on the simulated bus they are one node.
#[cfg(feature = "default")]
#[derive(Clone, Debug)]
pub struct J1939Transport {
    outbound: Arc<dyn Bus>,
    inbound: Arc<dyn Bus>,
    source: u8,
    destination: u8,
    pgn: u32,
    priority: u8,
    block: u8,
    timeout: Duration,
    standing: Standing<Session>,
}

#[cfg(feature = "default")]
impl J1939Transport {
    /// A node at address `source`, sending [`PROPRIETARY_B`] to everyone
    /// until told otherwise.
    #[must_use]
    pub fn new(outbound: Arc<dyn Bus>, inbound: Arc<dyn Bus>, source: u8) -> Self {
        Self {
            outbound,
            inbound,
            source,
            destination: GLOBAL,
            pgn: PROPRIETARY_B,
            priority: DEFAULT_PRIORITY,
            block: u8::MAX,
            timeout: DEFAULT_TIMEOUT,
            standing: Standing::default(),
        }
    }

    /// A node at address `source` on one node of a bus, both directions on
    /// it: what a vehicle's interface and the simulated bus are.
    #[must_use]
    pub fn on_node(node: Arc<dyn Bus>, source: u8) -> Self {
        Self::new(Arc::clone(&node), node, source)
    }

    /// Send `pgn` to `destination`: [`GLOBAL`] broadcasts, and a long
    /// payload then goes by BAM rather than RTS/CTS.
    #[must_use]
    pub const fn addressed_to(mut self, pgn: u32, destination: u8) -> Self {
        self.pgn = pgn;
        self.destination = destination;
        self
    }

    /// Zero is the most urgent, seven the least.
    #[must_use]
    pub const fn at_priority(mut self, priority: u8) -> Self {
        self.priority = priority;
        self
    }

    /// How many packets this node clears at once when it receives by
    /// RTS/CTS; 255 clears them all.
    #[must_use]
    pub const fn clearing(mut self, block: u8) -> Self {
        self.block = if block == 0 { 1 } else { block };
        self
    }

    /// Put `payload` on the bus as `pgn` to `destination`: one frame when
    /// it fits, the transport protocol when it does not.
    ///
    /// # Errors
    /// A payload over [`CEILING`], a receiver that aborts or never clears,
    /// or a bus that refused a frame.
    pub fn deliver(&self, pgn: u32, destination: u8, payload: &[u8]) -> Result<()> {
        let packets = transfer::packets_for(payload.len())?;
        if payload.len() <= SINGLE_FRAME {
            return self.transmit(pgn, destination, payload);
        }
        let Ok(size) = u16::try_from(payload.len()) else {
            return Err(protocol_error(format!(
                "{} bytes, over the size a TP.CM frame says",
                payload.len()
            )));
        };
        if destination == GLOBAL {
            let announce = Control::Broadcast { size, packets, pgn };
            self.transmit(TP_CM, GLOBAL, &announce.encode())?;
            return self.send_packets(destination, payload, 1, packets);
        }
        let request = Control::RequestToSend { size, packets, pgn };
        self.transmit(TP_CM, destination, &request.encode())?;
        loop {
            match self.read_control()? {
                Control::ClearToSend { packets: 0, .. } => {}
                Control::ClearToSend { packets, next, .. } => {
                    self.send_packets(destination, payload, next, packets)?;
                }
                Control::EndOfMessage { .. } => return Ok(()),
                Control::Abort {
                    reason: RESOURCES_NEEDED,
                    ..
                } => {
                    return Err(TransportError::retryable(
                        "the receiver aborted the transfer, its resources needed elsewhere: \
                         send it again",
                    ));
                }
                Control::Abort { reason, .. } => {
                    return Err(protocol_error(format!(
                        "the receiver aborted the transfer, reason {reason}"
                    )));
                }
                other => {
                    return Err(protocol_error(format!("{other:?} while sending")));
                }
            }
        }
    }

    /// `count` packets from sequence number `from` on, none past the last.
    fn send_packets(&self, destination: u8, payload: &[u8], from: u8, count: u8) -> Result<()> {
        let first = from.max(1);
        let packets = (first..=u8::MAX)
            .zip(
                payload
                    .chunks(PACKET_DATA)
                    .skip(usize::from(first).saturating_sub(1)),
            )
            .take(usize::from(count));
        for (sequence, chunk) in packets {
            self.transmit(TP_DT, destination, &transfer::packet(sequence, chunk)?)?;
        }
        Ok(())
    }

    fn transmit(&self, pgn: u32, destination: u8, data: &[u8]) -> Result<()> {
        let id = Identifier::new(self.priority, pgn, destination, self.source)?;
        self.outbound.transmit(&Frame::new(id.raw(), true, data)?)
    }

    fn read_control(&self) -> Result<Control> {
        let (id, data) = self.read_frame()?;
        if id.pgn != TP_CM {
            return Err(protocol_error("a frame that was not connection management"));
        }
        Control::parse(&data)
    }

    fn read_frame(&self) -> Result<(Identifier, Vec<u8>)> {
        // A wait longer than the clock counts never ends.
        let deadline = Instant::now().checked_add(self.timeout);
        loop {
            if let Some(frame) = self.inbound.receive(self.timeout)? {
                if !frame.extended {
                    return Err(protocol_error("an 11-bit identifier is no J1939 frame"));
                }
                return Ok((Identifier::parse(frame.id)?, frame.data));
            }
            if deadline.is_some_and(|deadline| Instant::now() >= deadline) {
                return Err(protocol_error("no J1939 frame before the deadline"));
            }
            // An in-process bus answers at once when it is empty; let the
            // peer's thread have the core rather than spin on it.
            std::thread::yield_now();
        }
    }

    /// `j1939://<bus>/0x<pgn>?to=0x<destination>`, either part optional:
    /// what `target` overrides of this node's group and destination.
    fn addressed(&self, target: &str) -> Result<(u32, u8)> {
        let Some(named) = Target::under(Self::SCHEMES, target) else {
            return Ok((self.pgn, self.destination));
        };
        let path = named.path();
        let pgn = if path.is_empty() {
            self.pgn
        } else {
            prefixed_number(path)
                .map_err(|why| protocol_error(format!("{path} is not a group number: {why}")))?
        };
        let destination = match named.query_value("to") {
            Some(to) => prefixed_number(&to)
                .map_err(|why| protocol_error(format!("{to} is not an address: {why}")))?,
            None => self.destination,
        };
        Ok((pgn, destination))
    }
}

#[cfg(feature = "default")]
impl Transport for J1939Transport {
    fn name(&self) -> &'static str {
        "j1939"
    }

    fn directions(&self) -> Directions {
        Directions::BOTH
    }

    fn arrivals(&self) -> transport::Arrivals {
        transport::Arrivals::Ordered("one line or bus, answered in the order it speaks")
    }

    fn waiting(&self) -> transport::Waiting {
        transport::Waiting::Waits("a read of the bus waits for a frame until the timeout")
    }

    /// One parameter group, as [`J1939Transport::collect`] takes it: a
    /// transfer by RTS/CTS answered after the receive cycle, a single frame
    /// or a broadcast at-most-once ([`AT_MOST_ONCE`]).
    fn receive_up_to(&self, _most: usize) -> Result<Vec<Arrived>> {
        Ok(vec![self.collect()?])
    }

    fn sending(&self) -> transport::Sending {
        transport::Sending::Gathered("one J1939 transfer carries the whole body")
    }

    /// `target` may name a group and a destination, overriding the node's.
    fn send_from(&self, target: &str, outgoing: transport::Outgoing<'_>) -> Result<()> {
        let bytes: &[u8] = &outgoing.gather()?;
        let (pgn, destination) = self.addressed(target)?;
        self.deliver(pgn, destination, bytes)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Two nodes on one simulated bus.
    fn two_nodes() -> (Arc<dyn Bus>, Arc<dyn Bus>) {
        let session = Session::fresh();
        (session.near, session.far)
    }

    #[test]
    fn a_target_overrides_the_group_and_the_destination() {
        // A node does not hear its own frames, so another sends what it
        // collects, from the same source address.
        let (there, here) = two_nodes();
        let sender = J1939Transport::on_node(there, 0x10);
        let node = J1939Transport::on_node(here, 0x10).timing_out_after(Duration::from_millis(10));
        sender.send("j1939://can0/0xfeca", b"rpm").expect("sending");
        let arrived = node.collect().expect("collect");
        assert!(!arrived.defers(), "a single frame is at-most-once");
        let arrived = arrived.taken().expect("taken");
        assert_eq!(arrived.bytes, b"rpm");
        assert_eq!(arrived.origin_uri, "j1939://loopback/0xfeca?from=0x10");
        assert_eq!(
            node.addressed("j1939://can0/0xef00?to=0x21").expect("both"),
            (0xef00, 0x21)
        );
        assert_eq!(
            node.addressed("j1939://can0/?to=0x21").expect("to"),
            (PROPRIETARY_B, 0x21)
        );
        assert_eq!(
            node.addressed("elsewhere").expect("neither"),
            (PROPRIETARY_B, GLOBAL)
        );
        assert!(node.addressed("j1939://can0/zz").is_err());
        assert!(node.addressed("j1939://can0/0xef00?to=0x100").is_err());
        assert!(node.collect().is_err(), "the bus is quiet");
        assert_eq!(node.name(), "j1939");
        assert!(node.claims().is_none());
        assert!(node.directions().receives() && node.directions().sends());
    }

    #[test]
    fn a_frame_that_breaks_the_protocol_is_refused() {
        // The frames that break the protocol come from another node.
        let (bus, here) = two_nodes();
        let node = J1939Transport::on_node(here, 0x10).timing_out_after(Duration::from_millis(10));
        bus.transmit(&Frame::new(0x181, false, b"std").expect("frame"))
            .expect("transmit");
        assert!(node.collect().is_err(), "an 11-bit frame is not J1939");
        let data = Identifier::new(6, TP_DT, 0x10, 0x20).expect("id");
        bus.transmit(&Frame::new(data.raw(), true, &[1; 8]).expect("frame"))
            .expect("transmit");
        assert!(node.collect().is_err(), "a packet with no connection");
        let control = Identifier::new(6, TP_CM, 0x10, 0x20).expect("id");
        let request = Control::RequestToSend {
            size: 20,
            packets: 3,
            pgn: PROPRIETARY_A,
        };
        bus.transmit(&Frame::new(control.raw(), true, &request.encode()).expect("frame"))
            .expect("transmit");
        bus.transmit(&Frame::new(data.raw(), true, &[2; 8]).expect("frame"))
            .expect("transmit");
        let error = node.collect().expect_err("the second packet came first");
        assert!(error.message.contains("out of sequence"), "{error}");
        assert!(!error.retryable);
    }

    #[test]
    fn a_request_mid_transfer_ends_it_and_never_opens_a_transfer_inside_it() {
        let (bus, here) = two_nodes();
        let node = J1939Transport::on_node(here, 0x10).timing_out_after(Duration::from_millis(10));
        let control = Identifier::new(6, TP_CM, 0x10, 0x20).expect("id");
        let send = |control_frame: Control| {
            let frame = Frame::new(control.raw(), true, &control_frame.encode()).expect("frame");
            bus.transmit(&frame).expect("transmit");
        };
        // A bus node opening a transfer, then another inside it, again and
        // again: each was taken a level deeper until the stack ran out.
        let request = Control::RequestToSend {
            size: 20,
            packets: 3,
            pgn: PROPRIETARY_A,
        };
        for _ in 0..200 {
            send(request);
        }
        for pair in ["the first two", "the next two"] {
            let error = node.collect().expect_err(pair);
            assert!(
                error
                    .message
                    .contains("a control frame in the middle of the data"),
                "{pair}: {error}"
            );
            assert!(!error.retryable);
        }

        // Its abort mid-transfer says the sender's reason, and the transfer
        // the sender then starts again is taken whole.
        let (bus, here) = two_nodes();
        let node = J1939Transport::on_node(here, 0x10).timing_out_after(Duration::from_millis(10));
        let send = |frame: &[u8], pgn: u32| {
            let id = Identifier::new(6, pgn, 0x10, 0x20).expect("id");
            bus.transmit(&Frame::new(id.raw(), true, frame).expect("frame"))
                .expect("transmit");
        };
        let announce = Control::Broadcast {
            size: 9,
            packets: 2,
            pgn: PROPRIETARY_A,
        };
        send(&announce.encode(), TP_CM);
        let abort = Control::Abort {
            reason: 3,
            pgn: PROPRIETARY_A,
        };
        send(&abort.encode(), TP_CM);
        let error = node.collect().expect_err("aborted");
        assert!(
            error.message.contains("aborted the transfer, reason 3"),
            "{error}"
        );
        send(&announce.encode(), TP_CM);
        send(&transfer::packet(1, b"abcdefg").expect("packet"), TP_DT);
        send(&transfer::packet(2, b"hi").expect("packet"), TP_DT);
        let arrived = node.collect().expect("whole").taken().expect("taken");
        assert_eq!(arrived.bytes, b"abcdefghi");
    }
}
