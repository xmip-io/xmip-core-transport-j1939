//! A parameter group as a node takes it off the bus, whole, and the answer
//! a transfer by RTS/CTS gets once the receive cycle has ended.
//!
//! One transfer at a time: J1939-21 lets a sender start over with a new
//! request or announcement, and an abort gives a transfer up, so a control
//! frame among the data ends the transfer in hand rather than opening one
//! inside it.

use context::property::J1939_SOURCE_ADDRESS;
use transport::error::{Result, TransportError, protocol_error};
use transport::{Acknowledgement, Arrived};

use crate::transfer::{self, Control, PACKET_DATA, TP_CM, TP_DT};
use crate::{AT_MOST_ONCE, Identifier, J1939Transport};

impl J1939Transport {
    /// Take one parameter group off the bus, whole: a single frame as it
    /// is, a transfer collected packet by packet. A transfer by RTS/CTS is
    /// answered by the arrival's verdict: the end of message acknowledgement
    /// on accepted, an abort for any other reason on refused, which the
    /// sender does not send again, an abort (resources needed elsewhere) on
    /// failed, after which the sender sends it again. A single frame and a
    /// broadcast are at-most-once ([`AT_MOST_ONCE`]).
    ///
    /// # Errors
    /// A malformed frame, a packet out of sequence, or a peer that stops.
    pub fn collect(&self) -> Result<Arrived> {
        let (id, data) = self.read_frame()?;
        match id.pgn {
            TP_CM => self.collect_transfer(id.source, &data),
            TP_DT => Err(protocol_error("a data packet with no connection open")),
            _ => Ok(Arrived::whole(
                id.origin(self.inbound.name()),
                data,
                Acknowledgement::at_most_once(AT_MOST_ONCE),
            )
            .observing(J1939_SOURCE_ADDRESS, id.source.to_string())),
        }
    }

    fn collect_transfer(&self, peer: u8, control: &[u8]) -> Result<Arrived> {
        match Control::parse(control)? {
            Control::Broadcast { size, packets, pgn } => {
                self.receive_packets(peer, pgn, size, packets, false)
            }
            Control::RequestToSend { size, packets, pgn } => {
                self.receive_packets(peer, pgn, size, packets, true)
            }
            Control::Abort { reason, .. } => Err(aborted(reason)),
            other => Err(protocol_error(format!("{other:?} with no request open"))),
        }
    }

    fn receive_packets(
        &self,
        peer: u8,
        pgn: u32,
        size: u16,
        packets: u8,
        clearing: bool,
    ) -> Result<Arrived> {
        // Room for what the packets announced carry, at most the ceiling,
        // never for the size the sender claimed beside them.
        let mut bytes = Vec::with_capacity(usize::from(packets).saturating_mul(PACKET_DATA));
        let mut received: u8 = 0;
        while received < packets {
            // Fewer received than announced, so neither what is left nor the
            // next sequence number passes 255.
            let left = packets.saturating_sub(received);
            let next = received.saturating_add(1);
            let window = if clearing {
                let cleared = left.min(self.block);
                let clear = Control::ClearToSend {
                    packets: cleared,
                    next,
                    pgn,
                };
                self.transmit(TP_CM, peer, &clear.encode())?;
                cleared
            } else {
                left
            };
            for expected in (next..=u8::MAX).take(usize::from(window)) {
                let (id, data) = self.read_frame()?;
                if id.pgn == TP_CM {
                    // Until 2026-12-06 a request here opened a transfer a
                    // level deeper, so a bus node sending requests
                    // mid-transfer nested them until the stack ran out; its
                    // sender now asks again after its own wait, unanswered.
                    return Err(match Control::parse(&data)? {
                        Control::Abort { reason, .. } => aborted(reason),
                        _ => protocol_error("a control frame in the middle of the data"),
                    });
                }
                if id.pgn != TP_DT {
                    return Err(protocol_error("a frame of another group mid-transfer"));
                }
                let (index, chunk) = transfer::unpack(&data)?;
                if index != expected {
                    return Err(protocol_error("a data packet out of sequence"));
                }
                bytes.extend_from_slice(chunk);
            }
            // At most what is left: the sum stays at `packets`.
            received = received.saturating_add(window);
        }
        bytes.truncate(usize::from(size));
        let acknowledgement = if clearing {
            let answering = self.clone();
            Acknowledgement::deferred(move |verdict| {
                let answer = Control::answering(verdict, size, packets, pgn);
                answering.transmit(TP_CM, peer, &answer.encode())
            })
        } else {
            Acknowledgement::at_most_once(AT_MOST_ONCE)
        };
        let origin = Identifier::new(self.priority, pgn, self.source, peer)?;
        Ok(
            Arrived::whole(origin.origin(self.inbound.name()), bytes, acknowledgement)
                .observing(J1939_SOURCE_ADDRESS, peer.to_string()),
        )
    }
}

/// What a sender's connection abort says, whenever it comes: the transfer
/// is given up, for `reason`.
fn aborted(reason: u8) -> TransportError {
    protocol_error(format!("the sender aborted the transfer, reason {reason}"))
}
