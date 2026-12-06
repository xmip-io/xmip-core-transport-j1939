# xmip-core-transport-j1939

J1939 transport: SAE J1939 over a Controller Area Network (CAN), the bus of trucks, tractors and ships, its 29-bit identifiers carrying a priority, a parameter group number (PGN) and the sender's address. One Stream is one parameter group: eight bytes or fewer in one frame, up to 1785 bytes by J1939-21's transport protocol, a broadcast announce message (BAM) to every node or a request to send and clear to send (RTS/CTS) between two. A Receive Location takes one group off the CAN interface its address names, `can0`; a Send Location puts one on it. The bus is the can-bus technology's, and the service links this one on Linux alone, where the kernel's SocketCAN gives it an interface. A technology of [xmip-core-transport](https://github.com/xmip-io/xmip-core-transport).

An arrival's origin is `j1939://<bus>/0x<pgn>?from=0x<source>`, and it carries the sender's address as the J1939 source address the identity gates read. A send target may name another group and destination, `j1939://can0/0xef00?to=0x21`, either part optional, read by `net::Target` in [xmip-core-library-net](https://github.com/xmip-io/xmip-core-library-net); a target that names neither sends the Location's `pgn` to its `destination`. Sending to 255 broadcasts, and a long group then goes by BAM.

## Acknowledgement

A transfer by RTS/CTS is acknowledged after the whole receive cycle: the
sender waits for the end of message acknowledgement, sent on Accepted; a
connection abort with reason 255 (any other reason, J1939-21 section 5.10.3.5),
sent on Refused, which fails the sender's send as permanent so it does not send
the group again (J1939-21 has no abort reason that says refused, and 255 is the
one that does not ask for a repeat); or a connection abort with reason 2
(resources needed elsewhere), sent on Failed, which fails the sender's send as
retryable so it sends the group again. A
single frame and a broadcast announced by BAM are answered by nobody:
acceptance is at-most-once there. Each parameter group arrives whole.

## Security

- **The wire.** The host's, both sides: the vehicle's CAN bus. J1939-21 defines no protection.
- **What it presents.** Nothing. A Location naming a secret is refused as its node starts.
- **Not spoken yet.** Nothing: J1939-21 defines none (open problem 278).

## The declaration

`src/declaration.rs` declares the settings and the scheme `j1939`, which `Configured` reads; the crate builds with its `declaration` feature alone, as the capability's guide says: [The declaration](https://github.com/xmip-io/xmip-core-transport/blob/main/doc/adding-a-transport.md#the-declaration).

| setting | side | default | what it sets |
| --- | --- | --- | --- |
| `source` | both | required | this node's address on the bus |
| `pgn` | send | 0xff00, Proprietary B | the group a send carries when its target names none |
| `destination` | send | 255, every node | the node a send goes to when its target names none |
| `priority` | both | 6 | each frame's priority, 0 the most urgent |
| `block` | receive | optional | how many packets each clear to send allows; all when left out |
| `timeout` | both | 1 s | the wait on a peer that stops mid-transfer |

The declaration also holds J1939-21's bounds the code takes, `GLOBAL` and `MAX_PGN`. The can-bus technology is behind the default feature, and `socketcan` turns the default on with it.

## Not built yet

- A Receive Location keeps to no address: it takes transfers meant for other nodes, and answers another node's request to send (open problem 311).

## Verification

The included workflow is manual-only and calls the versioned shared workflow at
`xmip-io/.github@v1`.
