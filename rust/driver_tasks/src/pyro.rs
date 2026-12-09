//! Pyro channels. This task ends every pulse itself, so a flight task that crashes or hangs
//! can't leave a fire pin on.

use crate::board;
use crate::messages::{Fire, PyroStatus, send_or_drop};
use drivers::pyro::PyroChannel;
use strangelove::mailbox::{Receiver, Sender};
use strangelove::static_task;
use strangelove::time::{Duration, Instant, Timer};

const POLL: Duration = Duration::from_millis(1);
const STATUS_EVERY: Duration = Duration::from_millis(100);
const MAX_PULSE_MS: u16 = 2000;

#[static_task(fault_policy = Restart, stack_size = 4096)]
#[receives(crate::FIRE_COMMANDS)]
#[sends(crate::PYRO_STATUS)]
pub async fn pyro(commands: Receiver<Fire>, tx: Sender<PyroStatus>) {
    // opening a channel drives its fire pin low; if even that fails, restart and try again
    let mut channels: [_; 4] = core::array::from_fn(|i| {
        let (continuity, fire) = board::pyro(i);
        PyroChannel::new(continuity, fire).expect("pyro pin")
    });
    let mut off_at: [Option<Instant>; 4] = [None; 4];
    let mut next_status = Instant::now();

    loop {
        let now = Instant::now();
        let mut changed = false;

        for (channel, off) in channels.iter_mut().zip(&mut off_at) {
            if off.is_some_and(|t| now >= t) && channel.set_firing(false).is_ok() {
                *off = None;
                changed = true;
            }
        }

        if let Ok(cmd) = commands.try_recv_without_waiting() {
            let i = cmd.channel as usize;
            // set before firing, so the pin is always switched off again
            off_at[i] = Some(now + Duration::from_millis(cmd.pulse_ms.min(MAX_PULSE_MS) as u64));
            let _ = channels[i].set_firing(true);
            changed = true;
        }

        if changed || now >= next_status {
            next_status = now + STATUS_EVERY;
            let status = PyroStatus {
                continuity: core::array::from_fn(|i| channels[i].has_continuity().unwrap_or(false)),
                firing: off_at.map(|t| t.is_some()),
            };
            send_or_drop(&tx, status).await;
        }
        Timer::after(POLL).await;
    }
}
