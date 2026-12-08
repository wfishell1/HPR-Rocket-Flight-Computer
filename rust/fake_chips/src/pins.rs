//! Fake GPIO: output pins that log their edges, and pyro channels wired to a fake igniter.
//!
//! [`igniter`] returns the two pins a `drivers::pyro::PyroChannel` needs: the continuity
//! sense input and the fire output. The continuity input reads high while an e-match is
//! connected. Like a real e-match, it burns open a short time after current starts flowing,
//! so continuity drops once the channel has fired. The simulation can also disconnect it
//! (a broken wire) through the returned [`Igniter`] handle.

use crate::World;
use embedded_hal::digital::{ErrorType, InputPin, OutputPin};
use std::cell::RefCell;
use std::convert::Infallible;
use std::rc::Rc;

/// An output pin (beeper, radio reset, ...) that remembers its level and logs each change.
pub struct FakeOutputPin {
    world: World,
    pub high: bool,
    /// (time_us, new level)
    pub edges: Vec<(u32, bool)>,
}

impl FakeOutputPin {
    pub fn new(world: World) -> Self {
        FakeOutputPin { world, high: false, edges: Vec::new() }
    }

    fn set(&mut self, level: bool) {
        if level != self.high {
            self.high = level;
            self.edges.push((self.world.borrow().now_us, level));
        }
    }
}

impl ErrorType for FakeOutputPin {
    type Error = Infallible;
}

impl OutputPin for FakeOutputPin {
    fn set_low(&mut self) -> Result<(), Infallible> {
        self.set(false);
        Ok(())
    }
    fn set_high(&mut self) -> Result<(), Infallible> {
        self.set(true);
        Ok(())
    }
}

/// State of one e-match.
#[derive(Debug, Clone)]
pub struct IgniterState {
    /// wired to the board
    pub connected: bool,
    /// how long current must flow before the bridgewire burns open; `None` = never
    pub burns_open_after_us: Option<u32>,
    /// when the fire pin went high, while it stays high
    fire_start_us: Option<u32>,
    /// the bridgewire has burned open
    pub burned: bool,
    /// (time_us, fire pin level)
    pub fire_edges: Vec<(u32, bool)>,
}

/// Handle the simulation keeps to inspect or break an igniter.
pub type Igniter = Rc<RefCell<IgniterState>>;

/// Typical e-match: fires within a few milliseconds.
pub const EMATCH_BURN_US: u32 = 20_000;

pub struct ContinuityPin {
    world: World,
    igniter: Igniter,
}

pub struct FirePin {
    world: World,
    igniter: Igniter,
}

fn burn_check(st: &mut IgniterState, now: u32) {
    if !st.connected {
        return; // no current flows through an e-match that isn't there
    }
    if let (Some(start), Some(burn)) = (st.fire_start_us, st.burns_open_after_us) {
        if now.wrapping_sub(start) >= burn {
            st.burned = true;
        }
    }
}

/// A pyro channel's continuity and fire pins, with an e-match on the end.
pub fn igniter(world: World, connected: bool, burns_open_after_us: Option<u32>) -> (ContinuityPin, FirePin, Igniter) {
    let st = Rc::new(RefCell::new(IgniterState {
        connected,
        burns_open_after_us,
        fire_start_us: None,
        burned: false,
        fire_edges: Vec::new(),
    }));
    (ContinuityPin { world: world.clone(), igniter: st.clone() }, FirePin { world, igniter: st.clone() }, st)
}

impl ErrorType for ContinuityPin {
    type Error = Infallible;
}

impl InputPin for ContinuityPin {
    fn is_high(&mut self) -> Result<bool, Infallible> {
        let now = self.world.borrow().now_us;
        let mut st = self.igniter.borrow_mut();
        burn_check(&mut st, now);
        Ok(st.connected && !st.burned)
    }
    fn is_low(&mut self) -> Result<bool, Infallible> {
        self.is_high().map(|h| !h)
    }
}

impl ErrorType for FirePin {
    type Error = Infallible;
}

impl OutputPin for FirePin {
    fn set_low(&mut self) -> Result<(), Infallible> {
        let now = self.world.borrow().now_us;
        let mut st = self.igniter.borrow_mut();
        burn_check(&mut st, now);
        if st.fire_start_us.take().is_some() {
            st.fire_edges.push((now, false));
        }
        Ok(())
    }
    fn set_high(&mut self) -> Result<(), Infallible> {
        let now = self.world.borrow().now_us;
        let mut st = self.igniter.borrow_mut();
        if st.fire_start_us.is_none() {
            st.fire_start_us = Some(now);
            st.fire_edges.push((now, true));
        }
        burn_check(&mut st, now);
        Ok(())
    }
}
