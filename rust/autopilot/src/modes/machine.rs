//! Runs events through the rule table.

use super::{rules, state_info, Conditions, Event, Events, FlightState, StateInfo, Transition};
use crate::core::{Instant, LogLine};

/// One state change (or refused arm/disarm), logged on the `state` stream.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StateEvent {
    pub from: FlightState,
    pub to: FlightState,
    pub event: Event,
    pub accepted: bool,
}

impl StateEvent {
    pub const STREAM: &'static str = "state";
    pub const FIELDS: &'static str = "from,event,to,result";
    pub fn log(&self, t: Instant) -> LogLine {
        let mut l = LogLine::start(Self::STREAM, t);
        l.s(self.from.as_str())
            .s(self.event.as_str())
            .s(self.to.as_str());
        l.s(if self.accepted { "ok" } else { "refused" });
        l
    }
}

pub type Changes = heapless::Vec<StateEvent, 4>;

pub struct StateMachine {
    table: &'static [Transition],
    state: FlightState,
    last_rejected: bool,
}

impl Default for StateMachine {
    fn default() -> Self {
        Self::new(rules::TRANSITIONS)
    }
}

impl StateMachine {
    pub fn new(table: &'static [Transition]) -> Self {
        Self {
            table,
            state: FlightState::Boot,
            last_rejected: false,
        }
    }

    pub fn state(&self) -> FlightState {
        self.state
    }

    pub fn info(&self) -> &'static StateInfo {
        state_info(self.state)
    }

    /// True if the last event matched a row but its guard said no.
    pub fn last_rejected(&self) -> bool {
        self.last_rejected
    }

    /// Applies the first matching row; returns true if the state changed.
    pub fn dispatch(&mut self, e: Event, c: &Conditions) -> bool {
        self.last_rejected = false;
        for t in self.table {
            if t.event != e || t.from.is_some_and(|f| f != self.state) || t.to == self.state {
                continue;
            }
            if let Some(guard) = t.guard {
                if !guard(c) {
                    self.last_rejected = true;
                    continue;
                }
            }
            self.state = t.to;
            self.last_rejected = false;
            return true;
        }
        false
    }

    /// Runs this cycle's events through the rules. Returns the changes (and
    /// refused arm/disarm requests) for the log.
    pub fn handle(&mut self, events: &Events, c: &Conditions) -> Changes {
        let mut changes = Changes::new();
        for &e in events {
            let before = self.state;
            let changed = self.dispatch(e, c);
            let arm_related = matches!(e, Event::ArmRequest | Event::DisarmRequest);
            if changed || (arm_related && self.last_rejected) {
                let _ = changes.push(StateEvent {
                    from: before,
                    to: self.state,
                    event: e,
                    accepted: changed,
                });
            }
        }
        changes
    }
}
