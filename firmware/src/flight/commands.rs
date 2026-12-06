//! Console commands only the flight firmware has (the console service handles
//! help/params/set/... itself). They become requests to the task that owns the
//! thing: arm/disarm -> control task, save -> SD task, restart / i2c scan -> the
//! device's owner task.

use autopilot::core::{Instant, LogLine, LogOutput};
use autopilot::modes::{Event, FlightState};
use autopilot::services::console::{self, Args, Outcome};
use heapless::{Deque, String, Vec};
use rtic::Mutex;

use super::devices::Requests;

pub const HELP: &[&str] = &[
    "save  (write PARAMS.TXT)",
    "sd start | stop | verify | status  (stop before removing card)",
    "arm | disarm  (needs sys.console_arm 1)",
    "state  (current flight state)",
    "i2c scan  (addresses that answer)",
];

/// A command copied out of the console's line buffer, so the settings lock can
/// be released before it runs.
pub enum Command {
    Restart(String<16>),
    Other(Vec<String<16>, 4>),
}

impl Command {
    pub fn from_outcome(o: Outcome) -> Option<Command> {
        match o {
            Outcome::Done => None,
            Outcome::Restart(name) => {
                Some(Command::Restart(String::try_from(name).unwrap_or_default()))
            }
            Outcome::Command(args) => Some(Command::Other(copy_args(&args))),
        }
    }

    pub fn run(
        &self,
        now: Instant,
        mode: FlightState,
        console_arm: bool,
        out: &mut dyn LogOutput,
        events: &mut impl Mutex<T = Deque<Event, 8>>,
        requests: &mut impl Mutex<T = Requests>,
    ) {
        let args = match self {
            Command::Restart(name) => {
                if requests.lock(|r| r.restart(name)) {
                    console::ok(out, "restart requested");
                } else {
                    console::error(out, "no such device");
                }
                return;
            }
            Command::Other(args) => args,
        };
        let words: Vec<&str, 4> = args.iter().map(|a| a.as_str()).collect();
        match words.as_slice() {
            ["sd", action @ ("start" | "stop" | "verify" | "status")] => {
                let code = match *action { "start" => 1, "stop" => 2, "verify" => 3, _ => 4 };
                if requests.lock(|r| {
                    if r.sd_command.is_some() { false } else { r.sd_command = Some(code); true }
                }) { console::ok(out, "SD request queued; wait for #sd_result"); }
                else { console::error(out, "SD request busy"); }
            }
            ["save"] => {
                requests.lock(|r| r.save_params = true);
                console::ok(out, "saving PARAMS.TXT");
            }
            [cmd @ ("arm" | "disarm")] if console_arm => {
                let e = if *cmd == "arm" {
                    Event::ArmRequest
                } else {
                    Event::DisarmRequest
                };
                events.lock(|q| q.push_back(e).ok());
                console::ok(out, "request sent to state machine");
            }
            ["arm" | "disarm"] => console::error(
                out,
                "console arming is off (set sys.console_arm 1, bench use only, props off)",
            ),
            ["state"] => {
                let mut l = LogLine::start("#state", now);
                l.s(mode.as_str());
                out.line(&mut l);
            }
            ["i2c", "scan"] => {
                requests.lock(|r| r.i2c_scan = true);
                console::ok(out, "scanning");
            }
            _ => console::error(out, "unknown command (try help)"),
        }
    }
}

fn copy_args(args: &Args) -> Vec<String<16>, 4> {
    args.iter()
        .take(4)
        .map(|a| String::try_from(*a).unwrap_or_default())
        .collect()
}
