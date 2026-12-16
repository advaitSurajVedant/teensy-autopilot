//! Text commands on the USB serial port, identical to the C++ version.
//!
//! Replies are '#' lines so they can share the stream with data. Every command is
//! echoed as `#cmd,<t_us>,<line>` and every change as `#param_set,<t_us>,<name>,<value>`,
//! so a captured log records exactly what was changed and when.
//!
//! Built in: help, hello, schema, status, params [prefix], get, set, restart, log on|off.
//! Anything else is handed back to the firmware as [`Outcome::Command`].

use crate::core::params::{ParamKind, Params, REBOOT, RESTART};
use crate::core::{Health, Instant, LogLine, LogOutput, SetResult};
use crate::services::health_report::{write_schema, HEALTH_FIELDS};

#[derive(Clone, Copy)]
pub struct FirmwareInfo {
    pub name: &'static str,
    pub language: &'static str,
    pub version: &'static str,
}

/// What the console needs from the firmware for one command.
pub struct Context<'a> {
    pub params: &'a mut dyn Params,
    /// (device name, health snapshot)
    pub devices: &'a [(&'static str, Health)],
    /// (stream, fields) for every stream the firmware logs
    pub schemas: &'a [(&'static str, &'static str)],
    /// Usage lines of firmware-specific commands
    pub help: &'a [&'static str],
}

pub type Args<'a> = heapless::Vec<&'a str, 6>;

pub enum Outcome<'a> {
    Done,
    /// `restart <device|all>`: the firmware restarts it on its owner task.
    Restart(&'a str),
    /// Not a built-in: the firmware handles it (args[0] is the command).
    Command(Args<'a>),
}

pub const MAX_LINE: usize = 96;

pub struct Console {
    info: FirmwareInfo,
    line: heapless::Vec<u8, MAX_LINE>,
    data_logging: bool,
}

fn reply(out: &mut dyn LogOutput, kind: &str, text: &str) {
    let mut l = LogLine::new();
    l.raw("#").raw(kind).raw(",").raw(text);
    out.line(&mut l);
}

impl Console {
    pub fn new(info: FirmwareInfo) -> Self {
        Self {
            info,
            line: heapless::Vec::new(),
            data_logging: true,
        }
    }

    pub fn data_logging_enabled(&self) -> bool {
        self.data_logging
    }

    /// Feed one byte; returns a complete command line.
    pub fn feed(&mut self, c: u8) -> Option<heapless::String<MAX_LINE>> {
        if c == b'\r' || c == b'\n' {
            if self.line.is_empty() {
                return None;
            }
            let text = core::str::from_utf8(&self.line).unwrap_or("");
            let mut s = heapless::String::new();
            let _ = s.push_str(text);
            self.line.clear();
            return Some(s);
        }
        let _ = self.line.push(c);
        None
    }

    pub fn print_hello(&self, out: &mut dyn LogOutput) {
        let mut l = LogLine::new();
        l.raw("#hello,")
            .raw(self.info.name)
            .raw(",")
            .raw(self.info.language)
            .raw(",")
            .raw(self.info.version);
        out.line(&mut l);
    }

    pub fn print_schema(&self, ctx: &Context, out: &mut dyn LogOutput) {
        for (stream, fields) in ctx.schemas {
            write_schema(out, stream, fields);
        }
        write_schema(out, "health", HEALTH_FIELDS);
    }

    pub fn print_param(p: &dyn Params, i: usize, out: &mut dyn LogOutput) {
        let info = p.info(i);
        let mut l = LogLine::new();
        l.raw("#param,").raw(info.name);
        match info.kind {
            ParamKind::Int => l.fmt(format_args!(",{}", p.get(i) as i32)),
            ParamKind::Float => l.fmt(format_args!(",{}", p.get(i))),
        };
        l.fmt(format_args!(",{},{},{}", info.min, info.max, info.flags))
            .s(info.help);
        out.line(&mut l);
    }

    pub fn execute<'l>(
        &mut self,
        line: &'l str,
        now: Instant,
        ctx: &mut Context,
        out: &mut dyn LogOutput,
    ) -> Outcome<'l> {
        let mut echo = LogLine::start("#cmd", now);
        echo.s(line);
        out.line(&mut echo);

        let mut args = Args::new();
        for a in line.split_whitespace() {
            if args.push(a).is_err() {
                break;
            }
        }
        let Some(&cmd) = args.first() else {
            return Outcome::Done;
        };
        match (cmd, args.len()) {
            ("help", _) => {
                reply(
                    out,
                    "help",
                    "hello | schema | status | params [prefix] | get <name> | set <name> <value>",
                );
                reply(out, "help", "restart <device|all> | log on|off");
                for h in ctx.help {
                    reply(out, "help", h);
                }
            }
            ("hello", _) => self.print_hello(out),
            ("schema", _) => self.print_schema(ctx, out),
            ("status", _) => {
                for (name, h) in ctx.devices {
                    let mut l = LogLine::start("#status", now);
                    l.s(name)
                        .s(h.state().as_str())
                        .u(h.ok_count())
                        .u(h.error_count());
                    out.line(&mut l);
                }
            }
            ("params", n) => {
                let prefix = if n > 1 { args[1] } else { "" };
                for i in 0..ctx.params.count() {
                    if ctx.params.info(i).name.starts_with(prefix) {
                        Self::print_param(ctx.params, i, out);
                    }
                }
                reply(out, "ok", "params");
            }
            ("get", 2) => match ctx.params.index_of(args[1]) {
                Some(i) => Self::print_param(ctx.params, i, out),
                None => reply(out, "error", "unknown parameter"),
            },
            ("set", 3) => self.set(args[1], args[2], now, ctx, out),
            ("set", _) => reply(out, "error", "usage: set <name> <value>"),
            ("restart", 2) => return Outcome::Restart(args[1]),
            ("restart", _) => reply(out, "error", "usage: restart <device|all>"),
            ("log", 2) => {
                self.data_logging = args[1] != "off";
                reply(
                    out,
                    "ok",
                    if self.data_logging {
                        "log on"
                    } else {
                        "log off"
                    },
                );
            }
            _ => return Outcome::Command(args),
        }
        Outcome::Done
    }

    fn set(
        &mut self,
        name: &str,
        value: &str,
        now: Instant,
        ctx: &mut Context,
        out: &mut dyn LogOutput,
    ) {
        let r = ctx.params.set_from_text(name, value);
        if r != SetResult::Ok {
            let mut l = LogLine::new();
            l.raw("#error,set ").raw(name).raw(": ").raw(r.as_str());
            out.line(&mut l);
            return;
        }
        let i = ctx.params.index_of(name).unwrap_or(0);
        let info = ctx.params.info(i);
        let mut l = LogLine::start("#param_set", now);
        l.s(info.name);
        match info.kind {
            ParamKind::Int => l.fmt(format_args!(",{}", ctx.params.get(i) as i32)),
            ParamKind::Float => l.fmt(format_args!(",{}", ctx.params.get(i))),
        };
        out.line(&mut l);
        let text = if info.flags & RESTART != 0 {
            "applies after: restart <device>"
        } else if info.flags & REBOOT != 0 {
            "applies after reboot"
        } else {
            "applied"
        };
        reply(out, "ok", text);
    }
}

/// Reply helper for firmware commands.
pub fn ok(out: &mut dyn LogOutput, text: &str) {
    reply(out, "ok", text);
}
pub fn error(out: &mut dyn LogOutput, text: &str) {
    reply(out, "error", text);
}

#[cfg(any(test, feature = "testkit"))]
pub mod tests;
