use crate::command::Command;
use crate::inverter::Inverter;
use crate::metric_collector::MetricCollector;
use crate::protos::hoymiles::RealData::HMSStateResponse;
use log::{error, info};
use std::time::Duration;

/// Time without a fresh reading after which the inverter counts as offline, e.g. at night
pub const OFFLINE_AFTER_DEFAULT: Duration = Duration::from_secs(300);

/// The last reading with the momentary values (power, current, PV voltage) set to 0, published
/// once the inverter is offline so they don't keep their last value. Energy counters, daily
/// yields and the values of the grid side are kept.
pub fn offline_state(last: &HMSStateResponse) -> HMSStateResponse {
    let mut state = last.clone();
    state.pv_current_power = 0;
    for port in state.port_state.iter_mut() {
        port.pv_vol = 0;
        port.pv_cur = 0;
        port.pv_power = 0;
    }
    for inverter in state.inverter_state.iter_mut() {
        inverter.pv_current_power = 0;
        inverter.ac_current = 0;
        inverter.reactive_power = 0;
    }
    for inverter in state.three_phase_inverter_state.iter_mut() {
        inverter.power = 0;
        inverter.reactive_power = 0;
        inverter.current_a = 0;
        inverter.current_b = 0;
        inverter.current_c = 0;
    }
    state
}

/// Pause after a stale reading, doubled for each further stale one up to STALE_BACKOFF_MAX.
/// Polling again within ~30 s restarts the DTU's lockout; about a minute without requests
/// let it recover in measurements.
pub const STALE_BACKOFF: Duration = Duration::from_secs(60);
pub const STALE_BACKOFF_MAX: Duration = Duration::from_secs(600);

/// Warnings are fetched with every n-th successful reading (about every 5 minutes by default)
pub const WARNINGS_EVERY_NTH_READING: u64 = 10;

/// Time to wait before the next reading
pub fn next_delay(interval: Duration, consecutive_stale: u32) -> Duration {
    if consecutive_stale == 0 {
        return interval;
    }
    let backoff = STALE_BACKOFF.saturating_mul(1 << (consecutive_stale - 1).min(10));
    backoff.min(STALE_BACKOFF_MAX).max(interval)
}

/// Polls the inverter and passes readings, warnings and commands between it and the outputs.
pub struct Poller<'a> {
    inverter: Inverter<'a>,
    outputs: Vec<Box<dyn MetricCollector>>,
    interval: Duration,
    readings: u64,
    consecutive_stale: u32,
    /// `None` keeps the last values when the inverter goes offline
    offline_after: Option<Duration>,
    /// last fresh reading, the base of the offline state
    last_reading: Option<HMSStateResponse>,
    /// sum of the delays since the last fresh reading
    since_reading: Duration,
    /// the offline state has been published since the last fresh reading
    offline_published: bool,
}

impl<'a> Poller<'a> {
    pub fn new(
        inverter: Inverter<'a>,
        outputs: Vec<Box<dyn MetricCollector>>,
        interval: Duration,
    ) -> Self {
        Self {
            inverter,
            outputs,
            interval,
            readings: 0,
            consecutive_stale: 0,
            offline_after: Some(OFFLINE_AFTER_DEFAULT),
            last_reading: None,
            since_reading: Duration::ZERO,
            offline_published: false,
        }
    }

    /// Sets the time without a fresh reading after which the momentary values are published as
    /// 0, see [`offline_state`]; `None` keeps the last values.
    pub fn with_offline_after(mut self, offline_after: Option<Duration>) -> Self {
        self.offline_after = offline_after;
        self
    }

    /// Runs one cycle and returns the time to wait before the next one.
    pub fn cycle(&mut self) -> Duration {
        let delay = self.poll();
        self.since_reading = self.since_reading.saturating_add(delay);
        delay
    }

    /// Publishes the offline state once the inverter has been without fresh readings for long
    /// enough, e.g. at night when the inverter (and the DTU) are off.
    fn publish_offline_state_if_due(&mut self) {
        let (Some(offline_after), Some(last)) = (self.offline_after, &self.last_reading) else {
            return;
        };
        if self.offline_published || self.since_reading < offline_after {
            return;
        }
        info!(
            "no fresh reading for {}s, publishing the inverter as idle",
            self.since_reading.as_secs()
        );
        let state = offline_state(last);
        self.outputs.iter_mut().for_each(|output| {
            output.publish(&state);
            output.publish_inverter_online(&state, false);
        });
        self.offline_published = true;
    }

    fn poll(&mut self) -> Duration {
        // a command takes the place of this cycle's reading, so that the DTU doesn't get more
        // requests than its rate limit allows
        let commands: Vec<Command> = self
            .outputs
            .iter_mut()
            .flat_map(|output| output.commands())
            .collect();
        if let Some(Command::SetPowerLimit(percent)) = commands.last() {
            if let Err(e) = self.inverter.set_power_limit(*percent) {
                error!("could not set the power limit: {e}");
            }
            return self.interval;
        }

        let reading = self.inverter.update_state();
        if self.inverter.last_reading_stale() {
            self.consecutive_stale += 1;
        } else {
            self.consecutive_stale = 0;
        }
        let mut delay = next_delay(self.interval, self.consecutive_stale);
        if self.consecutive_stale > 0 {
            info!(
                "DTU served stale data, waiting {}s before the next request",
                delay.as_secs()
            );
        }
        if let Some(r) = reading {
            let report_online = self.offline_after.is_some();
            self.outputs.iter_mut().for_each(|output| {
                output.publish(&r);
                if report_online {
                    output.publish_inverter_online(&r, true);
                }
            });

            // warnings rarely change; every request counts towards the DTU's rate limit
            if self.readings.is_multiple_of(WARNINGS_EVERY_NTH_READING) {
                if let Some(warnings) = self.inverter.fetch_warnings() {
                    self.outputs
                        .iter_mut()
                        .for_each(|output| output.publish_warnings(&r, &warnings));
                }
                // keep the next reading clear of the DTU's ~30 s window after this request
                delay += Duration::from_secs(1);
            }
            self.readings += 1;
            self.last_reading = Some(r);
            self.since_reading = Duration::ZERO;
            self.offline_published = false;
        } else {
            self.publish_offline_state_if_due();
        }
        delay
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::inverter::FRAME_HEADER_LENGTH;
    use crate::protos::hoymiles::{
        CommandPB::{CommandReqDTO, CommandResDTO},
        RealData::{InverterState, PortState, ThreePhaseInverterState, Warning, WarningsResponse},
    };
    use crate::test_support::{fake_dtu, frame_reply, reply_to, request_command, Reply};
    use protobuf::Message;
    use std::cell::RefCell;
    use std::rc::Rc;

    const INTERVAL: Duration = Duration::from_millis(30_500);

    /// What the outputs received
    #[derive(Default)]
    struct Log {
        published: Vec<i32>,
        warnings: Vec<usize>,
        online: Vec<bool>,
    }

    struct TestOutput {
        log: Rc<RefCell<Log>>,
        commands: Vec<Command>,
    }

    impl MetricCollector for TestOutput {
        fn publish(&mut self, hms_state: &HMSStateResponse) {
            self.log
                .borrow_mut()
                .published
                .push(hms_state.pv_current_power);
        }

        fn publish_warnings(&mut self, _hms_state: &HMSStateResponse, warnings: &[Warning]) {
            self.log.borrow_mut().warnings.push(warnings.len());
        }

        fn publish_inverter_online(&mut self, _hms_state: &HMSStateResponse, online: bool) {
            self.log.borrow_mut().online.push(online);
        }

        fn commands(&mut self) -> Vec<Command> {
            std::mem::take(&mut self.commands)
        }
    }

    fn reading(power: i32, link: i32) -> HMSStateResponse {
        let mut response = HMSStateResponse::new();
        response.pv_current_power = power;
        let mut inverter = InverterState::new();
        inverter.link = link;
        response.inverter_state.push(inverter);
        response
    }

    fn fresh(power: i32) -> Reply {
        Box::new(move |req| reply_to(req, &reading(power, 1)))
    }

    fn stale() -> Reply {
        Box::new(|req| reply_to(req, &reading(0, 0)))
    }

    fn warnings(count: usize) -> Reply {
        Box::new(move |req| {
            let mut response = WarningsResponse::new();
            response.warnings = vec![Warning::new(); count];
            frame_reply(req, 0xa204, &response.write_to_bytes().unwrap())
        })
    }

    fn command_accepted() -> Reply {
        Box::new(|req| frame_reply(req, 0xa205, &CommandReqDTO::new().write_to_bytes().unwrap()))
    }

    /// A poller for a fake DTU with `replies`, one output with `commands` queued
    fn poller(port: u16, commands: Vec<Command>) -> (Poller<'static>, Rc<RefCell<Log>>) {
        let log = Rc::new(RefCell::new(Log::default()));
        let output = TestOutput {
            log: log.clone(),
            commands,
        };
        let inverter = Inverter::with_port("127.0.0.1", port);
        (Poller::new(inverter, vec![Box::new(output)], INTERVAL), log)
    }

    #[test]
    fn first_reading_is_published_with_warnings() {
        let (port, dtu) = fake_dtu(vec![fresh(5500), warnings(2), fresh(5600)]);
        let (mut poller, log) = poller(port, vec![]);
        // warnings are fetched right after the reading; the next pause is a second longer
        assert_eq!(poller.cycle(), INTERVAL + Duration::from_secs(1));
        assert_eq!(poller.cycle(), INTERVAL);
        assert_eq!(log.borrow().published, [5500, 5600]);
        assert_eq!(log.borrow().warnings, [2]);
        let commands: Vec<u16> = dtu
            .join()
            .unwrap()
            .iter()
            .map(|r| request_command(r))
            .collect();
        assert_eq!(commands, [0xa311, 0xa304, 0xa311]);
    }

    #[test]
    fn warnings_are_fetched_every_nth_reading() {
        let mut replies = vec![fresh(1), warnings(0)];
        for n in 2..=WARNINGS_EVERY_NTH_READING {
            replies.push(fresh(n as i32));
        }
        replies.push(fresh(11));
        replies.push(warnings(1));
        let (port, dtu) = fake_dtu(replies);
        let (mut poller, log) = poller(port, vec![]);
        for _ in 0..=WARNINGS_EVERY_NTH_READING {
            poller.cycle();
        }
        assert_eq!(log.borrow().published.len(), 11);
        assert_eq!(log.borrow().warnings, [0, 1]);
        let warning_requests = dtu
            .join()
            .unwrap()
            .iter()
            .filter(|r| request_command(r) == 0xa304)
            .count();
        assert_eq!(warning_requests, 2);
    }

    #[test]
    fn failing_warnings_request_still_publishes_the_reading() {
        let (port, dtu) = fake_dtu(vec![fresh(100), Box::new(|_| Vec::new())]);
        let (mut poller, log) = poller(port, vec![]);
        assert_eq!(poller.cycle(), INTERVAL + Duration::from_secs(1));
        assert_eq!(log.borrow().published, [100]);
        assert!(log.borrow().warnings.is_empty());
        dtu.join().unwrap();
    }

    #[test]
    fn stale_readings_back_off_until_a_fresh_one() {
        let (port, dtu) = fake_dtu(vec![
            fresh(1),
            warnings(0),
            stale(),
            stale(),
            stale(),
            fresh(2),
        ]);
        let (mut poller, log) = poller(port, vec![]);
        poller.cycle();
        assert_eq!(poller.cycle(), Duration::from_secs(60));
        assert_eq!(poller.cycle(), Duration::from_secs(120));
        assert_eq!(poller.cycle(), Duration::from_secs(240));
        assert_eq!(poller.cycle(), INTERVAL);
        // stale readings aren't published
        assert_eq!(log.borrow().published, [1, 2]);
        dtu.join().unwrap();
    }

    #[test]
    fn unreachable_inverter_keeps_the_normal_interval() {
        let port = std::net::TcpListener::bind("127.0.0.1:0")
            .unwrap()
            .local_addr()
            .unwrap()
            .port();
        let (mut poller, log) = poller(port, vec![]);
        assert_eq!(poller.cycle(), INTERVAL);
        assert!(log.borrow().published.is_empty());
    }

    #[test]
    fn command_takes_the_place_of_the_reading() {
        let (port, dtu) = fake_dtu(vec![command_accepted(), fresh(7), warnings(0)]);
        let commands = vec![Command::SetPowerLimit(80), Command::SetPowerLimit(50)];
        let (mut poller, log) = poller(port, commands);
        assert_eq!(poller.cycle(), INTERVAL);
        assert!(log.borrow().published.is_empty());
        poller.cycle();
        assert_eq!(log.borrow().published, [7]);

        let requests = dtu.join().unwrap();
        assert_eq!(request_command(&requests[0]), 0xa305);
        // only the latest command is sent
        let command = CommandResDTO::parse_from_bytes(&requests[0][FRAME_HEADER_LENGTH..]).unwrap();
        assert_eq!(command.data, "A:500,B:0,C:0\r");
        assert_eq!(request_command(&requests[1]), 0xa311);
    }

    #[test]
    fn rejected_command_keeps_polling() {
        let rejected: Reply = Box::new(|req| {
            let mut response = CommandReqDTO::new();
            response.err_code = 3;
            frame_reply(req, 0xa205, &response.write_to_bytes().unwrap())
        });
        let (port, dtu) = fake_dtu(vec![rejected, fresh(9), warnings(0)]);
        let (mut poller, log) = poller(port, vec![Command::SetPowerLimit(50)]);
        assert_eq!(poller.cycle(), INTERVAL);
        poller.cycle();
        assert_eq!(log.borrow().published, [9]);
        dtu.join().unwrap();
    }

    #[test]
    fn offline_inverter_is_published_as_idle_once() {
        let (port, dtu) = fake_dtu(vec![
            fresh(1),
            warnings(0),
            stale(),
            stale(),
            stale(),
            fresh(2),
        ]);
        let (poller, log) = poller(port, vec![]);
        let mut poller = poller.with_offline_after(Some(Duration::from_secs(60)));
        poller.cycle(); // fresh, 31.5 s until the next cycle
        poller.cycle(); // stale after 31.5 s: not yet offline
        assert_eq!(log.borrow().published, [1]);
        poller.cycle(); // stale after 91.5 s: offline
        assert_eq!(log.borrow().published, [1, 0]);
        poller.cycle(); // stale, already published as idle
        poller.cycle(); // fresh again
        assert_eq!(log.borrow().published, [1, 0, 2]);
        assert_eq!(log.borrow().online, [true, false, true]);
        dtu.join().unwrap();
    }

    #[test]
    fn unreachable_inverter_is_published_as_idle() {
        let (port, dtu) = fake_dtu(vec![fresh(1), warnings(0)]);
        let (poller, log) = poller(port, vec![]);
        let mut poller = poller.with_offline_after(Some(Duration::from_secs(60)));
        poller.cycle();
        dtu.join().unwrap();
        // the fake DTU has stopped listening
        poller.cycle();
        poller.cycle();
        assert_eq!(log.borrow().published, [1, 0]);
    }

    #[test]
    fn offline_state_can_be_disabled() {
        let (port, dtu) = fake_dtu(vec![fresh(1), warnings(0), stale(), stale(), fresh(2)]);
        let (poller, log) = poller(port, vec![]);
        let mut poller = poller.with_offline_after(None);
        for _ in 0..4 {
            poller.cycle();
        }
        assert_eq!(log.borrow().published, [1, 2]);
        // without the offline detection the status would stay online forever
        assert!(log.borrow().online.is_empty());
        dtu.join().unwrap();
    }

    #[test]
    fn nothing_is_published_as_idle_before_the_first_reading() {
        let (port, dtu) = fake_dtu(vec![stale(), stale()]);
        let (poller, log) = poller(port, vec![]);
        let mut poller = poller.with_offline_after(Some(Duration::ZERO));
        poller.cycle();
        poller.cycle();
        assert!(log.borrow().published.is_empty());
        dtu.join().unwrap();
    }

    #[test]
    fn offline_state_zeroes_momentary_values_only() {
        let mut last = reading(5500, 1);
        last.pv_daily_yield = 1200;
        let mut pv = PortState::new();
        (pv.pv_vol, pv.pv_cur, pv.pv_power) = (350, 820, 2870);
        (pv.pv_energy_total, pv.pv_daily_yield) = (1_427_310, 600);
        last.port_state.push(pv);
        let inverter = &mut last.inverter_state[0];
        (inverter.pv_current_power, inverter.ac_current) = (5500, 240);
        (inverter.reactive_power, inverter.grid_voltage) = (12, 2310);
        inverter.temperature = 215;
        let mut three_phase = ThreePhaseInverterState::new();
        (three_phase.power, three_phase.reactive_power) = (900, 20);
        (
            three_phase.current_a,
            three_phase.current_b,
            three_phase.current_c,
        ) = (100, 110, 120);
        three_phase.voltage_a = 2300;
        last.three_phase_inverter_state.push(three_phase);

        let state = offline_state(&last);
        assert_eq!(state.pv_current_power, 0);
        assert_eq!(state.pv_daily_yield, 1200);
        let pv = &state.port_state[0];
        assert_eq!((pv.pv_vol, pv.pv_cur, pv.pv_power), (0, 0, 0));
        assert_eq!((pv.pv_energy_total, pv.pv_daily_yield), (1_427_310, 600));
        let inverter = &state.inverter_state[0];
        assert_eq!(
            (
                inverter.pv_current_power,
                inverter.ac_current,
                inverter.reactive_power
            ),
            (0, 0, 0)
        );
        assert_eq!((inverter.grid_voltage, inverter.temperature), (2310, 215));
        let three_phase = &state.three_phase_inverter_state[0];
        assert_eq!(
            (
                three_phase.power,
                three_phase.reactive_power,
                three_phase.current_a,
                three_phase.current_b,
                three_phase.current_c
            ),
            (0, 0, 0, 0, 0)
        );
        assert_eq!(three_phase.voltage_a, 2300);
    }

    #[test]
    fn back_off_sequence() {
        assert_eq!(next_delay(INTERVAL, 0), INTERVAL);
        assert_eq!(next_delay(INTERVAL, 1), Duration::from_secs(60));
        assert_eq!(next_delay(INTERVAL, 2), Duration::from_secs(120));
        assert_eq!(next_delay(INTERVAL, 4), Duration::from_secs(480));
        assert_eq!(next_delay(INTERVAL, 5), STALE_BACKOFF_MAX);
        assert_eq!(next_delay(INTERVAL, 40), STALE_BACKOFF_MAX);
        // a configured interval longer than the back-off wins
        let long = Duration::from_secs(900);
        assert_eq!(next_delay(long, 1), long);
    }

    #[test]
    fn default_collector_methods_do_nothing() {
        struct PublishOnly;
        impl MetricCollector for PublishOnly {
            fn publish(&mut self, _hms_state: &HMSStateResponse) {}
        }
        let mut output = PublishOnly;
        output.publish(&HMSStateResponse::new());
        output.publish_warnings(&HMSStateResponse::new(), &[Warning::new()]);
        output.publish_inverter_online(&HMSStateResponse::new(), false);
        assert!(output.commands().is_empty());
    }
}
