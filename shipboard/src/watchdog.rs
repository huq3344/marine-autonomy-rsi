//! Hardware-independent watchdog state machine (driven by monotonic timestamps in ms).
//! Trips on missed control heartbeats or stale sensor/link input; latches safe state until explicit reset.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WatchdogState { Healthy, Tripped }

#[derive(Debug, Clone)]
pub struct WatchdogConfig {
    pub heartbeat_timeout_ms: u64,   // max allowed gap between control-loop heartbeats (e.g. 150 ms at 10 Hz loop)
    pub sensor_timeout_ms: u64,      // max allowed age of incoming vessel navigation data (link stall)
}

#[derive(Debug, Clone)]
pub struct Watchdog {
    pub cfg: WatchdogConfig,
    pub state: WatchdogState,
    pub last_heartbeat_ms: u64,
    pub last_sensor_rx_ms: u64,
    pub trip_count: u64,
    pub last_trip_reason: String,
    pub last_trip_latency_estimate_ms: u64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TripEvent { pub now_ms: u64, pub reason: String, pub emergency_rudder_deg: f64, pub emergency_thrust_pct: f64 }

impl Watchdog {
    pub fn new(cfg: WatchdogConfig, start_ms: u64) -> Self {
        Self {
            cfg, state: WatchdogState::Healthy,
            last_heartbeat_ms: start_ms, last_sensor_rx_ms: start_ms,
            trip_count: 0, last_trip_reason: String::new(), last_trip_latency_estimate_ms: 0,
        }
    }

    pub fn heartbeat(&mut self, now_ms: u64) {
        if self.state == WatchdogState::Healthy { self.last_heartbeat_ms = now_ms; }
    }

    pub fn on_sensor_rx(&mut self, now_ms: u64) {
        self.last_sensor_rx_ms = now_ms;
    }

    /// Check timers; on transition Healthy -> Tripped returns TripEvent carrying emergency stop command.
    pub fn check(&mut self, now_ms: u64) -> Option<TripEvent> {
        if self.state == WatchdogState::Tripped { return None; }
        let hb_gap = now_ms.saturating_sub(self.last_heartbeat_ms);
        let sn_gap = now_ms.saturating_sub(self.last_sensor_rx_ms);
        let reason = if hb_gap > self.cfg.heartbeat_timeout_ms {
            Some(format!("control_heartbeat_timeout gap_ms={} budget_ms={}", hb_gap, self.cfg.heartbeat_timeout_ms))
        } else if sn_gap > self.cfg.sensor_timeout_ms {
            Some(format!("navigation_input_timeout gap_ms={} budget_ms={}", sn_gap, self.cfg.sensor_timeout_ms))
        } else { None };
        if let Some(r) = reason {
            self.state = WatchdogState::Tripped;
            self.trip_count += 1;
            self.last_trip_reason = r.clone();
            self.last_trip_latency_estimate_ms = if hb_gap > self.cfg.heartbeat_timeout_ms { hb_gap - self.cfg.heartbeat_timeout_ms } else { sn_gap - self.cfg.sensor_timeout_ms };
            return Some(TripEvent { now_ms, reason: r, emergency_rudder_deg: 0.0, emergency_thrust_pct: 0.0 });
        }
        None
    }

    /// Safe-mode command override applied to every command output while tripped.
    pub fn apply_to_command(&self, rudder_deg: f64, thrust_pct: f64) -> (f64, f64, u8) {
        if self.state == WatchdogState::Tripped { (0.0, 0.0, 1) } else { (rudder_deg, thrust_pct, 0) }
    }

    /// Explicit supervised reset only (requires fresh sensor input and heartbeat within budget).
    pub fn supervised_reset(&mut self, now_ms: u64) -> bool {
        if now_ms.saturating_sub(self.last_heartbeat_ms) > self.cfg.heartbeat_timeout_ms { return false; }
        if now_ms.saturating_sub(self.last_sensor_rx_ms) > self.cfg.sensor_timeout_ms { return false; }
        self.state = WatchdogState::Healthy;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn trips_on_heartbeat_loss_and_latches() {
        let mut w = Watchdog::new(WatchdogConfig { heartbeat_timeout_ms: 100, sensor_timeout_ms: 500 }, 1000);
        assert!(w.check(1050).is_none());
        let ev = w.check(1150).unwrap(); // gap 150 > 100 (boundary at 1100 passes strict >)
        assert_eq!(ev.emergency_thrust_pct, 0.0);
        assert_eq!(w.state, WatchdogState::Tripped);
        assert_eq!(w.apply_to_command(20.0, 80.0), (0.0, 0.0, 1));
        // stays tripped even if heartbeats resume without supervised reset
        w.heartbeat(1200);
        assert!(w.check(1210).is_none());
        assert!(!w.supervised_reset(1250)); // last accepted heartbeat still at 1000 (ignored while tripped) -> hb gap 250 > 100
    }

    #[test]
    fn supervised_reset_requires_fresh_inputs() {
        let mut w = Watchdog::new(WatchdogConfig { heartbeat_timeout_ms: 100, sensor_timeout_ms: 500 }, 0);
        assert!(w.check(500).is_some());
        w.heartbeat(500); // heartbeat() ignored while tripped -> still last_heartbeat_ms=0 -> reset must fail
        assert!(!w.supervised_reset(500));
    }
}
