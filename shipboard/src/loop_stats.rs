//! Periodic loop timing, jitter and deadline-miss statistics (pure std).

#[derive(Debug, Clone)]
pub struct LoopStats {
    pub n_intervals: usize,
    pub period_ms_target: f64,
    pub min_interval_ms: f64,
    pub mean_interval_ms: f64,
    pub p95_interval_ms: f64,
    pub p99_interval_ms: f64,
    pub max_interval_ms: f64,
    pub std_interval_ms: f64,
    pub max_jitter_abs_ms: f64,
    pub deadline_misses: usize,
    pub deadline_miss_rate: f64,
    pub max_work_duration_ms: f64,
    pub mean_work_duration_ms: f64,
}

#[derive(Debug, Default, Clone)]
pub struct LoopStatsCollector {
    pub period_ms: f64,
    pub intervals_ms: Vec<f64>,
    pub work_ms: Vec<f64>,
}

impl LoopStatsCollector {
    pub fn new(period_ms: f64) -> Self { Self { period_ms, intervals_ms: Vec::new(), work_ms: Vec::new() } }
    pub fn push(&mut self, interval_ms: f64, work_ms: f64) { self.intervals_ms.push(interval_ms); self.work_ms.push(work_ms); }

    pub fn summarize(&self) -> LoopStats {
        let mut s = self.intervals_ms.clone();
        s.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let n = s.len();
        if n == 0 {
            return LoopStats { n_intervals: 0, period_ms_target: self.period_ms, min_interval_ms: 0.0, mean_interval_ms: 0.0, p95_interval_ms: 0.0, p99_interval_ms: 0.0, max_interval_ms: 0.0, std_interval_ms: 0.0, max_jitter_abs_ms: 0.0, deadline_misses: 0, deadline_miss_rate: 0.0, max_work_duration_ms: 0.0, mean_work_duration_ms: 0.0 };
        }
        let mean = s.iter().sum::<f64>() / n as f64;
        let var = s.iter().map(|x| (x - mean) * (x - mean)).sum::<f64>() / n as f64;
        let pctl = |q: f64| -> f64 {
            let idx = ((q * (n - 1) as f64).round() as usize).min(n - 1);
            s[idx]
        };
        // Deadline miss: period interval exceeds 1.5x target OR work execution exceeds target period budget
        let work_budget_misses = self.work_ms.iter().filter(|w| **w > self.period_ms).count();
        let interval_misses = s.iter().filter(|x| **x > self.period_ms * 1.5).count();
        let misses = interval_misses.max(work_budget_misses);
        let mean_w = if self.work_ms.is_empty() { 0.0 } else { self.work_ms.iter().sum::<f64>() / self.work_ms.len() as f64 };
        let max_w = self.work_ms.iter().cloned().fold(0.0_f64, f64::max);
        LoopStats {
            n_intervals: n,
            period_ms_target: self.period_ms,
            min_interval_ms: r3(s[0]),
            mean_interval_ms: r3(mean),
            p95_interval_ms: r3(pctl(0.95)),
            p99_interval_ms: r3(pctl(0.99)),
            max_interval_ms: r3(s[n - 1]),
            std_interval_ms: r3(var.sqrt()),
            max_jitter_abs_ms: r3(s.iter().map(|x| (x - self.period_ms).abs()).fold(0.0_f64, f64::max)),
            deadline_misses: misses,
            deadline_miss_rate: r3(misses as f64 / n as f64),
            max_work_duration_ms: r3(max_w),
            mean_work_duration_ms: r3(mean_w),
        }
    }
}

fn r3(v: f64) -> f64 { (v * 1000.0).round() / 1000.0 }

pub fn stats_to_json(s: &LoopStats) -> String {
    format!(
        "{{\"n_intervals\":{},\"period_ms_target\":{:.3},\"min_interval_ms\":{:.3},\"mean_interval_ms\":{:.3},\"p95_interval_ms\":{:.3},\"p99_interval_ms\":{:.3},\"max_interval_ms\":{:.3},\"std_interval_ms\":{:.3},\"max_jitter_abs_ms\":{:.3},\"deadline_misses\":{},\"deadline_miss_rate\":{:.5},\"max_work_duration_ms\":{:.3},\"mean_work_duration_ms\":{:.3}}}",
        s.n_intervals, s.period_ms_target, s.min_interval_ms, s.mean_interval_ms, s.p95_interval_ms, s.p99_interval_ms, s.max_interval_ms, s.std_interval_ms, s.max_jitter_abs_ms, s.deadline_misses, s.deadline_miss_rate, s.max_work_duration_ms, s.mean_work_duration_ms
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn exact_stats_on_known_samples() {
        let mut c = LoopStatsCollector::new(20.0);
        for _ in 0..98 { c.push(20.0, 2.0); }
        c.push(35.0, 2.0); // 35 > 20*1.5=30 -> deadline miss
        c.push(20.0, 25.0); // work > 20 budget -> also caught by max()
        let s = c.summarize();
        assert_eq!(s.n_intervals, 100);
        assert!((s.mean_interval_ms - 20.15).abs() < 1e-6);
        assert_eq!(s.deadline_misses, 1); // interval misses count=1, work misses=1 -> max=1
        assert!((s.deadline_miss_rate - 0.01).abs() < 1e-6);
    }
}
