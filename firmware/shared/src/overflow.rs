//! キューあふれの報告のまとめ方（段階5の見直し）。
//!
//! 捨てた件数（累計）が増え始めたら、1回のあふれの始まりとする。増えない状態が `quiet_us` 続いたら、
//! そこまでの件数を1件にまとめて報告する。長く続くあふれも、始まりから `max_us` たったら、それまでの分を報告する。

/// 1件の報告。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OverflowReport {
    /// 捨てた件数
    pub lost: u32,
    /// あふれの始まり（最初に件数の増加を見つけた時刻）[us]
    pub start_us: u64,
}

#[derive(Debug)]
pub struct OverflowReporter {
    quiet_us: u64,
    max_us: u64,
    reported: u32,
    seen: u32,
    start_us: Option<u64>,
    last_change_us: u64,
}

impl OverflowReporter {
    pub const fn new(quiet_us: u64, max_us: u64) -> Self {
        Self {
            quiet_us,
            max_us,
            reported: 0,
            seen: 0,
            start_us: None,
            last_change_us: 0,
        }
    }

    /// 時刻 `now_us` の捨てた件数の累計 `total` を渡す。報告の時になったら、報告を返す。
    pub fn observe(&mut self, now_us: u64, total: u32) -> Option<OverflowReport> {
        if total != self.seen {
            self.seen = total;
            self.last_change_us = now_us;
            if self.start_us.is_none() {
                self.start_us = Some(now_us);
            }
        }
        let start = self.start_us?;
        let quiet = now_us.saturating_sub(self.last_change_us) >= self.quiet_us;
        let long = now_us.saturating_sub(start) >= self.max_us;
        if quiet || long {
            self.take()
        } else {
            None
        }
    }

    /// まだ報告していない分があれば、時刻によらず報告を返す（記録を止めるときに使う）。
    /// `total` は、その時点の累計。
    pub fn flush(&mut self, now_us: u64, total: u32) -> Option<OverflowReport> {
        if total != self.seen {
            self.seen = total;
            self.last_change_us = now_us;
            if self.start_us.is_none() {
                self.start_us = Some(now_us);
            }
        }
        self.take()
    }

    fn take(&mut self) -> Option<OverflowReport> {
        let start = self.start_us.take()?;
        let lost = self.seen.wrapping_sub(self.reported);
        self.reported = self.seen;
        (lost > 0).then_some(OverflowReport {
            lost,
            start_us: start,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const Q: u64 = 200_000;
    const M: u64 = 1_000_000;

    #[test]
    fn あふれがなければ報告しない() {
        let mut r = OverflowReporter::new(Q, M);
        for t in (0..5_000_000).step_by(10_000) {
            assert_eq!(r.observe(t, 0), None);
        }
    }

    #[test]
    fn 一回のあふれを一件にまとめる() {
        let mut r = OverflowReporter::new(Q, M);
        // 1.0秒から1.1秒まで、10msごとに捨てた件数が増える
        let mut total = 0;
        let mut reports = Vec::new();
        for t in (0..3_000_000u64).step_by(10_000) {
            if (1_000_000..1_100_000).contains(&t) {
                total += 250;
            }
            if let Some(rep) = r.observe(t, total) {
                reports.push(rep);
            }
        }
        assert_eq!(
            reports,
            vec![OverflowReport {
                lost: 2500,
                start_us: 1_000_000
            }]
        );
    }

    #[test]
    fn 増えない時間が短いうちは報告しない() {
        let mut r = OverflowReporter::new(Q, M);
        assert_eq!(r.observe(0, 10), None);
        assert_eq!(r.observe(199_999, 10), None);
        assert_eq!(
            r.observe(200_000, 10),
            Some(OverflowReport {
                lost: 10,
                start_us: 0
            })
        );
    }

    #[test]
    fn 長く続くあふれは一秒ごとに報告する() {
        let mut r = OverflowReporter::new(Q, M);
        let mut reports = Vec::new();
        // 2.5秒間、10msごとに1件ずつ増え続ける
        for (i, t) in (0..2_500_000u64).step_by(10_000).enumerate() {
            if let Some(rep) = r.observe(t, i as u32 + 1) {
                reports.push(rep);
            }
        }
        assert_eq!(reports.len(), 2);
        assert_eq!(reports[0].start_us, 0);
        assert_eq!(reports[1].start_us, 1_010_000);
        let lost: u32 = reports.iter().map(|r| r.lost).sum();
        assert!(lost <= 250);
    }

    #[test]
    fn 止めるときは残りを報告する() {
        let mut r = OverflowReporter::new(Q, M);
        assert_eq!(r.observe(0, 5), None);
        assert_eq!(
            r.flush(50_000, 7),
            Some(OverflowReport {
                lost: 7,
                start_us: 0
            })
        );
        assert_eq!(r.flush(60_000, 7), None);
    }

    #[test]
    fn 報告のあとの新しいあふれは別の件にする() {
        let mut r = OverflowReporter::new(Q, M);
        r.observe(0, 3);
        assert_eq!(
            r.observe(300_000, 3),
            Some(OverflowReport {
                lost: 3,
                start_us: 0
            })
        );
        assert_eq!(r.observe(400_000, 8), None);
        assert_eq!(
            r.observe(600_000, 8),
            Some(OverflowReport {
                lost: 5,
                start_us: 400_000
            })
        );
    }
}
