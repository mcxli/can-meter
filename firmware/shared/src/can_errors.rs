//! CANのエラーの通知の集計（段階6）。
//!
//! 配線や通信速度の誤りでは、バスエラーの通知が大量に来ることがある。1件ずつ補助ログへ書くと、
//! キューがあふれるため、種類ごとに数えて、一定の間隔でまとめて報告する。

/// エラーの通知の種類。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CanErrorKind {
    /// バスエラー（ビット・スタッフ・CRC・フォームなどのエラーを検出した）
    BusError,
    /// エラーパッシブになった
    ErrorPassive,
    /// エラーの警告の閾値を超えた
    ErrorWarning,
    /// バスオフになった
    BusOff,
    /// ドライバーの受信キューが満杯で、フレームを捨てた
    RxQueueFull,
    /// コントローラーの受信FIFOがあふれた
    RxFifoOverflow,
}

impl CanErrorKind {
    const ALL: [CanErrorKind; 6] = [
        CanErrorKind::BusError,
        CanErrorKind::ErrorPassive,
        CanErrorKind::ErrorWarning,
        CanErrorKind::BusOff,
        CanErrorKind::RxQueueFull,
        CanErrorKind::RxFifoOverflow,
    ];

    /// 補助ログの `detail` に書く名前。
    pub const fn name(self) -> &'static str {
        match self {
            CanErrorKind::BusError => "bus_error",
            CanErrorKind::ErrorPassive => "error_passive",
            CanErrorKind::ErrorWarning => "error_warning",
            CanErrorKind::BusOff => "bus_off",
            CanErrorKind::RxQueueFull => "rx_queue_full",
            CanErrorKind::RxFifoOverflow => "rx_fifo_overflow",
        }
    }

    const fn index(self) -> usize {
        self as usize
    }
}

/// 種類ごとの件数と、報告の間隔。
#[derive(Debug)]
pub struct CanErrorCounter {
    counts: [u32; 6],
    interval_us: u64,
    last_report_us: u64,
}

impl CanErrorCounter {
    /// 時刻 `now_us` から数え始め、`interval_us` ごとに報告する。
    pub const fn new(now_us: u64, interval_us: u64) -> Self {
        Self {
            counts: [0; 6],
            interval_us,
            last_report_us: now_us,
        }
    }

    pub fn add(&mut self, kind: CanErrorKind) {
        self.add_count(kind, 1);
    }

    /// 通知を `n` 件まとめて数える（割り込みで数えた件数を、まとめて移すときに使う）。
    pub fn add_count(&mut self, kind: CanErrorKind, n: u32) {
        let c = &mut self.counts[kind.index()];
        *c = c.saturating_add(n);
    }

    /// 送れなかった報告を、件数に戻す（次の報告に含める）。`detail` は `take_report` の返した形式。
    pub fn restore(&mut self, detail: &str) {
        for part in detail.split(' ') {
            let Some((name, n)) = part.split_once('=') else {
                continue;
            };
            let Ok(n) = n.parse::<u32>() else { continue };
            if let Some(kind) = CanErrorKind::ALL.iter().find(|k| k.name() == name) {
                self.add_count(*kind, n);
            }
        }
    }

    /// 報告の時刻になっていて、数えた通知があれば、`detail` の文字列（例 `bus_error=12 error_passive=1`）を返し、
    /// 件数を0に戻す。通知がなければ `None`（時刻だけ進める）。時刻になっていなければ `None`。
    pub fn take_report(&mut self, now_us: u64) -> Option<String> {
        if now_us.saturating_sub(self.last_report_us) < self.interval_us {
            return None;
        }
        self.last_report_us = now_us;
        self.take_pending()
    }

    /// 報告の時刻によらず、数えた通知があれば、`detail` の文字列を返して件数を0に戻す（受信を止めるときに使う）。
    pub fn take_pending(&mut self) -> Option<String> {
        let parts: Vec<String> = CanErrorKind::ALL
            .iter()
            .filter(|k| self.counts[k.index()] > 0)
            .map(|k| format!("{}={}", k.name(), self.counts[k.index()]))
            .collect();
        self.counts = [0; 6];
        (!parts.is_empty()).then(|| parts.join(" "))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 間隔ごとに種類と件数をまとめて報告する() {
        let mut c = CanErrorCounter::new(0, 1_000_000);
        for _ in 0..12 {
            c.add(CanErrorKind::BusError);
        }
        c.add(CanErrorKind::ErrorPassive);
        assert_eq!(c.take_report(999_999), None);
        assert_eq!(
            c.take_report(1_000_000).as_deref(),
            Some("bus_error=12 error_passive=1")
        );
    }

    #[test]
    fn 報告したら件数を0に戻す() {
        let mut c = CanErrorCounter::new(0, 1_000_000);
        c.add(CanErrorKind::RxQueueFull);
        assert!(c.take_report(1_000_000).is_some());
        assert_eq!(c.take_report(2_000_000), None);
    }

    #[test]
    fn 通知がなければ報告しない() {
        let mut c = CanErrorCounter::new(0, 1_000_000);
        assert_eq!(c.take_report(5_000_000), None);
    }

    #[test]
    fn 報告は前回の報告から数える() {
        let mut c = CanErrorCounter::new(0, 1_000_000);
        c.add(CanErrorKind::BusOff);
        assert!(c.take_report(1_500_000).is_some());
        c.add(CanErrorKind::BusOff);
        assert_eq!(c.take_report(2_000_000), None);
        assert_eq!(c.take_report(2_500_000).as_deref(), Some("bus_off=1"));
    }

    #[test]
    fn 名前は種類ごとに異なる() {
        let names: Vec<&str> = CanErrorKind::ALL.iter().map(|k| k.name()).collect();
        for (i, a) in names.iter().enumerate() {
            for b in &names[i + 1..] {
                assert_ne!(a, b);
            }
        }
    }

    #[test]
    fn 止めるときは時刻によらず残りを返す() {
        let mut c = CanErrorCounter::new(0, 1_000_000);
        c.add(CanErrorKind::RxFifoOverflow);
        assert_eq!(c.take_pending().as_deref(), Some("rx_fifo_overflow=1"));
        assert_eq!(c.take_pending(), None);
    }

    #[test]
    fn まとめて数える() {
        let mut c = CanErrorCounter::new(0, 1_000_000);
        c.add_count(CanErrorKind::BusError, 5);
        c.add(CanErrorKind::BusError);
        assert_eq!(c.take_pending().as_deref(), Some("bus_error=6"));
    }

    #[test]
    fn 送れなかった報告は次の報告に含める() {
        let mut c = CanErrorCounter::new(0, 1_000_000);
        c.add_count(CanErrorKind::BusError, 3);
        let r = c.take_report(1_000_000).unwrap();
        c.restore(&r);
        c.add(CanErrorKind::BusOff);
        assert_eq!(
            c.take_report(2_000_000).as_deref(),
            Some("bus_error=3 bus_off=1")
        );
    }
}
