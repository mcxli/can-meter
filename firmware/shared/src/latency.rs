//! 表示遅延の測定（段階3、要件 UI-04）。
//!
//! 画面の部品（数値の文字）を最初に変えた時刻から、そのあと最初に表示が切り替わった時刻までを、
//! 表示遅延として数える。切り替わりの前に同じ部品が2回変わった場合も、最初に変えた時刻から数える
//! （表示されなかった値の分だけ、長めに出る）。表示の切り替わりの時刻は、画面のポート（C）が、測定を始めたあと最初の
//! 切り替わりだけを記録する。時刻の単位はマイクロ秒。
//!
//! 測るのは、画面の処理が値を受け取ってから、表示に切り替わるまで。CANの受信から画面の処理が値を
//! 受け取るまでの待ち（画面の更新の設定上の周期は100msだが、描画などで延びることがある）と、液晶が実際に光るまでの遅れは含まない。

/// 1回ずつの測定。測定中は、最初に変えた時刻を保つ。
#[derive(Debug, Default)]
pub struct LatencyProbe {
    started_us: Option<u64>,
}

impl LatencyProbe {
    pub const fn new() -> Self {
        Self { started_us: None }
    }

    /// 部品を時刻 `t_us` に変えた。測定中でなければ測り始めて `true` を返す
    /// （呼び出し側は、表示の切り替わりの記録を始める）。測定中なら `false`。
    pub fn changed(&mut self, t_us: u64) -> bool {
        if self.started_us.is_some() {
            return false;
        }
        self.started_us = Some(t_us);
        true
    }

    /// 測り始めたあと、最初に表示が切り替わった時刻 `shown_us` を渡す。
    /// 測定中なら遅れを返して、測定を終える。測定中でなければ `None`。
    /// 切り替わりの時刻が、測り始めより前なら、測定を捨てる（`None`）。
    pub fn frame_shown(&mut self, shown_us: u64) -> Option<u64> {
        let started = self.started_us.take()?;
        shown_us.checked_sub(started)
    }

    pub fn is_measuring(&self) -> bool {
        self.started_us.is_some()
    }
}

/// 遅れの集計（件数・平均・最小・最大）。
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct LatencyStats {
    count: u32,
    sum_us: u64,
    min_us: u64,
    max_us: u64,
}

impl LatencyStats {
    pub const fn new() -> Self {
        Self {
            count: 0,
            sum_us: 0,
            min_us: 0,
            max_us: 0,
        }
    }

    pub fn add(&mut self, latency_us: u64) {
        if self.count == 0 {
            self.min_us = latency_us;
            self.max_us = latency_us;
        } else {
            self.min_us = self.min_us.min(latency_us);
            self.max_us = self.max_us.max(latency_us);
        }
        self.count = self.count.saturating_add(1);
        self.sum_us = self.sum_us.saturating_add(latency_us);
    }

    pub const fn count(&self) -> u32 {
        self.count
    }

    /// 平均（切り捨て）。件数が0なら `None`。
    pub fn mean_us(&self) -> Option<u64> {
        (self.count > 0).then(|| self.sum_us / u64::from(self.count))
    }

    pub fn min_us(&self) -> Option<u64> {
        (self.count > 0).then_some(self.min_us)
    }

    pub fn max_us(&self) -> Option<u64> {
        (self.count > 0).then_some(self.max_us)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 変えてから表示までの差を返す() {
        let mut p = LatencyProbe::new();
        assert!(p.changed(1_000));
        assert!(p.is_measuring());
        assert_eq!(p.frame_shown(31_000), Some(30_000));
        assert!(!p.is_measuring());
    }

    #[test]
    fn 測定中に変えても最初の時刻を保つ() {
        let mut p = LatencyProbe::new();
        assert!(p.changed(1_000));
        assert!(!p.changed(5_000));
        assert_eq!(p.frame_shown(31_000), Some(30_000));
    }

    #[test]
    fn 測定中でなければ表示の切り替わりを無視する() {
        let mut p = LatencyProbe::new();
        assert_eq!(p.frame_shown(31_000), None);
    }

    #[test]
    fn 測り始めより前の切り替わりは捨てる() {
        let mut p = LatencyProbe::new();
        p.changed(50_000);
        assert_eq!(p.frame_shown(40_000), None);
        assert!(!p.is_measuring());
    }

    #[test]
    fn 測定を終えたら次の測定を始められる() {
        let mut p = LatencyProbe::new();
        p.changed(0);
        p.frame_shown(10);
        assert!(p.changed(100));
        assert_eq!(p.frame_shown(130), Some(30));
    }

    #[test]
    fn 集計は件数_平均_最小_最大を返す() {
        let mut s = LatencyStats::new();
        assert_eq!(s.mean_us(), None);
        assert_eq!(s.min_us(), None);
        assert_eq!(s.max_us(), None);
        for v in [30_000, 10_000, 50_000] {
            s.add(v);
        }
        assert_eq!(s.count(), 3);
        assert_eq!(s.mean_us(), Some(30_000));
        assert_eq!(s.min_us(), Some(10_000));
        assert_eq!(s.max_us(), Some(50_000));
    }

    #[test]
    fn 平均は切り捨て() {
        let mut s = LatencyStats::new();
        s.add(1);
        s.add(2);
        assert_eq!(s.mean_us(), Some(1));
    }
}
