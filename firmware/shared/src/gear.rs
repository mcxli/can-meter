//! 回転数と車速からの前進ギアの推定（段階7。手順書 07 の「ギア推定」）。
//!
//! 回転数 ÷ 車速の比が、どのギアの比（各ギアの「1km/hあたりの回転数」）に近いかで決める。
//! 各ギアの比は、実車のログで確かめてから入れる。入れていない（`None`）あいだは、推定しない。
//!
//! 「--」（`None`）にする条件：回転数か車速がない、クラッチを踏んでいる（または不明）、低速、
//! 回転数が低い、どのギアの比とも許容範囲外、許容範囲に入るギアが2つ以上ある、候補が安定していない。
//! N・Rは、推定では決めない（前進ギアだけを返す）。

use crate::vehicle::Gear;

/// 推定の設定。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GearEstimatorConfig {
    /// 1〜6速の「1km/hあたりの回転数」[rpm/(km/h)]。実車のログで確かめるまで `None`
    pub rpm_per_kmh: Option<[f32; 6]>,
    /// 比の許容範囲（各ギアの比に対する割合。例 0.08 は ±8%）
    pub tolerance: f32,
    /// これより遅いときは推定しない [km/h]
    pub min_speed_kmh: u16,
    /// これより回転数が低いときは推定しない [rpm]
    pub min_rpm: u16,
    /// 同じ候補がこの時間続いたら表示する [ms]
    pub stable_ms: u64,
    /// 入力の間隔がこれより空いたら、安定の判定を数え直す [ms]（受信が途切れた時間を、安定とみなさない）
    pub max_gap_ms: u64,
}

impl GearEstimatorConfig {
    /// 仮の設定。比は未確定（`None`）のため、推定しない。許容範囲・低速・安定時間も、実車のログで決める仮の値。
    pub const fn provisional() -> Self {
        Self {
            rpm_per_kmh: None,
            tolerance: 0.08,
            min_speed_kmh: 10,
            min_rpm: 1000,
            stable_ms: 300,
            max_gap_ms: 300,
        }
    }
}

/// 1回分の入力。
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct GearInput {
    pub rpm: Option<u16>,
    pub speed_kmh: Option<u16>,
    /// クラッチを踏んでいるか（不明なら `None`）
    pub clutch_pressed: Option<bool>,
}

/// 推定の状態（候補と、その候補が始まった時刻）。
#[derive(Debug)]
pub struct GearEstimator {
    cfg: GearEstimatorConfig,
    candidate: Option<u8>,
    since_ms: u64,
    last_update_ms: Option<u64>,
}

impl GearEstimator {
    pub const fn new(cfg: GearEstimatorConfig) -> Self {
        Self {
            cfg,
            candidate: None,
            since_ms: 0,
            last_update_ms: None,
        }
    }

    /// 時刻 `now_ms` の入力から、表示するギアを返す（推定できなければ `None`）。
    pub fn update(&mut self, input: GearInput, now_ms: u64) -> Option<Gear> {
        let candidate = self.candidate_for(input);
        let gap = self
            .last_update_ms
            .is_some_and(|last| now_ms.saturating_sub(last) > self.cfg.max_gap_ms);
        self.last_update_ms = Some(now_ms);
        if candidate != self.candidate || gap {
            self.candidate = candidate;
            self.since_ms = now_ms;
        }
        let gear = self.candidate?;
        (now_ms.saturating_sub(self.since_ms) >= self.cfg.stable_ms).then_some(Gear::Forward(gear))
    }

    /// 入力だけから決まる候補（安定判定の前）。
    fn candidate_for(&self, input: GearInput) -> Option<u8> {
        let ratios = self.cfg.rpm_per_kmh?;
        let rpm = input.rpm?;
        let speed = input.speed_kmh?;
        if input.clutch_pressed != Some(false) {
            return None;
        }
        if speed < self.cfg.min_speed_kmh || rpm < self.cfg.min_rpm {
            return None;
        }
        let ratio = f32::from(rpm) / f32::from(speed);
        let mut found = None;
        for (i, &k) in ratios.iter().enumerate() {
            if k <= 0.0 {
                continue;
            }
            if ((ratio - k) / k).abs() <= self.cfg.tolerance {
                if found.is_some() {
                    return None; // 2つ以上のギアに当てはまる（比の設定が近すぎる）
                }
                found = Some(i as u8 + 1);
            }
        }
        found
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// テスト用の比（実車の値ではない。1速から順に小さくなる仮の値）
    const RATIOS: [f32; 6] = [120.0, 72.0, 51.0, 40.0, 33.0, 25.0];

    fn cfg() -> GearEstimatorConfig {
        GearEstimatorConfig {
            rpm_per_kmh: Some(RATIOS),
            ..GearEstimatorConfig::provisional()
        }
    }

    /// 画面と同じく100msごとに、`from_ms` から `to_ms` まで同じ入力を渡し、最後の結果を返す。
    fn run(e: &mut GearEstimator, inp: GearInput, from_ms: u64, to_ms: u64) -> Option<Gear> {
        let mut out = None;
        let mut t = from_ms;
        while t <= to_ms {
            out = e.update(inp, t);
            t += 100;
        }
        out
    }

    fn input(rpm: u16, speed: u16) -> GearInput {
        GearInput {
            rpm: Some(rpm),
            speed_kmh: Some(speed),
            clutch_pressed: Some(false),
        }
    }

    #[test]
    fn 比が未確定なら推定しない() {
        let mut e = GearEstimator::new(GearEstimatorConfig::provisional());
        for t in (0..2000).step_by(100) {
            assert_eq!(e.update(input(3000, 60), t), None);
        }
    }

    #[test]
    fn 安定時間のあとに比の近いギアを返す() {
        let mut e = GearEstimator::new(cfg());
        // 3速：51 rpm/(km/h) × 60 km/h ＝ 3060 rpm
        assert_eq!(e.update(input(3060, 60), 0), None);
        assert_eq!(e.update(input(3060, 60), 299), None);
        assert_eq!(e.update(input(3060, 60), 300), Some(Gear::Forward(3)));
    }

    #[test]
    fn 各ギアを判定する() {
        for (i, &k) in RATIOS.iter().enumerate() {
            let mut e = GearEstimator::new(cfg());
            let speed = 40;
            let rpm = (k * f32::from(speed)) as u16;
            assert_eq!(
                run(&mut e, input(rpm, speed), 0, 1000),
                Some(Gear::Forward(i as u8 + 1)),
                "{}速",
                i + 1
            );
        }
    }

    #[test]
    fn 候補が変わると安定時間を数え直す() {
        let mut e = GearEstimator::new(cfg());
        assert_eq!(run(&mut e, input(3060, 60), 0, 400), Some(Gear::Forward(3)));
        // 4速へ：40 × 60 ＝ 2400 rpm
        assert_eq!(e.update(input(2400, 60), 500), None);
        assert_eq!(e.update(input(2400, 60), 799), None);
        assert_eq!(e.update(input(2400, 60), 800), Some(Gear::Forward(4)));
    }

    #[test]
    fn クラッチを踏んでいるか不明なら推定しない() {
        let mut e = GearEstimator::new(cfg());
        let pressed = GearInput {
            clutch_pressed: Some(true),
            ..input(3060, 60)
        };
        let unknown = GearInput {
            clutch_pressed: None,
            ..input(3060, 60)
        };
        e.update(pressed, 0);
        assert_eq!(e.update(pressed, 1000), None);
        e.update(unknown, 1100);
        assert_eq!(e.update(unknown, 2000), None);
    }

    #[test]
    fn 低速と低回転と値なしでは推定しない() {
        let mut e = GearEstimator::new(cfg());
        for inp in [
            input(1200, 9), // 低速
            input(900, 20), // 低回転
            GearInput {
                rpm: None,
                ..input(3060, 60)
            }, // 回転数なし
            GearInput {
                speed_kmh: None,
                ..input(3060, 60)
            }, // 車速なし
        ] {
            e.update(inp, 0);
            assert_eq!(e.update(inp, 1000), None, "{inp:?}");
        }
    }

    #[test]
    fn どのギアとも合わなければ推定しない() {
        let mut e = GearEstimator::new(cfg());
        // 比 90（1速の120と2速の72のあいだ。どちらとも±8%を超える）
        e.update(input(3600, 40), 0);
        assert_eq!(e.update(input(3600, 40), 1000), None);
    }

    #[test]
    fn 二つのギアに当てはまるときは推定しない() {
        let close = [100.0, 95.0, 51.0, 40.0, 33.0, 25.0];
        let mut e = GearEstimator::new(GearEstimatorConfig {
            rpm_per_kmh: Some(close),
            ..cfg()
        });
        // 比 97.5 は 100 と 95 の両方の±8%に入る
        e.update(input(3900, 40), 0);
        assert_eq!(e.update(input(3900, 40), 1000), None);
    }

    #[test]
    fn 入力が途切れたら安定の判定を数え直す() {
        let mut e = GearEstimator::new(cfg());
        assert_eq!(e.update(input(3060, 60), 0), None);
        // 10秒後に同じ候補が来ても、途切れていた時間は安定とみなさない
        assert_eq!(e.update(input(3060, 60), 10_000), None);
        assert_eq!(e.update(input(3060, 60), 10_100), None);
        assert_eq!(e.update(input(3060, 60), 10_300), Some(Gear::Forward(3)));
    }

    #[test]
    fn 条件から外れたら直ちにnoneに戻る() {
        let mut e = GearEstimator::new(cfg());
        assert_eq!(run(&mut e, input(3060, 60), 0, 400), Some(Gear::Forward(3)));
        let pressed = GearInput {
            clutch_pressed: Some(true),
            ..input(3060, 60)
        };
        assert_eq!(e.update(pressed, 500), None);
    }
}
