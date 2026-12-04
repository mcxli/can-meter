//! メーターの表示の計算（画面に依存しない部分）。

/// 回転数のバーを `step_rpm` ごとのブロックに分けたときに、点けるブロックの数。
///
/// ブロック i（0始まり）は、`i × step` から `(i + 1) × step` の範囲を表す。回転数が範囲の終わりに
/// 達したブロックを点ける（例：step 250 で 800rpm なら、0〜750 の3個）。回転数がないときは0個。
/// `count` を上限にする。
pub fn lit_segments(rpm: Option<u16>, step_rpm: u16, count: usize) -> usize {
    if step_rpm == 0 {
        return 0;
    }
    rpm.map_or(0, |r| usize::from(r / step_rpm).min(count))
}

/// 最小値 `min` から `step` ごとのブロックに分けたときに、点けるブロックの数（温度のメーター用）。
///
/// 考え方は `lit_segments` と同じ。ブロック i は `min + i × step` から `min + (i + 1) × step` の範囲を表し、
/// 値が範囲の終わりに達したブロックを点ける。最小値より低いとき、値がないときは0個。`count` を上限にする。
pub fn lit_segments_from(value: Option<i32>, min: i32, step: i32, count: usize) -> usize {
    if step <= 0 {
        return 0;
    }
    match value {
        // 差は i64 で計算する（極端な値でも桁あふれしない）
        Some(v) if v > min => {
            ((i64::from(v) - i64::from(min)) / i64::from(step)).min(count as i64) as usize
        }
        _ => 0,
    }
}

/// 温度のメーターの範囲（色分けの区切り）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TempZone {
    /// 平常（青）
    Normal,
    /// 注意（橙）
    Warning,
    /// 危険（赤）
    Danger,
}

/// 温度 `value` が入る範囲。`warning_from` 以上で注意、`danger_from` 以上で危険。値がないときは `None`。
pub fn temp_zone(value: Option<i32>, warning_from: i32, danger_from: i32) -> Option<TempZone> {
    let v = value?;
    Some(if v >= danger_from {
        TempZone::Danger
    } else if v >= warning_from {
        TempZone::Warning
    } else {
        TempZone::Normal
    })
}

/// 2色（0xRRGGBB）のあいだの色。`num / den` が0なら `a`、1なら `b`。
pub fn lerp_color(a: u32, b: u32, num: u32, den: u32) -> u32 {
    lerp_color_u64(a, b, u64::from(num), u64::from(den))
}

/// `lerp_color` の本体。途中の計算は u64 で行う（大きな分母でも桁あふれしない）。
fn lerp_color_u64(a: u32, b: u32, num: u64, den: u64) -> u32 {
    if den == 0 {
        return a;
    }
    let num = num.min(den);
    let ch = |shift: u32| {
        let (ca, cb) = (
            u64::from((a >> shift) & 0xFF),
            u64::from((b >> shift) & 0xFF),
        );
        let v = (ca * (den - num) + cb * num + den / 2) / den;
        (v as u32) << shift
    };
    ch(16) | ch(8) | ch(0)
}

/// 3色のグラデーション（`start` → `middle` → `end`）の、`num / den` の位置の色。
pub fn gradient3(start: u32, middle: u32, end: u32, num: u32, den: u32) -> u32 {
    if den == 0 {
        return start;
    }
    // 前半・後半の中での位置は「2 × num / den」になる。2倍しても桁あふれしないよう、u64 で計算する
    let num = num.min(den);
    let half_or_less = u64::from(num) * 2 <= u64::from(den);
    if half_or_less {
        lerp_color_u64(start, middle, u64::from(num) * 2, u64::from(den))
    } else {
        lerp_color_u64(
            middle,
            end,
            u64::from(num) * 2 - u64::from(den),
            u64::from(den),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 範囲の終わりに達したブロックを点ける() {
        assert_eq!(lit_segments(Some(0), 250, 36), 0);
        assert_eq!(lit_segments(Some(249), 250, 36), 0);
        assert_eq!(lit_segments(Some(250), 250, 36), 1);
        assert_eq!(lit_segments(Some(800), 250, 36), 3);
        assert_eq!(lit_segments(Some(7500), 250, 36), 30);
    }

    #[test]
    fn 上限を超えない() {
        assert_eq!(lit_segments(Some(9000), 250, 36), 36);
        assert_eq!(lit_segments(Some(u16::MAX), 250, 36), 36);
    }

    #[test]
    fn 回転数がないときは点けない() {
        assert_eq!(lit_segments(None, 250, 36), 0);
        assert_eq!(lit_segments(Some(3000), 0, 36), 0);
    }

    #[test]
    fn 最小値から数える() {
        // 水温：50〜130℃を5℃ごと（16個）
        assert_eq!(lit_segments_from(Some(50), 50, 5, 16), 0);
        assert_eq!(lit_segments_from(Some(54), 50, 5, 16), 0);
        assert_eq!(lit_segments_from(Some(55), 50, 5, 16), 1);
        assert_eq!(lit_segments_from(Some(88), 50, 5, 16), 7);
        assert_eq!(lit_segments_from(Some(130), 50, 5, 16), 16);
        assert_eq!(lit_segments_from(Some(200), 50, 5, 16), 16);
    }

    #[test]
    fn 最小値より低いときと値がないときは点けない() {
        assert_eq!(lit_segments_from(Some(-40), 50, 5, 16), 0);
        assert_eq!(lit_segments_from(None, 50, 5, 16), 0);
        assert_eq!(lit_segments_from(Some(90), 50, 0, 16), 0);
    }

    #[test]
    fn 温度の範囲を判定する() {
        // 水温：105℃から注意、115℃から危険
        assert_eq!(temp_zone(Some(88), 105, 115), Some(TempZone::Normal));
        assert_eq!(temp_zone(Some(104), 105, 115), Some(TempZone::Normal));
        assert_eq!(temp_zone(Some(105), 105, 115), Some(TempZone::Warning));
        assert_eq!(temp_zone(Some(114), 105, 115), Some(TempZone::Warning));
        assert_eq!(temp_zone(Some(115), 105, 115), Some(TempZone::Danger));
        assert_eq!(temp_zone(None, 105, 115), None);
    }

    #[test]
    fn 二色のあいだの色() {
        assert_eq!(lerp_color(0x000000, 0xFF0000, 0, 2), 0x000000);
        assert_eq!(lerp_color(0x000000, 0xFF0000, 1, 2), 0x800000);
        assert_eq!(lerp_color(0x000000, 0xFF0000, 2, 2), 0xFF0000);
        assert_eq!(lerp_color(0x102030, 0x102030, 1, 3), 0x102030);
    }

    #[test]
    fn 三色のグラデーション() {
        let (s, m, e) = (0x0000FF, 0xFFFF00, 0xFF0000);
        assert_eq!(gradient3(s, m, e, 0, 100), s);
        assert_eq!(gradient3(s, m, e, 50, 100), m);
        assert_eq!(gradient3(s, m, e, 100, 100), e);
        // 範囲外は端の色
        assert_eq!(gradient3(s, m, e, 200, 100), e);
    }

    #[test]
    fn 極端な値でも桁あふれしない() {
        assert_eq!(lit_segments_from(Some(i32::MAX), -1, i32::MAX, 16), 1);
        assert_eq!(lit_segments_from(Some(i32::MAX), i32::MIN + 1, 1, 16), 16);
        assert_eq!(lerp_color(0xFFFFFF, 0xFFFFFF, 0, 20_000_000), 0xFFFFFF);
        assert_eq!(
            gradient3(0x0000FF, 0xFFFF00, 0xFF0000, u32::MAX, u32::MAX),
            0xFF0000
        );
        assert_eq!(
            gradient3(0x0000FF, 0xFFFF00, 0xFF0000, u32::MAX / 2, u32::MAX),
            0xFFFF00
        );
    }
}
