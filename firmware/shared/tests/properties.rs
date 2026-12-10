//! 性質のテスト（proptest）。入力を乱数でたくさん作り、どの入力でも成り立つはずの性質を確かめる。
//!
//! 例を1つずつ書く各モジュールのテストを補う。ここでは公開されている関数だけを使う。
//! 失敗すると、proptest が失敗した入力を小さくして示す（`proptest-regressions/` に保存される）。

use proptest::prelude::*;
use shared::can::{is_listen_only_running, CanFrame, FrameKind, IdFormat};
use shared::can_errors::{CanErrorCounter, CanErrorKind};
use shared::decode::{
    bits_le, decode, ID_BRAKE, ID_DYNAMICS, ID_ENGINE, ID_ENGINE_ALT, ID_SPEED, ID_TEMPS,
};
use shared::log_format::{can_row, csv_field, event_row, format_e6, Event, EventKind, CAN_HEADER};
use shared::log_policy::{file_index, next_session_dir, session_dir_name, Rotator};
use shared::meter::{gradient3, lerp_color, lit_segments, lit_segments_from, temp_zone, TempZone};
use shared::overflow::OverflowReporter;
use shared::shift_notice::{GearDisplay, ShiftNotice, ShiftNoticeConfig};
use shared::vehicle::{format_time, Limits, VehicleData};

// ---------------------------------------------------------------------------
// 入力の作り方

/// どんな値でも入りうるフレーム（範囲外のID・DLC、エラーフレームも含む）。
fn any_frame() -> impl Strategy<Value = CanFrame> {
    (
        any::<u32>(),
        any::<bool>(),
        prop_oneof![
            Just(FrameKind::Data),
            Just(FrameKind::Remote),
            Just(FrameKind::Error)
        ],
        any::<u8>(),
        any::<[u8; 8]>(),
    )
        .prop_map(|(id, ext, kind, dlc, data)| CanFrame {
            id,
            format: if ext {
                IdFormat::Extended
            } else {
                IdFormat::Standard
            },
            kind,
            dlc,
            data,
        })
}

/// 標準・データフレームで、IDを復号の対象に寄せたもの（復号の分岐を通りやすくする）。
fn decodable_frame() -> impl Strategy<Value = CanFrame> {
    (
        prop_oneof![
            Just(0x140u32),
            Just(0x360),
            Just(0xD1),
            Just(0xD0),
            Just(0x144),
            Just(0x141),
            0u32..=0x7FF
        ],
        0u8..=8,
        any::<[u8; 8]>(),
    )
        .prop_map(|(id, dlc, data)| CanFrame {
            id,
            format: IdFormat::Standard,
            kind: FrameKind::Data,
            dlc,
            data,
        })
}

const ERROR_KINDS: [CanErrorKind; 6] = [
    CanErrorKind::BusError,
    CanErrorKind::ErrorPassive,
    CanErrorKind::ErrorWarning,
    CanErrorKind::BusOff,
    CanErrorKind::RxQueueFull,
    CanErrorKind::RxFifoOverflow,
];

/// CSVの1行（行末の `\n` まで）を欄に分ける。`"` で囲んだ欄の中の `,`・改行・`""` を扱う（RFC 4180）。
/// 行として成り立たなければ `None`。
fn parse_csv_row(row: &str) -> Option<Vec<String>> {
    let body = row.strip_suffix('\n')?;
    let mut fields = Vec::new();
    let mut chars = body.chars().peekable();
    loop {
        let mut field = String::new();
        if chars.peek() == Some(&'"') {
            chars.next();
            loop {
                match chars.next()? {
                    '"' if chars.peek() == Some(&'"') => {
                        chars.next();
                        field.push('"');
                    }
                    '"' => break,
                    c => field.push(c),
                }
            }
            match chars.next() {
                None => {
                    fields.push(field);
                    return Some(fields);
                }
                Some(',') => fields.push(field),
                Some(_) => return None,
            }
        } else {
            loop {
                match chars.next() {
                    None => {
                        fields.push(field);
                        return Some(fields);
                    }
                    Some(',') => {
                        fields.push(field);
                        break;
                    }
                    Some('"' | '\n' | '\r') => return None,
                    Some(c) => field.push(c),
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// meter：ブロックの点灯数と色

proptest! {
    #[test]
    fn 回転数のブロックは割り算の結果で_上限を超えない(
        rpm in any::<u16>(), step in 1u16..=1000, count in 0usize..=64
    ) {
        let n = lit_segments(Some(rpm), step, count);
        prop_assert_eq!(n, usize::from(rpm / step).min(count));
        prop_assert!(n <= count);
    }

    #[test]
    fn 回転数が上がってもブロックは減らない(
        a in any::<u16>(), b in any::<u16>(), step in 1u16..=1000, count in 0usize..=64
    ) {
        let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
        prop_assert!(lit_segments(Some(lo), step, count) <= lit_segments(Some(hi), step, count));
    }

    #[test]
    fn 温度のブロックは上限を超えず_温度が上がっても減らない(
        a in any::<i32>(), b in any::<i32>(), min in any::<i32>(),
        step in 1i32..=i32::MAX, count in 0usize..=64
    ) {
        let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
        let n_lo = lit_segments_from(Some(lo), min, step, count);
        let n_hi = lit_segments_from(Some(hi), min, step, count);
        prop_assert!(n_hi <= count);
        prop_assert!(n_lo <= n_hi);
        if lo <= min {
            prop_assert_eq!(n_lo, 0);
        }
    }

    #[test]
    fn 温度の範囲は温度が上がると平常_注意_危険の順にしか進まない(
        a in any::<i32>(), b in any::<i32>(), w in any::<i32>(), d in any::<i32>()
    ) {
        let (warning, danger) = if w <= d { (w, d) } else { (d, w) };
        let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
        let rank = |z: Option<TempZone>| match z.unwrap() {
            TempZone::Normal => 0,
            TempZone::Warning => 1,
            TempZone::Danger => 2,
        };
        prop_assert!(
            rank(temp_zone(Some(lo), warning, danger)) <= rank(temp_zone(Some(hi), warning, danger))
        );
    }

    #[test]
    fn 二色のあいだの色は_各色の成分が両端のあいだに入る(
        a in 0u32..=0xFF_FFFF, b in 0u32..=0xFF_FFFF, num in any::<u32>(), den in 1u32..=u32::MAX
    ) {
        let c = lerp_color(a, b, num, den);
        prop_assert!(c <= 0xFF_FFFF);
        for shift in [16, 8, 0] {
            let (ca, cb, cc) = ((a >> shift) & 0xFF, (b >> shift) & 0xFF, (c >> shift) & 0xFF);
            prop_assert!(ca.min(cb) <= cc && cc <= ca.max(cb), "成分 {:X} が {:X}〜{:X} の外", cc, ca, cb);
        }
        prop_assert_eq!(lerp_color(a, b, 0, den), a);
        prop_assert_eq!(lerp_color(a, b, den, den), b);
    }

    #[test]
    fn 三色のグラデーションは両端と中央で指定の色になる(
        s in 0u32..=0xFF_FFFF, m in 0u32..=0xFF_FFFF, e in 0u32..=0xFF_FFFF, half in 1u32..=(u32::MAX / 2)
    ) {
        let den = half * 2;
        prop_assert_eq!(gradient3(s, m, e, 0, den), s);
        prop_assert_eq!(gradient3(s, m, e, half, den), m);
        prop_assert_eq!(gradient3(s, m, e, den, den), e);
        prop_assert_eq!(gradient3(s, m, e, u32::MAX, den), e);
    }
}

// ---------------------------------------------------------------------------
// can：フレームの作成と、受信専用の判定

proptest! {
    #[test]
    fn 受信専用の判定はmodeレジスタの下位3ビットが010のときだけ(mode in any::<u32>()) {
        prop_assert_eq!(is_listen_only_running(mode), mode & 0b111 == 0b010);
    }

    #[test]
    fn ドライバーの値からフレームを作っても_データは8バイトとdlcを越えない(
        id in any::<u32>(), ext in any::<bool>(), remote in any::<bool>(),
        dlc in any::<u16>(), data in proptest::collection::vec(any::<u8>(), 0..=16)
    ) {
        let f = CanFrame::from_raw(id, ext, remote, dlc, &data);
        prop_assert_eq!(f.id, id);
        prop_assert_eq!(f.dlc, u8::try_from(dlc).unwrap_or(u8::MAX));
        let copied = if remote { 0 } else { usize::from(dlc).min(8).min(data.len()) };
        prop_assert_eq!(&f.data[..copied], &data[..copied]);
        prop_assert!(f.data[copied..].iter().all(|&b| b == 0), "写した分より後ろは0: {:?}", f.data);
        prop_assert!(f.payload().len() <= 8);
        if remote {
            prop_assert!(f.payload().is_empty());
        }
    }
}

// ---------------------------------------------------------------------------
// decode：ビットの取り出しと復号

proptest! {
    #[test]
    fn ビットの取り出しは64ビットの整数で計算した値と一致する(
        data in any::<[u8; 8]>(), start in 0usize..=64, len in 0usize..=40
    ) {
        let got = bits_le(&data, start, len);
        if len == 0 || len > 32 || start + len > 64 {
            prop_assert_eq!(got, None);
        } else {
            let whole = u64::from_le_bytes(data);
            let expected = ((whole >> start) & ((1u64 << len) - 1)) as u32;
            prop_assert_eq!(got, Some(expected));
        }
    }

    #[test]
    fn 短いデータでは範囲を越えた取り出しをしない(
        data in proptest::collection::vec(any::<u8>(), 0..=8), start in 0usize..=70, len in 1usize..=32
    ) {
        let got = bits_le(&data, start, len);
        prop_assert_eq!(got.is_some(), start + len <= data.len() * 8);
    }

    #[test]
    fn どんなフレームでも復号はパニックせず_対象外のフレームからは何も取り出さない(f in any_frame()) {
        let d = decode(&f);
        let target = f.kind == FrameKind::Data && f.format == IdFormat::Standard && f.is_well_formed();
        if !target {
            prop_assert_eq!(d, Default::default());
        }
    }

    #[test]
    fn 復号した値は信号の範囲に入る(f in decodable_frame()) {
        let d = decode(&f);
        if let Some(rpm) = d.rpm { prop_assert!(rpm <= 0x3FFF); }
        if let Some(a) = d.accel_pct { prop_assert!(a <= 100); }
        if let Some(t) = d.oil_temp_c { prop_assert!((-40..=215).contains(&t)); }
        if let Some(t) = d.water_temp_c { prop_assert!((-40..=215).contains(&t)); }
        if let Some(g) = d.gear_raw { prop_assert!(g <= 0x0F); }
        // 取り出す項目は、そのIDの項目だけ。対象外のIDからは何も取り出さない。
        // DLCが短いと取り出せない項目があるため、8バイトのときだけ、そのIDの項目がそろうことも確かめる
        let groups = [
            (ID_ENGINE, d.rpm.is_some() || d.accel_pct.is_some() || d.clutch_pressed.is_some(),
             d.rpm.is_some() && d.accel_pct.is_some() && d.clutch_pressed.is_some()),
            (ID_TEMPS, d.oil_temp_c.is_some() || d.water_temp_c.is_some(),
             d.oil_temp_c.is_some() && d.water_temp_c.is_some()),
            (ID_SPEED, d.speed_kmh.is_some(), d.speed_kmh.is_some()),
            (ID_DYNAMICS, d.steering_deg_x10.is_some(), d.steering_deg_x10.is_some()),
            (ID_BRAKE, d.brake_pressed.is_some(), d.brake_pressed.is_some()),
            (ID_ENGINE_ALT, d.gear_raw.is_some(), d.gear_raw.is_some()),
        ];
        for (id, any_set, all_set) in groups {
            if id != f.id {
                prop_assert!(!any_set, "ID 0x{:X} のフレームから、0x{:X} の項目を取り出した", f.id, id);
            } else if f.dlc == 8 {
                prop_assert!(all_set, "ID 0x{:X}（DLC 8）の項目がそろわない: {:?}", f.id, d);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// log_format：CSVの行

proptest! {
    #[test]
    fn canの行はどんなフレームでもヘッダーと同じ列数で_データはdlc分(t in any::<u64>(), f in any_frame()) {
        let row = can_row(t, &f);
        let fields = parse_csv_row(&row).expect("CSVの行として読める");
        prop_assert_eq!(fields.len(), CAN_HEADER.trim_end().split(',').count());
        prop_assert_eq!(&fields[0], &t.to_string());
        prop_assert_eq!(&fields[4], &f.dlc.to_string());
        prop_assert_eq!(fields[5].len(), f.payload().len() * 2);
        let id = u32::from_str_radix(&fields[1], 16).expect("IDは16進");
        prop_assert_eq!(id, f.id);
    }

    #[test]
    fn イベントの詳細は_どんな文字列でもcsvとして読み戻せる(
        t in any::<u64>(), dropped in proptest::option::of(any::<u32>()),
        // 区切りの文字（`,`・`"`・改行）は、ふつうの乱数の文字列にはほとんど現れないため、多めに混ぜる
        detail in prop_oneof![any::<String>(), "[a-z ,\"\r\n]{0,20}"]
    ) {
        let e = Event { t_us: t, kind: EventKind::CanError, utc: None, dropped, detail: &detail };
        let fields = parse_csv_row(&event_row(&e)).expect("CSVの行として読める");
        prop_assert_eq!(fields.len(), 5);
        prop_assert_eq!(&fields[1], "CAN_ERROR");
        prop_assert_eq!(&fields[3], &dropped.map(|d| d.to_string()).unwrap_or_default());
        prop_assert_eq!(&fields[4], &detail);
    }

    #[test]
    fn csvの欄は区切りを含まなければそのまま(s in "[^,\"\r\n]*") {
        prop_assert_eq!(csv_field(&s), s);
    }

    #[test]
    fn 緯度経度の小数表示は元の整数に読み戻せる(e6 in any::<i32>()) {
        let s = format_e6(e6);
        let (neg, abs) = match s.strip_prefix('-') { Some(r) => (true, r), None => (false, s.as_str()) };
        let (int, frac) = abs.split_once('.').expect("小数点がある");
        prop_assert_eq!(frac.len(), 6);
        let v = int.parse::<i64>().unwrap() * 1_000_000 + frac.parse::<i64>().unwrap();
        prop_assert_eq!(if neg { -v } else { v }, i64::from(e6));
        prop_assert_eq!(neg, e6 < 0);
    }
}

// ---------------------------------------------------------------------------
// log_policy：保存先とファイル分割

proptest! {
    #[test]
    fn 次の保存先は既存の最大の番号の次(
        nums in proptest::collection::vec(1u32..=9999, 0..20),
        demos in proptest::collection::vec(any::<bool>(), 20),
        others in proptest::collection::vec("[A-Z_0-9]{0,12}", 0..5),
        demo in any::<bool>()
    ) {
        let mut names: Vec<String> =
            nums.iter().zip(&demos).map(|(&n, &d)| session_dir_name(n, d)).collect();
        // 保存先の形でない名前は数えない（`LOG_` で始まらないものに限る）
        names.extend(others.into_iter().filter(|o| !o.starts_with("LOG_")));
        let refs: Vec<&str> = names.iter().map(String::as_str).collect();
        let max = nums.iter().copied().max().unwrap_or(0);
        let next = next_session_dir(&refs, demo);
        if max >= 9999 {
            prop_assert_eq!(next, None);
        } else {
            prop_assert_eq!(next, Some(session_dir_name(max + 1, demo)));
        }
    }

    #[test]
    fn ファイルの番号は時刻が前後しても戻らず_進んだときだけ切り替える(
        start in 0u64..=1_000_000_000_000,
        offsets in proptest::collection::vec(-1_000_000_000i64..=4_000_000_000, 1..50)
    ) {
        let mut r = Rotator::new(start);
        let mut current = 0u32;
        for off in offsets {
            let t = start.saturating_add_signed(off);
            let p = r.place(t);
            prop_assert!(p.index >= current);
            prop_assert_eq!(p.rotated, p.index > current);
            if let Some(i) = file_index(start, t) {
                prop_assert_eq!(p.index, i.max(current));
            }
            current = p.index;
        }
    }
}

// ---------------------------------------------------------------------------
// overflow・can_errors：報告のまとめ方

proptest! {
    #[test]
    fn あふれの報告は件数を落とさず_重ねて数えない(
        steps in proptest::collection::vec((0u64..=400_000, 0u32..=5), 0..200)
    ) {
        let mut r = OverflowReporter::new(200_000, 1_000_000);
        let (mut now, mut total, mut reported) = (0u64, 0u32, 0u64);
        let mut last_start = None;
        for (dt, inc) in steps {
            now += dt;
            total += inc;
            if let Some(rep) = r.observe(now, total) {
                prop_assert!(rep.lost > 0);
                prop_assert!(rep.start_us <= now);
                if let Some(prev) = last_start { prop_assert!(rep.start_us >= prev); }
                last_start = Some(rep.start_us);
                reported += u64::from(rep.lost);
            }
        }
        if let Some(rep) = r.flush(now, total) {
            reported += u64::from(rep.lost);
        }
        prop_assert_eq!(reported, u64::from(total));
        // 報告し終えたあとは、件数が増えない限り報告しない
        prop_assert_eq!(r.flush(now + 10_000_000, total), None);
    }

    #[test]
    fn 送れなかったエラーの報告を戻すと_同じ報告になる(
        counts in proptest::collection::vec((0usize..6, 1u32..=100_000), 0..20)
    ) {
        let mut c = CanErrorCounter::new(0, 1_000_000);
        for &(k, n) in &counts {
            c.add_count(ERROR_KINDS[k], n);
        }
        let first = c.take_pending();
        prop_assert_eq!(first.is_some(), !counts.is_empty());
        if let Some(detail) = &first {
            c.restore(detail);
            prop_assert_eq!(c.take_pending(), first);
        }
        prop_assert_eq!(c.take_pending(), None);
    }
}

// ---------------------------------------------------------------------------
// shift_notice・vehicle：表示の判定

proptest! {
    #[test]
    fn 回転数通知は発動値以上で点き_解除値以下で消え_ギアが無効なら点滅しない(
        release in 0u16..=9000, gap in 1u16..=2000, period in 2u32..=2000,
        // 発動値と解除値のあいだに入りやすいよう、回転数は主に0〜12000rpmから作る
        seq in proptest::collection::vec(
            (proptest::option::of(prop_oneof![9 => 0u16..=12_000, 1 => any::<u16>()]), any::<bool>()),
            1..100
        )
    ) {
        let activate = release + gap;
        let mut n = ShiftNotice::new(ShiftNoticeConfig::new(activate, release, period).unwrap());
        // 期待する通知の状態（ギアが無効なあいだも、回転数で状態は変わる）
        let mut expected = false;
        for (i, (rpm, gear_valid)) in seq.into_iter().enumerate() {
            match rpm {
                None => expected = false,
                Some(r) if r >= activate => expected = true,
                Some(r) if r <= release => expected = false,
                Some(_) => {} // あいだでは直前の状態を保つ
            }
            let shown = n.update(rpm, gear_valid, i as u64 * 37);
            if !gear_valid {
                prop_assert_eq!(shown, GearDisplay::Invalid);
                continue;
            }
            let notice = matches!(shown, GearDisplay::NoticeBright | GearDisplay::NoticeDim);
            prop_assert_eq!(notice, expected, "回転数 {:?}、表示 {:?}", rpm, shown);
        }
    }

    #[test]
    fn 表示する値はいつも範囲内で_古い値は表示しない(
        rpm in any::<u16>(), speed in any::<u16>(), water in any::<i16>(), oil in any::<i16>(),
        accel in any::<u8>(), set_ms in 0u64..=1_000_000, age in 0u64..=5000
    ) {
        let l = Limits::provisional();
        let mut d = VehicleData::new();
        d.rpm.set(rpm, set_ms);
        d.speed_kmh.set(speed, set_ms);
        d.water_temp_c.set(water, set_ms);
        d.oil_temp_c.set(oil, set_ms);
        d.accel_pct.set(accel, set_ms);
        let s = d.snapshot(set_ms + age, &l);
        if age > l.timeout_ms {
            prop_assert_eq!((s.rpm, s.speed_kmh, s.water_temp_c, s.oil_temp_c, s.accel_pct), (None, None, None, None, None));
        } else {
            prop_assert_eq!(s.rpm, (rpm <= l.rpm_max).then_some(rpm));
            prop_assert_eq!(s.speed_kmh, (speed <= l.speed_max_kmh).then_some(speed));
            let temp_ok = |t: i16| (l.temp_min_c..=l.temp_max_c).contains(&t);
            prop_assert_eq!(s.water_temp_c, temp_ok(water).then_some(water));
            prop_assert_eq!(s.oil_temp_c, temp_ok(oil).then_some(oil));
            prop_assert_eq!(s.accel_pct, (accel <= 100).then_some(accel));
        }
        // 時刻が巻き戻ったときも、古い値を出さない
        if set_ms > 0 {
            prop_assert_eq!(d.snapshot(set_ms - 1, &l).rpm, None);
        }
    }

    #[test]
    fn 時刻の表示は元の秒数に読み戻せる(t in 0u32..86_400) {
        let s = format_time(t);
        let parts: Vec<u32> = s.split(':').map(|p| p.parse().unwrap()).collect();
        prop_assert_eq!(parts.len(), 3);
        prop_assert_eq!(parts[0] * 3600 + parts[1] * 60 + parts[2], t);
    }
}
