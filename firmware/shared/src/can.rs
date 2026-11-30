//! CANフレーム（受信専用）。
//!
//! CAN通信はListen-onlyの受信専用で、フレームを送信しない（要件 CAN-04）。ここは受信したフレームの表現だけを持つ。

/// フレーム形式。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IdFormat {
    /// 標準フレーム（11ビットID）
    Standard,
    /// 拡張フレーム（29ビットID）
    Extended,
}

/// フレームの種別。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameKind {
    /// データフレーム
    Data,
    /// リモートフレーム（データなし）
    Remote,
    /// エラーフレーム（検出できたもの）
    Error,
}

/// 受信したCANフレーム。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CanFrame {
    pub id: u32,
    pub format: IdFormat,
    pub kind: FrameKind,
    /// データ長コード（0〜8）
    pub dlc: u8,
    /// データ。先頭から `dlc` バイトが有効（データフレームのみ）
    pub data: [u8; 8],
}

impl CanFrame {
    /// ドライバーから受け取った値で作る。DLCは受信したままの値を残す（ログ形式の仕様。9〜15も区別する）。
    /// データは、DLC分（8が上限。リモートフレームは0）だけ写し、足りない分は0で埋める。
    pub fn from_raw(id: u32, extended: bool, remote: bool, dlc: u16, data: &[u8]) -> Self {
        let kind = if remote {
            FrameKind::Remote
        } else {
            FrameKind::Data
        };
        let mut buf = [0u8; 8];
        if kind == FrameKind::Data {
            let n = usize::from(dlc).min(8).min(data.len());
            buf[..n].copy_from_slice(&data[..n]);
        }
        Self {
            id,
            format: if extended {
                IdFormat::Extended
            } else {
                IdFormat::Standard
            },
            kind,
            dlc: u8::try_from(dlc).unwrap_or(u8::MAX),
            data: buf,
        }
    }

    /// IDの最大値（標準 0x7FF、拡張 0x1FFFFFFF）。
    pub const fn max_id(format: IdFormat) -> u32 {
        match format {
            IdFormat::Standard => 0x7FF,
            IdFormat::Extended => 0x1FFF_FFFF,
        }
    }

    /// フレームとして成り立っているか（IDの範囲、DLCの範囲）。
    pub fn is_well_formed(&self) -> bool {
        self.id <= Self::max_id(self.format) && self.dlc <= 8
    }

    /// 有効なデータ部分。データフレーム以外は空。
    pub fn payload(&self) -> &[u8] {
        match self.kind {
            FrameKind::Data => &self.data[..usize::from(self.dlc.min(8))],
            FrameKind::Remote | FrameKind::Error => &[],
        }
    }
}

/// TWAI（CANコントローラー）の mode レジスタの値から、受信専用で動いているかを判定する。
///
/// ESP32-S3 の mode レジスタ（`DR_REG_TWAI_BASE`＝0x6002B000、ESP-IDF v5.5.3 の `twai_struct.h`）：
/// bit0 リセットモード、bit1 Listen-onlyモード、bit2 自己試験モード。
/// 動作中（リセットモードでない）で、Listen-only が有効、自己試験モードが無効のときだけ `true`。
pub const fn is_listen_only_running(mode_reg: u32) -> bool {
    let reset = mode_reg & 0b001 != 0;
    let listen_only = mode_reg & 0b010 != 0;
    let self_test = mode_reg & 0b100 != 0;
    !reset && listen_only && !self_test
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(kind: FrameKind, dlc: u8) -> CanFrame {
        CanFrame {
            id: 0x7E0,
            format: IdFormat::Standard,
            kind,
            dlc,
            data: [1, 2, 3, 4, 5, 6, 7, 8],
        }
    }

    #[test]
    fn データフレームはdlc分だけが有効() {
        assert_eq!(frame(FrameKind::Data, 3).payload(), &[1, 2, 3]);
        assert_eq!(frame(FrameKind::Data, 0).payload(), &[] as &[u8]);
        assert_eq!(frame(FrameKind::Data, 8).payload().len(), 8);
    }

    #[test]
    fn リモートとエラーはデータなし() {
        assert!(frame(FrameKind::Remote, 4).payload().is_empty());
        assert!(frame(FrameKind::Error, 0).payload().is_empty());
    }

    #[test]
    fn idとdlcの範囲を検証する() {
        assert!(frame(FrameKind::Data, 8).is_well_formed());
        assert!(!frame(FrameKind::Data, 9).is_well_formed());
        let mut f = frame(FrameKind::Data, 1);
        f.id = 0x800;
        assert!(!f.is_well_formed());
        f.format = IdFormat::Extended;
        assert!(f.is_well_formed());
        f.id = 0x2000_0000;
        assert!(!f.is_well_formed());
    }

    #[test]
    fn 範囲外のdlcでもpayloadは境界を越えない() {
        // 不正なフレームでも、payloadがパニックしない
        assert_eq!(frame(FrameKind::Data, 200).payload().len(), 8);
    }

    #[test]
    fn ドライバーの値から標準のデータフレームを作る() {
        let f = CanFrame::from_raw(0x140, false, false, 3, &[1, 2, 3]);
        assert_eq!(f.id, 0x140);
        assert_eq!(f.format, IdFormat::Standard);
        assert_eq!(f.kind, FrameKind::Data);
        assert_eq!(f.dlc, 3);
        assert_eq!(f.data, [1, 2, 3, 0, 0, 0, 0, 0]);
        assert!(f.is_well_formed());
    }

    #[test]
    fn 拡張idとリモートフレームを区別する() {
        let f = CanFrame::from_raw(0x18DA_F110, true, true, 8, &[]);
        assert_eq!(f.format, IdFormat::Extended);
        assert_eq!(f.kind, FrameKind::Remote);
        assert_eq!(f.dlc, 8);
        assert_eq!(f.data, [0; 8]);
    }

    #[test]
    fn dlcは受信したまま残しデータは8バイトまで() {
        let f = CanFrame::from_raw(0x1, false, false, 15, &[9; 8]);
        assert_eq!(f.dlc, 15);
        assert_eq!(f.data, [9; 8]);
        assert_eq!(f.payload(), &[9; 8]);
        // ログには、DLC 15 と8バイトのデータが残る
        assert_eq!(
            crate::log_format::can_row(1, &f),
            "1,001,STD,DATA,15,0909090909090909\n"
        );
        let g = CanFrame::from_raw(0x1, false, false, 4, &[7, 7]);
        assert_eq!(g.dlc, 4);
        assert_eq!(g.data, [7, 7, 0, 0, 0, 0, 0, 0]);
    }

    #[test]
    fn listen_onlyで動作中なら受信専用と判定する() {
        assert!(is_listen_only_running(0b010));
        // 受信フィルターのモード（bit3）は、判定に関係しない
        assert!(is_listen_only_running(0b1010));
    }

    #[test]
    fn 通常モード_自己試験_リセット中は受信専用と判定しない() {
        assert!(!is_listen_only_running(0b000)); // 通常モード（送信・ACKをしうる）
        assert!(!is_listen_only_running(0b110)); // 自己試験モード
        assert!(!is_listen_only_running(0b011)); // リセット中（動作していない）
        assert!(!is_listen_only_running(0b100)); // 自己試験モードのみ
    }
}
