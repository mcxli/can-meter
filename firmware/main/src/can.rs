//! 実車CANの受信（段階6）。受信専用（Listen-only）で、全IDのフレームをログへ渡す。
//!
//! ESP-IDF v5.5 の新しいTWAIドライバー（`esp_twai`・`esp_twai_onchip`）を使う。旧ドライバー（`twai_receive`）は、
//! DLCが8を超えるフレームで、受信のバッファの後ろを負の長さで0埋めする（v5.5.3 の `twai.c`）ため使わない。
//! 新しいドライバーは、受け取る側がバッファの長さを渡し、写すデータを8バイトと、その長さまでに抑える。
//!
//! 要件 CAN-04：データフレーム・診断要求・ACK・エラーフレームを送信しない。
//! - コントローラーを Listen-only で動かす（`enable_listen_only`。ACK・エラーフレームも出さない）。
//! - **TXのピンを割り当てない**（`io_cfg.tx = -1`。Listen-only のときだけ許される）。コントローラーの出力が
//!   トランシーバーにつながらないため、仮にコントローラーが送ろうとしても、バスに出ない。
//! - 送信キューの長さを0にし、送信の処理を書かない（Listen-only のノードでは、送信の関数がエラーを返す）。
//! - ESP32系のTWAIは、Listen-only でも優勢ビットのエラーフレームを出すことがある（エラッタ）。ESP-IDF の対策
//!   `CONFIG_TWAI_ERRATA_FIX_LISTEN_ONLY_DOM`（REC を128にしてエラーパッシブにする）が無効なビルドは、コンパイルが通らない。
//!   そのため、開始直後に `error_passive` の通知が1回出る。
//!
//! 要件 CAN-05：表示するIDで受信を絞らない（フィルターは既定の全受信のまま）。
//! 端子：ESP32-S3-Touch-LCD-4.3B の CAN（TX=GPIO15、RX=GPIO16。Waveshare公式サンプル `07_TWAIreceive` の値）。

use crate::logger::{self, Msg};
use crate::vehicle_state;
use esp_idf_svc::sys::*;
use shared::can::{is_listen_only_running, CanFrame};
use shared::can_errors::{CanErrorCounter, CanErrorKind};
use shared::decode::{apply, decode};
use shared::log_format::EventKind;
use std::ffi::c_void;
use std::sync::atomic::{AtomicPtr, AtomicU32, Ordering};
use std::sync::mpsc::SyncSender;

/// 受信の待ち時間 [ms]。この間隔で、エラーの件数と記録の状態も確かめる。
const RECEIVE_TIMEOUT_MS: u32 = 10;
/// 割り込みから受信スレッドへ渡すキューの長さ（フレーム数）。
const RX_QUEUE_LEN: u32 = 128;
/// エラーの通知をまとめて報告する間隔 [us]。
const ERROR_REPORT_US: u64 = 1_000_000;
/// 通信速度 [bit/s]（公開情報の候補。`docs/実装仕様/CAN情報の調査.md`）。
const BITRATE: u32 = 500_000;
/// RXのピン（TXは割り当てない）。
const RX_GPIO: gpio_num_t = 16;
/// TWAIの mode レジスタの番地（ESP32-S3。ESP-IDF v5.5.3 の `reg_base.h` の `DR_REG_TWAI_BASE`）。
const TWAI_MODE_REG: usize = 0x6002_B000;
/// FreeRTOS の `queueQUEUE_TYPE_BASE` と `queueSEND_TO_BACK`（マクロのため、バインディングに生成されない）。
const QUEUE_TYPE_BASE: u8 = 0;
const SEND_TO_BACK: BaseType_t = 0;

/// 割り込みから受信スレッドへ渡す1フレーム。
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct RxItem {
    t_us: i64,
    id: u32,
    dlc: u16,
    extended: bool,
    remote: bool,
    data: [u8; 8],
}

/// 割り込みと受信スレッドで共有するもの（割り込みの中では、ログ出力・メモリ確保をしない）。
static RX_QUEUE: AtomicPtr<QueueDefinition> = AtomicPtr::new(core::ptr::null_mut());
static ISR_BUS_ERRORS: AtomicU32 = AtomicU32::new(0);
static ISR_ERROR_WARNING: AtomicU32 = AtomicU32::new(0);
static ISR_ERROR_PASSIVE: AtomicU32 = AtomicU32::new(0);
static ISR_BUS_OFF: AtomicU32 = AtomicU32::new(0);
static ISR_RX_QUEUE_FULL: AtomicU32 = AtomicU32::new(0);

/// フレームを受信した（割り込みの中で呼ばれる）。
unsafe extern "C" fn on_rx_done(
    handle: twai_node_handle_t,
    _edata: *const twai_rx_done_event_data_t,
    _user_ctx: *mut c_void,
) -> bool {
    let mut item = RxItem::default();
    let mut frame: twai_frame_t = core::mem::zeroed();
    frame.buffer = item.data.as_mut_ptr();
    frame.buffer_len = item.data.len();
    if twai_node_receive_from_isr(handle, &mut frame) != ESP_OK {
        return false;
    }
    item.t_us = esp_timer_get_time();
    item.id = frame.header.id;
    item.dlc = frame.header.dlc;
    item.extended = frame.header.__bindgen_anon_1.ide() != 0;
    item.remote = frame.header.__bindgen_anon_1.rtr() != 0;
    let queue = RX_QUEUE.load(Ordering::Relaxed);
    if queue.is_null() {
        return false;
    }
    let mut woken: BaseType_t = 0;
    let sent = xQueueGenericSendFromISR(
        queue,
        &item as *const RxItem as *const c_void,
        &mut woken,
        SEND_TO_BACK,
    );
    if sent != 1 {
        ISR_RX_QUEUE_FULL.fetch_add(1, Ordering::Relaxed);
    }
    woken != 0
}

/// バスのエラーを検出した（割り込みの中で呼ばれる）。
unsafe extern "C" fn on_error(
    _handle: twai_node_handle_t,
    _edata: *const twai_error_event_data_t,
    _user_ctx: *mut c_void,
) -> bool {
    ISR_BUS_ERRORS.fetch_add(1, Ordering::Relaxed);
    false
}

/// エラーの状態が変わった（割り込みの中で呼ばれる）。
unsafe extern "C" fn on_state_change(
    _handle: twai_node_handle_t,
    edata: *const twai_state_change_event_data_t,
    _user_ctx: *mut c_void,
) -> bool {
    if edata.is_null() {
        return false;
    }
    let counter = match (*edata).new_sta {
        s if s == twai_error_state_t_TWAI_ERROR_WARNING => &ISR_ERROR_WARNING,
        s if s == twai_error_state_t_TWAI_ERROR_PASSIVE => &ISR_ERROR_PASSIVE,
        s if s == twai_error_state_t_TWAI_ERROR_BUS_OFF => &ISR_BUS_OFF,
        _ => return false,
    };
    counter.fetch_add(1, Ordering::Relaxed);
    false
}

// 受信専用の対策（エラッタ対策）が有効なビルドであることを、コンパイル時に確かめる。
// 無効なビルドでは、この定数がバインディングに生成されないため、コンパイルが通らない。
const _: () = assert!(CONFIG_TWAI_ERRATA_FIX_LISTEN_ONLY_DOM == 1);

/// CANの受信を始め、受信したフレームを復号の候補で共有の車両データへ入れ（画面に出す）、
/// 記録中は `tx` へも送るスレッドを起動する。`tx` が `None`（SDが使えない）ときは、表示だけを行う。
///
/// 記録が止まっても（「記録停止」、書き込みの失敗）、受信と表示は続ける（要件 PWR-05・TEST-08）。
/// 記録が止まったときは、最後のエラーの報告を渡してから、`tx` を手放す。
pub fn spawn_vehicle_can(tx: Option<SyncSender<Msg>>) -> Result<(), String> {
    let queue = unsafe {
        xQueueGenericCreate(RX_QUEUE_LEN, core::mem::size_of::<RxItem>() as u32, QUEUE_TYPE_BASE)
    };
    if queue.is_null() {
        return Err("CANの受信キューを作れない".into());
    }
    RX_QUEUE.store(queue, Ordering::Relaxed);

    let mut cfg = twai_onchip_node_config_t::default();
    cfg.io_cfg.tx = -1; // TXを割り当てない（受信専用）
    cfg.io_cfg.rx = RX_GPIO;
    cfg.io_cfg.quanta_clk_out = -1;
    cfg.io_cfg.bus_off_indicator = -1;
    cfg.bit_timing.bitrate = BITRATE;
    cfg.tx_queue_depth = 0;
    cfg.flags.set_enable_listen_only(1);

    let mut node: twai_node_handle_t = core::ptr::null_mut();
    let ret = unsafe { twai_new_node_onchip(&cfg, &mut node) };
    if ret != ESP_OK {
        return Err(format!("CANのノードを作れない（{ret}）"));
    }
    let cbs = twai_event_callbacks_t {
        on_tx_done: None,
        on_rx_done: Some(on_rx_done),
        on_state_change: Some(on_state_change),
        on_error: Some(on_error),
    };
    let ret = unsafe { twai_node_register_event_callbacks(node, &cbs, core::ptr::null_mut()) };
    if ret != ESP_OK {
        unsafe { twai_node_delete(node) };
        return Err(format!("CANのコールバックを登録できない（{ret}）"));
    }
    let ret = unsafe { twai_node_enable(node) };
    if ret != ESP_OK {
        unsafe { twai_node_delete(node) };
        return Err(format!("CANを開始できない（{ret}）"));
    }
    // コントローラーが実際に受信専用で動いていることを、レジスタで確かめる。確かめられなければ止める
    // SAFETY: TWAIの mode レジスタ（32ビット）。開始後に1回読むだけで、書き込まない
    let mode_reg = unsafe { core::ptr::read_volatile(TWAI_MODE_REG as *const u32) };
    if !is_listen_only_running(mode_reg) {
        unsafe {
            twai_node_disable(node);
            twai_node_delete(node);
        }
        return Err(format!("CANが受信専用で動いていない（mode=0x{mode_reg:X}）。受信を止めた"));
    }
    log::info!("CAN: modeレジスタ=0x{mode_reg:X}（Listen-only、動作中、自己試験なし）");
    log::info!(
        "CAN: Listen-only、{}kbps、全ID受信、TXなし（RX=GPIO{RX_GPIO}）、エラッタ対策あり で受信を開始した",
        BITRATE / 1000
    );

    let node_addr = node as usize;
    let logging = tx.is_some();
    if logging {
        logger::producer_started();
    }
    let spawned = std::thread::Builder::new()
        .name("can_rx".into())
        .stack_size(8 * 1024)
        .spawn(move || receive_loop(node_addr as twai_node_handle_t, tx));
    if let Err(e) = spawned {
        if logging {
            logger::producer_finished();
        }
        unsafe {
            twai_node_disable(node);
            twai_node_delete(node);
        }
        return Err(format!("CANの受信スレッドを起動できない: {e}"));
    }
    Ok(())
}

fn receive_loop(_node: twai_node_handle_t, mut tx: Option<SyncSender<Msg>>) {
    let queue = RX_QUEUE.load(Ordering::Relaxed);
    let timeout = RECEIVE_TIMEOUT_MS * configTICK_RATE_HZ / 1000;
    let mut errors = CanErrorCounter::new(logger::now_us(), ERROR_REPORT_US);
    let mut received: u64 = 0;
    let mut logged: u64 = 0;
    let mut max_dlc: u16 = 0;
    // 受信は止めない（記録が止まっても、表示を続ける）。ノードは、電源が切れるまで使い続ける
    loop {
        // 記録が止まった（または書き込み側が終了した）ら、その時点でキューにあるフレーム（記録中に受信した分）を
        // ログへ渡してから、ログへの送り先を手放す。それ以降に受信したフレームは、表示だけに使う
        if tx.is_some() && logger::state() != logger::LogState::Recording {
            let mut item = RxItem::default();
            while unsafe { xQueueReceive(queue, &mut item as *mut RxItem as *mut c_void, 0) } == 1 {
                let f = CanFrame::from_raw(item.id, item.extended, item.remote, item.dlc, &item.data);
                apply(&decode(&f), &mut vehicle_state::lock(), item.t_us as u64 / 1000);
                received += 1;
                if let Some(t) = &tx {
                    logger::send(t, Msg::Can(item.t_us as u64, f));
                    logged += 1;
                }
            }
            finish_logging(&mut tx, &mut errors, logged);
        }
        let mut item = RxItem::default();
        let got = unsafe { xQueueReceive(queue, &mut item as *mut RxItem as *mut c_void, timeout) };
        if got == 1 {
            let f = CanFrame::from_raw(item.id, item.extended, item.remote, item.dlc, &item.data);
            // 復号の候補で、画面に出す値を更新する（候補の値。実車で照合するまで確定ではない）
            let d = decode(&f);
            apply(&d, &mut vehicle_state::lock(), item.t_us as u64 / 1000);
            received += 1;
            if received == 1 {
                log::info!("CAN: 最初のフレームを受信した（ID 0x{:X}）", f.id);
            }
            if item.dlc > 8 && item.dlc > max_dlc {
                log::warn!("CAN: DLCが8を超えるフレームを受信した（ID 0x{:X}、DLC {}）", f.id, item.dlc);
            }
            max_dlc = max_dlc.max(item.dlc);
            if let Some(t) = &tx {
                if logger::send(t, Msg::Can(item.t_us as u64, f)) {
                    logged += 1;
                } else {
                    finish_logging(&mut tx, &mut errors, logged);
                }
            }
        }
        move_isr_counts(&mut errors);
        if let Some(detail) = errors.take_report(logger::now_us()) {
            match &tx {
                Some(_) => {
                    if !report_error(tx.as_ref().unwrap(), &mut errors, detail) {
                        finish_logging(&mut tx, &mut errors, logged);
                    }
                }
                // 記録していないときは、デバッグログにだけ出す
                None => log::warn!("CAN: {detail}"),
            }
        }
    }
}

/// 記録が止まったときに、最後の報告のあとに数えた通知を渡し、ログへの送り先を手放す。
/// 書き込み側は、これ（`producer_finished`）を待ってからログを閉じる。
fn finish_logging(tx: &mut Option<SyncSender<Msg>>, errors: &mut CanErrorCounter, logged: u64) {
    let Some(t) = tx.take() else { return };
    move_isr_counts(errors);
    // 最後の報告は、次の機会がないため、書き込み側が受け取るまで少し送り直す
    if let Some(detail) = errors.take_pending() {
        send_final_report(&t, detail);
    }
    drop(t);
    logger::producer_finished();
    log::info!(
        "CAN: 記録への送信を止めた（記録へ送ったフレーム {logged} 件。あふれで捨てた分を含む）。受信と表示は続ける"
    );
}

/// 止めるときの最後のエラーの報告を、書き込み側が受け取るまで送り直す（最大で約200ms）。
fn send_final_report(tx: &SyncSender<Msg>, detail: String) {
    log::warn!("CAN: {detail}");
    for _ in 0..20 {
        let event = Msg::Event {
            t_us: logger::now_us(),
            kind: EventKind::CanError,
            utc: None,
            dropped: None,
            detail: detail.clone(),
        };
        match logger::try_send(tx, event) {
            logger::SendResult::Full => std::thread::sleep(std::time::Duration::from_millis(10)),
            logger::SendResult::Sent | logger::SendResult::Closed => return,
        }
    }
    log::warn!("CAN: 最後のエラーの報告を、ログに残せなかった");
}

/// 割り込みで数えた件数を、集計へ移す。受信キューのあふれで捨てたフレームは、ログの捨てた件数に加える
/// （補助ログの `QUEUE_OVERFLOW` に、件数として残る）。
fn move_isr_counts(errors: &mut CanErrorCounter) {
    let lost = ISR_RX_QUEUE_FULL.swap(0, Ordering::Relaxed);
    if lost > 0 {
        logger::add_dropped(lost);
    }
    for (counter, kind) in [
        (&ISR_BUS_ERRORS, CanErrorKind::BusError),
        (&ISR_ERROR_WARNING, CanErrorKind::ErrorWarning),
        (&ISR_ERROR_PASSIVE, CanErrorKind::ErrorPassive),
        (&ISR_BUS_OFF, CanErrorKind::BusOff),
    ] {
        let n = counter.swap(0, Ordering::Relaxed);
        if n > 0 {
            errors.add_count(kind, n);
        }
    }
}

/// エラーの報告を補助ログへ送る。キューが満杯で送れなければ、件数を戻して次の報告に含める。
/// 書き込み側が終了していれば `false`。
fn report_error(tx: &SyncSender<Msg>, errors: &mut CanErrorCounter, detail: String) -> bool {
    log::warn!("CAN: {detail}");
    let event = Msg::Event {
        t_us: logger::now_us(),
        kind: EventKind::CanError,
        utc: None,
        dropped: None,
        detail: detail.clone(),
    };
    match logger::try_send(tx, event) {
        logger::SendResult::Sent => true,
        logger::SendResult::Full => {
            errors.restore(&detail);
            true
        }
        logger::SendResult::Closed => false,
    }
}
