//! 画面とCANの受信スレッドで共有する車両データ（段階7の準備）。
//!
//! CANの受信スレッドが、復号した値を入れ（`shared::decode::apply`）、画面が、表示のたびに読む
//! （`VehicleData::snapshot`）。時刻は、どちらも起動からの経過時間 [ms]（`esp_timer`）で数える。

use esp_idf_svc::sys::esp_timer_get_time;
use shared::vehicle::VehicleData;
use std::sync::{Mutex, MutexGuard};

static VEHICLE: Mutex<VehicleData> = Mutex::new(VehicleData::new());

/// 起動からの経過時間 [ms]。
pub fn now_ms() -> u64 {
    (unsafe { esp_timer_get_time() } / 1000) as u64
}

/// 共有の車両データを使う。ほかのスレッドが使用中に異常終了していても、データを使い続ける
/// （表示を止めないため）。
pub fn lock() -> MutexGuard<'static, VehicleData> {
    VEHICLE.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
}
