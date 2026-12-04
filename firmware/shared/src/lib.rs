//! CANメーターの共通ロジック。
//!
//! ESP-IDF・LVGLなどのハードウェア依存を持たない。`firmware/main`・`firmware/gps` から使い、
//! Macのホストで `cargo test` により検証する。

pub mod can;
pub mod can_errors;
pub mod decode;
pub mod demo;
pub mod latency;
pub mod log_format;
pub mod log_policy;
pub mod meter;
pub mod overflow;
pub mod reading;
pub mod shift_notice;
pub mod vehicle;
