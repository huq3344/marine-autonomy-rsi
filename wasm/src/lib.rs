//! Zero-dependency WASM NDJSON bridge for `marine_autonomy::lab::handle_message_state`.
//!
//! Preserves exact NDJSON request/response semantics of the TCP `lab_autopilot`
//! server: the host writes one UTF-8 JSON line into the input buffer and calls
//! `call_handle(in_len)`, then reads back one UTF-8 JSON response line from the
//! output buffer. No external crates, no WASI imports.

#![allow(static_mut_refs)]

use marine_autonomy::lab::{handle_message_state, LabServerState};

const IN_CAP: usize = 512 * 1024;
const OUT_CAP: usize = 1024 * 1024;

static mut IN_BUF: [u8; IN_CAP] = [0u8; IN_CAP];
static mut OUT_BUF: [u8; OUT_CAP] = [0u8; OUT_CAP];
static mut STATE: Option<LabServerState> = None;

fn state() -> &'static mut LabServerState {
    unsafe { STATE.get_or_insert_with(LabServerState::new) }
}

#[no_mangle]
pub extern "C" fn in_ptr() -> *mut u8 { unsafe { IN_BUF.as_mut_ptr() } }
#[no_mangle]
pub extern "C" fn in_cap() -> usize { IN_CAP }
#[no_mangle]
pub extern "C" fn out_ptr() -> *const u8 { unsafe { OUT_BUF.as_ptr() } }
#[no_mangle]
pub extern "C" fn out_cap() -> usize { OUT_CAP }

/// Reset internal server state to a fresh process-equivalent instance.
#[no_mangle]
pub extern "C" fn reset_server_state() {
    unsafe { STATE = Some(LabServerState::new()) };
}

/// Handle one NDJSON line (without trailing newline). Returns output byte length
/// (read from `out_ptr()`), or `usize::MAX` if input exceeds capacity.
#[no_mangle]
pub extern "C" fn call_handle(in_len: usize) -> usize {
    if in_len > IN_CAP { return usize::MAX; }
    let input = unsafe { std::str::from_utf8_unchecked(&IN_BUF[..in_len]) };
    let resp = handle_message_state(state(), input);
    let bytes = resp.as_bytes();
    let n = bytes.len().min(OUT_CAP);
    unsafe { OUT_BUF[..n].copy_from_slice(&bytes[..n]) };
    n
}
