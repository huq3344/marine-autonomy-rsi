//! Signed-off model package integrity check before loading:
//! manifest.txt (key=value lines: model_id, weights_file, weights_sha256, max_abs_weight) + weights binary file.
//! Refuses loading on missing manifest, hash mismatch (tampering/corruption) or out-of-bound non-finite weights.

use std::fs;
use std::path::Path;
use crate::sha256::{sha256_hex, digest_eq_const_time};

#[derive(Debug, Clone)]
pub struct ModelPackage {
    pub model_id: String,
    pub weights: Vec<f32>,
    pub weights_sha256: String,
    /// Verified exact bridge reset NDJSON request carrying trained policy (mode/z/cw/cost_scale/shield) + lab config + route.
    pub policy_reset_json: Option<String>,
    pub policy_reset_sha256: String,
}

#[derive(Debug, Clone, PartialEq)]
pub enum LoadError {
    Io(String),
    MissingField(String),
    BadHex(String),
    HashMismatch { expected: String, actual: String },
    NonFiniteOrOutOfBounds { index: usize },
    EmptyWeights,
}

pub fn sha256_hex_file(path: &Path) -> Result<String, LoadError> {
    let bytes = fs::read(path).map_err(|e| LoadError::Io(format!("{}: {}", path.display(), e)))?;
    Ok(sha256_hex(&bytes))
}

pub fn load_verified_model_package(dir: &Path, expected_model_id: Option<&str>) -> Result<ModelPackage, LoadError> {
    let manifest_path = dir.join("manifest.txt");
    let text = fs::read_to_string(&manifest_path).map_err(|e| LoadError::Io(format!("{}: {}", manifest_path.display(), e)))?;
    let mut model_id = None;
    let mut weights_file = None;
    let mut expected_sha = None;
    let mut max_abs = 10.0_f64;
    let mut reset_file: Option<String> = None;
    let mut reset_sha: Option<String> = None;
    for line in text.lines() {
        let l = line.trim();
        if l.is_empty() || l.starts_with('#') { continue; }
        let mut kv = l.splitn(2, '=');
        let k = kv.next().unwrap_or("").trim();
        let v = kv.next().unwrap_or("").trim();
        match k {
            "model_id" => model_id = Some(v.to_string()),
            "weights_file" => weights_file = Some(v.to_string()),
            "weights_sha256" => expected_sha = Some(v.to_string()),
            "max_abs_weight" => max_abs = v.parse().unwrap_or(10.0),
            "reset_file" => reset_file = Some(v.to_string()),
            "reset_sha256" => reset_sha = Some(v.to_string()),
            _ => {}
        }
    }
    let model_id = model_id.ok_or_else(|| LoadError::MissingField("model_id".into()))?;
    if let Some(want) = expected_model_id {
        if model_id != want { return Err(LoadError::MissingField(format!("model_id mismatch: got {} want {}", model_id, want))); }
    }
    let weights_file = weights_file.ok_or_else(|| LoadError::MissingField("weights_file".into()))?;
    let expected_sha = expected_sha.ok_or_else(|| LoadError::MissingField("weights_sha256".into()))?;
    if expected_sha.len() != 64 || !expected_sha.chars().all(|c| c.is_ascii_hexdigit()) {
        return Err(LoadError::BadHex(expected_sha));
    }
    let wpath = dir.join(&weights_file);
    let raw = fs::read(&wpath).map_err(|e| LoadError::Io(format!("{}: {}", wpath.display(), e)))?;
    let actual_sha = sha256_hex(&raw);
    if !digest_eq_const_time(&actual_sha, &expected_sha) {
        return Err(LoadError::HashMismatch { expected: expected_sha.to_lowercase(), actual: actual_sha });
    }
    if raw.len() % 4 != 0 || raw.is_empty() { return Err(LoadError::EmptyWeights); }
    let mut weights = Vec::with_capacity(raw.len() / 4);
    for (i, ch) in raw.chunks_exact(4).enumerate() {
        let val = f32::from_le_bytes([ch[0], ch[1], ch[2], ch[3]]);
        if !val.is_finite() || (val.abs() as f64) > max_abs { return Err(LoadError::NonFiniteOrOutOfBounds { index: i }); }
        weights.push(val);
    }
    // Optional policy reset route/config block is also hash-verified before closed loop is allowed.
    let (policy_reset_json, policy_reset_sha256) = match (reset_file, reset_sha) {
        (Some(rf), Some(rs)) => {
            if rs.len() != 64 || !rs.chars().all(|c| c.is_ascii_hexdigit()) { return Err(LoadError::BadHex(rs)); }
            let rb = fs::read(dir.join(&rf)).map_err(|e| LoadError::Io(format!("{}: {}", rf, e)))?;
            let rsha = sha256_hex(&rb);
            if !digest_eq_const_time(&rsha, &rs) {
                return Err(LoadError::HashMismatch { expected: rs.to_lowercase(), actual: rsha });
            }
            let s = String::from_utf8(rb).map_err(|_| LoadError::MissingField("reset_not_utf8".into()))?;
            (Some(s), rsha)
        }
        (None, None) => (None, String::new()),
        _ => return Err(LoadError::MissingField("reset_file_and_reset_sha256_must_appear_together".into())),
    };
    Ok(ModelPackage { model_id, weights, weights_sha256: actual_sha, policy_reset_json, policy_reset_sha256 })
}

pub fn write_model_package(dir: &Path, model_id: &str, weights: &[f32]) -> Result<(), String> {
    fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    let mut raw = Vec::with_capacity(weights.len() * 4);
    for w in weights { raw.extend_from_slice(&w.to_le_bytes()); }
    let hash = sha256_hex(&raw);
    fs::write(dir.join("weights.bin"), &raw).map_err(|e| e.to_string())?;
    let manifest = format!("model_id={}\nweights_file=weights.bin\nweights_sha256={}\nmax_abs_weight=10.0\n", model_id, hash);
    fs::write(dir.join("manifest.txt"), manifest).map_err(|e| e.to_string())
}

/// Write a deployable trained-policy package: bridge_reset.json holds the exact PolicyBridge reset
/// request (policy block with mode/z/cw/shield params + full lab config + route + V6 perception).
pub fn write_policy_model_package(dir: &Path, model_id: &str, weights: &[f32], reset_json: &str) -> Result<(), String> {
    write_model_package(dir, model_id, weights)?;
    let rbytes = reset_json.as_bytes();
    let rsha = sha256_hex(rbytes);
    fs::write(dir.join("bridge_reset.json"), rbytes).map_err(|e| e.to_string())?;
    let wsha = load_verified_wsha_only(dir)?;
    let manifest = format!(
        "model_id={}\nweights_file=weights.bin\nweights_sha256={}\nmax_abs_weight=10.0\nreset_file=bridge_reset.json\nreset_sha256={}\n",
        model_id, wsha, rsha
    );
    fs::write(dir.join("manifest.txt"), manifest).map_err(|e| e.to_string())
}

fn load_verified_wsha_only(dir: &Path) -> Result<String, String> {
    let b = fs::read(dir.join("weights.bin")).map_err(|e| e.to_string())?;
    Ok(sha256_hex(&b))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn hash_gate_blocks_single_byte_tamper() {
        let base = std::env::temp_dir().join(format!("rsi_mp_test_{}", std::process::id()));
        let _ = fs::remove_dir_all(&base);
        write_model_package(&base, "policy_v6_test", &[0.1, -0.2, 0.3, 0.4]).unwrap();
        let ok = load_verified_model_package(&base, Some("policy_v6_test"));
        assert!(ok.is_ok());
        let mut bytes = fs::read(base.join("weights.bin")).unwrap();
        bytes[5] ^= 0x01;
        fs::write(base.join("weights.bin"), &bytes).unwrap();
        let bad = load_verified_model_package(&base, Some("policy_v6_test"));
        assert!(matches!(bad, Err(LoadError::HashMismatch { .. })), "{:?}", bad);
        let _ = fs::remove_dir_all(&base);
    }

    #[test]
    fn policy_reset_block_tamper_is_rejected() {
        let base = std::env::temp_dir().join(format!("rsi_mp_policy_test_{}", std::process::id()));
        let _ = fs::remove_dir_all(&base);
        let rj = "{\"type\":\"reset\",\"policy\":{\"enabled\":true,\"mode\":0,\"cw\":[0,0,0]}}";
        write_policy_model_package(&base, "pol_pkg", &[1.0, 2.0], rj).unwrap();
        let loaded = load_verified_model_package(&base, Some("pol_pkg")).unwrap();
        assert_eq!(loaded.policy_reset_json.as_deref(), Some(rj));
        let mut b = fs::read(base.join("bridge_reset.json")).unwrap();
        let pos = b.len() - 3;
        b[pos] ^= 0x01;
        fs::write(base.join("bridge_reset.json"), &b).unwrap();
        let bad = load_verified_model_package(&base, Some("pol_pkg"));
        assert!(matches!(bad, Err(LoadError::HashMismatch { .. })), "{:?}", bad);
        let _ = fs::remove_dir_all(&base);
    }
}
