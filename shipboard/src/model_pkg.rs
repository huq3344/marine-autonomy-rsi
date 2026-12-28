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
    Ok(ModelPackage { model_id, weights, weights_sha256: actual_sha })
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
}
