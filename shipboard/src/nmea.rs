//! NMEA 0183 / IEC 61162-1 sentence framing, XOR checksum validation, RMC/HDT parsing and proprietary command encoding.

#[derive(Debug, Clone, PartialEq)]
pub struct OwnShipNav {
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub sog_ms: f64,
    pub cog_deg: f64,
    pub heading_deg: f64,
    pub gnss_valid: bool,
}

pub fn nmea_checksum(body: &str) -> u8 {
    body.as_bytes().iter().fold(0u8, |acc, b| acc ^ b)
}

/// Wrap a sentence body (without leading '$' or trailing checksum) into "$BODY*HH".
pub fn wrap_sentence(body: &str) -> String { format!("${}*{:02X}", body, nmea_checksum(body)) }

/// Validate framing ($ or ! start, exactly one '*', 2 hex checksum digits, checksum match, no stray CR/LF inside body).
pub fn validate_sentence(line: &str) -> bool {
    let s = line.trim_end_matches(['\r', '\n']);
    if s.len() < 7 { return false; }
    if !(s.starts_with('$') || s.starts_with('!')) { return false; }
    let star = match s.rfind('*') { Some(i) if i > 1 && s.len() - i == 3 => i, _ => return false };
    if s[..star].contains('*') { return false; }
    let body = &s[1..star];
    if body.contains('\r') || body.contains('\n') { return false; }
    let hex = &s[star + 1..];
    match u8::from_str_radix(hex, 16) { Ok(want) => nmea_checksum(body) == want, Err(_) => false }
}

pub fn parse_rmc(s: &str) -> Option<(f64, f64, f64, f64, bool)> {
    if !validate_sentence(s) { return None; }
    let body = s.trim().split('*').next()?;
    let f: Vec<&str> = body[1..].split(',').collect();
    if f.len() < 8 || !f[0].ends_with("RMC") { return None; }
    let status_ok = f[2] == "A";
    let lat = parse_dm_latlon(f[3], f[4], true)?;
    let lon = parse_dm_latlon(f[5], f[6], false)?;
    let sog_kn: f64 = f[7].parse().ok()?;
    let cog: f64 = f.get(8)?.parse().unwrap_or(0.0);
    Some((lat, lon, sog_kn * 0.514444, norm_deg(cog), status_ok))
}

pub fn parse_hdt(s: &str) -> Option<f64> {
    if !validate_sentence(s) { return None; }
    let body = s.trim().split('*').next()?;
    let f: Vec<&str> = body[1..].split(',').collect();
    if f.len() < 3 || !f[0].ends_with("HDT") || f[2] != "T" { return None; }
    f[1].parse::<f64>().ok().map(norm_deg)
}

/// NMEA 0183 RSA (Rudder Sensor Angle): $--RSA,angle_deg,status*HH; positive = starboard.
pub fn encode_rsa(rudder_deg: f64, status_ok: bool) -> String {
    wrap_sentence(&format!("PMRSA,{:.2},{}", rudder_deg.clamp(-45.0, 45.0), if status_ok { "A" } else { "V" }))
}

pub fn parse_rsa(s: &str) -> Option<f64> {
    if !validate_sentence(s) { return None; }
    let body = s.trim().split('*').next()?;
    let f: Vec<&str> = body[1..].split(',').collect();
    if f.len() < 3 || !f[0].ends_with("RSA") || f[2] != "A" { return None; }
    let v: f64 = f[1].parse().ok()?;
    if !v.is_finite() || v.abs() > 60.0 { return None; }
    Some(v)
}

fn parse_dm_latlon(dm: &str, hemi: &str, is_lat: bool) -> Option<f64> {
    if dm.len() < 7 { return None; }
    let split_at = if is_lat { 2 } else { 3 };
    let deg: f64 = dm[..split_at].parse().ok()?;
    let min: f64 = dm[split_at..].parse().ok()?;
    let mut v = deg + min / 60.0;
    if hemi == "S" || hemi == "W" { v = -v; } else if hemi != "N" && hemi != "E" { return None; }
    Some(v)
}

pub fn norm_deg(d: f64) -> f64 { ((d % 360.0) + 360.0) % 360.0 }

pub fn wrap_pi_deg(d: f64) -> f64 { let x = norm_deg(d); if x > 180.0 { x - 360.0 } else { x } }

fn fmt_lat_dm(lat: f64) -> (String, &'static str) {
    let ns = if lat >= 0.0 { "N" } else { "S" };
    let a = lat.abs();
    let deg = a.floor() as u32;
    let min = (a - deg as f64) * 60.0;
    (format!("{:02}{:07.4}", deg, min), ns)
}

fn fmt_lon_dm(lon: f64) -> (String, &'static str) {
    let ew = if lon >= 0.0 { "E" } else { "W" };
    let a = lon.abs();
    let deg = a.floor() as u32;
    let min = (a - deg as f64) * 60.0;
    (format!("{:03}{:07.4}", deg, min), ew)
}

pub fn encode_own_nmea(lat: f64, lon: f64, sog_ms: f64, cog_deg: f64, heading_deg: f64) -> Vec<String> {
    let (la, ns) = fmt_lat_dm(lat);
    let (lo, ew) = fmt_lon_dm(lon);
    let st = if lat.is_finite() && lon.is_finite() { "A" } else { "V" };
    // Field positions: 0=GPRMC 1=time 2=status 3=lat 4=N/S 5=lon 6=E/W 7=sog_kn 8=cog
    let rmc_clean = format!("GPRMC,120000.00,{},{},{},{},{},{:.2},{:.2},120126,", st, la, ns, lo, ew, sog_ms.max(0.0) / 0.514444, norm_deg(cog_deg));
    let hdt = wrap_sentence(&format!("GPHDT,{:.2},T", norm_deg(heading_deg)));
    vec![wrap_sentence(&rmc_clean), hdt]
}

/// Proprietary RSI shipboard actuator command sentence: $PMRSI,rudder_deg,thrust_pct,mode,seq*HH
/// mode: 0=normal closed-loop, 1=watchdog emergency stop, 2=degraded/manual supervision hold
pub fn encode_actuator_cmd(rudder_deg: f64, thrust_pct: f64, mode: u8, seq: u64) -> String {
    wrap_sentence(&format!("PMRSI,{:.2},{:.2},{},{}", rudder_deg.clamp(-35.0, 35.0), thrust_pct.clamp(0.0, 100.0), mode, seq))
}

#[derive(Debug, Clone, PartialEq)]
pub struct ActuatorCmd { pub rudder_deg: f64, pub thrust_pct: f64, pub mode: u8, pub seq: u64 }

pub fn parse_actuator_cmd(s: &str) -> Option<ActuatorCmd> {
    if !validate_sentence(s) { return None; }
    let body = s.trim().split('*').next()?;
    let f: Vec<&str> = body[1..].split(',').collect();
    if f.len() < 5 || f[0] != "PMRSI" { return None; }
    Some(ActuatorCmd { rudder_deg: f[1].parse().ok()?, thrust_pct: f[2].parse().ok()?, mode: f[3].parse().ok()?, seq: f[4].parse().ok()? })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn checksum_and_validation() {
        let s = wrap_sentence("GPHDT,123.45,T");
        assert!(validate_sentence(&s));
        assert!(validate_sentence(&format!("{}\r\n", s)));
        let bad = s.replace("123.45", "123.46");
        assert!(!validate_sentence(&bad));
        let rmc = encode_own_nmea(30.12345, 122.54321, 5.0, 90.0, 91.0);
        for l in &rmc { assert!(validate_sentence(l), "{}", l); }
        let (la, lo, sog, cog, ok) = parse_rmc(&rmc[0]).unwrap();
        assert!(ok && (la - 30.12345).abs() < 1e-4 && (lo - 122.54321).abs() < 1e-4 && (sog - 5.0).abs() < 0.01 && (cog - 90.0).abs() < 1e-6);
        assert!((parse_hdt(&rmc[1]).unwrap() - 91.0).abs() < 1e-6);
    }
    #[test]
    fn actuator_roundtrip() {
        let c = encode_actuator_cmd(-12.34, 56.7, 0, 99);
        let p = parse_actuator_cmd(&c).unwrap();
        assert!((p.rudder_deg - -12.34).abs() < 1e-6 && (p.thrust_pct - 56.7).abs() < 1e-6 && p.mode == 0 && p.seq == 99);
    }
    #[test]
    fn rsa_rudder_feedback_roundtrip_and_reject_bad() {
        let s = encode_rsa(-18.25, true);
        assert!(validate_sentence(&s), "{}", s);
        assert!((parse_rsa(&s).unwrap() - -18.25).abs() < 1e-6);
        assert!(parse_rsa(&encode_rsa(12.0, false)).is_none());
        assert!(parse_rsa("$PMRSA,12.00,A*00").is_none());
    }
}
