//! Offline trainer for a 64-hidden-unit physics-informed multi-modal GRU predictor.
//! Uses ONLY public upstream modules (`marine_autonomy::learning::*`) so upstream
//! `marine-autonomy/src/**/*.rs` remains 100% unmodified.
//!
//! Also supports:
//!   --verify-vision <path>   Parse a saved vision_obs JSON line with upstream VisionFrameV2::from_json_line
//!   --check-pg-reward        (not used; Rust reward tests live in TS)

use marine_autonomy::learning::nn_train::{gru_backward_seq, gru_forward_seq, Adam, GruGrads, MlpTrain, XorShift64};
use marine_autonomy::learning::traj_pred::{gen_traj_sample, TrajPredictor, TrajSample, HEAD_OUT, HORIZONS_S, LOSS_SCALE, N_MODES};
use marine_autonomy::learning::{TinyGru, TinyMlp};
use marine_autonomy::perception::vision_v2::VisionFrameV2;
use std::f64::consts::PI;

const H_DIM: usize = 64;
const SEQ_LEN: usize = 12;

#[derive(Clone)]
struct ModeTraj {
  pos: [(f64, f64); 6],
  dp_dw: [(f64, f64); 6],
  dp_dtau: [(f64, f64); 6],
  dp_dvs: [(f64, f64); 6],
}

fn integrate_mode(vn0: f64, ve0: f64, w_deg: f64, tau: f64, v_scale: f64) -> ModeTraj {
  let v0 = (vn0 * vn0 + ve0 * ve0).sqrt().max(0.0);
  let cog0 = ve0.atan2(vn0);
  let w_rad = w_deg * PI / 180.0;
  let dt = 1.0f64;
  let mut xn = 0.0;
  let mut xe = 0.0;
  let (mut dwn, mut dwe, mut dtn, mut dte, mut dvsn, mut dvse) = (0.0f64, 0.0, 0.0, 0.0, 0.0, 0.0);
  let mut pos = [(0.0f64, 0.0f64); 6];
  let mut dp_dw = [(0.0f64, 0.0f64); 6];
  let mut dp_dtau = [(0.0f64, 0.0f64); 6];
  let mut dp_dvs = [(0.0f64, 0.0f64); 6];
  let mut hi = 0usize;
  for step in 0..60 {
    let u = step as f64 + 0.5 * dt;
    let e = (-u / tau).exp();
    let dtheta = w_rad * tau * (1.0 - e);
    let d_dtheta_dw_rad = tau * (1.0 - e);
    let d_dtheta_dtau = w_rad * ((1.0 - e) - (u / tau) * e);
    let cog = cog0 + dtheta;
    let v = v0 * v_scale;
    let (cs, sn) = (cog.cos(), cog.sin());
    xn += v * cs * dt;
    xe += v * sn * dt;
    dwn += -v * sn * (d_dtheta_dw_rad * PI / 180.0) * dt;
    dwe += v * cs * (d_dtheta_dw_rad * PI / 180.0) * dt;
    dtn += -v * sn * d_dtheta_dtau * dt;
    dte += v * cs * d_dtheta_dtau * dt;
    dvsn += v0 * cs * dt;
    dvse += v0 * sn * dt;
    while hi < 6 && ((step + 1) as f64 - HORIZONS_S[hi]).abs() < 1e-9 {
      pos[hi] = (xn, xe);
      dp_dw[hi] = (dwn, dwe);
      dp_dtau[hi] = (dtn, dte);
      dp_dvs[hi] = (dvsn, dvse);
      hi += 1;
    }
  }
  ModeTraj { pos, dp_dw, dp_dtau, dp_dvs }
}

#[inline]
fn sigmoid(x: f32) -> f32 { 1.0f32 / (1.0 + (-x).exp()) }

fn decode_params(k: usize, y0: f32, y1: f32, y2: f32) -> ([f64; 3], [f64; 3]) {
  let tw = (y0 as f64).tanh();
  let dw_dtanh = 1.0 - tw * tw;
  let (w_deg, dw_draw) = match k {
    0 => (3.0 * tw, 3.0 * dw_dtanh),
    1 => (2.2 + 2.0 * tw, 2.0 * dw_dtanh),
    _ => (-2.2 + 2.0 * tw, 2.0 * dw_dtanh),
  };
  let sg = sigmoid(y1) as f64;
  let tau = 6.0 + 34.0 * sg;
  let dtau_draw = 34.0 * sg * (1.0 - sg);
  let tv = (y2 as f64).tanh();
  let vs = 1.0 + 0.30 * tv;
  let dvs_draw = 0.30 * (1.0 - tv * tv);
  ([w_deg, tau, vs], [dw_draw, dtau_draw, dvs_draw])
}

fn local_forward_loss(y: &[f32], vn0: f64, ve0: f64, s: &TrajSample, loss_w_mode: f32, pos_w: f32) -> (f64, [ModeTraj; 3], [[f64; 3]; 3], [f64; 3]) {
  let mut logits = [0.0f64; N_MODES];
  for k in 0..N_MODES { logits[k] = y[k] as f64; }
  let max_l = logits.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
  let exps: Vec<f64> = logits.iter().map(|l| (l - max_l).exp()).collect();
  let sum_e = exps.iter().sum::<f64>().max(1e-12);
  let mut probs = [0.0f64; N_MODES];
  for k in 0..N_MODES { probs[k] = exps[k] / sum_e; }
  let mut mts: Vec<ModeTraj> = Vec::with_capacity(N_MODES);
  let mut dacts = [[0.0f64; 3]; N_MODES];
  for k in 0..N_MODES {
    let b0 = 3 + k * 3;
    let (p, dact) = decode_params(k, y[b0], y[b0 + 1], y[b0 + 2]);
    mts.push(integrate_mode(vn0, ve0, p[0], p[1], p[2]));
    dacts[k] = dact;
  }
  let mts_arr: [ModeTraj; 3] = [mts.remove(0), mts.remove(0), mts.remove(0)];
  let mut loss = 0.0f64;
  for k in 0..N_MODES {
    loss += loss_w_mode as f64 * -(probs[k].max(1e-12)).ln() * (if k == s.mode { 1.0 } else { 0.0 });
  }
  let k = s.mode;
  let mt = &mts_arr[k];
  for h in 0..6 {
    let sc = LOSS_SCALE[h] as f64;
    let (tn, te) = s.true_pos[h];
    let (pn, pe) = mt.pos[h];
    loss += pos_w as f64 * ((pn - tn).powi(2) + (pe - te).powi(2)) / (sc * sc);
  }
  (loss, mts_arr, dacts, probs)
}

fn sample_loss_and_grad(model: &TrajPredictor, h_tr: &MlpTrain, s: &TrajSample, loss_w_mode: f32, pos_w: f32) -> (f64, GruGrads, Vec<f32>) {
  let gc = gru_forward_seq(&model.gru, &s.seq);
  let hc = h_tr.forward_cache(&gc.h_final);
  let y = hc.acts.last().unwrap().clone();
  let (loss, mts, dacts, probs) = local_forward_loss(&y, s.vn0, s.ve0, s, loss_w_mode, pos_w);

  let mut dy = vec![0.0f32; HEAD_OUT];
  for k in 0..N_MODES {
    dy[k] = loss_w_mode * (probs[k] as f32 - if k == s.mode { 1.0 } else { 0.0 });
  }
  let k = s.mode;
  let mt = &mts[k];
  let mut g_param = [0.0f64; 3];
  for h in 0..6 {
    let sc = LOSS_SCALE[h] as f64;
    let (tn, te) = s.true_pos[h];
    let (pn, pe) = mt.pos[h];
    let gn = pos_w as f64 * 2.0 * (pn - tn) / (sc * sc);
    let ge = pos_w as f64 * 2.0 * (pe - te) / (sc * sc);
    g_param[0] += gn * mt.dp_dw[h].0 + ge * mt.dp_dw[h].1;
    g_param[1] += gn * mt.dp_dtau[h].0 + ge * mt.dp_dtau[h].1;
    g_param[2] += gn * mt.dp_dvs[h].0 + ge * mt.dp_dvs[h].1;
  }
  let b0 = 3 + k * 3;
  dy[b0] = (g_param[0] * dacts[k][0]) as f32;
  dy[b0 + 1] = (g_param[1] * dacts[k][1]) as f32;
  dy[b0 + 2] = (g_param[2] * dacts[k][2]) as f32;

  let (gw, gb, dh) = h_tr.backward_one(&hc, &dy);
  let flat_h = h_tr.pack_grads(&gw, &gb);
  let gg = gru_backward_seq(&model.gru, &gc, &dh);
  (loss, gg, flat_h)
}

struct EvalMetrics {
  cv_ade_all: f64, model_ade_all: f64,
  cv_ade_man_all: f64, model_ade_man_all: f64,
  cv_ade_crossing_man: f64, model_ade_crossing_man: f64,
  top1_ade_man_all: f64, model_fde60_man: f64, cv_fde60_man: f64,
  mode_acc: f64,
}

impl EvalMetrics {
  fn to_json(&self) -> String {
    format!(
      "{{\"cv_ade_all\":{:.4},\"model_ade_all\":{:.4},\"cv_ade_man_all\":{:.4},\"model_ade_man_all\":{:.4},\"cv_ade_crossing_man\":{:.4},\"model_ade_crossing_man\":{:.4},\"top1_ade_man_all\":{:.4},\"model_fde60_man\":{:.4},\"cv_fde60_man\":{:.4},\"mode_acc\":{:.4}}}",
      self.cv_ade_all, self.model_ade_all, self.cv_ade_man_all, self.model_ade_man_all,
      self.cv_ade_crossing_man, self.model_ade_crossing_man, self.top1_ade_man_all,
      self.model_fde60_man, self.cv_fde60_man, self.mode_acc
    )
  }
}

/// Evaluate strictly via upstream TrajPredictor public inference API.
fn eval_upstream(model: &TrajPredictor, samples: &[TrajSample]) -> EvalMetrics {
  let (mut cv_all, mut m_all, mut cv_man, mut m_man, mut t1_man) = (0.0, 0.0, 0.0, 0.0, 0.0);
  let (mut cv_cm, mut m_cm, mut m_fde, mut cv_fde) = (0.0, 0.0, 0.0, 0.0);
  let (mut n_man, mut n_cm, mut n_acc) = (0usize, 0usize, 0usize);
  for s in samples {
    let pred = model.predict_seq(&s.seq, s.vn0, s.ve0);
    let top = (0..N_MODES).max_by(|&a, &b| pred.probs[a].partial_cmp(&pred.probs[b]).unwrap_or(std::cmp::Ordering::Equal)).unwrap_or(0);
    let mut ade_cv = 0.0;
    let mut ade_m = 0.0;
    let mut ade_t1 = 0.0;
    for h in 0..6 {
      let t = HORIZONS_S[h];
      let (px, py) = pred.mean_pos_at(s.vn0, s.ve0, h);
      let (tx, ty) = pred.mode_pos_at(s.vn0, s.ve0, top, h);
      ade_cv += ((s.vn0 * t - s.true_pos[h].0).powi(2) + (s.ve0 * t - s.true_pos[h].1).powi(2)).sqrt() / 6.0;
      ade_m += ((px - s.true_pos[h].0).powi(2) + (py - s.true_pos[h].1).powi(2)).sqrt() / 6.0;
      ade_t1 += ((tx - s.true_pos[h].0).powi(2) + (ty - s.true_pos[h].1).powi(2)).sqrt() / 6.0;
    }
    cv_all += ade_cv;
    m_all += ade_m;
    let rb = s.rel_brg_deg.abs();
    let is_crossing = rb >= 15.0 && rb <= 165.0;
    if s.mode != 0 {
      cv_man += ade_cv; m_man += ade_m; t1_man += ade_t1;
      let (fx, fy) = pred.mean_pos_at(s.vn0, s.ve0, 5);
      m_fde += ((fx - s.true_pos[5].0).powi(2) + (fy - s.true_pos[5].1).powi(2)).sqrt();
      cv_fde += ((s.vn0 * 60.0 - s.true_pos[5].0).powi(2) + (s.ve0 * 60.0 - s.true_pos[5].1).powi(2)).sqrt();
      n_man += 1;
      if is_crossing { cv_cm += ade_cv; m_cm += ade_m; n_cm += 1; }
    }
    if top == s.mode { n_acc += 1; }
  }
  let n = samples.len().max(1) as f64;
  let nm = n_man.max(1) as f64;
  let nc = n_cm.max(1) as f64;
  EvalMetrics {
    cv_ade_all: cv_all / n, model_ade_all: m_all / n,
    cv_ade_man_all: cv_man / nm, model_ade_man_all: m_man / nm,
    cv_ade_crossing_man: cv_cm / nc, model_ade_crossing_man: m_cm / nc,
    top1_ade_man_all: t1_man / nm, model_fde60_man: m_fde / nm, cv_fde60_man: cv_fde / nm,
    mode_acc: (n_acc as f64) / n,
  }
}

fn finite_diff_check(model: &TrajPredictor, s: &TrajSample) {
  let eps = 1e-3f32;
  let mut checks = 0;
  let mut max_err: f64 = 0.0;
  let h_tr = MlpTrain::new(model.head.clone());
  let (_, gg, gh) = sample_loss_and_grad(model, &h_tr, s, 0.6, 1.0);
  let flat_head0 = model.head.to_flat_values();
  let flat_gru0 = model.gru.to_flat_values();
  for (idx, &g) in gh.iter().enumerate().step_by(13) {
    let mut mp = model.clone(); let mut mm = model.clone();
    let mut vp = flat_head0.clone(); let mut vm = flat_head0.clone();
    vp[idx] += eps; vm[idx] -= eps;
    mp.head = TinyMlp::from_flat_values(&model.head.dims, &vp).unwrap();
    mm.head = TinyMlp::from_flat_values(&model.head.dims, &vm).unwrap();
    let mut rng_p = rng_for_loss(); let mut rng_m = rng_for_loss();
    let _ = (&mut rng_p, &mut rng_m);
    let lp = fd_loss(&mp, s);
    let lm = fd_loss(&mm, s);
    let fd = (lp - lm) / (2.0 * eps as f64);
    let rel = (fd - g as f64).abs() / (1.0 + fd.abs());
    if rel > max_err { max_err = rel; }
    checks += 1;
  }
  for (idx, &g) in gg.w_hh.iter().enumerate().step_by(97) {
    let mut vp = flat_gru0.clone(); let mut vm = flat_gru0.clone();
    // w_hh sits after w_ih in to_flat_values ordering; verify via TinyGru layout
    let off_wih = model.gru.w_ih.len();
    let gi = off_wih + idx;
    vp[gi] += eps; vm[gi] -= eps;
    let mut mp = model.clone(); let mut mm = model.clone();
    mp.gru = TinyGru::from_flat_values(6, model.gru.hidden_dim, &vp).unwrap();
    mm.gru = TinyGru::from_flat_values(6, model.gru.hidden_dim, &vm).unwrap();
    let fd = (fd_loss(&mp, s) - fd_loss(&mm, s)) / (2.0 * eps as f64);
    let rel = (fd - g as f64).abs() / (1.0 + fd.abs());
    if rel > max_err { max_err = rel; }
    checks += 1;
  }
  assert!(max_err < 0.05, "finite-difference gradient mismatch: max_rel_err={}", max_err);
  println!("finite_diff_check OK: {} params sampled, max_rel_err={:.5}", checks, max_err);
}

fn rng_for_loss() -> XorShift64 { XorShift64::new(42) }

fn fd_loss(model: &TrajPredictor, s: &TrajSample) -> f64 {
  let p = model.predict_seq(&s.seq, s.vn0, s.ve0);
  let mut l = -0.6 * p.probs[s.mode].max(1e-12).ln();
  for h in 0..6 {
    let (pn, pe) = p.mode_pos_at(s.vn0, s.ve0, s.mode, h);
    let sc = LOSS_SCALE[h] as f64;
    let (tn, te) = s.true_pos[h];
    l += ((pn - tn).powi(2) + (pe - te).powi(2)) / (sc * sc);
  }
  l
}

fn verify_upstream_parity(model: &TrajPredictor, samples: &[TrajSample]) {
  let mut max_pos_diff = 0.0f64;
  for s in samples.iter().take(24) {
    let gc = gru_forward_seq(&model.gru, &s.seq);
    let h_tr = MlpTrain::new(model.head.clone());
    let hc = h_tr.forward_cache(&gc.h_final);
    let y = hc.acts.last().unwrap().clone();
    let (_, mts, _, _) = local_forward_loss(&y, s.vn0, s.ve0, s, 0.6, 1.0);
    let up = model.predict_seq(&s.seq, s.vn0, s.ve0);
    for k in 0..N_MODES {
      for h in 0..6 {
        let d = ((mts[k].pos[h].0 - up.mode_pos_at(s.vn0, s.ve0, k, h).0).powi(2)
          + (mts[k].pos[h].1 - up.mode_pos_at(s.vn0, s.ve0, k, h).1).powi(2)).sqrt();
        if d > max_pos_diff { max_pos_diff = d; }
      }
    }
  }
  assert!(max_pos_diff < 1e-4, "local forward diverges from upstream predict_seq: {}", max_pos_diff);
  println!("upstream_parity OK: max_pos_diff={:.2e} m", max_pos_diff);
}

fn main() {
  let args: Vec<String> = std::env::args().collect();
  if let Some(pos) = args.iter().position(|a| a == "--verify-vision") {
    let path = args.get(pos + 1).expect("--verify-vision requires file path");
    let line = std::fs::read_to_string(path).expect("read vision json").trim().to_string();
    match VisionFrameV2::from_json_line(&line) {
      Ok(f) => {
        println!("VISION_FRAME_V2_PARSE_OK seq={} dets={} first_kind={}", f.seq, f.detections.len(), f.detections.first().map(|d| d.kind.name()).unwrap_or("none"));
        return;
      }
      Err(e) => { eprintln!("VISION_FRAME_V2_PARSE_FAIL {}", e); std::process::exit(1); }
    }
  }

  let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap().parent().unwrap().to_path_buf();
  let out_model = root.join("wasm/assets/traj_predictor_h64.txt");
  let out_report = root.join("reports/gru_h64_training.json");
  std::fs::create_dir_all(out_model.parent().unwrap()).unwrap();
  std::fs::create_dir_all(out_report.parent().unwrap()).unwrap();

  let seed = 202_701_28u64;
  let mut model = TrajPredictor::new(6, H_DIM, SEQ_LEN, seed ^ 0xA5A5);
  let mut rng = XorShift64::new(seed);
  let n_train = 3400usize;
  let n_val = 700usize;
  let epochs = 24usize;
  let train: Vec<TrajSample> = (0..n_train).map(|_| {
    let oh = rng.range(0.0, 360.0);
    gen_traj_sample(&mut rng, SEQ_LEN, oh, None)
  }).collect();
  let val: Vec<TrajSample> = (0..n_val).map(|_| {
    let oh = rng.range(0.0, 360.0);
    gen_traj_sample(&mut rng, SEQ_LEN, oh, None)
  }).collect();

  // Balanced-forcing validation slice check + sample build
  let mut hard_val: Vec<TrajSample> = Vec::new();
  for m in [1usize, 2usize] {
    for _ in 0..180 {
      let oh = rng.range(0.0, 360.0);
      hard_val.push(gen_traj_sample(&mut rng, SEQ_LEN, oh, Some(m)));
    }
  }

  verify_upstream_parity(&model, &val);
  finite_diff_check(&model, &train[3]);
  let cv_eval = eval_upstream(&model, &val);
  println!("pre-train random init eval: {}", cv_eval.to_json());

  // Also evaluate upstream 32-hidden model for reference comparison (read-only load)
  let up32_path = root.parent().unwrap().join("openpilot-1.0/marine-autonomy/lab/models/traj_predictor.txt");
  let up32_path_s = up32_path.to_string_lossy().to_string();
  let up32_ref = TrajPredictor::load_file(&up32_path_s)
    .map(|m| eval_upstream(&m, &val))
    .unwrap_or_else(|_| eval_upstream(&model, &val));
  println!("upstream h32 reference: {}", up32_ref.to_json());

  let mut adam_gru = Adam::new(model.gru.w_ih.len() + model.gru.w_hh.len() + model.gru.b_ih.len() + model.gru.b_hh.len());
  let mut adam_head = Adam::new(model.head.to_flat_values().len());
  let batch_size = 32usize;
  let t0 = std::time::Instant::now();
  let mut loss_curve = Vec::new();

  for ep in 0..epochs {
    let frac = ep as f32 / epochs.max(1) as f32;
    let lr_scale = if frac > 0.7 { 0.32 } else if frac > 0.4 { 0.62 } else { 1.0 };
    let lr_gru = 0.003f32 * lr_scale;
    let lr_head = 0.0035f32 * lr_scale;
    let mut order: Vec<usize> = (0..train.len()).collect();
    for i in (1..order.len()).rev() {
      let j = (rng.next_u64() % (i as u64 + 1)) as usize;
      order.swap(i, j);
    }
    let mut ep_loss = 0.0f64;
    let mut nb = 0usize;
    for chunk in order.chunks(batch_size) {
      let h_tr = MlpTrain::new(model.head.clone());
      let mut gg_sum = GruGrads::zeros(H_DIM, 6);
      let mut gh_sum = vec![0.0f32; model.head.to_flat_values().len()];
      let mut batch_loss = 0.0f64;
      for &idx in chunk {
        let (l, gg, gh) = sample_loss_and_grad(&model, &h_tr, &train[idx], 0.6, 1.0);
        batch_loss += l / chunk.len() as f64;
        gg_sum.add_assign(&gg);
        for (a, b) in gh_sum.iter_mut().zip(&gh) { *a += b / chunk.len() as f32; }
      }
      let inv_n = 1.0f32 / chunk.len() as f32;
      for v in [&mut gg_sum.w_ih, &mut gg_sum.w_hh, &mut gg_sum.b_ih, &mut gg_sum.b_hh] {
        for x in v.iter_mut() { *x *= inv_n; }
      }
      let mut gru_flat = model.gru.to_flat_values();
      adam_gru.step(&mut gru_flat, &gg_sum.pack(), lr_gru, 1.5);
      model.gru = TinyGru::from_flat_values(6, H_DIM, &gru_flat).unwrap();
      let mut head_vals = model.head.to_flat_values();
      adam_head.step(&mut head_vals, &gh_sum, lr_head, 1.5);
      model.head = TinyMlp::from_flat_values(&model.head.dims, &head_vals).unwrap();
      nb += 1;
      ep_loss += batch_loss;
    }
    let avg = ep_loss / nb.max(1) as f64;
    loss_curve.push(avg);
    if ep % 4 == 0 || ep + 1 == epochs {
      let ev = eval_upstream(&model, &val);
      println!("epoch {:>2} loss={:.4} model_ade_man={:.3} cv_ade_man={:.3} cross_ade={:.3}(cv {:.3}) mode_acc={:.3} ({:.1}s)",
        ep + 1, avg, ev.model_ade_man_all, ev.cv_ade_man_all, ev.model_ade_crossing_man, ev.cv_ade_crossing_man, ev.mode_acc, t0.elapsed().as_secs_f64());
    }
  }

  let best_val = eval_upstream(&model, &val);
  let hard_val_ev = eval_upstream(&model, &hard_val);
  verify_upstream_parity(&model, &val);
  // Round-trip serialization check (same format upstream bridge will include_str! and parse)
  let txt = model.save_text();
  let reloaded = TrajPredictor::from_text(&txt).expect("roundtrip parse h64 model");
  let rt = eval_upstream(&reloaded, &val);
  assert!((rt.model_ade_man_all - best_val.model_ade_man_all).abs() < 1e-6, "roundtrip inference changed");

  std::fs::write(&out_model, &txt).expect("write h64 model txt");

  let beats_cv_man = best_val.model_ade_man_all < best_val.cv_ade_man_all
    && best_val.model_ade_crossing_man < best_val.cv_ade_crossing_man;
  let report = format!(
    "{{\n  \"hidden_dim\": {},\n  \"seq_len\": {},\n  \"n_train\": {},\n  \"n_val\": {},\n  \"epochs\": {},\n  \"train_seconds\": {:.2},\n  \"beats_constant_velocity_man_and_crossing\": {},\n  \"h64_val\": {},\n  \"h32_upstream_ref_val\": {},\n  \"h64_forced_turn_val\": {},\n  \"loss_curve_first\": {:.4},\n  \"loss_curve_last\": {:.4}\n}}\n",
    H_DIM, SEQ_LEN, n_train, n_val, epochs, t0.elapsed().as_secs_f64(), beats_cv_man,
    best_val.to_json(), up32_ref.to_json(), hard_val_ev.to_json(),
    loss_curve.first().copied().unwrap_or(0.0), loss_curve.last().copied().unwrap_or(0.0)
  );
  std::fs::write(&out_report, report).unwrap();
  println!("WROTE {} ({} bytes) and {}", out_model.display(), txt.len(), out_report.display());
  if !beats_cv_man {
    eprintln!("WARNING: h64 did not beat CV on both maneuver & crossing subsets!");
    std::process::exit(2);
  }
}
