// SPDX-License-Identifier: LicenseRef-MITNC-1.0
// Open uGyro v2 (`UGYRO-2`) / S1H-UGYRO v1.1 pure-Rust streaming decoder (zero external crates).
// Specification: SPEC.md

use std::f64::consts::PI;
use std::io::{Error, ErrorKind, Read, Result, Seek, SeekFrom};
use std::sync::atomic::{AtomicBool, Ordering};

pub const FFT_N: usize = 48;
pub const CP_N: usize = 16;
pub const SYM_N: usize = 64;
pub const PAGE_N: usize = 1024;
pub const SAMPLE_RATE_HZ: f64 = 48_000.0;
pub const BINS: [usize; 4] = [20, 21, 22, 23]; // 20, 21, 22, 23 kHz @ 48 kHz

pub const MAGIC_V11_STEREO: u8 = 0xA6;
pub const MAGIC_V2_STEREO: u8 = 0xA7;
pub const MAGIC_V2_MONO: u8 = 0xA9;

pub const PILOT_STEREO_L: u8 = 0xFF;
pub const PILOT_STEREO_R: u8 = 0xAA;
pub const PILOT_MONO: u8 = 0xF5;

const HPF_HALF: usize = 16; // 33-tap symmetric Blackman-windowed HPF
const PROBE_PAGES: usize = 140; // ~2.99 s fast probe window
const STREAM_BLOCK_PAGES: usize = 256; // ~5.46 s per streaming decode block (~4 MiB RAM)
const SILENCE_PEAK_FS: f64 = 1.5e-5; // ~-96.5 dBFS (works for both normalized [-1,1] and raw PCM)

#[derive(Debug, Clone, PartialEq)]
pub struct UGyroDescriptor {
    pub flags: u8,
    pub tick_stride: u32,
    pub imu_rate_hz: u16,
    pub scale_lsb_per_dps: f64,
    pub orientation: String,
    pub readout_dir: u8,
    pub readout_ms: Option<f64>,
    pub av_offset_s: f64,
    pub model: String,
}

impl Default for UGyroDescriptor {
    fn default() -> Self {
        Self {
            flags: 0x20,
            tick_stride: 2,
            imu_rate_hz: 250,
            scale_lsb_per_dps: 128.0,
            orientation: "XYZ".to_string(),
            readout_dir: 0,
            readout_ms: None,
            av_offset_s: 0.0,
            model: "Panasonic S1H".to_string(),
        }
    }
}

impl UGyroDescriptor {
    fn default_mono() -> Self {
        Self {
            flags: 0x11,
            tick_stride: 1,
            imu_rate_hz: 47,
            scale_lsb_per_dps: 128.0,
            orientation: "XYZ".to_string(),
            readout_dir: 0,
            readout_ms: None,
            av_offset_s: 0.0,
            model: "OpenUGyro-Mono".to_string(),
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct GyroSample {
    pub timestamp_s: f64,
    pub gx_dps: f64,
    pub gy_dps: f64,
    pub gz_dps: f64,
    pub raw_gx: i16,
    pub raw_gy: i16,
    pub raw_gz: i16,
}

#[derive(Debug, Clone)]
pub struct DecodeResult {
    pub protocol: &'static str,
    pub channel_label: String,
    pub page_offset: usize,
    pub crc_ok: usize,
    pub pages_total: usize,
    pub hw_tick_hz: f64,
    pub max_residual_ms: f64,
    pub descriptor: UGyroDescriptor,
    pub descriptor_verified: bool,
    pub samples: Vec<GyroSample>,
}

pub fn crc16_ccitt(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

pub fn crc8_smbus(data: &[u8]) -> u8 {
    let mut crc: u8 = 0;
    for &b in data {
        crc ^= b;
        for _ in 0..8 {
            if (crc & 0x80) != 0 {
                crc = (crc << 1) ^ 0x07;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

pub fn parse_descriptor(buf: &[u8; 32]) -> Option<UGyroDescriptor> {
    if &buf[0..3] != b"UG2" {
        return None;
    }
    if crc8_smbus(&buf[0..31]) != buf[31] {
        return None;
    }
    let flags = buf[3];
    let stride = ((flags >> 4) & 0x0F) as u32;
    let tick_stride = if stride == 0 { 1 } else { stride };
    let imu_rate_hz = u16::from_le_bytes([buf[4], buf[5]]);
    let scale_q4 = u16::from_le_bytes([buf[6], buf[7]]);
    let orient = std::str::from_utf8(&buf[8..11]).ok()?.to_string();
    let readout_dir = buf[11];
    let readout_10us = u16::from_le_bytes([buf[12], buf[13]]);
    let av_off_100us = i16::from_le_bytes([buf[14], buf[15]]);
    let end = buf[16..31].iter().position(|&b| b == 0).unwrap_or(15);
    let model = std::str::from_utf8(&buf[16..16 + end])
        .unwrap_or("OpenUGyro")
        .trim()
        .to_string();
    let is_mono = (flags & 0x01) != 0;
    Some(UGyroDescriptor {
        flags,
        tick_stride,
        imu_rate_hz: if imu_rate_hz == 0 {
            if is_mono { 47 } else { 250 }
        } else {
            imu_rate_hz
        },
        scale_lsb_per_dps: if scale_q4 == 0 { 128.0 } else { scale_q4 as f64 / 16.0 },
        orientation: if orient.len() == 3 { orient } else { "XYZ".to_string() },
        readout_dir,
        readout_ms: if readout_10us > 0 { Some(readout_10us as f64 * 0.01) } else { None },
        av_offset_s: av_off_100us as f64 * 1e-4,
        model: if model.is_empty() { "OpenUGyro".to_string() } else { model },
    })
}

fn build_basis() -> ([[f64; FFT_N]; 4], [[f64; FFT_N]; 4]) {
    let mut cos_t = [[0.0; FFT_N]; 4];
    let mut sin_t = [[0.0; FFT_N]; 4];
    for (bi, &bin) in BINS.iter().enumerate() {
        for k in 0..FFT_N {
            let ph = 2.0 * PI * (bin as f64) * (k as f64) / (FFT_N as f64);
            cos_t[bi][k] = ph.cos();
            sin_t[bi][k] = ph.sin();
        }
    }
    (cos_t, sin_t)
}

fn make_hpf(fc_hz: f64, fs: f64) -> [f64; 33] {
    let fc = fc_hz / fs;
    let mut h = [0.0f64; 33];
    for (i, slot) in h.iter_mut().enumerate() {
        let k = i as isize - HPF_HALF as isize;
        let w = 0.42
            - 0.5 * (2.0 * PI * (i as f64) / (2 * HPF_HALF) as f64).cos()
            + 0.08 * (4.0 * PI * (i as f64) / (2 * HPF_HALF) as f64).cos();
        let lp = if k == 0 {
            2.0 * fc
        } else {
            (2.0 * PI * fc * (k as f64)).sin() / (PI * (k as f64))
        };
        let hp = if k == 0 { 1.0 - lp } else { -lp };
        *slot = hp * w;
    }
    h
}

fn apply_hpf(sig: &[f64], h: &[f64; 33]) -> Vec<f64> {
    let n = sig.len();
    let mut out = vec![0.0f64; n];
    for (i, dst) in out.iter_mut().enumerate() {
        let mut acc = 0.0f64;
        let lo = i.saturating_sub(HPF_HALF);
        let hi = (i + HPF_HALF).min(n - 1);
        for (j, &x) in sig[lo..=hi].iter().enumerate() {
            acc += x * h[lo + j + HPF_HALF - i];
        }
        *dst = acc;
    }
    out
}

#[inline]
fn dft4(seg: &[f64], cos_t: &[[f64; FFT_N]; 4], sin_t: &[[f64; FFT_N]; 4]) -> ([f64; 4], [f64; 4]) {
    let mut re = [0.0f64; 4];
    let mut im = [0.0f64; 4];
    for bi in 0..4 {
        let mut r = 0.0;
        let mut m = 0.0;
        for k in 0..FFT_N {
            let x = seg[k];
            r += x * cos_t[bi][k];
            m += x * sin_t[bi][k];
        }
        re[bi] = r;
        im[bi] = m;
    }
    (re, im)
}

fn pilot_expected(byte_val: u8) -> ([f64; 4], [f64; 4]) {
    let mut ei = [0.0f64; 4];
    let mut eq = [0.0f64; 4];
    for bi in 0..4 {
        ei[bi] = if ((byte_val >> (bi * 2)) & 1) != 0 { 1.0 } else { -1.0 };
        eq[bi] = if ((byte_val >> (bi * 2 + 1)) & 1) != 0 { 1.0 } else { -1.0 };
    }
    (ei, eq)
}

fn median(vals: &mut [f64]) -> f64 {
    if vals.is_empty() {
        return 0.0;
    }
    vals.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let m = vals.len() / 2;
    if vals.len() % 2 == 1 {
        vals[m]
    } else {
        0.5 * (vals[m - 1] + vals[m])
    }
}

#[derive(Clone, Copy)]
struct PhaseRef {
    hr: [f64; 4],
    hi: [f64; 4],
    h2: [f64; 4],
}

fn estimate_ref(
    sig_hp: &[f64],
    off: usize,
    sym_idx: usize,
    known_byte: u8,
    cos_t: &[[f64; FFT_N]; 4],
    sin_t: &[[f64; FFT_N]; 4],
    max_pg: usize,
) -> PhaseRef {
    let avail = (sig_hp.len().saturating_sub(off)) / PAGE_N;
    let n_pg = avail.min(max_pg).max(1);
    let (ex_i, ex_q) = pilot_expected(known_byte);
    let g = CP_N / 2;

    let mut hr_bins = [
        Vec::with_capacity(n_pg),
        Vec::with_capacity(n_pg),
        Vec::with_capacity(n_pg),
        Vec::with_capacity(n_pg),
    ];
    let mut hi_bins = [
        Vec::with_capacity(n_pg),
        Vec::with_capacity(n_pg),
        Vec::with_capacity(n_pg),
        Vec::with_capacity(n_pg),
    ];

    for pg in 0..n_pg {
        let start = off + pg * PAGE_N + sym_idx * SYM_N + g;
        if start + FFT_N > sig_hp.len() {
            break;
        }
        let (re, im) = dft4(&sig_hp[start..start + FFT_N], cos_t, sin_t);
        for bi in 0..4 {
            hr_bins[bi].push(0.5 * (re[bi] * ex_i[bi] + im[bi] * ex_q[bi]));
            hi_bins[bi].push(0.5 * (im[bi] * ex_i[bi] - re[bi] * ex_q[bi]));
        }
    }

    let mut hr = [0.0; 4];
    let mut hi = [0.0; 4];
    let mut h2 = [1e-18; 4];
    for bi in 0..4 {
        hr[bi] = median(&mut hr_bins[bi]);
        hi[bi] = median(&mut hi_bins[bi]);
        h2[bi] = hr[bi] * hr[bi] + hi[bi] * hi[bi] + 1e-18;
    }
    PhaseRef { hr, hi, h2 }
}

fn demod_page_bytes(
    sig_hp: &[f64],
    page_start: usize,
    pref: &PhaseRef,
    cos_t: &[[f64; FFT_N]; 4],
    sin_t: &[[f64; FFT_N]; 4],
) -> [u8; 13] {
    let g = CP_N / 2;
    let mut out = [0u8; 13];
    for (si, dst) in out.iter_mut().enumerate() {
        let start = page_start + (si + 3) * SYM_N + g;
        if start + FFT_N > sig_hp.len() {
            break;
        }
        let (re, im) = dft4(&sig_hp[start..start + FFT_N], cos_t, sin_t);
        let mut b = 0u8;
        for bi in 0..4 {
            let ei = (re[bi] * pref.hr[bi] + im[bi] * pref.hi[bi]) / pref.h2[bi];
            let eq = (im[bi] * pref.hr[bi] - re[bi] * pref.hi[bi]) / pref.h2[bi];
            if ei >= 0.0 {
                b |= 1 << (bi * 2);
            }
            if eq >= 0.0 {
                b |= 1 << (bi * 2 + 1);
            }
        }
        *dst = b;
    }
    out
}

#[inline]
fn unpack_6bit_signed(buf: &[u8], idx: usize) -> i32 {
    let bit = idx * 6;
    let by = bit >> 3;
    let sh = bit & 7;
    let mut val = ((buf[by] >> sh) & 0x3F) as i32;
    if sh > 2 {
        val |= ((buf[by + 1] as i32) << (8 - sh)) & 0x3F;
    }
    if (val & 0x20) != 0 { val - 64 } else { val }
}

fn linear_regression(pairs: &[(u64, f64)]) -> (f64, f64, f64) {
    if pairs.len() < 2 {
        return (1.0 / 500.0, pairs.first().map(|p| p.1).unwrap_or(0.0), 0.0);
    }
    let seq0 = pairs[0].0;
    let n = pairs.len() as f64;
    let mut sx = 0.0;
    let mut sy = 0.0;
    let mut sxx = 0.0;
    let mut sxy = 0.0;
    for &(seq, t) in pairs {
        let x = (seq - seq0) as f64;
        sx += x;
        sy += t;
        sxx += x * x;
        sxy += x * t;
    }
    let denom = n * sxx - sx * sx;
    let slope = if denom.abs() > 1e-12 { (n * sxy - sx * sy) / denom } else { 1.0 / 500.0 };
    let intercept = (sy - slope * sx) / n;
    let mut max_res_ms = 0.0f64;
    for &(seq, t) in pairs {
        let x = (seq - seq0) as f64;
        let r = ((slope * x + intercept) - t).abs() * 1000.0;
        if r > max_res_ms {
            max_res_ms = r;
        }
    }
    (slope, intercept, max_res_ms)
}

fn dedup_coherence_peaks(cands: &[(f64, usize)], min_coh: f64) -> Vec<usize> {
    let mut distinct: Vec<usize> = Vec::with_capacity(16);
    for &(coh, off) in cands {
        if coh < min_coh {
            break;
        }
        let far = distinct.iter().all(|&prev| {
            let d1 = (off + PAGE_N - prev) % PAGE_N;
            let d2 = (prev + PAGE_N - off) % PAGE_N;
            d1.min(d2) >= 32
        });
        if far {
            distinct.push(off);
            if distinct.len() >= 16 {
                break;
            }
        }
    }
    distinct
}

#[derive(Clone, Copy)]
struct StereoLock {
    magic: u8,
    page_off: usize,
    ref_l: PhaseRef,
    ref_r: PhaseRef,
}

#[derive(Clone, Copy)]
struct MonoLock {
    page_off: usize,
    ref_c: PhaseRef,
}

fn probe_stereo_lock(
    ch_l: &[f64],
    ch_r: &[f64],
    hp: &[f64; 33],
    cos_t: &[[f64; FFT_N]; 4],
    sin_t: &[[f64; FFT_N]; 4],
) -> Result<StereoLock> {
    let n = ch_l.len().min(ch_r.len());
    if n < PAGE_N * 3 {
        return Err(Error::new(ErrorKind::InvalidData, "Audio too short (< 3 pages)"));
    }
    let probe_len = n.min((PROBE_PAGES + 2) * PAGE_N);
    let peak_l = ch_l[..probe_len].iter().fold(0.0f64, |m, &v| m.max(v.abs()));
    let peak_r = ch_r[..probe_len].iter().fold(0.0f64, |m, &v| m.max(v.abs()));
    if peak_l < SILENCE_PEAK_FS || peak_r < SILENCE_PEAK_FS {
        return Err(Error::new(ErrorKind::InvalidData, "Channel pair is silent"));
    }

    let l_hp = apply_hpf(&ch_l[..probe_len], hp);
    let r_hp = apply_hpf(&ch_r[..probe_len], hp);

    let scan_pg = ((probe_len - PAGE_N) / PAGE_N).min(PROBE_PAGES);
    let g = CP_N / 2;
    let mut cands: Vec<(f64, usize)> = Vec::with_capacity(256);
    for off in (0..PAGE_N).step_by(4) {
        let (mut sum_re_l, mut sum_im_l, mut sum_mag_l) = ([0.0; 4], [0.0; 4], [0.0; 4]);
        let (mut sum_re_r, mut sum_im_r, mut sum_mag_r) = ([0.0; 4], [0.0; 4], [0.0; 4]);
        for pg in 0..scan_pg {
            let s = off + pg * PAGE_N + g;
            let (rl, il) = dft4(&l_hp[s..s + FFT_N], cos_t, sin_t);
            let (rr, ir) = dft4(&r_hp[s..s + FFT_N], cos_t, sin_t);
            for bi in 0..4 {
                sum_re_l[bi] += rl[bi];
                sum_im_l[bi] += il[bi];
                sum_mag_l[bi] += rl[bi].hypot(il[bi]);
                sum_re_r[bi] += rr[bi];
                sum_im_r[bi] += ir[bi];
                sum_mag_r[bi] += rr[bi].hypot(ir[bi]);
            }
        }
        let mut coh_l = 0.0;
        let mut coh_r = 0.0;
        let mut mag_l = 0.0;
        let mut mag_r = 0.0;
        for bi in 0..4 {
            let vl = sum_re_l[bi].hypot(sum_im_l[bi]);
            let vr = sum_re_r[bi].hypot(sum_im_r[bi]);
            coh_l += vl / (sum_mag_l[bi] + 1e-18);
            coh_r += vr / (sum_mag_r[bi] + 1e-18);
            mag_l += vl;
            mag_r += vr;
        }
        let min_coh = (coh_l * 0.25).min(coh_r * 0.25);
        if min_coh >= 0.80 {
            // Weight by coherent magnitude so full-window symbol centers always beat half-empty silence edges
            cands.push((min_coh * mag_l.min(mag_r), off));
        }
    }
    cands.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));

    if cands.is_empty() {
        return Err(Error::new(ErrorKind::InvalidData, "No Open uGyro stereo pilot found"));
    }

    let distinct_cands = dedup_coherence_peaks(&cands, 0.0);
    for &cand in &distinct_cands {
        for d in [0isize, -2, 2, -4, 4, -1, 1, -3, 3] {
            let page_off = ((cand as isize + d - (2 * SYM_N) as isize).rem_euclid(PAGE_N as isize)) as usize;
            let ref_l = estimate_ref(&l_hp, page_off, 2, PILOT_STEREO_L, cos_t, sin_t, scan_pg);
            let ref_r = estimate_ref(&r_hp, page_off, 2, PILOT_STEREO_R, cos_t, sin_t, scan_pg);
            let mut ok_v2 = 0usize;
            let mut ok_v11 = 0usize;
            let test_pg = ((probe_len - page_off) / PAGE_N).min(scan_pg);
            for pg in 0..test_pg {
                let ps = page_off + pg * PAGE_N;
                let bl = demod_page_bytes(&l_hp, ps, &ref_l, cos_t, sin_t);
                let br = demod_page_bytes(&r_hp, ps, &ref_r, cos_t, sin_t);
                let mut pkt = [0u8; 26];
                pkt[..13].copy_from_slice(&bl);
                pkt[13..].copy_from_slice(&br);
                let want = u16::from_le_bytes([pkt[24], pkt[25]]);
                if crc16_ccitt(&pkt[..24]) == want {
                    if pkt[0] == MAGIC_V2_STEREO {
                        ok_v2 += 1;
                    } else if pkt[0] == MAGIC_V11_STEREO {
                        ok_v11 += 1;
                    }
                }
            }
            let need = (test_pg / 2).max(2);
            if ok_v2 >= need {
                return Ok(StereoLock { magic: MAGIC_V2_STEREO, page_off, ref_l, ref_r });
            }
            if ok_v11 >= need {
                return Ok(StereoLock { magic: MAGIC_V11_STEREO, page_off, ref_l, ref_r });
            }
        }
    }
    Err(Error::new(ErrorKind::InvalidData, "CRC-16 stereo lock failed"))
}

fn probe_mono_lock(
    ch: &[f64],
    hp: &[f64; 33],
    cos_t: &[[f64; FFT_N]; 4],
    sin_t: &[[f64; FFT_N]; 4],
) -> Result<MonoLock> {
    let n = ch.len();
    if n < PAGE_N * 3 {
        return Err(Error::new(ErrorKind::InvalidData, "Audio too short (< 3 pages)"));
    }
    let probe_len = n.min((PROBE_PAGES + 2) * PAGE_N);
    let peak = ch[..probe_len].iter().fold(0.0f64, |m, &v| m.max(v.abs()));
    if peak < SILENCE_PEAK_FS {
        return Err(Error::new(ErrorKind::InvalidData, "Mono channel is silent"));
    }

    let c_hp = apply_hpf(&ch[..probe_len], hp);
    let scan_pg = ((probe_len - PAGE_N) / PAGE_N).min(PROBE_PAGES);
    let g = CP_N / 2;
    let mut cands: Vec<(f64, usize)> = Vec::with_capacity(256);
    for off in (0..PAGE_N).step_by(4) {
        let (mut sum_re, mut sum_im, mut sum_mag) = ([0.0; 4], [0.0; 4], [0.0; 4]);
        for pg in 0..scan_pg {
            let s = off + pg * PAGE_N + g;
            let (rc, ic) = dft4(&c_hp[s..s + FFT_N], cos_t, sin_t);
            for bi in 0..4 {
                sum_re[bi] += rc[bi];
                sum_im[bi] += ic[bi];
                sum_mag[bi] += rc[bi].hypot(ic[bi]);
            }
        }
        let mut coh = 0.0;
        let mut mag = 0.0;
        for bi in 0..4 {
            let v = sum_re[bi].hypot(sum_im[bi]);
            coh += v / (sum_mag[bi] + 1e-18);
            mag += v;
        }
        let mean_coh = coh * 0.25;
        if mean_coh >= 0.80 {
            cands.push((mean_coh * mag, off));
        }
    }
    cands.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));

    if cands.is_empty() {
        return Err(Error::new(ErrorKind::InvalidData, "No Open uGyro mono pilot found"));
    }

    let distinct_cands = dedup_coherence_peaks(&cands, 0.0);
    for &cand in &distinct_cands {
        for d in [0isize, -2, 2, -4, 4, -1, 1, -3, 3] {
            let page_off = ((cand as isize + d - (2 * SYM_N) as isize).rem_euclid(PAGE_N as isize)) as usize;
            let ref_c = estimate_ref(&c_hp, page_off, 2, PILOT_MONO, cos_t, sin_t, scan_pg);
            let mut ok = 0usize;
            let test_pg = ((probe_len - page_off) / PAGE_N).min(scan_pg);
            for pg in 0..test_pg {
                let ps = page_off + pg * PAGE_N;
                let pkt = demod_page_bytes(&c_hp, ps, &ref_c, cos_t, sin_t);
                let want = u16::from_le_bytes([pkt[11], pkt[12]]);
                if pkt[0] == MAGIC_V2_MONO && crc16_ccitt(&pkt[..11]) == want {
                    ok += 1;
                }
            }
            let need = (test_pg / 2).max(2);
            if ok >= need {
                return Ok(MonoLock { page_off, ref_c });
            }
        }
    }
    Err(Error::new(ErrorKind::InvalidData, "CRC-16 mono lock failed"))
}

fn finalize_stereo_packets(
    magic: u8,
    page_off: usize,
    n_pg: usize,
    channel_label: &str,
    valid_pkts: Vec<(usize, [u8; 26])>,
    descriptor: Option<UGyroDescriptor>,
) -> Result<DecodeResult> {
    if valid_pkts.is_empty() {
        return Err(Error::new(ErrorKind::InvalidData, "No valid Open uGyro stereo packets"));
    }

    let desc_verified = descriptor.is_some();
    let desc = descriptor.unwrap_or_default();
    let stride = desc.tick_stride as u64;

    let mut imu_hi: u64 = 0;
    let mut last_imu16: Option<u16> = None;
    let mut page_pairs: Vec<(u64, f64)> = Vec::with_capacity(valid_pkts.len());
    let mut raw_pts: Vec<(u64, i16, i16, i16)> = Vec::with_capacity(valid_pkts.len() * 6);

    for &(pg, ref pkt) in &valid_pkts {
        let n_samp = (pkt[2] & 0x0F) as usize;
        let shift = ((pkt[2] >> 4) & 0x07) as u32;
        if n_samp == 0 || n_samp > 6 {
            continue;
        }
        let imu16 = u16::from_le_bytes([pkt[3], pkt[4]]);
        if let Some(prev) = last_imu16 {
            if imu16.wrapping_sub(prev) <= 0x8000 && imu16 < prev {
                imu_hi += 0x10000;
            }
        }
        last_imu16 = Some(imu16);
        let imu_seq = imu_hi + imu16 as u64;
        let page_t = (page_off + pg * PAGE_N) as f64 / SAMPLE_RATE_HZ;
        page_pairs.push((imu_seq + (n_samp as u64) * stride, page_t));

        let mut c0 = i16::from_le_bytes([pkt[5], pkt[6]]) as i32;
        let mut c1 = i16::from_le_bytes([pkt[7], pkt[8]]) as i32;
        let mut c2 = i16::from_le_bytes([pkt[9], pkt[10]]) as i32;

        let map_axes = |a0: i32, a1: i32, a2: i32| -> (i16, i16, i16) {
            if magic == MAGIC_V2_STEREO {
                (
                    a0.clamp(-32768, 32767) as i16,
                    a1.clamp(-32768, 32767) as i16,
                    a2.clamp(-32768, 32767) as i16,
                )
            } else {
                // Legacy v1.1 (0xA6): (yaw, pitch, roll) -> Gyroflow XYZ (-yaw, -pitch, +roll)
                (
                    (-a0).clamp(-32768, 32767) as i16,
                    (-a1).clamp(-32768, 32767) as i16,
                    a2.clamp(-32768, 32767) as i16,
                )
            }
        };

        let (x, y, z) = map_axes(c0, c1, c2);
        raw_pts.push((imu_seq, x, y, z));
        for i in 1..n_samp {
            let idx = (i - 1) * 3;
            c0 += unpack_6bit_signed(&pkt[11..23], idx) << shift;
            c1 += unpack_6bit_signed(&pkt[11..23], idx + 1) << shift;
            c2 += unpack_6bit_signed(&pkt[11..23], idx + 2) << shift;
            let (x, y, z) = map_axes(c0, c1, c2);
            raw_pts.push((imu_seq + (i as u64) * stride, x, y, z));
        }
    }

    if page_pairs.is_empty() {
        return Err(Error::new(ErrorKind::InvalidData, "No IMU samples inside valid packets"));
    }

    let seq0 = page_pairs[0].0;
    let (slope, intercept, max_res_ms) = linear_regression(&page_pairs);
    let inv_scale = 1.0 / desc.scale_lsb_per_dps;
    let samples = raw_pts
        .into_iter()
        .map(|(s, gx, gy, gz)| {
            let t = (slope * (s as f64 - seq0 as f64) + intercept + desc.av_offset_s).max(0.0);
            GyroSample {
                timestamp_s: t,
                gx_dps: gx as f64 * inv_scale,
                gy_dps: gy as f64 * inv_scale,
                gz_dps: gz as f64 * inv_scale,
                raw_gx: gx,
                raw_gy: gy,
                raw_gz: gz,
            }
        })
        .collect();

    Ok(DecodeResult {
        protocol: if magic == MAGIC_V2_STEREO { "Open-uGyro-v2" } else { "S1H-uGyro-v1.1" },
        channel_label: channel_label.to_string(),
        page_offset: page_off,
        crc_ok: valid_pkts.len(),
        pages_total: n_pg,
        hw_tick_hz: 1.0 / slope,
        max_residual_ms: max_res_ms,
        descriptor: desc,
        descriptor_verified: desc_verified,
        samples,
    })
}

fn finalize_mono_packets(
    page_off: usize,
    n_pg: usize,
    channel_label: &str,
    valid_pkts: Vec<(usize, [u8; 13])>,
    descriptor: Option<UGyroDescriptor>,
) -> Result<DecodeResult> {
    if valid_pkts.is_empty() {
        return Err(Error::new(ErrorKind::InvalidData, "No valid Open uGyro mono packets"));
    }

    let desc_verified = descriptor.is_some();
    let desc = descriptor.unwrap_or_else(UGyroDescriptor::default_mono);
    let stride = desc.tick_stride as u64;

    let mut imu_hi: u64 = 0;
    let mut last_imu16: Option<u16> = None;
    let mut page_pairs: Vec<(u64, f64)> = Vec::with_capacity(valid_pkts.len());
    let mut raw_pts: Vec<(u64, i16, i16, i16)> = Vec::with_capacity(valid_pkts.len());

    for &(pg, ref pkt) in &valid_pkts {
        let imu16 = u16::from_le_bytes([pkt[2], pkt[3]]);
        if let Some(prev) = last_imu16 {
            if imu16.wrapping_sub(prev) <= 0x8000 && imu16 < prev {
                imu_hi += 0x10000;
            }
        }
        last_imu16 = Some(imu16);
        let imu_seq = imu_hi + imu16 as u64;
        let page_t = (page_off + pg * PAGE_N) as f64 / SAMPLE_RATE_HZ;
        page_pairs.push((imu_seq + stride, page_t));

        let gx = i16::from_le_bytes([pkt[4], pkt[5]]);
        let gy = i16::from_le_bytes([pkt[6], pkt[7]]);
        let gz = i16::from_le_bytes([pkt[8], pkt[9]]);
        raw_pts.push((imu_seq, gx, gy, gz));
    }

    let seq0 = page_pairs[0].0;
    let (slope, intercept, max_res_ms) = linear_regression(&page_pairs);
    let inv_scale = 1.0 / desc.scale_lsb_per_dps;
    let samples = raw_pts
        .into_iter()
        .map(|(s, gx, gy, gz)| {
            let t = (slope * (s as f64 - seq0 as f64) + intercept + desc.av_offset_s).max(0.0);
            GyroSample {
                timestamp_s: t,
                gx_dps: gx as f64 * inv_scale,
                gy_dps: gy as f64 * inv_scale,
                gz_dps: gz as f64 * inv_scale,
                raw_gx: gx,
                raw_gy: gy,
                raw_gz: gz,
            }
        })
        .collect();

    Ok(DecodeResult {
        protocol: "Open-uGyro-v2-Mono",
        channel_label: channel_label.to_string(),
        page_offset: page_off,
        crc_ok: valid_pkts.len(),
        pages_total: n_pg,
        hw_tick_hz: 1.0 / slope,
        max_residual_ms: max_res_ms,
        descriptor: desc,
        descriptor_verified: desc_verified,
        samples,
    })
}

/// Decode Open uGyro v2 (`0xA7`) or Legacy S1H v1.1 (`0xA6`) from in-memory 48 kHz stereo PCM arrays.
/// Uses a fast 3-second probe before filtering the remainder in bounded streaming blocks.
pub fn decode_stereo(ch_l: &[f64], ch_r: &[f64], channel_label: &str) -> Result<DecodeResult> {
    let n = ch_l.len().min(ch_r.len());
    let hp = make_hpf(18_500.0, SAMPLE_RATE_HZ);
    let (cos_t, sin_t) = build_basis();
    let lock = probe_stereo_lock(&ch_l[..n], &ch_r[..n], &hp, &cos_t, &sin_t)?;

    let n_pg = (n - lock.page_off) / PAGE_N;
    let mut valid_pkts: Vec<(usize, [u8; 26])> = Vec::with_capacity(n_pg);
    let mut desc_buf = [0u8; 32];
    let mut desc_mask: u32 = 0;
    let mut descriptor: Option<UGyroDescriptor> = None;

    let mut pg_cursor = 0usize;
    while pg_cursor < n_pg {
        let block_pgs = (n_pg - pg_cursor).min(STREAM_BLOCK_PAGES);
        let core_start = lock.page_off + pg_cursor * PAGE_N;
        let core_end = core_start + block_pgs * PAGE_N;
        let pad_start = core_start.saturating_sub(HPF_HALF);
        let pad_end = (core_end + HPF_HALF).min(n);
        let lead = core_start - pad_start;

        let l_hp = apply_hpf(&ch_l[pad_start..pad_end], &hp);
        let r_hp = apply_hpf(&ch_r[pad_start..pad_end], &hp);

        for local_pg in 0..block_pgs {
            let ps = lead + local_pg * PAGE_N;
            let bl = demod_page_bytes(&l_hp, ps, &lock.ref_l, &cos_t, &sin_t);
            let br = demod_page_bytes(&r_hp, ps, &lock.ref_r, &cos_t, &sin_t);
            let mut pkt = [0u8; 26];
            pkt[..13].copy_from_slice(&bl);
            pkt[13..].copy_from_slice(&br);
            let want = u16::from_le_bytes([pkt[24], pkt[25]]);
            if pkt[0] != lock.magic || crc16_ccitt(&pkt[..24]) != want {
                continue;
            }
            if lock.magic == MAGIC_V2_STEREO && descriptor.is_none() {
                let slot = (pkt[1] & 0x1F) as usize;
                desc_buf[slot] = pkt[23];
                desc_mask |= 1u32 << slot;
                if desc_mask == 0xFFFF_FFFF {
                    descriptor = parse_descriptor(&desc_buf);
                }
            }
            valid_pkts.push((pg_cursor + local_pg, pkt));
        }
        pg_cursor += block_pgs;
    }

    finalize_stereo_packets(lock.magic, lock.page_off, n_pg, channel_label, valid_pkts, descriptor)
}

/// Decode Open uGyro v2 Mono (`0xA9`) from an in-memory 48 kHz mono PCM array.
pub fn decode_mono(ch: &[f64], channel_label: &str) -> Result<DecodeResult> {
    let n = ch.len();
    let hp = make_hpf(18_500.0, SAMPLE_RATE_HZ);
    let (cos_t, sin_t) = build_basis();
    let lock = probe_mono_lock(ch, &hp, &cos_t, &sin_t)?;

    let n_pg = (n - lock.page_off) / PAGE_N;
    let mut valid_pkts: Vec<(usize, [u8; 13])> = Vec::with_capacity(n_pg);
    let mut desc_buf = [0u8; 32];
    let mut desc_mask: u32 = 0;
    let mut descriptor: Option<UGyroDescriptor> = None;

    let mut pg_cursor = 0usize;
    while pg_cursor < n_pg {
        let block_pgs = (n_pg - pg_cursor).min(STREAM_BLOCK_PAGES);
        let core_start = lock.page_off + pg_cursor * PAGE_N;
        let core_end = core_start + block_pgs * PAGE_N;
        let pad_start = core_start.saturating_sub(HPF_HALF);
        let pad_end = (core_end + HPF_HALF).min(n);
        let lead = core_start - pad_start;

        let c_hp = apply_hpf(&ch[pad_start..pad_end], &hp);
        for local_pg in 0..block_pgs {
            let ps = lead + local_pg * PAGE_N;
            let pkt = demod_page_bytes(&c_hp, ps, &lock.ref_c, &cos_t, &sin_t);
            let want = u16::from_le_bytes([pkt[11], pkt[12]]);
            if pkt[0] != MAGIC_V2_MONO || crc16_ccitt(&pkt[..11]) != want {
                continue;
            }
            if descriptor.is_none() {
                let slot = (pkt[1] & 0x1F) as usize;
                desc_buf[slot] = pkt[10];
                desc_mask |= 1u32 << slot;
                if desc_mask == 0xFFFF_FFFF {
                    descriptor = parse_descriptor(&desc_buf);
                }
            }
            valid_pkts.push((pg_cursor + local_pg, pkt));
        }
        pg_cursor += block_pgs;
    }

    finalize_mono_packets(lock.page_off, n_pg, channel_label, valid_pkts, descriptor)
}

// ---- Streaming Audio Chunk Readers (QuickTime/MP4 & RIFF/WAV) ----

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SampleEncoding {
    Int16Le,
    Int16Be,
    Int24Le,
    Int24Be,
    Float32Le,
    Float32Be,
}

impl SampleEncoding {
    fn bytes_per_sample(self) -> usize {
        match self {
            SampleEncoding::Int16Le | SampleEncoding::Int16Be => 2,
            SampleEncoding::Int24Le | SampleEncoding::Int24Be => 3,
            SampleEncoding::Float32Le | SampleEncoding::Float32Be => 4,
        }
    }

    #[inline]
    fn decode_normalized(self, bytes: &[u8]) -> f64 {
        match self {
            SampleEncoding::Int16Le => i16::from_le_bytes([bytes[0], bytes[1]]) as f64 / 32768.0,
            SampleEncoding::Int16Be => i16::from_be_bytes([bytes[0], bytes[1]]) as f64 / 32768.0,
            SampleEncoding::Int24Le => {
                let mut v = (bytes[0] as i32) | ((bytes[1] as i32) << 8) | ((bytes[2] as i32) << 16);
                if (v & 0x80_0000) != 0 {
                    v -= 0x100_0000;
                }
                v as f64 / 8_388_608.0
            }
            SampleEncoding::Int24Be => {
                let mut v = ((bytes[0] as i32) << 16) | ((bytes[1] as i32) << 8) | (bytes[2] as i32);
                if (v & 0x80_0000) != 0 {
                    v -= 0x100_0000;
                }
                v as f64 / 8_388_608.0
            }
            SampleEncoding::Float32Le => f32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]) as f64,
            SampleEncoding::Float32Be => f32::from_be_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]) as f64,
        }
    }
}

#[derive(Debug, Clone)]
struct AudioChunk {
    file_offset: u64,
    start_frame: usize,
    frames: usize,
}

#[derive(Debug, Clone)]
struct AudioTrack {
    encoding: SampleEncoding,
    nch: usize,
    non_interleaved: bool,
    total_frames: usize,
    chunks: Vec<AudioChunk>,
}

impl AudioTrack {
    /// Read a window of `[start_frame, start_frame + want_frames)` into per-channel buffers for the
    /// requested channel indices `wanted_chs` without touching video data or out-of-window chunks.
    fn read_window<R: Read + Seek>(
        &self,
        r: &mut R,
        start_frame: usize,
        want_frames: usize,
        wanted_chs: &[usize],
    ) -> Result<Vec<Vec<f64>>> {
        if start_frame >= self.total_frames || want_frames == 0 {
            return Ok(vec![Vec::new(); wanted_chs.len()]);
        }
        let actual_frames = want_frames.min(self.total_frames - start_frame);
        let end_frame = start_frame + actual_frames;
        let bps = self.encoding.bytes_per_sample();
        let frame_bytes = self.nch * bps;

        let mut out = vec![Vec::with_capacity(actual_frames); wanted_chs.len()];
        let mut scratch = Vec::new();

        // Binary search for the first chunk whose end exceeds start_frame.
        let mut idx = self
            .chunks
            .partition_point(|c| c.start_frame.saturating_add(c.frames) <= start_frame);

        while idx < self.chunks.len() {
            let chunk = &self.chunks[idx];
            if chunk.start_frame >= end_frame {
                break;
            }
            let c_lo = start_frame.saturating_sub(chunk.start_frame);
            let c_hi = (end_frame - chunk.start_frame).min(chunk.frames);
            if c_hi > c_lo {
                let n = c_hi - c_lo;
                if self.non_interleaved {
                    // Planar layout inside chunk: each channel holds chunk.frames * bps bytes contiguously.
                    let chan_stride = (chunk.frames as u64) * (bps as u64);
                    scratch.resize(n * bps, 0);
                    for (oi, &ch) in wanted_chs.iter().enumerate() {
                        let off = chunk.file_offset + (ch as u64) * chan_stride + (c_lo as u64) * (bps as u64);
                        r.seek(SeekFrom::Start(off))?;
                        r.read_exact(&mut scratch)?;
                        let dst = &mut out[oi];
                        for i in 0..n {
                            dst.push(self.encoding.decode_normalized(&scratch[i * bps..(i + 1) * bps]));
                        }
                    }
                } else {
                    let off = chunk.file_offset + (c_lo as u64) * (frame_bytes as u64);
                    scratch.resize(n * frame_bytes, 0);
                    r.seek(SeekFrom::Start(off))?;
                    r.read_exact(&mut scratch)?;
                    for i in 0..n {
                        let base = i * frame_bytes;
                        for (oi, &ch) in wanted_chs.iter().enumerate() {
                            let o = base + ch * bps;
                            out[oi].push(self.encoding.decode_normalized(&scratch[o..o + bps]));
                        }
                    }
                }
            }
            idx += 1;
        }
        Ok(out)
    }
}

enum StereoCandidate {
    SingleTrack { track_idx: usize, ch_l: usize, ch_r: usize, label: String },
    SplitTracks { track_l: usize, track_r: usize, label: String },
}

struct MonoCandidate {
    track_idx: usize,
    ch: usize,
    label: String,
}

fn read_u16_be<R: Read>(r: &mut R) -> Result<u16> {
    let mut b = [0u8; 2];
    r.read_exact(&mut b)?;
    Ok(u16::from_be_bytes(b))
}

fn read_u32_be<R: Read>(r: &mut R) -> Result<u32> {
    let mut b = [0u8; 4];
    r.read_exact(&mut b)?;
    Ok(u32::from_be_bytes(b))
}

fn read_u64_be<R: Read>(r: &mut R) -> Result<u64> {
    let mut b = [0u8; 8];
    r.read_exact(&mut b)?;
    Ok(u64::from_be_bytes(b))
}

fn read_f64_be<R: Read>(r: &mut R) -> Result<f64> {
    let mut b = [0u8; 8];
    r.read_exact(&mut b)?;
    Ok(f64::from_be_bytes(b))
}

fn parse_boxes<R: Read + Seek>(r: &mut R, start: u64, end: u64) -> Result<Vec<([u8; 4], u64, u64, u64)>> {
    let mut out = Vec::new();
    let mut pos = start;
    while pos + 8 <= end {
        r.seek(SeekFrom::Start(pos))?;
        let mut hdr = [0u8; 8];
        if r.read_exact(&mut hdr).is_err() {
            break;
        }
        let sz32 = u32::from_be_bytes([hdr[0], hdr[1], hdr[2], hdr[3]]) as u64;
        let typ = [hdr[4], hdr[5], hdr[6], hdr[7]];
        let (sz, hsz) = if sz32 == 1 {
            if pos + 16 > end {
                break;
            }
            (read_u64_be(r)?, 16u64)
        } else if sz32 == 0 {
            (end - pos, 8u64)
        } else {
            (sz32, 8u64)
        };
        if sz < hsz {
            break;
        }
        let next = match pos.checked_add(sz) {
            Some(v) if v <= end => v,
            _ => break,
        };
        out.push((typ, pos, pos + hsz, next));
        pos = next;
    }
    Ok(out)
}

fn find_box<R: Read + Seek>(r: &mut R, start: u64, end: u64, target: &[u8; 4]) -> Result<Option<(u64, u64, u64)>> {
    for (typ, p0, d0, p1) in parse_boxes(r, start, end)? {
        if &typ == target {
            return Ok(Some((p0, d0, p1)));
        }
    }
    Ok(None)
}

/// Inspect QuickTime `enda` atom inside sound sample description extensions (either directly or under `wave`).
/// Returns `Some(true)` for little-endian (`enda != 0`), `Some(false)` for big-endian, `None` if absent.
fn find_enda_little_endian<R: Read + Seek>(r: &mut R, ext_start: u64, ext_end: u64) -> Result<Option<bool>> {
    if ext_start + 8 > ext_end {
        return Ok(None);
    }
    for (typ, _p0, d0, p1) in parse_boxes(r, ext_start, ext_end)? {
        if &typ == b"enda" && d0 + 2 <= p1 {
            r.seek(SeekFrom::Start(d0))?;
            return Ok(Some(read_u16_be(r)? != 0));
        }
        if &typ == b"wave" {
            if let Some(le) = find_enda_little_endian(r, d0, p1)? {
                return Ok(Some(le));
            }
        }
    }
    Ok(None)
}

fn is_valid_48khz(sr: f64) -> bool {
    (sr - SAMPLE_RATE_HZ).abs() <= 1.0
}

fn parse_stsd_audio<R: Read + Seek>(
    r: &mut R,
    stsd_data: u64,
    stsd_end: u64,
) -> Result<Option<(SampleEncoding, usize, bool)>> {
    if stsd_data + 16 > stsd_end {
        return Ok(None);
    }
    // stsd fullbox: version/flags (4B) + entry_count (4B) + first SampleEntry
    r.seek(SeekFrom::Start(stsd_data + 4))?;
    let entry_count = read_u32_be(r)?;
    if entry_count == 0 {
        return Ok(None);
    }
    let entry_start = stsd_data + 8;
    if entry_start + 36 > stsd_end {
        return Ok(None);
    }
    r.seek(SeekFrom::Start(entry_start))?;
    let entry_sz = read_u32_be(r)? as u64;
    let entry_end = entry_start.saturating_add(entry_sz).min(stsd_end);
    let mut fmt = [0u8; 4];
    r.read_exact(&mut fmt)?;
    // Skip 6 reserved + 2 data_ref_index
    r.seek(SeekFrom::Start(entry_start + 16))?;
    let version = read_u16_be(r)?;

    if version == 2 {
        // Apple QuickTime Sound Sample Description v2
        if entry_start + 72 > entry_end {
            return Ok(None);
        }
        r.seek(SeekFrom::Start(entry_start + 36))?;
        let _struct_sz = read_u32_be(r)?;
        let sample_rate = read_f64_be(r)?;
        if !is_valid_48khz(sample_rate) {
            return Ok(None);
        }
        let nch = read_u32_be(r)? as usize;
        let _always7f = read_u32_be(r)?;
        let bits = read_u32_be(r)?;
        let flags = read_u32_be(r)?;
        if nch == 0 || nch > 64 {
            return Ok(None);
        }
        let is_float = (flags & 0x01) != 0;
        let is_be = (flags & 0x02) != 0;
        let is_signed = (flags & 0x04) != 0;
        let non_interleaved = (flags & 0x20) != 0;

        let encoding = match (&fmt, bits, is_float, is_signed, is_be) {
            (b"lpcm", 16, false, true, false) | (b"sowt", 16, _, _, _) => SampleEncoding::Int16Le,
            (b"lpcm", 16, false, true, true) | (b"twos", 16, _, _, _) => SampleEncoding::Int16Be,
            (b"lpcm", 24, false, true, false) => SampleEncoding::Int24Le,
            (b"lpcm", 24, false, true, true) => SampleEncoding::Int24Be,
            (b"lpcm", 32, true, _, false) => SampleEncoding::Float32Le,
            (b"lpcm", 32, true, _, true) => SampleEncoding::Float32Be,
            (b"in24", 24, _, _, be) => {
                if be { SampleEncoding::Int24Be } else { SampleEncoding::Int24Le }
            }
            (b"fl32", 32, _, _, be) => {
                if be { SampleEncoding::Float32Be } else { SampleEncoding::Float32Le }
            }
            _ => return Ok(None),
        };
        return Ok(Some((encoding, nch, non_interleaved)));
    }

    // Sound Sample Description v0 or v1
    r.seek(SeekFrom::Start(entry_start + 24))?;
    let nch = read_u16_be(r)? as usize;
    let bps = read_u16_be(r)? as usize;
    let _comp_id = read_u16_be(r)?;
    let _pkt_sz = read_u16_be(r)?;
    let sr_16_16 = read_u32_be(r)?;
    let sample_rate = (sr_16_16 as f64) / 65536.0;
    if !is_valid_48khz(sample_rate) || nch == 0 || nch > 64 {
        return Ok(None);
    }

    let ext_start = entry_start + if version == 1 { 52 } else { 36 };
    let enda_le = find_enda_little_endian(r, ext_start, entry_end)?;

    let encoding = match (&fmt, bps) {
        (b"sowt", 16) => SampleEncoding::Int16Le,
        (b"twos", 16) => SampleEncoding::Int16Be,
        (b"in24", 24) => {
            // QuickTime spec: in24 defaults to big-endian unless `enda` != 0 specifies little-endian
            if enda_le.unwrap_or(false) {
                SampleEncoding::Int24Le
            } else {
                SampleEncoding::Int24Be
            }
        }
        (b"fl32", 32) => {
            if enda_le.unwrap_or(false) {
                SampleEncoding::Float32Le
            } else {
                SampleEncoding::Float32Be
            }
        }
        _ => return Ok(None),
    };
    Ok(Some((encoding, nch, false)))
}

fn parse_mov_audio_tracks<R: Read + Seek>(r: &mut R, file_size: u64) -> Result<Vec<AudioTrack>> {
    let moov = find_box(r, 0, file_size, b"moov")?
        .ok_or_else(|| Error::new(ErrorKind::InvalidData, "No moov box found"))?;

    let mut tracks = Vec::new();
    for (typ, _p0, d0, p1) in parse_boxes(r, moov.1, moov.2)? {
        if &typ != b"trak" {
            continue;
        }
        let mdia = match find_box(r, d0, p1, b"mdia")? { Some(b) => b, None => continue };
        let hdlr = match find_box(r, mdia.1, mdia.2, b"hdlr")? { Some(b) => b, None => continue };
        if hdlr.1 + 12 > hdlr.2 {
            continue;
        }
        r.seek(SeekFrom::Start(hdlr.1 + 8))?;
        let mut htype = [0u8; 4];
        r.read_exact(&mut htype)?;
        if &htype != b"soun" {
            continue;
        }

        let minf = match find_box(r, mdia.1, mdia.2, b"minf")? { Some(b) => b, None => continue };
        let stbl = match find_box(r, minf.1, minf.2, b"stbl")? { Some(b) => b, None => continue };
        let stsd = match find_box(r, stbl.1, stbl.2, b"stsd")? { Some(b) => b, None => continue };
        let stsc = match find_box(r, stbl.1, stbl.2, b"stsc")? { Some(b) => b, None => continue };
        let stco = find_box(r, stbl.1, stbl.2, b"stco")?;
        let co64 = find_box(r, stbl.1, stbl.2, b"co64")?;

        let (encoding, nch, non_interleaved) = match parse_stsd_audio(r, stsd.1, stsd.2)? {
            Some(v) => v,
            None => continue,
        };

        let mut offs: Vec<u64> = Vec::new();
        if let Some(b) = stco {
            if b.1 + 8 > b.2 {
                continue;
            }
            r.seek(SeekFrom::Start(b.1 + 4))?;
            let nc = read_u32_be(r)? as usize;
            offs.reserve(nc);
            for _ in 0..nc {
                offs.push(read_u32_be(r)? as u64);
            }
        } else if let Some(b) = co64 {
            if b.1 + 8 > b.2 {
                continue;
            }
            r.seek(SeekFrom::Start(b.1 + 4))?;
            let nc = read_u32_be(r)? as usize;
            offs.reserve(nc);
            for _ in 0..nc {
                offs.push(read_u64_be(r)?);
            }
        } else {
            continue;
        }

        if stsc.1 + 8 > stsc.2 || offs.is_empty() {
            continue;
        }
        r.seek(SeekFrom::Start(stsc.1 + 4))?;
        let ns = read_u32_be(r)? as usize;
        if ns == 0 {
            continue;
        }
        let mut stsc_e = Vec::with_capacity(ns);
        for _ in 0..ns {
            stsc_e.push((read_u32_be(r)? as usize, read_u32_be(r)? as usize, read_u32_be(r)?));
        }

        // O(chunks + stsc_entries) expansion of chunk frame counts
        let mut chunks = Vec::with_capacity(offs.len());
        let mut frame_cursor = 0usize;
        let mut stsc_idx = 0usize;
        for (ci, &off) in offs.iter().enumerate() {
            let chunk_num = ci + 1;
            while stsc_idx + 1 < stsc_e.len() && chunk_num >= stsc_e[stsc_idx + 1].0 {
                stsc_idx += 1;
            }
            let frames = stsc_e[stsc_idx].1;
            if frames > 0 {
                chunks.push(AudioChunk {
                    file_offset: off,
                    start_frame: frame_cursor,
                    frames,
                });
                frame_cursor = frame_cursor.saturating_add(frames);
            }
        }
        if frame_cursor >= PAGE_N * 3 {
            tracks.push(AudioTrack {
                encoding,
                nch,
                non_interleaved,
                total_frames: frame_cursor,
                chunks,
            });
        }
    }
    Ok(tracks)
}

fn parse_wav_audio_track<R: Read + Seek>(r: &mut R, file_size: u64) -> Result<AudioTrack> {
    if file_size < 44 {
        return Err(Error::new(ErrorKind::InvalidData, "WAV file too short"));
    }
    r.seek(SeekFrom::Start(0))?;
    let mut riff = [0u8; 12];
    r.read_exact(&mut riff)?;
    if &riff[0..4] != b"RIFF" || &riff[8..12] != b"WAVE" {
        return Err(Error::new(ErrorKind::InvalidData, "Not a RIFF/WAVE file"));
    }

    let mut pos = 12u64;
    let mut fmt_info: Option<(SampleEncoding, usize)> = None;
    let mut data_span: Option<(u64, u64)> = None;

    while pos + 8 <= file_size {
        r.seek(SeekFrom::Start(pos))?;
        let mut hdr = [0u8; 8];
        r.read_exact(&mut hdr)?;
        let id = [hdr[0], hdr[1], hdr[2], hdr[3]];
        let sz = u32::from_le_bytes([hdr[4], hdr[5], hdr[6], hdr[7]]) as u64;
        let payload = pos + 8;
        let chunk_end = payload.saturating_add(sz).min(file_size);

        if &id == b"fmt " && sz >= 16 {
            let mut fbuf = vec![0u8; (sz as usize).min(40)];
            r.read_exact(&mut fbuf)?;
            let mut fmt_tag = u16::from_le_bytes([fbuf[0], fbuf[1]]);
            let nch = u16::from_le_bytes([fbuf[2], fbuf[3]]) as usize;
            let sample_rate = u32::from_le_bytes([fbuf[4], fbuf[5], fbuf[6], fbuf[7]]) as f64;
            let bps = u16::from_le_bytes([fbuf[14], fbuf[15]]) as usize;

            if fmt_tag == 0xFFFE && fbuf.len() >= 26 {
                // WAVE_FORMAT_EXTENSIBLE: subformat GUID starts at byte 24, first 2 bytes hold real tag
                fmt_tag = u16::from_le_bytes([fbuf[24], fbuf[25]]);
            }

            if !is_valid_48khz(sample_rate) {
                return Err(Error::new(
                    ErrorKind::InvalidData,
                    format!("Unsupported WAV sample rate: {} Hz (expected 48000 Hz)", sample_rate),
                ));
            }
            if nch == 0 || nch > 64 {
                return Err(Error::new(ErrorKind::InvalidData, "Invalid WAV channel count"));
            }
            let enc = match (fmt_tag, bps) {
                (1, 16) => SampleEncoding::Int16Le,
                (1, 24) => SampleEncoding::Int24Le,
                (3, 32) => SampleEncoding::Float32Le,
                _ => {
                    return Err(Error::new(
                        ErrorKind::InvalidData,
                        format!("Unsupported WAV format tag={} bps={}", fmt_tag, bps),
                    ));
                }
            };
            fmt_info = Some((enc, nch));
        } else if &id == b"data" {
            data_span = Some((payload, chunk_end - payload));
            if fmt_info.is_some() {
                break;
            }
        }
        // RIFF chunks are word-aligned (padded to even byte boundary)
        pos = payload.saturating_add(sz + (sz & 1));
    }

    let (encoding, nch) = fmt_info.ok_or_else(|| Error::new(ErrorKind::InvalidData, "No WAV fmt chunk"))?;
    let (data_off, data_len) = data_span.ok_or_else(|| Error::new(ErrorKind::InvalidData, "No WAV data chunk"))?;
    let frame_bytes = (nch * encoding.bytes_per_sample()) as u64;
    let total_frames = (data_len / frame_bytes) as usize;
    if total_frames < PAGE_N * 3 {
        return Err(Error::new(ErrorKind::InvalidData, "WAV audio too short (< 3 pages)"));
    }

    Ok(AudioTrack {
        encoding,
        nch,
        non_interleaved: false,
        total_frames,
        chunks: vec![AudioChunk {
            file_offset: data_off,
            start_frame: 0,
            frames: total_frames,
        }],
    })
}

fn build_candidates(tracks: &[AudioTrack]) -> (Vec<StereoCandidate>, Vec<MonoCandidate>) {
    let mut stereo = Vec::new();
    let mut mono = Vec::new();

    // 1. Multi-channel tracks: priority Ch3/Ch4 (Atomos HDMI), then Ch1/Ch2, then remaining pairs
    for (ti, tr) in tracks.iter().enumerate() {
        let prefix = if tracks.len() > 1 { format!("T{}:", ti + 1) } else { String::new() };
        if tr.nch >= 4 {
            stereo.push(StereoCandidate::SingleTrack {
                track_idx: ti,
                ch_l: 2,
                ch_r: 3,
                label: format!("{}Ch3/Ch4", prefix),
            });
        }
        if tr.nch >= 2 {
            stereo.push(StereoCandidate::SingleTrack {
                track_idx: ti,
                ch_l: 0,
                ch_r: 1,
                label: format!("{}Ch1/Ch2", prefix),
            });
        }
        let mut c = 4;
        while c + 1 < tr.nch {
            stereo.push(StereoCandidate::SingleTrack {
                track_idx: ti,
                ch_l: c,
                ch_r: c + 1,
                label: format!("{}Ch{}/Ch{}", prefix, c + 1, c + 2),
            });
            c += 2;
        }
    }

    // 2. Paired standalone mono tracks (e.g. recorders splitting 4/8 ch into individual 1ch `soun` tracks)
    let mono_track_idxs: Vec<usize> = tracks
        .iter()
        .enumerate()
        .filter_map(|(i, t)| if t.nch == 1 { Some(i) } else { None })
        .collect();
    if mono_track_idxs.len() >= 4 {
        stereo.push(StereoCandidate::SplitTracks {
            track_l: mono_track_idxs[2],
            track_r: mono_track_idxs[3],
            label: format!("T{}/T{}", mono_track_idxs[2] + 1, mono_track_idxs[3] + 1),
        });
    }
    if mono_track_idxs.len() >= 2 {
        stereo.push(StereoCandidate::SplitTracks {
            track_l: mono_track_idxs[0],
            track_r: mono_track_idxs[1],
            label: format!("T{}/T{}", mono_track_idxs[0] + 1, mono_track_idxs[1] + 1),
        });
    }
    let mut mi = 4;
    while mi + 1 < mono_track_idxs.len() {
        stereo.push(StereoCandidate::SplitTracks {
            track_l: mono_track_idxs[mi],
            track_r: mono_track_idxs[mi + 1],
            label: format!("T{}/T{}", mono_track_idxs[mi] + 1, mono_track_idxs[mi + 1] + 1),
        });
        mi += 2;
    }

    // 3. Individual mono channels for Open uGyro v2 Mono (`0xA9`) fallback
    for (ti, tr) in tracks.iter().enumerate() {
        let prefix = if tracks.len() > 1 { format!("T{}:", ti + 1) } else { String::new() };
        for ch in 0..tr.nch {
            mono.push(MonoCandidate {
                track_idx: ti,
                ch,
                label: format!("{}Ch{}", prefix, ch + 1),
            });
        }
    }

    (stereo, mono)
}

fn check_cancelled(cancel_flag: &AtomicBool) -> Result<()> {
    if cancel_flag.load(Ordering::Relaxed) {
        Err(Error::new(ErrorKind::Interrupted, "Decoding cancelled"))
    } else {
        Ok(())
    }
}

fn decode_tracks_streaming<R: Read + Seek, F: FnMut(f64)>(
    r: &mut R,
    tracks: &[AudioTrack],
    cancel_flag: &AtomicBool,
    mut progress_cb: F,
) -> Result<DecodeResult> {
    if tracks.is_empty() {
        return Err(Error::new(ErrorKind::NotFound, "No compatible 48 kHz PCM audio tracks found"));
    }

    let hp = make_hpf(18_500.0, SAMPLE_RATE_HZ);
    let (cos_t, sin_t) = build_basis();
    let probe_frames = (PROBE_PAGES + 2) * PAGE_N;
    let (stereo_cands, mono_cands) = build_candidates(tracks);

    // Cache each track's ~3s probe window once so stereo, split-track, and mono probes never re-read I/O.
    let mut probe_cache: Vec<Option<Vec<Vec<f64>>>> = vec![None; tracks.len()];
    fn ensure_probe<R: Read + Seek>(
        r: &mut R,
        tracks: &[AudioTrack],
        probe_cache: &mut [Option<Vec<Vec<f64>>>],
        ti: usize,
        probe_frames: usize,
    ) -> Result<()> {
        if probe_cache[ti].is_none() {
            let tr = &tracks[ti];
            let all_chs: Vec<usize> = (0..tr.nch).collect();
            probe_cache[ti] = Some(tr.read_window(r, 0, probe_frames, &all_chs)?);
        }
        Ok(())
    }

    // Phase 1A: Fast ~3s probe on stereo candidate pairs (`0xA7` / `0xA6`)
    for cand in &stereo_cands {
        check_cancelled(cancel_flag)?;
        let (lock_res, total_frames, label) = match cand {
            StereoCandidate::SingleTrack { track_idx, ch_l, ch_r, label } => {
                ensure_probe(r, tracks, &mut probe_cache, *track_idx, probe_frames)?;
                let bufs = probe_cache[*track_idx].as_ref().unwrap();
                let res = probe_stereo_lock(&bufs[*ch_l], &bufs[*ch_r], &hp, &cos_t, &sin_t);
                (res, tracks[*track_idx].total_frames, label.as_str())
            }
            StereoCandidate::SplitTracks { track_l, track_r, label } => {
                ensure_probe(r, tracks, &mut probe_cache, *track_l, probe_frames)?;
                ensure_probe(r, tracks, &mut probe_cache, *track_r, probe_frames)?;
                let bl = &probe_cache[*track_l].as_ref().unwrap()[0];
                let br = &probe_cache[*track_r].as_ref().unwrap()[0];
                let n = tracks[*track_l].total_frames.min(tracks[*track_r].total_frames);
                let res = probe_stereo_lock(bl, br, &hp, &cos_t, &sin_t);
                (res, n, label.as_str())
            }
        };

        if let Ok(lock) = lock_res {
            // Release probe cache immediately before full-stream decode to keep peak memory minimal
            probe_cache.clear();
            // Phase 2A: Bounded-memory streaming decode across the entire audio track
            let n_pg = (total_frames.saturating_sub(lock.page_off)) / PAGE_N;
            let mut valid_pkts: Vec<(usize, [u8; 26])> = Vec::with_capacity(n_pg);
            let mut desc_buf = [0u8; 32];
            let mut desc_mask: u32 = 0;
            let mut descriptor: Option<UGyroDescriptor> = None;

            let mut pg_cursor = 0usize;
            while pg_cursor < n_pg {
                check_cancelled(cancel_flag)?;
                let block_pgs = (n_pg - pg_cursor).min(STREAM_BLOCK_PAGES);
                let core_start = lock.page_off + pg_cursor * PAGE_N;
                let core_end = core_start + block_pgs * PAGE_N;
                let pad_start = core_start.saturating_sub(HPF_HALF);
                let pad_end = (core_end + HPF_HALF).min(total_frames);
                let lead = core_start - pad_start;
                let win_len = pad_end - pad_start;

                let (raw_l, raw_r) = match cand {
                    StereoCandidate::SingleTrack { track_idx, ch_l, ch_r, .. } => {
                        let bufs = tracks[*track_idx].read_window(r, pad_start, win_len, &[*ch_l, *ch_r])?;
                        (bufs[0].clone(), bufs[1].clone())
                    }
                    StereoCandidate::SplitTracks { track_l, track_r, .. } => {
                        let bl = tracks[*track_l].read_window(r, pad_start, win_len, &[0])?;
                        let br = tracks[*track_r].read_window(r, pad_start, win_len, &[0])?;
                        (bl[0].clone(), br[0].clone())
                    }
                };

                let l_hp = apply_hpf(&raw_l, &hp);
                let r_hp = apply_hpf(&raw_r, &hp);

                for local_pg in 0..block_pgs {
                    let ps = lead + local_pg * PAGE_N;
                    let bl = demod_page_bytes(&l_hp, ps, &lock.ref_l, &cos_t, &sin_t);
                    let br = demod_page_bytes(&r_hp, ps, &lock.ref_r, &cos_t, &sin_t);
                    let mut pkt = [0u8; 26];
                    pkt[..13].copy_from_slice(&bl);
                    pkt[13..].copy_from_slice(&br);
                    let want = u16::from_le_bytes([pkt[24], pkt[25]]);
                    if pkt[0] != lock.magic || crc16_ccitt(&pkt[..24]) != want {
                        continue;
                    }
                    if lock.magic == MAGIC_V2_STEREO && descriptor.is_none() {
                        let slot = (pkt[1] & 0x1F) as usize;
                        desc_buf[slot] = pkt[23];
                        desc_mask |= 1u32 << slot;
                        if desc_mask == 0xFFFF_FFFF {
                            descriptor = parse_descriptor(&desc_buf);
                        }
                    }
                    valid_pkts.push((pg_cursor + local_pg, pkt));
                }

                pg_cursor += block_pgs;
                progress_cb(pg_cursor as f64 / n_pg.max(1) as f64);
            }

            return finalize_stereo_packets(
                lock.magic,
                lock.page_off,
                n_pg,
                label,
                valid_pkts,
                descriptor,
            );
        }
    }

    // Phase 1B: Fast ~3s probe on individual channels for Open uGyro v2 Mono (`0xA9`)
    for cand in &mono_cands {
        check_cancelled(cancel_flag)?;
        ensure_probe(r, tracks, &mut probe_cache, cand.track_idx, probe_frames)?;
        let ch_probe = &probe_cache[cand.track_idx].as_ref().unwrap()[cand.ch];
        if let Ok(lock) = probe_mono_lock(ch_probe, &hp, &cos_t, &sin_t) {
            probe_cache.clear();
            let tr = &tracks[cand.track_idx];
            let total_frames = tr.total_frames;
            let n_pg = (total_frames.saturating_sub(lock.page_off)) / PAGE_N;
            let mut valid_pkts: Vec<(usize, [u8; 13])> = Vec::with_capacity(n_pg);
            let mut desc_buf = [0u8; 32];
            let mut desc_mask: u32 = 0;
            let mut descriptor: Option<UGyroDescriptor> = None;

            let mut pg_cursor = 0usize;
            while pg_cursor < n_pg {
                check_cancelled(cancel_flag)?;
                let block_pgs = (n_pg - pg_cursor).min(STREAM_BLOCK_PAGES);
                let core_start = lock.page_off + pg_cursor * PAGE_N;
                let core_end = core_start + block_pgs * PAGE_N;
                let pad_start = core_start.saturating_sub(HPF_HALF);
                let pad_end = (core_end + HPF_HALF).min(total_frames);
                let lead = core_start - pad_start;
                let win_len = pad_end - pad_start;

                let raw_c = tr.read_window(r, pad_start, win_len, &[cand.ch])?;
                let c_hp = apply_hpf(&raw_c[0], &hp);

                for local_pg in 0..block_pgs {
                    let ps = lead + local_pg * PAGE_N;
                    let pkt = demod_page_bytes(&c_hp, ps, &lock.ref_c, &cos_t, &sin_t);
                    let want = u16::from_le_bytes([pkt[11], pkt[12]]);
                    if pkt[0] != MAGIC_V2_MONO || crc16_ccitt(&pkt[..11]) != want {
                        continue;
                    }
                    if descriptor.is_none() {
                        let slot = (pkt[1] & 0x1F) as usize;
                        desc_buf[slot] = pkt[10];
                        desc_mask |= 1u32 << slot;
                        if desc_mask == 0xFFFF_FFFF {
                            descriptor = parse_descriptor(&desc_buf);
                        }
                    }
                    valid_pkts.push((pg_cursor + local_pg, pkt));
                }

                pg_cursor += block_pgs;
                progress_cb(pg_cursor as f64 / n_pg.max(1) as f64);
            }

            return finalize_mono_packets(
                lock.page_off,
                n_pg,
                &cand.label,
                valid_pkts,
                descriptor,
            );
        }
    }

    Err(Error::new(
        ErrorKind::NotFound,
        "No Open uGyro telemetry found in audio tracks",
    ))
}

/// Streaming zero-copy Open uGyro decoder for QuickTime/MP4 streams (skips all video `mdat`).
pub fn decode_mov_stream_with_progress<R: Read + Seek, F: FnMut(f64)>(
    r: &mut R,
    file_size: u64,
    cancel_flag: &AtomicBool,
    progress_cb: F,
) -> Result<DecodeResult> {
    let tracks = parse_mov_audio_tracks(r, file_size)?;
    decode_tracks_streaming(r, &tracks, cancel_flag, progress_cb)
}

/// Streaming zero-copy Open uGyro decoder for QuickTime/MP4 streams.
pub fn decode_mov_stream<R: Read + Seek>(r: &mut R, file_size: u64) -> Result<DecodeResult> {
    let cancel = AtomicBool::new(false);
    decode_mov_stream_with_progress(r, file_size, &cancel, |_| {})
}

/// Streaming Open uGyro decoder for RIFF/WAVE (`.wav`) streams (16/24-bit PCM or 32-bit float @ 48 kHz).
pub fn decode_wav_stream_with_progress<R: Read + Seek, F: FnMut(f64)>(
    r: &mut R,
    file_size: u64,
    cancel_flag: &AtomicBool,
    progress_cb: F,
) -> Result<DecodeResult> {
    let track = parse_wav_audio_track(r, file_size)?;
    decode_tracks_streaming(r, &[track], cancel_flag, progress_cb)
}

/// Streaming Open uGyro decoder for RIFF/WAVE (`.wav`) streams.
pub fn decode_wav_stream<R: Read + Seek>(r: &mut R, file_size: u64) -> Result<DecodeResult> {
    let cancel = AtomicBool::new(false);
    decode_wav_stream_with_progress(r, file_size, &cancel, |_| {})
}

/// Auto-detect container (`.wav` RIFF/WAVE or `.mov`/`.mp4` ISOBMFF/QuickTime) and decode Open uGyro.
pub fn decode_auto_stream_with_progress<R: Read + Seek, F: FnMut(f64)>(
    r: &mut R,
    file_size: u64,
    cancel_flag: &AtomicBool,
    progress_cb: F,
) -> Result<DecodeResult> {
    if file_size < 12 {
        return Err(Error::new(ErrorKind::InvalidData, "Input stream too short"));
    }
    r.seek(SeekFrom::Start(0))?;
    let mut head = [0u8; 12];
    r.read_exact(&mut head)?;
    if &head[0..4] == b"RIFF" && &head[8..12] == b"WAVE" {
        decode_wav_stream_with_progress(r, file_size, cancel_flag, progress_cb)
    } else {
        decode_mov_stream_with_progress(r, file_size, cancel_flag, progress_cb)
    }
}

/// Auto-detect container (`.wav` or `.mov`/`.mp4`) and decode Open uGyro.
pub fn decode_auto_stream<R: Read + Seek>(r: &mut R, file_size: u64) -> Result<DecodeResult> {
    let cancel = AtomicBool::new(false);
    decode_auto_stream_with_progress(r, file_size, &cancel, |_| {})
}

// ---- Reference Encoder (for self-tests & third-party hardware/firmware reference) ----

pub fn build_descriptor(
    model: &str,
    imu_rate_hz: u16,
    tick_stride: u8,
    scale_lsb_per_dps: f64,
    orientation: &str,
    readout_ms: f64,
    av_offset_s: f64,
) -> [u8; 32] {
    build_descriptor_with_flags(
        model,
        imu_rate_hz,
        (tick_stride & 0x0F) << 4,
        scale_lsb_per_dps,
        orientation,
        0,
        readout_ms,
        av_offset_s,
    )
}

#[allow(clippy::too_many_arguments)]
pub fn build_descriptor_with_flags(
    model: &str,
    imu_rate_hz: u16,
    flags: u8,
    scale_lsb_per_dps: f64,
    orientation: &str,
    readout_dir: u8,
    readout_ms: f64,
    av_offset_s: f64,
) -> [u8; 32] {
    let mut d = [0u8; 32];
    d[0..3].copy_from_slice(b"UG2");
    d[3] = flags;
    d[4..6].copy_from_slice(&imu_rate_hz.to_le_bytes());
    let q4 = (scale_lsb_per_dps * 16.0).round().clamp(1.0, 65535.0) as u16;
    d[6..8].copy_from_slice(&q4.to_le_bytes());
    let ob = orientation.as_bytes();
    d[8..11].copy_from_slice(&ob[..3.min(ob.len())]);
    d[11] = readout_dir;
    let r10 = (readout_ms * 100.0).round().clamp(0.0, 65535.0) as u16;
    d[12..14].copy_from_slice(&r10.to_le_bytes());
    let av100 = (av_offset_s * 10000.0).round().clamp(-32768.0, 32767.0) as i16;
    d[14..16].copy_from_slice(&av100.to_le_bytes());
    let mb = model.as_bytes();
    let ml = mb.len().min(15);
    d[16..16 + ml].copy_from_slice(&mb[..ml]);
    d[31] = crc8_smbus(&d[0..31]);
    d
}

pub fn encode_mono_packet(
    pg_seq: u8,
    imu_seq: u16,
    sample: (i16, i16, i16),
    desc: &[u8; 32],
) -> [u8; 13] {
    let mut pkt = [0u8; 13];
    pkt[0] = MAGIC_V2_MONO;
    pkt[1] = pg_seq;
    pkt[2..4].copy_from_slice(&imu_seq.to_le_bytes());
    pkt[4..6].copy_from_slice(&sample.0.to_le_bytes());
    pkt[6..8].copy_from_slice(&sample.1.to_le_bytes());
    pkt[8..10].copy_from_slice(&sample.2.to_le_bytes());
    pkt[10] = desc[(pg_seq & 0x1F) as usize];
    let crc = crc16_ccitt(&pkt[..11]);
    pkt[11..13].copy_from_slice(&crc.to_le_bytes());
    pkt
}

pub fn modulate_symbol(byte_val: u8, amp: f64) -> [f64; SYM_N] {
    let (ei, eq) = pilot_expected(byte_val);
    let mut out = [0.0f64; SYM_N];
    const TAPER: usize = 8;
    for (n, dst) in out.iter_mut().enumerate() {
        let m = (n + FFT_N - CP_N) % FFT_N;
        let mut s = 0.0;
        for bi in 0..4 {
            let ph = 2.0 * PI * (BINS[bi] as f64) * (m as f64) / (FFT_N as f64);
            s += ei[bi] * ph.cos() + eq[bi] * ph.sin();
        }
        let w = if n < TAPER {
            0.5 * (1.0 - (PI * (n as f64 + 0.5) / (TAPER as f64)).cos())
        } else if n >= SYM_N - TAPER {
            let t = SYM_N - 1 - n;
            0.5 * (1.0 - (PI * (t as f64 + 0.5) / (TAPER as f64)).cos())
        } else {
            1.0
        };
        *dst = amp * s * w;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    fn pack_6bit(buf: &mut [u8], idx: usize, val: i32) {
        let u = (val & 0x3F) as u32;
        let bit = idx * 6;
        let by = bit >> 3;
        let sh = bit & 7;
        buf[by] |= (u << sh) as u8;
        if sh > 2 {
            buf[by + 1] |= (u >> (8 - sh)) as u8;
        }
    }

    fn inject_page_lpf(dst: &mut [f64], bytes_13: &[u8; 13], pilot: u8, amp: f64) {
        assert_eq!(dst.len(), PAGE_N);
        let orig = dst.to_vec();
        for sym in 2..16 {
            let b = if sym == 2 { pilot } else { bytes_13[sym - 3] };
            let w = modulate_symbol(b, amp);
            for k in 0..SYM_N {
                let n = sym * SYM_N + k;
                let n1 = (n + 1).min(PAGE_N - 1);
                let n3 = (n + 3).min(PAGE_N - 1);
                let y = (16.0 * orig[n] + 9.0 * (orig[n - 1] + orig[n1]) - (orig[n - 3] + orig[n3])) / 32.0;
                dst[n] = y + w[k];
            }
        }
    }

    fn make_stereo_v2_pcm(
        desc: &[u8; 32],
        n_pages: usize,
        lead_in: usize,
        scale_amp: f64,
        noise_scale: f64,
    ) -> (Vec<f64>, Vec<f64>, Vec<(i16, i16, i16)>) {
        let total = lead_in + n_pages * PAGE_N + 512;
        let mut ch_l = vec![0.0f64; total];
        let mut ch_r = vec![0.0f64; total];
        for i in 0..total {
            let t = i as f64 / SAMPLE_RATE_HZ;
            ch_l[i] = noise_scale * (0.36 * (2.0 * PI * 880.0 * t).sin() + 0.12 * (2.0 * PI * 3200.0 * t).cos());
            ch_r[i] = noise_scale * (0.33 * (2.0 * PI * 1320.0 * t).sin() - 0.15 * (2.0 * PI * 4100.0 * t).cos());
        }

        let mut expected = Vec::new();
        let mut seq: u16 = 100;
        let stride = (((desc[3] >> 4) & 0x0F).max(1)) as u16;
        for pg in 0..n_pages {
            let mut pkt = [0u8; 26];
            pkt[0] = MAGIC_V2_STEREO;
            pkt[1] = pg as u8;
            let n_samp = 4usize;
            pkt[2] = n_samp as u8;
            pkt[3..5].copy_from_slice(&seq.to_le_bytes());

            let base_x = (pg as i16) * 10 - 200;
            let base_y = -(pg as i16) * 7 + 150;
            let base_z = (pg as i16) * 5;
            pkt[5..7].copy_from_slice(&base_x.to_le_bytes());
            pkt[7..9].copy_from_slice(&base_y.to_le_bytes());
            pkt[9..11].copy_from_slice(&base_z.to_le_bytes());
            expected.push((base_x, base_y, base_z));
            let (mut cx, mut cy, mut cz) = (base_x as i32, base_y as i32, base_z as i32);
            for i in 1..n_samp {
                let (dx, dy, dz) = (3, -2, 5);
                cx += dx;
                cy += dy;
                cz += dz;
                pack_6bit(&mut pkt[11..23], (i - 1) * 3, dx);
                pack_6bit(&mut pkt[11..23], (i - 1) * 3 + 1, dy);
                pack_6bit(&mut pkt[11..23], (i - 1) * 3 + 2, dz);
                expected.push((cx as i16, cy as i16, cz as i16));
            }
            pkt[23] = desc[pg & 31];
            let crc = crc16_ccitt(&pkt[..24]);
            pkt[24..26].copy_from_slice(&crc.to_le_bytes());
            seq = seq.wrapping_add((n_samp as u16) * stride);

            let p0 = lead_in + pg * PAGE_N;
            let mut bl = [0u8; 13];
            let mut br = [0u8; 13];
            bl.copy_from_slice(&pkt[..13]);
            br.copy_from_slice(&pkt[13..]);
            inject_page_lpf(&mut ch_l[p0..p0 + PAGE_N], &bl, PILOT_STEREO_L, scale_amp);
            inject_page_lpf(&mut ch_r[p0..p0 + PAGE_N], &br, PILOT_STEREO_R, scale_amp);
        }
        (ch_l, ch_r, expected)
    }

    fn box_wrap(typ: &[u8; 4], payload: &[u8]) -> Vec<u8> {
        let sz = (8 + payload.len()) as u32;
        let mut out = Vec::with_capacity(sz as usize);
        out.extend_from_slice(&sz.to_be_bytes());
        out.extend_from_slice(typ);
        out.extend_from_slice(payload);
        out
    }

    fn build_minimal_mov(
        tracks_spec: &[(Vec<u8>, Vec<u8>, usize)], // (stsd_entry_bytes, raw_mdat_audio, total_frames)
    ) -> Vec<u8> {
        // Place mdat first, then moov at tail (exact external recorder layout)
        let mut mdat_body = Vec::new();
        let mut offsets = Vec::new();
        for (_stsd_entry, raw, _frames) in tracks_spec {
            offsets.push(8u32 + mdat_body.len() as u32);
            mdat_body.extend_from_slice(raw);
        }
        let mdat = box_wrap(b"mdat", &mdat_body);

        let mut moov_body = Vec::new();
        for (idx, (stsd_entry, _raw, frames)) in tracks_spec.iter().enumerate() {
            let mut stsd_payload = Vec::new();
            stsd_payload.extend_from_slice(&0u32.to_be_bytes()); // version/flags
            stsd_payload.extend_from_slice(&1u32.to_be_bytes()); // entry_count
            stsd_payload.extend_from_slice(stsd_entry);
            let stsd = box_wrap(b"stsd", &stsd_payload);

            // Split into 2 chunks to exercise multi-chunk streaming window reads
            let half = frames / 2;
            let rem = frames - half;
            let bytes_per_frame = _raw.len() / *frames;
            let mut stsc_p = Vec::new();
            stsc_p.extend_from_slice(&0u32.to_be_bytes());
            stsc_p.extend_from_slice(&2u32.to_be_bytes());
            stsc_p.extend_from_slice(&1u32.to_be_bytes());
            stsc_p.extend_from_slice(&(half as u32).to_be_bytes());
            stsc_p.extend_from_slice(&1u32.to_be_bytes());
            stsc_p.extend_from_slice(&2u32.to_be_bytes());
            stsc_p.extend_from_slice(&(rem as u32).to_be_bytes());
            stsc_p.extend_from_slice(&1u32.to_be_bytes());
            let stsc = box_wrap(b"stsc", &stsc_p);

            let mut stco_p = Vec::new();
            stco_p.extend_from_slice(&0u32.to_be_bytes());
            stco_p.extend_from_slice(&2u32.to_be_bytes());
            stco_p.extend_from_slice(&offsets[idx].to_be_bytes());
            stco_p.extend_from_slice(&(offsets[idx] + (half * bytes_per_frame) as u32).to_be_bytes());
            let stco = box_wrap(b"stco", &stco_p);

            let mut stbl_p = Vec::new();
            stbl_p.extend_from_slice(&stsd);
            stbl_p.extend_from_slice(&stsc);
            stbl_p.extend_from_slice(&stco);
            let minf = box_wrap(b"minf", &box_wrap(b"stbl", &stbl_p));

            let mut hdlr_p = vec![0u8; 12];
            hdlr_p[8..12].copy_from_slice(b"soun");
            let hdlr = box_wrap(b"hdlr", &hdlr_p);

            let mut mdia_p = Vec::new();
            mdia_p.extend_from_slice(&hdlr);
            mdia_p.extend_from_slice(&minf);
            let trak = box_wrap(b"trak", &box_wrap(b"mdia", &mdia_p));
            moov_body.extend_from_slice(&trak);
        }

        let moov = box_wrap(b"moov", &moov_body);
        let mut file = mdat;
        file.extend_from_slice(&moov);
        file
    }

    fn build_stsd_v1_entry(fmt: &[u8; 4], nch: u16, bps: u16, sample_rate_hz: u32, enda_le: Option<bool>) -> Vec<u8> {
        let mut ext = Vec::new();
        if let Some(le) = enda_le {
            let enda = box_wrap(b"enda", &(if le { 1u16 } else { 0u16 }).to_be_bytes());
            ext.extend_from_slice(&box_wrap(b"wave", &enda));
        }
        let mut entry = vec![0u8; 52];
        let total_sz = (52 + ext.len()) as u32;
        entry[0..4].copy_from_slice(&total_sz.to_be_bytes());
        entry[4..8].copy_from_slice(fmt);
        entry[14..16].copy_from_slice(&1u16.to_be_bytes());
        entry[16..18].copy_from_slice(&1u16.to_be_bytes()); // version 1
        entry[24..26].copy_from_slice(&nch.to_be_bytes());
        entry[26..28].copy_from_slice(&bps.to_be_bytes());
        entry[32..36].copy_from_slice(&(sample_rate_hz << 16).to_be_bytes());
        entry.extend_from_slice(&ext);
        entry
    }

    fn build_stsd_v2_lpcm(nch: u32, bits: u32, sample_rate: f64, flags: u32) -> Vec<u8> {
        let mut entry = vec![0u8; 72];
        entry[0..4].copy_from_slice(&72u32.to_be_bytes());
        entry[4..8].copy_from_slice(b"lpcm");
        entry[14..16].copy_from_slice(&1u16.to_be_bytes());
        entry[16..18].copy_from_slice(&2u16.to_be_bytes()); // version 2
        entry[36..40].copy_from_slice(&72u32.to_be_bytes());
        entry[40..48].copy_from_slice(&sample_rate.to_be_bytes());
        entry[48..52].copy_from_slice(&nch.to_be_bytes());
        entry[52..56].copy_from_slice(&0x7F00_0000u32.to_be_bytes());
        entry[56..60].copy_from_slice(&bits.to_be_bytes());
        entry[60..64].copy_from_slice(&flags.to_be_bytes());
        entry
    }

    fn build_wav(fmt_tag: u16, nch: u16, bps: u16, sample_rate: u32, data: &[u8]) -> Vec<u8> {
        let mut fmt_body = Vec::with_capacity(16);
        fmt_body.extend_from_slice(&fmt_tag.to_le_bytes());
        fmt_body.extend_from_slice(&nch.to_le_bytes());
        fmt_body.extend_from_slice(&sample_rate.to_le_bytes());
        let byte_rate = sample_rate * (nch as u32) * (bps as u32 / 8);
        let block_align = nch * (bps / 8);
        fmt_body.extend_from_slice(&byte_rate.to_le_bytes());
        fmt_body.extend_from_slice(&block_align.to_le_bytes());
        fmt_body.extend_from_slice(&bps.to_le_bytes());

        let mut body = Vec::new();
        body.extend_from_slice(b"WAVE");
        body.extend_from_slice(b"fmt ");
        body.extend_from_slice(&(fmt_body.len() as u32).to_le_bytes());
        body.extend_from_slice(&fmt_body);
        body.extend_from_slice(b"data");
        body.extend_from_slice(&(data.len() as u32).to_le_bytes());
        body.extend_from_slice(data);

        let mut out = Vec::with_capacity(8 + body.len());
        out.extend_from_slice(b"RIFF");
        out.extend_from_slice(&(body.len() as u32).to_le_bytes());
        out.extend_from_slice(&body);
        out
    }

    #[test]
    fn test_s1h_descriptor_crc8_exact_match() {
        let d = build_descriptor("Panasonic S1H", 250, 2, 128.0, "XYZ", 22.5, 0.0);
        assert_eq!(d[31], 0xDE);
        let parsed = parse_descriptor(&d).expect("valid UG2 descriptor");
        assert_eq!(parsed.model, "Panasonic S1H");
        assert_eq!(parsed.imu_rate_hz, 250);
        assert_eq!(parsed.tick_stride, 2);
        assert!((parsed.scale_lsb_per_dps - 128.0).abs() < 1e-6);
        assert_eq!(parsed.orientation, "XYZ");
        assert!((parsed.readout_ms.unwrap() - 22.5).abs() < 1e-6);

        // Verify a known reference 32-byte UG2 descriptor byte vector (CRC-8 = 0x35)
        let fw_desc: [u8; 32] = [
            0x55, 0x47, 0x32, 0x20, 0xFA, 0x00, 0x00, 0x08,
            0x7A, 0x78, 0x59, 0x00, 0xCA, 0x08, 0xAA, 0x05,
            0x50, 0x61, 0x6E, 0x61, 0x73, 0x6F, 0x6E, 0x69,
            0x63, 0x20, 0x53, 0x31, 0x48, 0x00, 0x00, 0x35,
        ];
        let fw_parsed = parse_descriptor(&fw_desc).expect("live S1H firmware UG2 descriptor");
        assert_eq!(fw_parsed.orientation, "zxY");
        assert!((fw_parsed.av_offset_s - 0.145).abs() < 1e-6);
        assert!((fw_parsed.readout_ms.unwrap() - 22.5).abs() < 1e-6);
        assert_eq!(
            build_descriptor("Panasonic S1H", 250, 2, 128.0, "zxY", 22.5, 0.145),
            fw_desc
        );
    }

    #[test]
    fn test_open_ugyro_v2_roundtrip_with_speech_noise_and_offset() {
        let desc = build_descriptor("ESP32-HotShoe", 200, 1, 65.5, "YXz", 15.0, 0.002);
        let n_pages = 50usize;
        let lead_in = 371usize;
        // Exact ultra-quiet firmware amplitude in 16-bit LSB scale: amp16=8 -> A = 8 * sqrt(2)/2
        let (mut ch_l, mut ch_r, expected_pts) =
            make_stereo_v2_pcm(&desc, n_pages, lead_in, 8.0 * 0.70710678, 32768.0);
        for v in &mut ch_l { *v = v.round(); }
        for v in &mut ch_r { *v = v.round(); }

        let res = decode_stereo(&ch_l, &ch_r, "Ch3/Ch4").expect("decode Open uGyro v2");
        assert_eq!(res.protocol, "Open-uGyro-v2");
        assert_eq!(res.crc_ok, n_pages);
        assert!(res.page_offset.abs_diff(lead_in) <= CP_N / 2);
        assert!(res.descriptor_verified);
        assert_eq!(res.descriptor.model, "ESP32-HotShoe");
        assert_eq!(res.descriptor.imu_rate_hz, 200);
        assert_eq!(res.descriptor.orientation, "YXz");
        assert!((res.descriptor.scale_lsb_per_dps - 65.5).abs() < 1e-6);
        assert!((res.descriptor.readout_ms.unwrap() - 15.0).abs() < 1e-6);
        assert!((res.descriptor.av_offset_s - 0.002).abs() < 1e-6);
        assert_eq!(res.samples.len(), expected_pts.len());
        for (got, want) in res.samples.iter().zip(expected_pts.iter()) {
            assert_eq!((got.raw_gx, got.raw_gy, got.raw_gz), *want);
        }
    }

    #[test]
    fn test_open_ugyro_v2_mono_roundtrip_and_wav_float32() {
        let desc = build_descriptor_with_flags(
            "TRS-Mono-IMU",
            47,
            0x11, // tick_stride=1, mono=1
            65.5,
            "zyX",
            0,
            12.0,
            -0.004,
        );
        let n_pages = 48usize;
        let lead_in = 193usize;
        let total = lead_in + n_pages * PAGE_N + 512;

        // Left channel: loud audible voice/LTC only (no uGyro); Right channel: speech + Mono 0xA9 @ -68.9 dBFS
        let mut ch_l = vec![0.0f64; total];
        let mut ch_r = vec![0.0f64; total];
        for i in 0..total {
            let t = i as f64 / SAMPLE_RATE_HZ;
            ch_l[i] = 0.5 * (2.0 * PI * 1200.0 * t).sin();
            ch_r[i] = 0.35 * (2.0 * PI * 660.0 * t).sin();
        }

        let mut expected = Vec::with_capacity(n_pages);
        let norm_amp = (8.0 * 0.70710678) / 32768.0;
        for pg in 0..n_pages {
            let sample = ((pg as i16) * 25 - 400, -(pg as i16) * 19 + 300, (pg as i16) * 13);
            expected.push(sample);
            let pkt = encode_mono_packet(pg as u8, 500 + pg as u16, sample, &desc);
            let p0 = lead_in + pg * PAGE_N;
            inject_page_lpf(&mut ch_r[p0..p0 + PAGE_N], &pkt, PILOT_MONO, norm_amp);
        }

        // Pack into 32-bit IEEE float stereo WAV (`[-1.0, +1.0]` normalized!)
        let mut wav_data = Vec::with_capacity(total * 2 * 4);
        for i in 0..total {
            wav_data.extend_from_slice(&(ch_l[i] as f32).to_le_bytes());
            wav_data.extend_from_slice(&(ch_r[i] as f32).to_le_bytes());
        }
        let wav = build_wav(3, 2, 32, 48_000, &wav_data);
        let sz = wav.len() as u64;
        let mut cur = Cursor::new(wav);
        let res = decode_auto_stream(&mut cur, sz).expect("decode Mono 0xA9 from float32 WAV");
        assert_eq!(res.protocol, "Open-uGyro-v2-Mono");
        assert_eq!(res.channel_label, "Ch2");
        assert_eq!(res.crc_ok, n_pages);
        assert!(res.descriptor_verified);
        assert_eq!(res.descriptor.model, "TRS-Mono-IMU");
        assert_eq!(res.descriptor.orientation, "zyX");
        assert!((res.descriptor.av_offset_s - (-0.004)).abs() < 1e-6);
        assert_eq!(res.samples.len(), expected.len());
        for (got, want) in res.samples.iter().zip(expected.iter()) {
            assert_eq!((got.raw_gx, got.raw_gy, got.raw_gz), *want);
        }
    }

    #[test]
    fn test_mov_containers_lpcm_v2_in24_be_split_mono_and_cancel() {
        let desc = build_descriptor("BMD-Assist", 250, 2, 128.0, "zxY", 18.0, 0.01);
        let n_pages = 40usize;
        let lead_in = 83usize;
        let norm_amp = (8.0 * 0.70710678) / 32768.0;
        let (ch_l, ch_r, expected) = make_stereo_v2_pcm(&desc, n_pages, lead_in, norm_amp, 1.0);
        let total = ch_l.len();

        // 1) QuickTime v2 `lpcm` 32-bit float big-endian stereo
        let mut raw_f32_be = Vec::with_capacity(total * 8);
        for i in 0..total {
            raw_f32_be.extend_from_slice(&(ch_l[i] as f32).to_be_bytes());
            raw_f32_be.extend_from_slice(&(ch_r[i] as f32).to_be_bytes());
        }
        // flags = float(0x01) | big_endian(0x02) | packed(0x08) = 0x0B
        let stsd_lpcm = build_stsd_v2_lpcm(2, 32, 48_000.0, 0x0B);
        let mov_lpcm = build_minimal_mov(&[(stsd_lpcm, raw_f32_be, total)]);
        let mut progress_steps = 0usize;
        let cancel = AtomicBool::new(false);
        let res = decode_auto_stream_with_progress(
            &mut Cursor::new(&mov_lpcm),
            mov_lpcm.len() as u64,
            &cancel,
            |p| {
                assert!((0.0..=1.0).contains(&p));
                progress_steps += 1;
            },
        )
        .expect("decode QuickTime v2 lpcm float32 BE");
        assert_eq!(res.descriptor.model, "BMD-Assist");
        assert_eq!(res.samples.len(), expected.len());
        assert!(progress_steps >= 1);

        // Verify cancellation aborts cleanly
        cancel.store(true, Ordering::Relaxed);
        let err = decode_auto_stream_with_progress(
            &mut Cursor::new(&mov_lpcm),
            mov_lpcm.len() as u64,
            &cancel,
            |_| {},
        )
        .unwrap_err();
        assert_eq!(err.kind(), ErrorKind::Interrupted);

        // 2) Two separate 1-channel `in24` big-endian tracks (no `enda` -> QuickTime spec BE)
        let encode_i24_be = |buf: &[f64]| -> Vec<u8> {
            let mut out = Vec::with_capacity(buf.len() * 3);
            for &v in buf {
                let s = (v * 8_388_608.0).round().clamp(-8_388_608.0, 8_388_607.0) as i32;
                out.push(((s >> 16) & 0xFF) as u8);
                out.push(((s >> 8) & 0xFF) as u8);
                out.push((s & 0xFF) as u8);
            }
            out
        };
        let stsd_in24_be = build_stsd_v1_entry(b"in24", 1, 24, 48_000, None);
        let mov_split = build_minimal_mov(&[
            (stsd_in24_be.clone(), encode_i24_be(&ch_l), total),
            (stsd_in24_be, encode_i24_be(&ch_r), total),
        ]);
        let res_split = decode_auto_stream(&mut Cursor::new(&mov_split), mov_split.len() as u64)
            .expect("decode split 1ch in24 BE tracks");
        assert_eq!(res_split.channel_label, "T1/T2");
        assert_eq!(res_split.samples.len(), expected.len());

        // 3) Atomos-style `in24` little-endian with `wave/enda=1`
        let mut raw_in24_le = Vec::with_capacity(total * 6);
        for i in 0..total {
            for v in [ch_l[i], ch_r[i]] {
                let s = (v * 8_388_608.0).round().clamp(-8_388_608.0, 8_388_607.0) as i32;
                raw_in24_le.push((s & 0xFF) as u8);
                raw_in24_le.push(((s >> 8) & 0xFF) as u8);
                raw_in24_le.push(((s >> 16) & 0xFF) as u8);
            }
        }
        let stsd_in24_le = build_stsd_v1_entry(b"in24", 2, 24, 48_000, Some(true));
        let mov_le = build_minimal_mov(&[(stsd_in24_le, raw_in24_le, total)]);
        let res_le = decode_auto_stream(&mut Cursor::new(&mov_le), mov_le.len() as u64)
            .expect("decode in24 LE with enda=1");
        assert_eq!(res_le.samples.len(), expected.len());

        // 4) Non-48 kHz sample rate (44.1 kHz) must be rejected cleanly
        let stsd_44k = build_stsd_v1_entry(b"sowt", 2, 16, 44_100, None);
        let raw_16 = vec![0u8; total * 4];
        let mov_44k = build_minimal_mov(&[(stsd_44k, raw_16, total)]);
        let err_44k = decode_auto_stream(&mut Cursor::new(&mov_44k), mov_44k.len() as u64).unwrap_err();
        assert_eq!(err_44k.kind(), ErrorKind::NotFound);
    }

    #[test]
    fn test_streaming_multi_block_matches_full_decode() {
        // > STREAM_BLOCK_PAGES (256) pages to exercise cross-block HPF overlap stitching
        let desc = build_descriptor("LongClip-Cam", 250, 2, 128.0, "XYZ", 20.0, 0.0);
        let n_pages = 310usize;
        let lead_in = 517usize;
        let norm_amp = (8.0 * 0.70710678) / 32768.0;
        let (ch_l, ch_r, expected) = make_stereo_v2_pcm(&desc, n_pages, lead_in, norm_amp, 0.8);
        let total = ch_l.len();

        let mut wav_data = Vec::with_capacity(total * 4);
        for i in 0..total {
            let l16 = (ch_l[i] * 32768.0).round().clamp(-32768.0, 32767.0) as i16;
            let r16 = (ch_r[i] * 32768.0).round().clamp(-32768.0, 32767.0) as i16;
            wav_data.extend_from_slice(&l16.to_le_bytes());
            wav_data.extend_from_slice(&r16.to_le_bytes());
        }
        let wav = build_wav(1, 2, 16, 48_000, &wav_data);
        let res = decode_auto_stream(&mut Cursor::new(&wav), wav.len() as u64)
            .expect("multi-block streaming decode");
        assert_eq!(res.crc_ok, n_pages);
        assert_eq!(res.samples.len(), expected.len());
        for (got, want) in res.samples.iter().zip(expected.iter()) {
            assert_eq!((got.raw_gx, got.raw_gy, got.raw_gz), *want);
        }
    }

    #[test]
    fn test_legacy_v11_0xa6_axis_mapping_and_fast_non_ugyro_reject() {
        // 1) Legacy 0xA6 (yaw, pitch, roll) -> Gyroflow XYZ (-yaw, -pitch, +roll)
        let n_pages = 16usize;
        let lead_in = 129usize;
        let total = lead_in + n_pages * PAGE_N + 512;
        let mut ch_l = vec![0.0f64; total];
        let mut ch_r = vec![0.0f64; total];
        let norm_amp = (8.0 * 0.70710678) / 32768.0;
        let mut expected = Vec::new();
        let mut seq = 200u16;

        for pg in 0..n_pages {
            let mut pkt = [0u8; 26];
            pkt[0] = MAGIC_V11_STEREO;
            pkt[1] = pg as u8;
            pkt[2] = 2u8; // shift=0, n_samp=2
            pkt[3..5].copy_from_slice(&seq.to_le_bytes());
            let (y0, p0, r0) = (120i16 + (pg as i16) * 5, -80i16, 45i16);
            pkt[5..7].copy_from_slice(&y0.to_le_bytes());
            pkt[7..9].copy_from_slice(&p0.to_le_bytes());
            pkt[9..11].copy_from_slice(&r0.to_le_bytes());
            expected.push((-y0, -p0, r0));
            pack_6bit(&mut pkt[11..23], 0, 4);
            pack_6bit(&mut pkt[11..23], 1, -3);
            pack_6bit(&mut pkt[11..23], 2, 2);
            expected.push((-(y0 + 4), -(p0 - 3), r0 + 2));
            pkt[23] = 0x00;
            let crc = crc16_ccitt(&pkt[..24]);
            pkt[24..26].copy_from_slice(&crc.to_le_bytes());
            seq = seq.wrapping_add(4);

            let pos = lead_in + pg * PAGE_N;
            let mut bl = [0u8; 13];
            let mut br = [0u8; 13];
            bl.copy_from_slice(&pkt[..13]);
            br.copy_from_slice(&pkt[13..]);
            inject_page_lpf(&mut ch_l[pos..pos + PAGE_N], &bl, PILOT_STEREO_L, norm_amp);
            inject_page_lpf(&mut ch_r[pos..pos + PAGE_N], &br, PILOT_STEREO_R, norm_amp);
        }

        let res = decode_stereo(&ch_l, &ch_r, "Ch3/Ch4").expect("decode legacy 0xA6");
        assert_eq!(res.protocol, "S1H-uGyro-v1.1");
        assert!(!res.descriptor_verified);
        assert_eq!(res.samples.len(), expected.len());
        for (got, want) in res.samples.iter().zip(expected.iter()) {
            assert_eq!((got.raw_gx, got.raw_gy, got.raw_gz), *want);
        }

        // 2) Verify two-phase probe never reads full audio of a long non-uGyro file
        struct CountingCursor {
            inner: Cursor<Vec<u8>>,
            bytes_read: usize,
        }
        impl Read for CountingCursor {
            fn read(&mut self, buf: &mut [u8]) -> Result<usize> {
                let n = self.inner.read(buf)?;
                self.bytes_read += n;
                Ok(n)
            }
        }
        impl Seek for CountingCursor {
            fn seek(&mut self, pos: SeekFrom) -> Result<u64> {
                self.inner.seek(pos)
            }
        }

        // 20-second plain speech stereo WAV (3.84 MB PCM), should read only ~3 s probe window
        let long_frames = 48_000 * 20;
        let mut speech = Vec::with_capacity(long_frames * 4);
        for i in 0..long_frames {
            let v = (10000.0 * (2.0 * PI * 440.0 * (i as f64) / 48_000.0).sin()) as i16;
            speech.extend_from_slice(&v.to_le_bytes());
            speech.extend_from_slice(&v.to_le_bytes());
        }
        let wav = build_wav(1, 2, 16, 48_000, &speech);
        let sz = wav.len() as u64;
        let mut reader = CountingCursor { inner: Cursor::new(wav), bytes_read: 0 };
        let err = decode_auto_stream(&mut reader, sz).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::NotFound);
        // Cached single-read probe reads only 1x (~3s * 4B ~= 582 KB), strictly < 20% of 3.84 MB file
        assert!(
            reader.bytes_read < (sz as usize) / 5,
            "Probe read too much of non-uGyro file: {} / {} bytes",
            reader.bytes_read,
            sz
        );
    }
}
