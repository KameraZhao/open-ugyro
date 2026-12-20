// SPDX-License-Identifier: LicenseRef-MITNC-1.0
use open_ugyro::ugyro::{self, DecodeResult};
use std::env;
use std::f64::consts::PI;
use std::fs::File;
use std::io::{BufWriter, Write};

fn print_usage(prog: &str) {
    eprintln!(
        "Usage:\n  {prog} <input.MOV|MP4|WAV> [--gcsv <output.gcsv>] [--offset-ms <MS>] [--json]"
    );
}

fn sanitize_id(s: &str) -> String {
    let out: String = s
        .chars()
        .map(|c| if c.is_ascii_alphanumeric() || c == '-' || c == '_' { c } else { '_' })
        .collect();
    if out.is_empty() { "OpenUGyro".to_string() } else { out }
}

fn json_escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if c.is_control() => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out
}

fn write_gcsv(path: &str, res: &DecodeResult, extra_offset_s: f64) -> std::io::Result<()> {
    let f = File::create(path)?;
    let mut w = BufWriter::new(f);
    let gscale = (PI / 180.0) / res.descriptor.scale_lsb_per_dps;
    writeln!(w, "GYROFLOW IMU LOG")?;
    writeln!(w, "version,1.3")?;
    writeln!(w, "id,{}", sanitize_id(&res.descriptor.model))?;
    writeln!(w, "orientation,{}", res.descriptor.orientation)?;
    if let Some(ro_ms) = res.descriptor.readout_ms {
        writeln!(w, "frame_readout_time,{:.4}", ro_ms)?;
    }
    writeln!(
        w,
        "note,Decoded {} on {} ({}/{} CRC-16 OK, residual={:.2} ms)",
        res.protocol, res.channel_label, res.crc_ok, res.pages_total, res.max_residual_ms
    )?;
    writeln!(w, "tscale,0.000001")?;
    writeln!(w, "gscale,{:.12}", gscale)?;
    writeln!(w, "t,gx,gy,gz")?;
    for s in &res.samples {
        let t_us = ((s.timestamp_s + extra_offset_s).max(0.0) * 1e6).round() as u64;
        writeln!(w, "{},{},{},{}", t_us, s.raw_gx, s.raw_gy, s.raw_gz)?;
    }
    w.flush()
}

fn main() {
    let args: Vec<String> = env::args().collect();
    if args.len() < 2 {
        print_usage(&args[0]);
        std::process::exit(1);
    }

    let mut input: Option<String> = None;
    let mut gcsv_out: Option<String> = None;
    let mut extra_offset_ms: f64 = 0.0;
    let mut json_mode = false;

    let mut i = 1usize;
    while i < args.len() {
        match args[i].as_str() {
            "-h" | "--help" => {
                print_usage(&args[0]);
                return;
            }
            "--json" => {
                json_mode = true;
            }
            "--gcsv" => {
                i += 1;
                if i >= args.len() {
                    eprintln!("Error: --gcsv requires an output path");
                    std::process::exit(1);
                }
                gcsv_out = Some(args[i].clone());
            }
            "--offset-ms" => {
                i += 1;
                if i >= args.len() {
                    eprintln!("Error: --offset-ms requires a numeric value");
                    std::process::exit(1);
                }
                extra_offset_ms = args[i].parse::<f64>().unwrap_or_else(|_| {
                    eprintln!("Error: invalid --offset-ms value '{}'", args[i]);
                    std::process::exit(1);
                });
            }
            s if s.starts_with('-') => {
                eprintln!("Unknown option: {}", s);
                print_usage(&args[0]);
                std::process::exit(1);
            }
            path => {
                if input.is_some() {
                    eprintln!("Unexpected extra argument: {}", path);
                    std::process::exit(1);
                }
                input = Some(path.to_string());
            }
        }
        i += 1;
    }

    let path = match input {
        Some(p) => p,
        None => {
            print_usage(&args[0]);
            std::process::exit(1);
        }
    };

    let mut f = File::open(&path).unwrap_or_else(|e| {
        eprintln!("[ERR]  failed to open {}: {}", path, e);
        std::process::exit(2);
    });
    let size = f.metadata().map(|m| m.len()).unwrap_or(0);

    match ugyro::decode_auto_stream(&mut f, size) {
        Ok(res) => {
            if let Some(ref out_path) = gcsv_out {
                if let Err(e) = write_gcsv(out_path, &res, extra_offset_ms * 1e-3) {
                    eprintln!("[ERR]  failed to write {}: {}", out_path, e);
                    std::process::exit(3);
                }
            }

            if json_mode {
                let ro_json = match res.descriptor.readout_ms {
                    Some(v) => format!("{:.4}", v),
                    None => "null".to_string(),
                };
                println!(
                    "{{\"protocol\":\"{}\",\"channel\":\"{}\",\"page_offset\":{},\"crc_ok\":{},\"pages_total\":{},\"hw_tick_hz\":{:.6},\"max_residual_ms\":{:.4},\"descriptor_verified\":{},\"model\":\"{}\",\"imu_rate_hz\":{},\"tick_stride\":{},\"scale_lsb_per_dps\":{:.4},\"orientation\":\"{}\",\"readout_ms\":{},\"av_offset_s\":{:.6},\"samples\":{}}}",
                    res.protocol,
                    json_escape(&res.channel_label),
                    res.page_offset,
                    res.crc_ok,
                    res.pages_total,
                    res.hw_tick_hz,
                    res.max_residual_ms,
                    res.descriptor_verified,
                    json_escape(&res.descriptor.model),
                    res.descriptor.imu_rate_hz,
                    res.descriptor.tick_stride,
                    res.descriptor.scale_lsb_per_dps,
                    json_escape(&res.descriptor.orientation),
                    ro_json,
                    res.descriptor.av_offset_s,
                    res.samples.len()
                );
                return;
            }

            println!("[OK]   {} ({})", path, res.protocol);
            println!(
                "[SYNC] pair={} | page_off={} | CRC-16={}/{} ({:.2}%) | hw_tick={:.3} Hz (max_resid={:.2} ms)",
                res.channel_label,
                res.page_offset,
                res.crc_ok,
                res.pages_total,
                (res.crc_ok as f64 / res.pages_total.max(1) as f64) * 100.0,
                res.hw_tick_hz,
                res.max_residual_ms
            );
            println!(
                "[DESC] verified={} | model=\"{}\" | rate={} Hz (stride={}) | scale={:.2} LSB/dps | orient={} | readout={:?} ms | av_off={:.4} s",
                res.descriptor_verified,
                res.descriptor.model,
                res.descriptor.imu_rate_hz,
                res.descriptor.tick_stride,
                res.descriptor.scale_lsb_per_dps,
                res.descriptor.orientation,
                res.descriptor.readout_ms,
                res.descriptor.av_offset_s
            );
            println!("[GYRO] {} samples", res.samples.len());
            if let (Some(first), Some(last)) = (res.samples.first(), res.samples.last()) {
                println!(
                    "  first: t={:.4}s dps=({:+.3}, {:+.3}, {:+.3})",
                    first.timestamp_s, first.gx_dps, first.gy_dps, first.gz_dps
                );
                println!(
                    "  last : t={:.4}s dps=({:+.3}, {:+.3}, {:+.3})",
                    last.timestamp_s, last.gx_dps, last.gy_dps, last.gz_dps
                );
            }
            if let Some(ref out_path) = gcsv_out {
                println!("[GCSV] wrote {}", out_path);
            }
        }
        Err(e) => {
            eprintln!("[ERR]  {}: {}", path, e);
            std::process::exit(2);
        }
    }
}
