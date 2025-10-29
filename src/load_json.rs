use std::fs;
use serde::Deserialize;
use anyhow::{ Context, bail };

#[derive(Debug, Deserialize)]
pub struct Root {
    pub result: Vec<TrajResult>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct TrajResult {
    pub time_stamp: f64,
    pub cost: f32,
    pub feasible: i32,
    pub num_states: usize,
    pub states: Vec<[f32; 3]>,
    pub num_actions: usize,
    pub actions: Vec<[f32; 2]>,
}

pub fn load_traj_json(path: &str) -> anyhow::Result<TrajResult> {
    // Read bytes 
    let bytes = fs::read(path).with_context(|| format!("Read file failed: {}", path))?;
    if bytes.is_empty() {
        bail!("File is empty: {}", path);
    }

    // check whether it is gzip
    if bytes.starts_with(&[0x1f, 0x8b]) {
        bail!("Detect gzip data, please first unzip the file");
    }
    let mut s = String::from_utf8(bytes).context("File has incorrect encoding format")?;

    // remove BOM
    if s.as_bytes().starts_with(&[0xEF, 0xBB, 0xBF]) {
        s = s.trim_start_matches('\u{feff}').to_string();
    }

    // Remove blank before first "{"
    let s_trim = s.trim_start();
    if !(s_trim.starts_with('{') || s_trim.starts_with('[')) {
        let preview: String = s_trim.chars().take(80).collect();
        bail!(
            "JSON is not started with '{{' or '[' `{}`.",
            preview
        );
    }

    // parse
    let root: Root = serde_json::from_str(s_trim).context("serde_json parse fail")?;
    if root.result.is_empty() {
        bail!("result is empty");
    }
    Ok(root.result[0].clone())
}
