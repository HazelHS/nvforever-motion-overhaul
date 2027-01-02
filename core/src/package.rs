use crate::bank::Bank;

#[cfg(not(target_arch = "wasm32"))]
const GROUP: usize = 12 << 20;
const FILE_LIMIT: usize = 64 << 20;
const INDEX: &[u8; 4] = b"NVMS";

/// Preserve single-file NVMB on small banks. For large banks the entry
/// file is a compact index. Each independently decoded NVMB group drops
/// its input buffer before reading the next. Matching indices stay global.
pub fn read(mut fetch: impl FnMut(&str) -> Result<Vec<u8>, String>) -> Result<Bank, String> {
    let index = fetch("")?;
    if !index.starts_with(INDEX) {
        return Bank::from_bytes(&index);
    }
    if index.len() < 16 || index.len() % 4 != 0 {
        return Err("bad motion bank index".into());
    }
    let words: Vec<_> = index[4..]
        .as_chunks::<4>()
        .0
        .iter()
        .map(|b| u32::from_le_bytes(*b) as usize)
        .collect();
    let (count, db_len) = (words[0], words[1]);
    if count == 0 || count > 4096 || words.len() != count + 2 || db_len > FILE_LIMIT {
        return Err("bad group count or database size".into());
    }
    let mut bank: Option<Bank> = None;
    for (i, &len) in words[2..].iter().enumerate() {
        let bytes = fetch(&format!(".part{i:03}.nvmb"))?;
        if bytes.len() != len || len > FILE_LIMIT {
            return Err(format!("invalid bank part {i}"));
        }
        let mut group = Bank::from_bytes(&bytes)?;
        if !group.matching.is_empty() {
            return Err("expected global matching index".into());
        }
        if let Some(base) = &mut bank {
            if base.tracks != group.tracks
                || base.pelvis_track != group.pelvis_track
                || base.source_leg != group.source_leg
                || base.target_legs != group.target_legs
            {
                return Err("different skeleton in bank group".into());
            }
            base.clips.append(&mut group.clips);
        } else {
            bank = Some(group);
        }
    }
    let mut bank = bank.ok_or("missing bank")?;
    if db_len != 0 {
        bank.matching = fetch(".matching.nvmb")?;
        if bank.matching.len() != db_len {
            return Err("wrong matching file size".into());
        }
    }
    Ok(bank)
}

#[cfg(not(target_arch = "wasm32"))]
pub fn write(
    bank: &Bank,
    mut save: impl FnMut(&str, &[u8]) -> Result<(), String>,
) -> Result<usize, String> {
    let sizes: Vec<_> = bank
        .clips
        .iter()
        .map(|c| c.rot_len() * 8 + c.frames as usize * 52 + c.cycles.len() * 4 + c.name.len() + 128)
        .collect();
    let estimate: usize = sizes.iter().sum();
    if estimate + bank.matching.len() < 32 << 20 {
        let bytes = bank.to_bytes();
        if bytes.len() < FILE_LIMIT {
            save("", &bytes)?;
            return Ok(bytes.len());
        }
    }
    if bank.matching.len() > FILE_LIMIT || estimate + 2 * bank.matching.len() + GROUP > 215 << 20 {
        return Err(
            "packed bank exceeds the 256 MiB player budget; trim redundant takes or resample"
                .into(),
        );
    }
    let mut lengths = Vec::new();
    let mut start = 0;
    while start < bank.clips.len() {
        let mut end = start;
        let mut used = 0;
        while end < sizes.len() && (end == start || used + sizes[end] <= GROUP) {
            used += sizes[end];
            end += 1;
        }
        let group = Bank {
            tracks: bank.tracks.clone(),
            source_leg: bank.source_leg,
            pelvis_track: bank.pelvis_track,
            target_legs: bank.target_legs.clone(),
            clips: bank.clips[start..end].to_vec(),
            matching: vec![],
        };
        let bytes = group.to_bytes();
        if bytes.len() > FILE_LIMIT {
            return Err("individual group too large".into());
        }
        save(&format!(".part{:03}.nvmb", lengths.len()), &bytes)?;
        lengths.push(bytes.len());
        start = end;
    }
    if !bank.matching.is_empty() {
        save(".matching.nvmb", &bank.matching)?;
    }
    let mut index = INDEX.to_vec();
    for n in [lengths.len(), bank.matching.len()]
        .iter()
        .chain(lengths.iter())
    {
        index.extend_from_slice(&(*n as u32).to_le_bytes());
    }
    save("", &index)?;
    Ok(index.len() + lengths.iter().sum::<usize>() + bank.matching.len())
}
