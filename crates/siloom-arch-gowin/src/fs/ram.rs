//! BSRAM initialization frames follow the logic array. Each physical memory
//! row contributes 256 frames, including space for uninitialized blocks.
use super::{Grid, Image, Result, Site, array, err, map, number};
use siloom_ir::Cell;

impl Grid<'_> {
    pub(super) fn ram_init(&self, image: &mut Image, (x, y): Site, cell: &Cell) -> Result<()> {
        let rows = array(&self.db["simplio_rows"])?;
        let base = rows
            .iter()
            .position(|v| v.as_u64() == Some(y as u64))
            .ok_or_else(|| err("invalid memory row"))?
            * 256;
        let offset = self.tile((x, 0))?.origin.0;
        let mut columns = [None; 72];
        for (pair, line) in map(&self.db["logicinfo"]["BSRAM_INIT"])? {
            let index = number(line)?;
            if let Some(col) = columns.get_mut(index) {
                *col = number(&pair[0])?.checked_sub(1);
            }
        }
        if image.init.is_empty() {
            image
                .init
                .resize(rows.len() * 256, vec![false; image.rows[0].len()]);
        }
        let word = if cell.attrs.get("BSRAM_SUBTYPE").is_some_and(|s| s == "X9") {
            9
        } else {
            8
        };
        for (key, bits) in &cell.params {
            let Some(suffix) = key.strip_prefix("INIT_RAM_") else {
                continue;
            };
            let row = usize::from_str_radix(suffix, 16).map_err(err)?;
            if row >= 64
                || suffix != format!("{row:02X}")
                || bits.len() != word * 32
                || !bits.bytes().all(|bit| matches!(bit, b'0' | b'1'))
            {
                return Err(err(format!("malformed {key}")));
            }
            for (i, b) in bits.bytes().rev().enumerate() {
                if b == b'0' {
                    continue;
                }
                // The ninth (parity) bit shares the eighth bit's address.
                let addr = row * 256 + (i / word) * 8 + (i % word).min(7);
                let lane = (i / word % 2) * 9 + i % word;
                let col = columns[lane * 4 + (addr >> 12)]
                    .ok_or_else(|| err("missing memory fuse column"))?;
                let frame = ((addr & 16) << 3) | ((addr & 32) << 1) | ((addr >> 6) & 63);
                let target = image.init[base + 255 - frame]
                    .get_mut(offset + col)
                    .ok_or_else(|| err("memory column outside frame"))?;
                *target = true;
            }
        }
        Ok(())
    }
}
