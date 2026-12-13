//! A sidecar for `--archive`. Keep PIP coordinates as packed pairs instead
//! of allocating a MessagePack tree for each switch in each tile type.
use super::{Result, Value, array, err, map, number};
use crate::apycula_msgpack::MpReader;
use rkyv::{Archive, Serialize, rancor::Error};
use siloom_archive::{MappedRkyv, fnv1a_bytes, write_file_atomic};
use std::io::Cursor;

#[derive(Archive, Serialize)]
pub(super) struct Switch {
    pub source: String,
    pub bits: Vec<[u8; 2]>,
}
#[derive(Archive, Serialize)]
pub(super) struct Mux {
    pub dest: String,
    pub switches: Vec<Switch>,
}
#[derive(Archive, Serialize)]
pub(super) struct TileRoutes {
    pub kind: u16,
    pub muxes: Vec<Mux>,
}
#[derive(Archive, Serialize)]
pub(super) struct Tables {
    version: u32,
    digest: u64,
    pub routes: Vec<TileRoutes>,
    metadata: Vec<u8>,
}
pub(super) type Backing = MappedRkyv<ArchivedTables>;
const VERSION: u32 = 2;

fn compile(raw: &[u8]) -> Result<Vec<u8>> {
    let mut payload = Vec::new();
    lzma_rs::xz_decompress(&mut Cursor::new(raw), &mut payload).map_err(err)?;
    let mut reader = MpReader::new(&payload);
    let mut routes = Vec::new();
    let mut sections = Vec::new();
    for _ in 0..reader.read_map_len().map_err(err)? {
        let key = reader.read_str().map_err(err)?;
        let value = match key {
            "tiles" => {
                let mut tiles = Vec::new();
                for _ in 0..reader.read_map_len().map_err(err)? {
                    let kind = u16::try_from(reader.read_i64().map_err(err)?).map_err(err)?;
                    let mut fields = Vec::new();
                    let mut muxes = Vec::new();
                    for _ in 0..reader.read_map_len().map_err(err)? {
                        let field = reader.read_str().map_err(err)?;
                        if field != "pips" {
                            fields.push((Value::from(field), reader.read_value().map_err(err)?));
                            continue;
                        }
                        // Preserve mux order: GW2A parks free spans in database order.
                        for _ in 0..reader.read_map_len().map_err(err)? {
                            let dest = reader.read_str().map_err(err)?.to_owned();
                            let mut switches = Vec::new();
                            for _ in 0..reader.read_map_len().map_err(err)? {
                                let source = reader.read_str().map_err(err)?.to_owned();
                                let value = reader.read_value().map_err(err)?;
                                let mut bits = Vec::new();
                                for pair in array(&value)? {
                                    bits.push([
                                        u8::try_from(number(&pair[0])?).map_err(err)?,
                                        u8::try_from(number(&pair[1])?).map_err(err)?,
                                    ]);
                                }
                                switches.push(Switch { source, bits });
                            }
                            switches.sort_unstable_by(|a, b| a.source.cmp(&b.source));
                            muxes.push(Mux { dest, switches });
                        }
                    }
                    tiles.push((Value::from(kind), Value::Map(fields)));
                    routes.push(TileRoutes { kind, muxes });
                }
                Value::Map(tiles)
            }
            "grid" | "logicinfo" | "shortval" | "longval" | "longfuses" | "const" | "cmd_hdr"
            | "extra_func" | "cmd_ftr" | "io_cfg" | "pin_bank" | "simplio_rows" | "hclk_pips" => {
                reader.read_value().map_err(err)?
            }
            _ => {
                reader.skip_value().map_err(err)?;
                continue;
            }
        };
        sections.push((Value::from(key), value));
    }
    let mut metadata = Vec::new();
    rmpv::encode::write_value(&mut metadata, &Value::Map(sections)).map_err(err)?;
    let tables = Tables {
        version: VERSION,
        digest: fnv1a_bytes(raw),
        routes,
        metadata,
    };
    let mut bytes = rkyv::to_bytes::<Error>(&tables).map_err(err)?.to_vec();
    bytes.extend(fnv1a_bytes(&bytes).to_le_bytes());
    Ok(bytes)
}

fn load(bytes: &[u8], digest: u64) -> Result<(Value, Backing)> {
    let (data, checksum) = bytes
        .split_at_checked(bytes.len().saturating_sub(8))
        .ok_or_else(|| err("short fuse archive"))?;
    if fnv1a_bytes(data).to_le_bytes() != checksum {
        return Err(err("fuse archive checksum mismatch"));
    }
    let backing = Backing::from_bytes(data).map_err(err)?;
    let root = backing.root();
    if root.version.to_native() != VERSION || root.digest.to_native() != digest {
        return Err(err("stale fuse archive"));
    }
    let db = rmpv::decode::read_value(&mut root.metadata.as_slice()).map_err(err)?;
    map(&db)?;
    Ok((db, backing))
}

pub(super) fn open(raw: &[u8], path: Option<&str>) -> Result<(Value, Backing)> {
    let digest = fnv1a_bytes(raw);
    if let Some(path) = path
        && let Ok(bytes) = std::fs::read(path)
        && let Ok(db) = load(&bytes, digest)
    {
        return Ok(db);
    }
    let bytes = compile(raw)?;
    let db = load(&bytes, digest)?;
    if let Some(path) = path {
        write_file_atomic(path, &bytes).map_err(err)?;
    }
    Ok(db)
}
