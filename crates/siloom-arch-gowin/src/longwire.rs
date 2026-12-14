//! Design-local views of characterized long-wire switches. The backing graph
//! and its archive stay unchanged, including every wire, BEL and PIP ID.
use crate::{GowinDb, GowinError, GowinFamily, GowinTiming, arch::is_gowin_dff};
use rustc_hash::FxHashMap;
use siloom_ir::NetId;
use siloom_physdb::{
    BelId, DelayPair, DelayPs, DeviceMeta, DeviceView, LegalDesign, PackedDesign, PipId, TileCoord,
    WireId,
};
use std::sync::Arc;

type Site = (u16, u16);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Channel {
    NanoLw0,
    PrimerLw0,
    PrimerLw1,
}

impl Channel {
    pub fn name(self) -> &'static str {
        match self {
            Self::PrimerLw1 => "LW1",
            _ => "LW0",
        }
    }
    fn sink(self) -> &'static str {
        match self {
            Self::PrimerLw1 => "LB11",
            _ => "LB01",
        }
    }
    fn feed(self) -> Site {
        match self {
            Self::NanoLw0 => (26, 18),
            Self::PrimerLw0 => (0, 25),
            Self::PrimerLw1 => (26, 27),
        }
    }
}

/// One registered enable whose entire fanout fits the measured CE0 region.
pub struct EnableBank {
    net: NetId,
    sites: Vec<Site>,
    channels: &'static [Channel],
}

impl EnableBank {
    pub fn net(&self) -> NetId {
        self.net
    }
    pub fn channels(&self) -> &'static [Channel] {
        self.channels
    }
    pub fn sinks(&self) -> usize {
        self.sites.len()
    }

    /// The Nano experiment has no board validation. Only the Primer has
    /// measured routes on silicon, with 64..=256 loads in the vendor sweep.
    pub fn placed(db: &dyn GowinDb, design: &LegalDesign) -> Option<Self> {
        if db.family_code() != "GW2A-18C"
            || db.meta().part != "GW2A-LV18PG256C8/I7"
            || db.meta().speed_grade != "C8/I7"
        {
            return None;
        }
        Self::find(
            db,
            design.packed(),
            |id| design.pr().cell_to_bel.get(&id).copied(),
            64..=256,
        )
    }

    pub fn fixed(db: &dyn GowinDb, packed: &PackedDesign) -> Option<Self> {
        Self::find(
            db,
            packed,
            |id| packed.fixed_bels.get(&id).copied(),
            1..=usize::MAX,
        )
    }

    fn find(
        db: &dyn GowinDb,
        packed: &PackedDesign,
        placement: impl Fn(siloom_ir::CellId) -> Option<BelId>,
        count: std::ops::RangeInclusive<usize>,
    ) -> Option<Self> {
        let (cols, channels): (_, &'static [Channel]) =
            match (db.family_code(), db.meta().speed_grade.as_str()) {
                ("GW1N-9C", "C6/I5") => (7..=24, &[Channel::NanoLw0]),
                ("GW2A-18C", "C8/I7") => (9..=24, &[Channel::PrimerLw1, Channel::PrimerLw0]),
                _ => return None,
            };
        let nl = &packed.netlist;
        nl.nets
            .iter()
            .filter_map(|net| {
                let driver = net.driver.as_ref()?;
                if net.is_clock
                    || !count.contains(&net.users.len())
                    || nl.interner.resolve(driver.port) != "Q"
                    || !is_gowin_dff(nl.cell_kind(driver.cell))
                {
                    return None;
                }
                let sites = net
                    .users
                    .iter()
                    .map(|u| {
                        let bel = placement(u.cell)?;
                        let TileCoord { x, y } = db.bel_coord(bel)?;
                        (is_gowin_dff(nl.cell_kind(u.cell))
                            && nl.interner.resolve(u.port) == "CE"
                            && db.bel_name(bel) == "DFF0"
                            && cols.contains(&x)
                            && matches!(y,10..=17|19..=26))
                        .then_some((x, y))
                    })
                    .collect::<Option<Vec<_>>>()?;
                Some(Self {
                    net: net.id,
                    sites,
                    channels,
                })
            })
            .max_by_key(Self::sinks)
    }
}

/// Sparse changes to the routing graph for one measured channel. Never use
/// the base CSR: its edges predate the missing fixed links and mux choices.
pub struct LongWireView {
    base: Arc<dyn GowinDb>,
    links: FxHashMap<PipId, (WireId, DelayPair)>,
    downhill: FxHashMap<WireId, Vec<PipId>>,
}

impl LongWireView {
    pub fn new(
        base: Arc<dyn GowinDb>,
        bank: &EnableBank,
        channel: Channel,
    ) -> Result<Self, String> {
        if !bank.channels.contains(&channel) {
            return Err("unsupported long-wire channel".into());
        }
        let mut switches = FxHashMap::default();
        let mut feed = None;
        for i in 0..base.num_pips() {
            let id = PipId(i as u32);
            let (TileCoord { x, y }, dst, src) = base.pip_parts(id).ok_or("missing switch name")?;
            if (x, y) == channel.feed() && dst == "CLK2" {
                feed = base.pip_dst(id);
            }
            if matches!(src, "SS00" | "LT01" | "UNK159" | "UNK164" | "UNK157")
                || src == channel.sink()
            {
                switches.insert((x, y, dst, src), id);
            }
        }
        let feed = feed.ok_or("missing CLK2 feed")?;
        let mut links = FxHashMap::default();
        let mut selected = FxHashMap::default();
        let mut link = |x: u16,
                        y: u16,
                        dst: &str,
                        src: &str,
                        from: WireId,
                        min,
                        max|
         -> Result<WireId, String> {
            let id = *switches
                .get(&(x, y, dst, src))
                .ok_or_else(|| format!("missing X{x}Y{y}/{dst}/{src}"))?;
            let to = base.pip_dst(id).ok_or("invalid long-wire destination")?;
            if selected.insert(to, id).is_some_and(|prior| prior != id) {
                return Err(format!("conflicting long-wire mux X{x}Y{y}/{dst}"));
            }
            links.insert(
                id,
                (
                    from,
                    DelayPair {
                        min: DelayPs(min),
                        max: DelayPs(max),
                    },
                ),
            );
            Ok(to)
        };
        // Apycula names the switches but omits their fixed connections.
        // glbsrc SCLK arcs, in ps. Each channel staggers its four-column taps.
        for &(col, y) in &bank.sites {
            let branch = match channel {
                Channel::NanoLw0 => {
                    let (x, spine, edge) = if y < 18 {
                        (27, "LWT0", 0)
                    } else {
                        (28, "LWB0", 28)
                    };
                    let trunk = link(x, 9, spine, "UNK159", feed, 149, 214)?;
                    let tap_x = ((col + 2) / 4) * 4 - 1;
                    let tap = link(tap_x, edge, "LT02", "SS00", trunk, 717 + 292, 984 + 414)?;
                    link(tap_x, y, "LBO0", "LT01", tap, 69, 102)?
                }
                Channel::PrimerLw0 | Channel::PrimerLw1 => {
                    let (trunk, tap_x) = if matches!(channel, Channel::PrimerLw1) {
                        (
                            link(27, 27, "LWT1", "UNK157", feed, 99, 143)?,
                            ((col - 1) / 4) * 4 + 2,
                        )
                    } else {
                        (
                            link(27, 27, "LWT0", "UNK164", feed, 99, 143)?,
                            ((col + 2) / 4) * 4 - 1,
                        )
                    };
                    let (edge, dst) = if y < 18 { (0, "LT02") } else { (18, "LT00") };
                    let tap = link(tap_x, edge, dst, "SS00", trunk, 478 + 195, 656 + 276)?;
                    link(tap_x, y, "LBO0", "LT01", tap, 46, 68)?
                }
            };
            link(
                col,
                y,
                "CE0",
                channel.sink(),
                branch,
                if matches!(channel, Channel::NanoLw0) {
                    56
                } else {
                    37
                },
                if matches!(channel, Channel::NanoLw0) {
                    80
                } else {
                    53
                },
            )?;
        }
        // Override only affected adjacency lists. Preserve the backing IDs so
        // incremental routing can keep the other nets in their original slots.
        let mut downhill = FxHashMap::default();
        for i in 0..base.num_pips() {
            let id = PipId(i as u32);
            if !base
                .pip_dst(id)
                .is_some_and(|dst| selected.contains_key(&dst))
            {
                continue;
            }
            let old = base.pip_src(id).ok_or("invalid long-wire source")?;
            downhill
                .entry(old)
                .or_insert_with(|| base.wire_downhill_pips(old).unwrap_or_default().to_vec())
                .retain(|&p| p != id);
        }
        for (&id, &(from, _)) in &links {
            downhill
                .entry(from)
                .or_insert_with(|| base.wire_downhill_pips(from).unwrap_or_default().to_vec())
                .push(id);
        }
        for edges in downhill.values_mut() {
            edges.sort_unstable();
        }
        Ok(Self {
            base,
            links,
            downhill,
        })
    }

    /// All selected switches must belong to this enable, not another net.
    pub fn used_by(&self, design: &LegalDesign, bank: &EnableBank) -> bool {
        design.pr().net_pips.get(&bank.net).is_some_and(|pips| {
            pips.iter().filter(|id| self.links.contains_key(id)).count() == self.links.len()
        })
    }
}

impl DeviceView for LongWireView {
    fn meta(&self) -> &DeviceMeta {
        self.base.meta()
    }
    fn num_bels(&self) -> usize {
        self.base.num_bels()
    }
    fn num_wires(&self) -> usize {
        self.base.num_wires()
    }
    fn num_pips(&self) -> usize {
        self.base.num_pips()
    }
    fn bel_kind(&self, b: BelId) -> Option<&str> {
        self.base.bel_kind(b)
    }
    fn bel_coord(&self, b: BelId) -> Option<TileCoord> {
        self.base.bel_coord(b)
    }
    fn bel_z(&self, b: BelId) -> Option<u16> {
        self.base.bel_z(b)
    }
    fn bel_pin_wire(&self, b: BelId, p: &str) -> Option<WireId> {
        self.base.bel_pin_wire(b, p)
    }
    fn bel_pins(&self, b: BelId) -> Vec<(&str, WireId)> {
        self.base.bel_pins(b)
    }
    fn wire_coord(&self, w: WireId) -> Option<TileCoord> {
        self.base.wire_coord(w)
    }
    fn wire_downhill_pips(&self, w: WireId) -> Option<&[PipId]> {
        self.downhill
            .get(&w)
            .map(Vec::as_slice)
            .or_else(|| self.base.wire_downhill_pips(w))
    }
    fn pip_src(&self, p: PipId) -> Option<WireId> {
        self.links
            .get(&p)
            .map(|l| l.0)
            .or_else(|| self.base.pip_src(p))
    }
    fn pip_dst(&self, p: PipId) -> Option<WireId> {
        self.base.pip_dst(p)
    }
    fn pip_delay(&self, p: PipId) -> Option<DelayPair> {
        self.links
            .get(&p)
            .map(|l| l.1)
            .or_else(|| self.base.pip_delay(p))
    }
    fn pip_is_clock(&self, p: PipId) -> bool {
        self.base.pip_is_clock(p)
    }
    fn wire_tile_classes(&self) -> Option<Vec<u32>> {
        self.base.wire_tile_classes()
    }
}
impl GowinDb for LongWireView {
    fn family_code(&self) -> &str {
        self.base.family_code()
    }
    fn pin_bel(&self, p: &str) -> Result<BelId, GowinError> {
        self.base.pin_bel(p)
    }
    fn bel_name(&self, b: BelId) -> &str {
        self.base.bel_name(b)
    }
    fn wire_name(&self, w: WireId) -> String {
        self.base.wire_name(w)
    }
    fn pip_parts(&self, p: PipId) -> Option<(TileCoord, &str, &str)> {
        self.base.pip_parts(p)
    }
    fn timing(&self) -> &GowinTiming {
        self.base.timing()
    }
    fn dqs_group_tile(&self, g: u32) -> Option<TileCoord> {
        self.base.dqs_group_tile(g)
    }
    fn dqs_pad_info(&self, b: BelId) -> Option<(u32, bool)> {
        self.base.dqs_pad_info(b)
    }
    fn has_dqs_metadata(&self) -> bool {
        self.base.has_dqs_metadata()
    }
    fn has_bottom_io_strap(&self, c: TileCoord) -> bool {
        self.base.has_bottom_io_strap(c)
    }
    fn iob_diff_is_true_lvds(&self, b: BelId) -> Option<bool> {
        self.base.iob_diff_is_true_lvds(b)
    }
    fn has_diff_iob_metadata(&self) -> bool {
        self.base.has_diff_iob_metadata()
    }
    fn family(&self) -> GowinFamily {
        self.base.family()
    }
    fn has_of_to_di(&self) -> bool {
        self.base.has_of_to_di()
    }
}
