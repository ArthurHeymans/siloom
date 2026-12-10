//! Flop and block alignment from function alone, for verification without a
//! [`BoundaryMap`](crate::BoundaryMap).
//!
//! Each `CANON_DFF` and `CANON_BOX` (a state cell) gets a color. Every round
//! simulates both netlists on the same random primary inputs, with each state
//! cell output driven by a value derived from its color, and recolors each
//! state cell by its old color, the values on its input pins and, while it
//! shares its color, which state cell pins and primary outputs change when
//! its outputs flip. Rounds stop once no class splits. If the netlists are
//! equivalent under some correspondence, corresponding cells keep equal colors
//! in every round, so a color held by exactly one cell on each side pairs
//! them. The pairing is only a naming hint: the oracle still proves every
//! cone, so a wrong pair fails verification rather than passing it.

use crate::canon::{CANON_BOX_KIND, CANON_DFF_KIND, VerifyError};
use siloom_ir::{CellId, ConstBit, DenseId, NetId, Netlist, PortDir, Signal, param};
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::hash::{DefaultHasher, Hash, Hasher};

/// 64-bit simulation words per net: 4096 patterns per round. PicoRV32's
/// `instr_xor` and `instr_xori` differ only under an 11-literal decode
/// condition; 2048 patterns are the fewest that separate them.
const WORDS: usize = 64;
type Words = [u64; WORDS];

/// Word `w` ORs (`k > 0`) or ANDs (`k < 0`) `|k|` hashes, `k = BIAS[w % 8]`,
/// so its bits are 1 with probability `1 - 2^-k` or `2^k`. Uniform bits
/// alone almost never set every low bit of a counter, so its high bits would
/// look alike.
const BIAS: [i8; 8] = [1, 1, 2, 4, 6, 8, -2, -4];

type Colors = BTreeMap<CellId, u64>;

fn hash(value: impl Hash) -> u64 {
    let mut h = DefaultHasher::new();
    value.hash(&mut h);
    h.finish()
}

/// Biased random simulation words for `seed`.
fn random(seed: impl Hash + Copy) -> Words {
    std::array::from_fn(|w| {
        let k = BIAS[w % BIAS.len()];
        let mut draws = (0..k.unsigned_abs()).map(|i| hash((seed, w, i)));
        let first = draws.next().unwrap_or(0);
        if k > 0 {
            draws.fold(first, |acc, d| acc | d)
        } else {
            draws.fold(first, |acc, d| acc & d)
        }
    })
}

fn value(values: &[Words], sig: Signal) -> Words {
    match sig {
        Signal::Net(net) => values[net.index()],
        Signal::Const(ConstBit::One) => [!0; WORDS],
        Signal::Const(_) => [0; WORDS],
    }
}

struct Lut {
    inputs: Vec<Signal>,
    table: u64,
    out: Option<NetId>,
}

/// A canonical netlist as state cells plus LUTs in evaluation order.
struct Model<'a> {
    nl: &'a Netlist,
    /// `CANON_DFF` and `CANON_BOX` cells.
    state: Vec<CellId>,
    /// Each LUT comes after the LUTs driving its inputs.
    luts: Vec<Lut>,
}

impl<'a> Model<'a> {
    fn new(nl: &'a Netlist) -> Result<Self, VerifyError> {
        let unsupported =
            |what: String| VerifyError::Alignment(format!("cannot align by function: {what}"));
        let mut state = Vec::new();
        let mut luts: BTreeMap<CellId, Lut> = BTreeMap::new();
        for cell in nl.cells.iter() {
            let kind = nl.interner.resolve(cell.kind);
            if kind == CANON_DFF_KIND || kind == CANON_BOX_KIND {
                state.push(cell.id);
                continue;
            }
            let arity = match kind {
                "LUT1" => 1,
                "LUT2" => 2,
                "LUT3" => 3,
                "LUT4" => 4,
                "LUT5" => 5,
                "LUT6" => 6,
                _ => return Err(unsupported(format!("cell kind `{kind}`"))),
            };
            let table = cell
                .params
                .get("INIT")
                .and_then(|init| param::parse_lut_init(init, arity))
                .ok_or_else(|| unsupported(format!("LUT `{}` INIT", cell.hier_name)))?;
            let pin = |name: &str| {
                cell.ports
                    .iter()
                    .find(|p| nl.interner.resolve(p.port) == name)
                    .map(|p| p.signal)
            };
            let inputs = ["I0", "I1", "I2", "I3", "I4", "I5"][..arity]
                .iter()
                .map(|name| pin(name).unwrap_or(Signal::Const(ConstBit::Zero)))
                .collect();
            let out = match pin("F") {
                Some(Signal::Net(net)) => Some(net),
                _ => None,
            };
            luts.insert(cell.id, Lut { inputs, table, out });
        }

        // Kahn's algorithm over LUT-to-LUT edges.
        let lut_driver = |sig: &Signal| match *sig {
            Signal::Net(net) => nl.nets[net]
                .driver
                .as_ref()
                .map(|d| d.cell)
                .filter(|c| luts.contains_key(c)),
            Signal::Const(_) => None,
        };
        let mut pending: BTreeMap<CellId, usize> = BTreeMap::new();
        let mut fanout: BTreeMap<CellId, Vec<CellId>> = BTreeMap::new();
        for (&id, lut) in &luts {
            let drivers: BTreeSet<CellId> = lut.inputs.iter().filter_map(lut_driver).collect();
            pending.insert(id, drivers.len());
            for d in drivers {
                fanout.entry(d).or_default().push(id);
            }
        }
        let mut ready: VecDeque<CellId> = pending
            .iter()
            .filter(|&(_, &n)| n == 0)
            .map(|(&id, _)| id)
            .collect();
        let mut order = Vec::with_capacity(luts.len());
        while let Some(id) = ready.pop_front() {
            order.push(id);
            for &user in fanout.get(&id).into_iter().flatten() {
                let n = pending.get_mut(&user).expect("LUT user");
                *n -= 1;
                if *n == 0 {
                    ready.push_back(user);
                }
            }
        }
        if order.len() != luts.len() {
            return Err(unsupported("combinational loop".into()));
        }
        let luts = order
            .into_iter()
            .map(|id| luts.remove(&id).expect("ordered LUT"))
            .collect();
        Ok(Self { nl, state, luts })
    }

    /// Values of every net when primary input bit `i` of port `p` carries
    /// `random((p, i))` and output pin `o` of state cell `c` carries
    /// `random((colors[c], o))`, complemented for `flip`.
    fn simulate(&self, colors: &Colors, flip: Option<CellId>) -> Vec<Words> {
        let nl = self.nl;
        let mut values = vec![[0u64; WORDS]; nl.nets.len()];
        // A net under several input names takes the lowest `(name, bit)`,
        // as the oracle names it: write in descending order, lowest last.
        let mut inputs: Vec<(&str, usize, NetId)> = nl
            .top_ports
            .iter()
            .filter(|tp| tp.dir == PortDir::Input)
            .flat_map(|tp| {
                tp.bits
                    .iter()
                    .enumerate()
                    .filter_map(|(bit, sig)| match *sig {
                        Signal::Net(net) => Some((tp.name.as_str(), bit, net)),
                        Signal::Const(_) => None,
                    })
            })
            .collect();
        inputs.sort_unstable_by(|a, b| (b.0, b.1).cmp(&(a.0, a.1)));
        for (name, bit, net) in inputs {
            values[net.index()] = random((name, bit));
        }
        for &id in &self.state {
            for p in nl.cells[id]
                .ports
                .iter()
                .filter(|p| p.dir == PortDir::Output)
            {
                if let Signal::Net(net) = p.signal {
                    let v = random((colors[&id], nl.interner.resolve(p.port)));
                    values[net.index()] = if flip == Some(id) { v.map(|w| !w) } else { v };
                }
            }
        }
        for lut in &self.luts {
            let inputs: Vec<Words> = lut.inputs.iter().map(|&s| value(&values, s)).collect();
            let out: Words = std::array::from_fn(|w| {
                (0..1usize << inputs.len())
                    .filter(|row| lut.table >> row & 1 == 1)
                    .map(|row| {
                        inputs.iter().enumerate().fold(!0u64, |acc, (i, v)| {
                            acc & if row >> i & 1 == 1 { v[w] } else { !v[w] }
                        })
                    })
                    .fold(0, |acc, m| acc | m)
            });
            if let Some(net) = lut.out {
                values[net.index()] = out;
            }
        }
        values
    }

    /// Every observation point, as `(owner, pin, value)`: state cell input
    /// pins (owner is the cell's color) and primary output bits (owner is the
    /// port name's hash), in netlist order.
    fn observe(&self, colors: &Colors, values: &[Words]) -> Vec<(u64, String, Words)> {
        let nl = self.nl;
        let mut out: Vec<(u64, String, Words)> = Vec::new();
        for &id in &self.state {
            for p in nl.cells[id]
                .ports
                .iter()
                .filter(|p| p.dir == PortDir::Input)
            {
                let pin = nl.interner.resolve(p.port).to_owned();
                out.push((colors[&id], pin, value(values, p.signal)));
            }
        }
        for tp in nl.top_ports.iter().filter(|tp| tp.dir == PortDir::Output) {
            for (bit, &sig) in tp.bits.iter().enumerate() {
                out.push((hash(&tp.name), bit.to_string(), value(values, sig)));
            }
        }
        out
    }

    /// One refinement round: hash each state cell's color with the values on
    /// its input pins and, with `fanout` and if another cell on this side
    /// shares its color, with the observation points its flip changes.
    fn recolor(&self, colors: &Colors, fanout: bool) -> Colors {
        let nl = self.nl;
        let values = self.simulate(colors, None);
        let mut class_size: BTreeMap<u64, usize> = BTreeMap::new();
        for c in colors.values() {
            *class_size.entry(*c).or_default() += 1;
        }
        let base = self.observe(colors, &values);
        self.state
            .iter()
            .map(|&id| {
                let inputs: BTreeMap<&str, Words> = nl.cells[id]
                    .ports
                    .iter()
                    .filter(|p| p.dir == PortDir::Input)
                    .map(|p| (nl.interner.resolve(p.port), value(&values, p.signal)))
                    .collect();
                let fanout: Vec<(u64, String, Words)> = if fanout && class_size[&colors[&id]] > 1 {
                    let flipped = self.observe(colors, &self.simulate(colors, Some(id)));
                    let mut diff: Vec<_> = base
                        .iter()
                        .zip(&flipped)
                        .filter(|(b, f)| b.2 != f.2)
                        .map(|(b, f)| (b.0, b.1.clone(), std::array::from_fn(|w| b.2[w] ^ f.2[w])))
                        .collect();
                    diff.sort();
                    diff
                } else {
                    Vec::new()
                };
                (id, hash((colors[&id], inputs, fanout)))
            })
            .collect()
    }

    fn initial_colors(&self) -> Colors {
        self.state
            .iter()
            .map(|&id| {
                let cell = &self.nl.cells[id];
                (
                    id,
                    hash((self.nl.interner.resolve(cell.kind), &cell.params)),
                )
            })
            .collect()
    }
}

fn classes(colors: &Colors) -> usize {
    colors.values().collect::<BTreeSet<_>>().len()
}

/// Rename every `CANON_DFF` and `CANON_BOX` of `candidate` to the reference
/// cell with the same functional color. Fails if any state cell lacks a color
/// held by exactly one cell on each side.
pub(crate) fn align_by_function(
    reference: &Netlist,
    candidate: &mut Netlist,
) -> Result<(), VerifyError> {
    let rename = {
        let (rm, cm) = (Model::new(reference)?, Model::new(candidate)?);
        let (mut rc, mut cc) = (rm.initial_colors(), cm.initial_colors());
        // Fan-out costs one simulation per tied cell, so use it only once
        // fan-in alone stops splitting. Each split takes at most two rounds
        // (fan-in, then fan-out), and there are fewer splits than cells, so
        // this many rounds always reach the fixed point.
        let mut fanout = false;
        for _ in 0..=2 * rc.len().max(cc.len()) + 1 {
            let (nr, nc) = (rm.recolor(&rc, fanout), cm.recolor(&cc, fanout));
            let split = classes(&nr) > classes(&rc) || classes(&nc) > classes(&cc);
            (rc, cc) = (nr, nc);
            if split {
                fanout = false;
            } else if fanout {
                break;
            } else {
                fanout = true;
            }
        }
        let mut by_color: BTreeMap<u64, (Vec<CellId>, Vec<CellId>)> = BTreeMap::new();
        for (&id, &c) in &rc {
            by_color.entry(c).or_default().0.push(id);
        }
        for (&id, &c) in &cc {
            by_color.entry(c).or_default().1.push(id);
        }
        let mut rename = BTreeMap::new();
        let mut unpaired = 0usize;
        for (r, c) in by_color.values() {
            match (r.as_slice(), c.as_slice()) {
                ([r], [c]) => {
                    rename.insert(*c, reference.cells[*r].hier_name.clone());
                }
                _ => unpaired += r.len(),
            }
        }
        if rename.len() != rc.len() || rename.len() != cc.len() {
            return Err(VerifyError::Alignment(format!(
                "cannot pair {unpaired} of {} reference flip-flop(s) and block(s) with \
                 the candidate's ({}) by function",
                rc.len(),
                cc.len()
            )));
        }
        rename
    };
    for (id, name) in rename {
        candidate.cells[id].hier_name = name;
    }
    Ok(())
}
