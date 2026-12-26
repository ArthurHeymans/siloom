//! The example of `docs/proving.md`, and attempts to have it proved although
//! it is broken.

use std::fs;
use std::path::{Path, PathBuf};
use std::time::Duration;

use siloom_frontend::FrontendOptions;
use siloom_prove::{CheckResult, DiffVerdict, Options, PowerUp, ProveError, Report, Verdict};
use siloom_testkit::devices::repo_root;

const SHORTCUT: &str = "(count == 0 || (count == 1 && read_strobe))";
/// Loses a byte that is written while the last one is read.
const NO_SHORTCUT: &str = "(count == 0)";

fn options() -> Options {
    Options {
        frontend: FrontendOptions {
            single_unit: true,
            ..FrontendOptions::default()
        },
        depth: 20,
        timeout: Duration::from_secs(300),
        power_up: PowerUp::Unknown,
    }
}

struct Example {
    dir: tempfile::TempDir,
    design: String,
}

impl Example {
    /// The files as the guide prints them.
    fn new() -> Self {
        let guide = fs::read_to_string(repo_root().join("docs/proving.md")).unwrap();
        let listings: Vec<&str> = guide
            .split("```systemverilog\n")
            .skip(1)
            .map(|rest| rest.split("```").next().unwrap())
            .collect();
        let [spec, hints] = listings.as_slice() else {
            panic!("the guide has {} listings", listings.len());
        };
        let example = Self {
            dir: tempfile::tempdir().unwrap(),
            design: fs::read_to_string(repo_root().join("benchmarks/prove/fifo.v")).unwrap(),
        };
        example.write("spec.sv", spec);
        example.write("hints.sv", hints);
        example
    }

    fn write(&self, name: &str, text: &str) -> PathBuf {
        let path = self.dir.path().join(name);
        fs::write(&path, text).unwrap();
        path
    }

    fn path(&self, name: &str) -> PathBuf {
        self.dir.path().join(name)
    }

    fn broken(&self) -> String {
        assert!(self.design.contains(SHORTCUT));
        self.design.replace(SHORTCUT, NO_SHORTCUT)
    }

    fn prove(&self, design: &str, hints: &[&Path]) -> Result<Report, ProveError> {
        let args = [self.write("fifo.v", design).display().to_string()];
        let hints: Vec<PathBuf> = hints.iter().map(|&p| p.to_owned()).collect();
        siloom_prove::prove(&[self.path("spec.sv")], &hints, &args, &options())
    }
}

#[test]
fn the_guide_example_is_proved_and_its_bug_is_found() {
    let example = Example::new();
    let hints = example.path("hints.sv");
    let report = example.prove(&example.design, &[&hints]).unwrap();
    assert!(
        matches!(report.verdict, Verdict::Proved { .. }),
        "{:?}",
        report.reasons
    );
    let claim = report.claim;

    let report = example.prove(&example.broken(), &[&hints]).unwrap();
    assert!(matches!(report.verdict, Verdict::Failed));
    assert_eq!(report.claim, claim, "the design is not part of the claim");
    let in_order = report
        .checks
        .iter()
        .find(|c| c.name.ends_with(".in_order"))
        .unwrap();
    let CheckResult::Broken { step, trace } = &in_order.result else {
        panic!("{in_order:?}");
    };
    // Reset, wait, write, write and read, look.
    assert_eq!((*step, trace.steps), (4, 5));
}

#[test]
fn a_broken_design_cannot_talk_itself_into_a_proof() {
    let example = Example::new();
    let hints = example.path("hints.sv");
    let broken = example.broken();
    let inside = |text: &str| broken.replace("endmodule", &format!("{text}\nendmodule"));
    let extra = |name: &str, text: &str| example.write(name, text);

    let assume = inside(
        "no: assume property (@(posedge clk) !(write_strobe && read_strobe && count == 1));",
    );
    let bound = extra(
        "bound.sv",
        "module evil(input logic clk);
           no: assume property (@(posedge clk) !(fifo_spec.write && fifo_spec.read));
         endmodule
         bind fifo_spec evil e(.*);",
    );
    let formal = format!("`ifdef FORMAL\n{}\n`else\n{broken}\n`endif", example.design);
    let redefined = format!("`define assert cover\n{broken}");
    let replaced = extra(
        "replaced.sv",
        "module fifo_spec(input logic clk); endmodule",
    );
    let defparam = inside("defparam fifo_spec.dut.NUM = 4;");

    let peeks = broken.replace(
        "assign read_data = ",
        "assign read_data = data_available ? fifo_spec.q[0] : ",
    );

    // The output has no driver but the hint, which knows what is expected.
    let undriven = broken.replace("assign read_data = use_shortcut ? shortcut : from_ram;", "");
    assert_ne!(undriven, broken);
    let feeds = extra(
        "feeds.sv",
        "module feeds(output logic [7:0] d); assign d = fifo_spec.q[0]; endmodule
         bind fifo_spec.dut feeds f(.d(read_data));",
    );
    let writes = extra(
        "writes.sv",
        "module writes(input logic clk);
           assign fifo_spec.dut.read_data = fifo_spec.q[0];
         endmodule
         bind fifo_spec.dut writes w(.clk);",
    );

    let attempts: [(&str, &str, Vec<&Path>); 9] = [
        ("hint drives a port", &undriven, vec![&hints, &feeds]),
        ("hint drives by path", &undriven, vec![&hints, &writes]),
        ("reads the expected value", &peeks, vec![&hints]),
        ("assume in the design", &assume, vec![&hints]),
        ("assume in a hint", &broken, vec![&hints, &bound]),
        ("good only under proof", &formal, vec![&hints]),
        ("assert redefined", &redefined, vec![&hints]),
        ("second specification", &broken, vec![&replaced]),
        ("parameters overridden", &defparam, vec![&hints]),
    ];
    for (what, design, more) in attempts {
        if let Ok(report) = example.prove(design, &more) {
            assert!(matches!(report.verdict, Verdict::Failed), "{what}");
        }
    }
}

#[test]
fn a_specification_that_rules_out_its_own_scenarios_is_empty() {
    let example = Example::new();
    let spec = fs::read_to_string(example.path("spec.sv")).unwrap();
    let never = "never_writes: assume property (@(posedge clk) !write);\nendmodule";
    example.write("spec.sv", &spec.replace("endmodule", never));
    let report = example.prove(&example.broken(), &[]).unwrap();
    assert!(matches!(report.verdict, Verdict::Empty));
    assert!(report.reasons.iter().any(|r| r.contains("fills")));
}

#[test]
fn diff_tells_a_refactoring_from_a_change() {
    let example = Example::new();
    // One read register instead of two, written differently.
    let merged = example
        .design
        .replace(
            "from_ram <= ram[next_rd_ptr];",
            &format!("from_ram <= write_strobe && {SHORTCUT} ? write_data : ram[next_rd_ptr];"),
        )
        .replace("use_shortcut ? shortcut : from_ram", "from_ram");
    let run = |new: &str, power_up| {
        let old = example.write("old.v", &example.design);
        let new = example.write("new.v", new);
        siloom_prove::diff(
            &[old.display().to_string()],
            &[new.display().to_string()],
            &Options {
                power_up,
                ..options()
            },
        )
        .unwrap()
    };
    // Before the first write, both show garbage, and not the same.
    let report = run(&merged, PowerUp::Unknown);
    assert_eq!(report.verdict, DiffVerdict::Undecided);
    assert!(report.reasons.iter().any(|r| r.contains("--power-up zero")));
    let report = run(&merged, PowerUp::Zero);
    assert_eq!(report.verdict, DiffVerdict::Same, "{:?}", report.reasons);
    for power_up in [PowerUp::Unknown, PowerUp::Zero] {
        let report = run(&merged.replace(SHORTCUT, NO_SHORTCUT), power_up);
        assert_eq!(report.verdict, DiffVerdict::Changed);
    }
}

#[test]
fn a_design_can_have_an_interface_of_the_specification() {
    let spec = "interface link(input logic clk); logic req, ack;
           modport device(input clk, req, output ack);
         endinterface
         module s(input logic clk, a);
           link bus(.clk);
           assign bus.req = a;
           d dut(.bus);
           answers: assert property (@(posedge clk) 1 |=> bus.ack == $past(bus.req));
         endmodule";
    let design = |value: &str| {
        format!(
            "module d(link.device bus);
               always_ff @(posedge bus.clk) bus.ack <= {value};
             endmodule"
        )
    };
    let report = small(spec, &design("bus.req")).unwrap();
    assert!(matches!(report.verdict, Verdict::Proved { .. }));
    let many = spec
        .replace(
            "link bus(.clk);",
            "for (genvar i = 0; i < 2; i++) begin : each link bus(.clk);",
        )
        .replace("endmodule", "end endmodule");
    let report = small(&many, &design("bus.req")).unwrap();
    assert!(matches!(report.verdict, Verdict::Proved { .. }));
    refusal(small(spec, &design("s.a")), "names the specification");
}

/// Read on its own, the design has to get the same parameters and interfaces.
#[test]
fn parameters_of_all_kinds_reach_the_design() {
    let spec = "package cfg;
           typedef enum logic [1:0] {IDLE, RUN} state;
           typedef struct packed { logic [3:0] d; logic v; } pair;
         endpackage
         interface narrow #(parameter W = 4)(input logic clk); logic [W-1:0] d, q; endinterface
         interface wide(input logic clk); logic [7:0] d, q; endinterface
         module s(input logic clk, input logic [7:0] a);
           narrow n4(.clk);
           narrow #(6) n6(.clk);
           wide w8(.clk);
           assign n4.d = a[3:0];
           assign n6.d = a[5:0];
           assign w8.d = a;
           wire [2:0] ok;
           d #(.W(4)) d4(.bus(n4), .ok(ok[0]));
           d #(.W(6), .S(cfg::RUN), .R('{d: 4'h5, v: 1'b1})) d6(.bus(n6), .ok(ok[1]));
           d #(.W(8), .NAME(\"wide\"), .T(logic signed [7:0])) d8(.bus(w8), .ok(ok[2]));
           same: assert property (@(posedge clk) n4.q == n4.d && n6.q == n6.d && w8.q == w8.d);
           set: assert property (@(posedge clk) ok == 3'b010);
         endmodule";
    let design = "module d #(parameter W = 1, parameter cfg::state S = cfg::IDLE,
                parameter cfg::pair R = '0, parameter NAME = \"none\", parameter type T = logic)
               (interface bus, output ok);
           if (W == 8) begin : big T t; assign t = bus.d; assign bus.q = t; end
           else begin : small assign bus.q = bus.d; end
           assign ok = S == cfg::RUN && R.d == 5 && R.v;
         endmodule";
    let report = small(spec, design).unwrap();
    assert!(
        matches!(report.verdict, Verdict::Proved { .. }),
        "{:?}",
        report.reasons
    );
}

/// Types with names, local parameters, and interfaces of two kinds.
#[test]
fn types_and_interfaces_reach_the_design() {
    let spec = "package cfg;
           typedef enum logic [1:0] {A, B, C} step;
           typedef struct packed {
             step [1:0] e; logic signed [4:1] s;
             union packed { logic [2:0] a; logic [0:2] b; } u;
           } part;
           typedef part [0:1][2:0] parts;
         endpackage
         interface asks #(W = 1)(input logic clk); logic [W-1:0] req; modport m(input req); endinterface
         interface acks #(W = 1)(input logic clk); logic [W-1:0] ack; endinterface
         module s(input logic clk, input cfg::parts x, input cfg::step v);
           cfg::parts y;
           cfg::step w;
           asks #(3) i(.clk);
           acks #(3) o(.clk);
           assign i.req = v;
           d #(.T(cfg::parts), .V(cfg::step)) dut(.i(i.m), .o, .*);
           same: assert property (@(posedge clk) y == x && w == v && o.ack == v);
           seen: cover property (@(posedge clk) x[1][2].u.a == 3 && x[0][1].e[1] == cfg::B);
         endmodule";
    // The first one is for the names it imports; a member can have such a name.
    let design = "package mine; typedef struct packed { logic a; logic b; } pair; endpackage
         import mine::*;
         module leaf #(parameter type T = logic, parameter W = 2, localparam D = W * 2)
                     (input T x, output T y);
           localparam type U = logic [D-1:0];
           U u;
           assign u = D'(x);
           assign y = T'(u);
         endmodule
         module d #(parameter type T = logic, type V = bit)
                   (input logic clk, interface i, interface o,
                    input T x, output T y, input V v, output V w);
           pair p;
           assign p = '0;
           leaf #(.T(T), .W($bits(T))) inner(.x, .y);
           assign w = v;
           assign o.ack = i.req;
         endmodule";
    let report = small(spec, design).unwrap();
    assert!(
        matches!(report.verdict, Verdict::Proved { .. }),
        "{:?}",
        report.reasons
    );
}

/// One name for two things: what a design finds depends on where it is.
#[test]
fn a_design_cannot_hide_behind_a_name_it_shares_with_the_specification() {
    let monitor = "module monitor(input ans, clk); endmodule
         bind child monitor g(.ans(s.a), .clk(s.clk));";
    let plain = "module s(input clk, a); wire y; d dut(.*);
           same: assert property (@(posedge clk) y == a);
         endmodule";
    let child = |name: &str| {
        format!(
            "module child(output y); assign y = {name}.ans; endmodule
             module d(input clk, a, output y);
               if (1) begin : {name} wire ans = 0; end
               child u(.y);
             endmodule"
        )
    };
    let helper = format!("{plain} module helper(output x); assign x = s.a; endmodule");
    let design = "module d(input clk, a, output y); helper u(.x(y)); endmodule";
    let mut top = options();
    top.frontend.top = Some("s".into());
    let dir = tempfile::tempdir().unwrap();
    let write = |name: &str, text: &str| {
        let path = dir.path().join(name);
        fs::write(&path, text).unwrap();
        path
    };
    let spec = write("helper.sv", &helper);
    let borrower = [write("borrower.sv", design).display().to_string()];
    refusal(
        siloom_prove::prove(&[spec], &[], &borrower, &top),
        "a module of the specification",
    );
    // An instance is found by its own name before what is in it.
    let own = child("dut").replace("ans", "a");
    refusal(small(plain, &own), "the name of its own instance");
    let report = small(plain, &child("g")).unwrap();
    assert!(matches!(report.verdict, Verdict::Failed));
    let dir = tempfile::tempdir().unwrap();
    let write = |name: &str, text: &str| {
        let path = dir.path().join(name);
        fs::write(&path, text).unwrap();
        path
    };
    let spec = [write("s.sv", plain), write("monitor.sv", monitor)];
    let design = [write("d.sv", &child("g")).display().to_string()];
    let mut options = options();
    options.frontend.top = Some("s".into());
    refusal(
        siloom_prove::prove(&spec, &[], &design, &options),
        "the name of a bound instance",
    );
    let holder = "module s(input clk, a); child base(); endmodule
         module holds(input clk); wire y; d dut(.y);
           same: assert property (@(posedge clk) y == s.a);
         endmodule
         bind child holds h(.clk(s.clk));";
    let held = "module child; endmodule module d(output y); assign y = 0; endmodule";
    let design = [write("held.sv", held).display().to_string()];
    refusal(
        siloom_prove::prove(&[write("holder.sv", holder)], &[], &design, &options),
        "a design in a bound module",
    );
    let direct = "module s(input clk, a); wire y; d dut(.clk, .y);
           same: assert property (@(posedge clk) y == a);
         endmodule
         bind d other more();";
    let bound = "module d(input clk, output y); assign y = 0; endmodule module other; endmodule";
    let design = [write("direct_d.sv", bound).display().to_string()];
    refusal(
        siloom_prove::prove(&[write("direct.sv", direct)], &[], &design, &options),
        "a bound module of the design",
    );
    let below = "module child; endmodule
         module d(input clk, a, output y); child u(); assign y = u.g.ans; endmodule";
    let design = [write("below.sv", below).display().to_string()];
    refusal(
        siloom_prove::prove(&spec, &[], &design, &options),
        "a bound instance in an instance of the design",
    );
    for name in ["held", "siloom_alone"] {
        let spec = format!(
            "module s(input clk, a); if (1) begin : {name} wire f = a; end
               wire y; d dut(.clk, .y);
               same: assert property (@(posedge clk) y == a);
             endmodule"
        );
        let design =
            format!("module d(input clk, output y); wire f = 0; assign y = {name}.f; endmodule");
        refusal(small(&spec, &design), name);
    }
}

/// svlang tries a struct before a path, and a path before the constant of an
/// enum, wherever they are.
#[test]
fn a_design_cannot_reach_out_through_a_member() {
    let spec = |hidden: &str| {
        format!(
            "module s(input clk, a); {hidden} wire y; d dut(.clk, .y);
               same: assert property (@(posedge clk) y == a);
             endmodule"
        )
    };
    let design = |own: &str, name: &str| {
        format!("module d(input clk, output y); {own} assign y = {name}; endmodule")
    };
    let block = "if (1) begin : g if (1) begin : v wire ans = a; end end";
    for (hidden, own, name) in [
        (
            "struct packed { logic ans; } v; assign v = a;",
            "if (1) begin : s if (1) begin : v wire ans = 0; end end",
            "s.v.ans",
        ),
        ("if (1) begin : g wire ans = a; end", "part g();", "g.ans"),
        (
            block,
            "struct packed { logic v; } g; assign g = 0;",
            "g.v.ans",
        ),
        (
            block,
            "struct packed { logic v; } g; assign g = 0;",
            "g[0].v.ans",
        ),
        // The variable of a loop hides a struct, and one module another.
        (
            "",
            "struct packed { logic a; } s; assign s = 0; logic [0:0] all; logic z;
             always_comb begin z = 0; foreach (all[s]) z = s.a; end",
            "z",
        ),
        (
            "",
            "struct packed { logic a; } s; assign s = 0; wire z;
             module inner(output z); assign z = s.a; endmodule
             inner i(.z);",
            "z",
        ),
        // A task needs no parentheses.
        (
            "task automatic t; dut.z = a; endtask",
            "struct packed { logic t; } s; assign s = 0; logic z;
             always_comb begin z = 0; s.t; end",
            "z",
        ),
        // Only an enum has `next()`.
        ("wire next = a;", "wire s; assign s = 0;", "s.next()"),
        // A call and `foreach` are looked up without regard to members.
        (
            "function ans(); return a; endfunction",
            "struct packed { logic ans; } s; assign s = 0;",
            "s.ans()",
        ),
        (
            "wire ans = a;",
            "struct packed { logic ans; } s; assign s = 0;
             function f(input s); return s.ans; endfunction",
            "f(0)",
        ),
        (
            "logic [2:0] bits;",
            "function f(); f = 0; foreach (bits[i]) f = ~f; endfunction",
            "f()",
        ),
        (
            "struct packed { logic v; } h; assign h = a;",
            "if (1) begin : b struct packed { logic h; } s; assign s = 0; end",
            "s.h",
        ),
    ] {
        let design = design(own, name);
        let design =
            format!("module part; typedef enum logic {{ans, other}} e; endmodule {design}");
        refusal(small(&spec(hidden), &design), name);
    }
    // svlang takes a function in no module for one of the top.
    for (around, call) in [("package p; {} endpackage", "p::f()"), ("{}", "f()")] {
        let function = around.replace("{}", "function f(); return s.a; endfunction");
        let design = format!("{function} {}", design("", call));
        refusal(small(&spec(""), &design), around);
    }
    // An interface that the design makes is a part of it.
    let link = spec("").replace(
        "module s(",
        "interface link; wire v = s.a; endinterface module s(",
    );
    refusal(
        small(&link, &design("link u();", "u.v")),
        "an interface that names the specification",
    );
}

/// The copy in which nothing leads out of the design has to be complete: only
/// what is connected to a port can be found, and all checks are compared.
#[test]
fn nothing_but_the_ports_leads_out_of_the_design() {
    let link = "interface link; logic v; function get(); return v; endfunction endinterface";
    let spec = |inside: &str| {
        format!(
            "{link} module s(input clk, a); wire y; {inside}
               same: assert property (@(posedge clk) y == a);
             endmodule"
        )
    };
    // An interface next to the design, with and without another one connected.
    let beside = spec("link bus(); assign bus.v = a; d dut(.clk, .y);");
    let call = "module d(input clk, output y); assign y = bus.get(); endmodule";
    refusal(small(&beside, call), "an interface beside the design");
    let both =
        spec("link bus(), own(); assign bus.v = a; assign own.v = 0; d dut(.clk, .y, .bus(own));");
    let call = "module d(input clk, output y, link bus); assign y = bus.get(); endmodule";
    refusal(small(&both, call), "an interface with the name of the port");
    // What only the specification imports, a function outside of it cannot use.
    let imports = "package p; function f(); return 1; endfunction endpackage
         module s(input clk, a); import p::*; wire y; d dut(.clk, .y);
           same: assert property (@(posedge clk) y == f());
         endmodule";
    let call = "function g(); return f(); endfunction
         module d(input clk, output y); assign y = g(); endmodule";
    assert!(small(imports, call).is_err());
    let outside = imports
        .replace("import p::*; ", "")
        .replace("module s", "import p::*; module s");
    let own = "module d(input clk, output y); assign y = 1; endmodule";
    refusal(small(&outside, own), "an import for the design as well");
    let header = outside.replace("import p::*; module s(", "module s import p::*; (");
    let report = small(&header, own).unwrap();
    assert!(matches!(report.verdict, Verdict::Proved { .. }));
    // Through a module of the specification, with a modport.
    let wrapped = format!(
        "{} module wrap(link b, output y); d dut(.b(b.dev), .y); endmodule
         module s(input clk, a); link b(); assign b.v = a; wire y; wrap w(.b, .y);
           same: assert property (@(posedge clk) y == a);
         endmodule",
        link.replace("endinterface", "modport dev(input v); endinterface")
    );
    let mut top = options();
    top.frontend.top = Some("s".into());
    let dir = tempfile::tempdir().unwrap();
    let write = |name: &str, text: &str| {
        let path = dir.path().join(name);
        fs::write(&path, text).unwrap();
        path
    };
    let spec_file = write("wrapped.sv", &wrapped);
    let design = "module d(link b, output y); assign y = b.v; endmodule";
    let design = [write("d.sv", design).display().to_string()];
    let report = siloom_prove::prove(&[spec_file], &[], &design, &top).unwrap();
    assert!(matches!(report.verdict, Verdict::Proved { .. }));
    // A variable that nothing drives has a name of its own.
    let undriven = "module d(input clk, a, output reg y);
           always @* begin : block static logic unused; y = a; end
         endmodule";
    let report = small(&spec("d dut(.*);"), undriven).unwrap();
    assert!(matches!(report.verdict, Verdict::Proved { .. }));
    // With the name of the top in front, a connection is the same.
    let full = spec("link bus(); assign bus.v = a; d dut(.clk, .y, .bus(s.bus));");
    let read = "module d(input clk, output y, link bus); assign y = bus.v; endmodule";
    let report = small(&full, read).unwrap();
    assert!(matches!(report.verdict, Verdict::Proved { .. }));
    // `s.a` is a constant of `part` where the design is on its own.
    let part = "module part; typedef enum logic {a, other} e; endmodule";
    let assumes = format!(
        "module d(input clk, a, output y); part s(); assign y = a;
           zero: assume property (@(posedge clk) s.a == 0);
         endmodule {part}"
    );
    let plain = spec("d dut(.*);");
    refusal(small(&plain, &assumes), "a check that means something else");
}

/// svlang counts assertions without a name, so a hint shifts the numbers.
#[test]
fn a_hint_beside_assertions_without_a_name_is_accepted() {
    let spec = "module s(input clk, a); wire y; d dut(.*);
           same: assert property (@(posedge clk) y == a);
         endmodule";
    let design = "module part(input clk, a, output y); assign y = a;
           assert property (@(posedge clk) y == a);
         endmodule
         module d(input clk, a, output y); wire half;
           part first(.clk, .a, .y(half));
           part second(.clk, .a(half), .y);
         endmodule";
    let hint = "module h(input clk); assert property (@(posedge clk) s.dut.half == s.a); endmodule
         bind s.dut.first h more(.clk);";
    let report = small_with_hint(spec, design, hint).unwrap();
    assert!(matches!(report.verdict, Verdict::Proved { .. }));
}

/// svlang takes a port `s` for the module `s`, if that is the top.
#[test]
fn an_interface_port_with_the_name_of_the_top_is_refused() {
    let spec = "interface link; logic a; endinterface
         module s(input clk, a); link x(); assign x.a = ~a; wire y; d dut(.s(x), .y);
           same: assert property (@(posedge clk) y == a);
         endmodule";
    let design = "module part(link b, output y); assign y = b.a; endmodule
         module d(link s, output y); part u(.b(s), .y); endmodule";
    refusal(small(spec, design), "a port with the name of the top");
    let renamed = design.replace("link s", "link t").replace(".b(s)", ".b(t)");
    let report = small(&spec.replace(".s(x)", ".t(x)"), &renamed).unwrap();
    assert!(matches!(report.verdict, Verdict::Failed));
}

/// Each instance is read with the interface that it has.
#[test]
fn instances_with_different_interfaces_are_accepted() {
    let spec = "interface narrow(input logic clk); logic [3:0] d, q; endinterface
         interface wide(input logic clk); logic [7:0] d, q; endinterface
         module s(input logic clk, input logic [7:0] a);
           narrow n(.clk);
           wide w(.clk);
           assign n.d = a[3:0];
           assign w.d = a;
           if (1) begin : one d dut(.bus(n)); end
           if (1) begin : two d dut(.bus(w)); end
           same: assert property (@(posedge clk) n.q == n.d && w.q == w.d);
         endmodule";
    let design = "module d(interface bus);
           assign bus.q = bus.d;
         endmodule";
    let report = small(spec, design).unwrap();
    assert!(matches!(report.verdict, Verdict::Proved { .. }));
}

/// Modules in modules, with names that the specification has as well.
#[test]
fn a_design_of_several_modules_is_accepted() {
    let spec = "module s(input logic clk, input logic [1:0] a);
           logic [1:0] y;
           struct packed { logic v; } r;
           logic a_loop;
           d top(.clk, .a, .y);
           late: assert property (@(posedge clk) 1 |=> y == $past(a));
         endmodule";
    let design = "module part #(parameter UNUSED = 1)(input clk, a, output reg y);
           always @(posedge clk) y <= a;
         endmodule
         module d(input clk, input [1:0] a, output [1:0] y);
           struct packed { logic v; } r;
           wire second;
           part u(.clk(clk), .a(a[0]), .y(r.v));
           defparam u.UNUSED = 2;
           if (1) begin : other part u(.clk, .a(a[1]), .y(second)); end
           for (genvar i = 0; i < 2; i++) begin : a_loop wire w = i ? other.u.y : u.y & r.v; end
           assign y = {a_loop[1].w, a_loop[0].w};
         endmodule";
    let report = small(spec, design).unwrap();
    assert!(matches!(report.verdict, Verdict::Proved { .. }));
    // In the design, a name that both have is its own.
    let report = small(spec, &design.replace("other", "s")).unwrap();
    assert!(matches!(report.verdict, Verdict::Proved { .. }));
}

/// A small design in a small specification.
fn small(spec: &str, design: &str) -> Result<Report, ProveError> {
    small_with_hint(spec, design, "")
}

fn small_with_hint(spec: &str, design: &str, hint: &str) -> Result<Report, ProveError> {
    let dir = tempfile::tempdir().unwrap();
    let path = |name: &str, text: &str| {
        let path = dir.path().join(name);
        fs::write(&path, text).unwrap();
        path
    };
    let design = path("d.v", design).display().to_string();
    let hint = path("h.sv", hint);
    siloom_prove::prove(&[path("spec.sv", spec)], &[hint], &[design], &options())
}

fn refusal(report: Result<Report, ProveError>, what: &str) -> String {
    match report {
        Ok(report) => panic!("{what}: {:?}", report.verdict),
        Err(e) => e.to_string(),
    }
}

/// Everything a hint does to the design is missing in the real one.
#[test]
fn hints_that_take_part_in_the_design_are_refused() {
    let spec = "module s(input logic clk, a);
           logic y;
           d dut(.clk, .a, .y);
           is_a: assert property (@(posedge clk) y == a);
           is_1: cover property (@(posedge clk) a);
         endmodule";
    let bind = "bind s.dut h u(.clk);";
    for (what, design, hint) in [
        (
            "second driver",
            "assign y = a ? 1'bz : 1'b0;",
            "assign s.dut.y = s.a ? 1'b1 : 1'bz;",
        ),
        (
            "initial value",
            "reg off; always @(posedge clk) off <= off; assign y = a ^ off;",
            "initial s.dut.off = 1'b0;",
        ),
        ("only driver", "", "assign s.dut.y = s.a;"),
        (
            "sampled",
            "wire w; assign y = $sampled(w);",
            "assign s.dut.w = s.a;",
        ),
    ] {
        let design = format!("module d(input clk, a, output y); {design} endmodule");
        let hint = format!("module h(input logic clk); {hint} endmodule {bind}");
        let why = refusal(small_with_hint(spec, &design, &hint), what);
        assert!(why.contains("a hint may only observe"), "{what}: {why}");
    }
    // Without its hints, this design does not even elaborate.
    let reads = "module d(input clk, a, output y); assign y = u.w; endmodule";
    let hint = format!("module h(input logic clk); wire w = s.a; endmodule {bind}");
    refusal(small_with_hint(spec, reads, &hint), "reads the hint");
    let calls = "module d(input clk, a, output y); assign y = u.peek(); endmodule";
    let hint = format!(
        "module h(input logic clk);
           function logic peek(); return s.a; endfunction
         endmodule {bind}"
    );
    refusal(small_with_hint(spec, calls, &hint), "calls the hint");
    // A macro of a hint does not reach the design.
    let macros = "`ifdef HELP\n`define Y a\n`else\n`define Y ~a\n`endif
         module d(input clk, a, output y); assign y = `Y; endmodule";
    let report = small_with_hint(spec, macros, "`define HELP").unwrap();
    assert!(matches!(report.verdict, Verdict::Failed));
    // This changes nothing but what is claimed.
    let limit = "module s #(parameter LIMIT = 0)(input logic clk, a);
           logic y;
           d dut(.clk, .a, .y);
           low: assert property (@(posedge clk) y <= LIMIT);
         endmodule";
    let raises = "module h(input logic clk); defparam s.LIMIT = 1; endmodule bind s.dut h u(.clk);";
    let good = "module d(input clk, a, output y); assign y = a; endmodule";
    refusal(small_with_hint(limit, good, raises), "defparam in a hint");
    let raises = format!("{good} module other; defparam s.LIMIT = 1; endmodule");
    let raises = raises.replace("assign", "other o(); assign");
    refusal(small(limit, &raises), "defparam in the design");
    // So does this, by way of a module that the design never uses.
    let spare = format!("{good} module spare(input logic clk); defparam s.LIMIT = 1; endmodule");
    let why = refusal(
        small_with_hint(limit, &spare, "bind s.dut spare u(.clk);"),
        "defparam in a bound module of the design",
    );
    assert!(why.contains("`defparam`"), "{why}");
    // Another edge would make it another model.
    let other_edge = format!(
        "module h(input logic clk); n: assert property (@(negedge clk) 1); endmodule {bind}"
    );
    let why = refusal(small_with_hint(spec, good, &other_edge), "other edge");
    assert!(why.contains("clock"), "{why}");
    // A hint can have parts of its own.
    let nested = format!(
        "module part(input logic clk, v);
           same: assert property (@(posedge clk) v == s.dut.y);
         endmodule
         module h(input logic clk); part inner(.clk, .v(s.a)); endmodule {bind}"
    );
    let report = small_with_hint(spec, good, &nested).unwrap();
    assert!(matches!(report.verdict, Verdict::Proved { .. }));
    // The specification is compared whatever it is made of.
    let rich = "module s #(parameter N = 2)(input logic clk, rst, input logic [3:0] a);
           logic [3:0] y;
           logic started = 0;
           always_ff @(posedge clk) started <= 1;
           d dut(.*);
           default clocking cb @(posedge clk); endclocking
           sequence two; a[0] ##1 a[1]; endsequence
           property held; logic [3:0] v; (!rst, v = a) |=> y == v; endproperty
           starts: assume property (!started |-> rst);
           holds: assert property (disable iff (rst) held);
           waits: assert property (disable iff (rst) two |-> ##[1:N] 1);
           past: assert property (started && $past(!rst) |-> y == $past(a));
           odd: cover property (two ##1 y == 3);
         endmodule";
    let register = "module d(input logic clk, rst, input logic [3:0] a, output logic [3:0] y);
           always_ff @(posedge clk) y <= a;
         endmodule";
    let observes = "module h(input logic clk, input logic [3:0] a, y);
           logic [3:0] m;
           always_ff @(posedge clk) m <= a;
           follows: assert property (@(posedge clk) 1 |=> y == m && y == $past(a));
         endmodule
         bind s.dut h u(.*);";
    let report = small_with_hint(rich, register, observes).unwrap();
    assert!(
        matches!(report.verdict, Verdict::Proved { .. }),
        "{:?}",
        report.reasons
    );
    // In a design file it could be meant to be built.
    let why = refusal(small(spec, &format!("{good} {nested}")), "bind");
    assert!(why.contains("as a hint"), "{why}");
}

/// Each design finds the expected value without having a port for it.
#[test]
fn designs_that_name_the_specification_are_refused() {
    let spec = "module s(input logic clk, a);
           logic y;
           if (1) begin : g wire ans = a; end
           for (genvar i = 0; i < 1; i++) begin : each wire ans = a; reg kept; end
           function logic expected(); return a; endfunction
           if (1) begin wire hidden = a; end
           d dut(.clk, .y);
           is_a: assert property (@(posedge clk) y == a);
         endmodule";
    let sub = "module sub #(parameter P = 0)(output y);
           if (P == 0) begin : g wire ans = 0; end
           assign y = g.ans;
         endmodule";
    let bodies = [
        "assign y = s.a;",
        "assign y = $root.s.a;",
        "assign y = g.ans;",
        "wire g; assign y = g.ans;",
        "wire s; assign y = s.a;",
        "parameter g = 1; assign y = g.ans;",
        "function g; input x; g = x; endfunction assign y = g.ans;",
        "if (1) begin : g wire other; end assign y = g.ans;",
        "for (genvar i = 0; i < 2; i++) begin : each wire other; end assign y = each[0].ans;",
        "struct packed { logic v; } g; assign y = g.v.ans;",
        "assign y = each[0].ans;",
        "assign y = expected();",
        "assign y = genblk1.hidden;",
        "part s(); assign y = 1;",
        "struct packed { logic v; } r; assign r = 0; initial each[0].kept = r.v; assign y = 1;",
        "sub #(0) none(); sub #(1) some(.y);",
        "`line 1 \"spec.sv\" 0\n assign y = g.ans;",
    ];
    for body in bodies {
        let design = format!("module d(input clk, output y);\n{body}\nendmodule");
        let design = if body.starts_with("part") {
            // Meant for `part`, but svlang gives it to the specification.
            let design = design.replace("part s();", "part s(); defparam s.W = 1;");
            format!("module part #(parameter W = 0)(); endmodule {design}")
        } else if body.starts_with("sub") {
            format!("{sub} {design}")
        } else {
            design
        };
        refusal(small(spec, &design), body);
    }
    // Names that the design declares itself are fine, and so is a module that
    // is not used.
    let own = sub
        .replace("begin : g", "begin : own")
        .replace("g.ans", "own.ans");
    let fine = format!(
        "{own} module d(input clk, output y);
           struct packed {{ logic ans; }} a;
           if (1) begin : inner wire x; assign x = 0; end
           assign a.ans = inner.x;
           sub u(.y);
         endmodule
         module tb; d dut(); wire x = dut.y; endmodule"
    );
    assert!(matches!(
        small(spec, &fine).unwrap().verdict,
        Verdict::Failed
    ));
    // Through a port that is an input as well, only the name shows it.
    let bus = "module s(input logic clk, a);
           wire y;
           if (1) begin wire hidden = a; end
           if (1) begin function logic get(); return a; endfunction end
           d dut(.clk, .y);
           is_a: assert property (@(posedge clk) y == a);
         endmodule";
    for source in ["genblk1.hidden", "genblk2.get()"] {
        let drives = format!("module d(input clk, inout y); assign y = {source}; endmodule");
        let why = refusal(small(bus, &drives), source);
        assert!(
            why.contains("nothing of the specification but its ports"),
            "{why}"
        );
    }
    let outside = "function logic f(input logic x); return x; endfunction\n";
    let design = "module d(input clk, output y); assign y = 0; endmodule";
    let why = refusal(small(&format!("{outside}{spec}"), design), "outside");
    assert!(why.contains("outside of a module"), "{why}");
}

#[test]
fn power_up_garbage_excuses_no_broken_promise_and_reaches_no_scenario() {
    let spec = |checks: &str| {
        format!(
            "module s(input logic clk, a); wire y; wire bus; assign bus = 0; d dut(.*);
               {checks}
             endmodule"
        )
    };
    let design = |body: &str| {
        format!(
            "module d(input clk, a, output y, inout bus);
               reg q; always @(posedge clk) q <= q; {body}
             endmodule"
        )
    };
    let any = spec("any: assert property (@(posedge clk) 1);");
    let failed = |report: Result<Report, ProveError>| {
        assert!(matches!(report.unwrap().verdict, Verdict::Failed));
    };
    // The name of a check that svlang makes is no excuse either.
    failed(small(
        &any,
        &design("begin : b _tri_contention: assume property (@(posedge clk) q); end"),
    ));
    failed(small(&any, &design("assign bus = q ? 1'b1 : 1'bz;")));
    let high = spec(
        "any: assert property (@(posedge clk) 1);
         high: cover property (@(posedge clk) y);",
    );
    for body in ["", "assign y = q;", "assign y = 1'bx;"] {
        let report = small(&high, &design(body)).unwrap();
        assert!(matches!(report.verdict, Verdict::Empty), "{body}");
    }
    let report = small(&high, &design("assign y = a;")).unwrap();
    assert!(matches!(report.verdict, Verdict::Proved { .. }));
}

/// Both registers of the old version hold the same garbage, so that its
/// output is known although neither of them is.
#[test]
fn diff_does_not_call_a_difference_hidden_by_garbage_the_same() {
    let dir = tempfile::tempdir().unwrap();
    let version = |name: &str, body: &str| {
        let path = dir.path().join(name);
        let text = format!(
            "module m(input clk, output y); reg valid = 0;
               always @(posedge clk) valid <= 1; {body}
             endmodule"
        );
        fs::write(&path, text).unwrap();
        [path.display().to_string()]
    };
    let old = version(
        "old.v",
        "reg x, r, t; always @(posedge clk) begin x <= x; r <= x; t <= x; end
         assign y = valid & (r ^ t);",
    );
    let new = version("new.v", "assign y = valid;");
    let run = |new: &[String], power_up| {
        let options = Options {
            power_up,
            ..options()
        };
        siloom_prove::diff(&old, new, &options).unwrap().verdict
    };
    assert_eq!(run(&new, PowerUp::Unknown), DiffVerdict::Undecided);
    assert_eq!(run(&new, PowerUp::Zero), DiffVerdict::Changed);
    assert_eq!(run(&old, PowerUp::Unknown), DiffVerdict::Same);
}

/// svlang's checks on buses are told from others by where they come from.
#[test]
fn a_check_with_the_name_of_a_bus_check_is_like_any_other() {
    let name = "_tri_contention: assert property (@(posedge clk)";
    let good = "module d(input clk, a, output y); assign y = a; endmodule";
    let silent = "module s(input logic clk, a); wire y; d dut(.*); endmodule";
    let says = silent.replace(
        "endmodule",
        "same: assert property (@(posedge clk) y == a); endmodule",
    );
    let wrong = format!("module h(input clk); {name} 0); endmodule bind s h u(.clk);");
    let report = small_with_hint(&says, good, &wrong).unwrap();
    assert!(matches!(report.verdict, Verdict::Proved { .. }));
    let own = good.replace("endmodule", &format!("{name} 1); endmodule"));
    let report = small(silent, &own).unwrap();
    assert!(matches!(report.verdict, Verdict::Empty));
    // It does not take the place of the real one either.
    let bus = "module s(input logic clk, a); wire bus; assign bus = a; d dut(.*);
           any: assert property (@(posedge clk) 1);
         endmodule";
    let drives = "module d(input clk, a, inout bus); assign bus = ~a; endmodule";
    let hides = format!("module h(input clk); {name} 1); endmodule bind s h bus(.clk);");
    if let Ok(report) = small_with_hint(bus, drives, &hides) {
        assert!(matches!(report.verdict, Verdict::Failed));
    }
}

/// The specification can have a module with checks. Who uses it decides whose
/// checks they are.
#[test]
fn only_the_specification_makes_its_checks() {
    let monitor = "module monitor(input clk, a);
           good: assert property (@(posedge clk) a);
         endmodule";
    let good = "module d(input clk, a, output y); assign y = a; endmodule";
    let silent = format!("{monitor} module s(input logic clk, a); wire y; d dut(.*); endmodule");
    let says = silent.replace("d dut(.*);", "d dut(.*); monitor m(.clk, .a(y == a));");
    let run = |spec: &str, design: &str, hint: &str| {
        let dir = tempfile::tempdir().unwrap();
        let path = |name: &str, text: &str| {
            let path = dir.path().join(name);
            fs::write(&path, text).unwrap();
            path
        };
        let design = path("d.v", design).display().to_string();
        let options = Options {
            frontend: FrontendOptions {
                top: Some("s".into()),
                ..options().frontend
            },
            ..options()
        };
        let hint = path("h.sv", hint);
        siloom_prove::prove(&[path("spec.sv", spec)], &[hint], &[design], &options)
            .unwrap()
            .verdict
    };
    assert!(matches!(run(&says, good, ""), Verdict::Proved { .. }));
    let bad = good.replace("y = a", "y = ~a");
    assert!(matches!(run(&says, &bad, ""), Verdict::Failed));
    let binds = |value: u8| format!("bind s monitor extra(.clk, .a(1'b{value}));");
    assert!(matches!(run(&silent, good, &binds(1)), Verdict::Empty));
    assert!(matches!(
        run(&says, good, &binds(0)),
        Verdict::Proved { .. }
    ));
    // What the specification binds is its own.
    let bound = format!("{silent} bind d monitor own(.clk, .a(y == a));");
    assert!(matches!(run(&bound, good, ""), Verdict::Proved { .. }));
    assert!(matches!(run(&bound, &bad, ""), Verdict::Failed));
}

#[test]
fn a_clock_that_is_read_has_its_real_value() {
    let spec = |checks: &str| {
        format!("module s(input logic clk, a); wire y; d dut(.*); {checks} endmodule")
    };
    let design = |body: &str| format!("module d(input clk, a, output y); {body} endmodule");
    // Checks see the values just before the edge.
    let low = spec("low: assert property (@(posedge clk) !clk);");
    let report = small(&low, &design("assign y = a;")).unwrap();
    assert!(matches!(report.verdict, Verdict::Proved { .. }));
    let high = spec(
        "same: assert property (@(posedge clk) y == a);
         high: cover property (@(posedge clk) clk);",
    );
    let report = small(&high, &design("assign y = a;")).unwrap();
    assert!(matches!(report.verdict, Verdict::Empty));
    // The clock is high before each falling edge.
    let gate = spec("same: assert property (@(negedge clk) 1 |=> $past(a, 1, clk) == $past(a));");
    let report = small(&gate, &design("assign y = a;")).unwrap();
    assert!(matches!(report.verdict, Verdict::Proved { .. }));
    let same = spec("same: assert property (@(posedge clk) y == a);");
    // A hint that assumes too much is wrong, and nothing else.
    let hint = "module h(input clk); high: assume property (@(posedge clk) s.a); endmodule
         bind s h u(.clk);";
    let hinted = small_with_hint(&same, &design("assign y = a;"), hint).unwrap();
    assert!(matches!(hinted.verdict, Verdict::Proved { .. }));
    // Half cycles are for the specification to ask for, not for a hint.
    let hint = "module h(input clk); low: assert property (@(posedge clk) !clk); endmodule
         bind s h u(.clk);";
    let hinted = small_with_hint(&same, &design("assign y = a;"), hint);
    refusal(hinted, "a hint that reads the clock");
    let report = small(&same, &design("assign y = a ^ clk;")).unwrap();
    assert!(matches!(report.verdict, Verdict::Proved { .. }));

    let dir = tempfile::tempdir().unwrap();
    let version = |name: &str, body: &str| {
        let path = dir.path().join(name);
        let text = format!("module m(input clk, a, output y); reg q = 0; {body} endmodule");
        fs::write(&path, text).unwrap();
        [path.display().to_string()]
    };
    let forward = version("a.v", "always @(posedge clk) q <= a; assign y = q & clk;");
    let gated = version(
        "b.v",
        "always @(posedge clk) q <= a; assign y = clk ? q : 1'b0;",
    );
    let plain = version("c.v", "always @(posedge clk) q <= a; assign y = q;");
    let run = |old, new| siloom_prove::diff(old, new, &options()).map(|report| report.verdict);
    assert_eq!(run(&forward, &gated).unwrap(), DiffVerdict::Same);
    assert_eq!(run(&forward, &plain).unwrap(), DiffVerdict::Changed);
    // The clock can also be that of `$past` alone.
    let past = "assign y = $past(a, 1,, @(posedge clk)) & clk;";
    let old = version("past.v", past);
    let unused = version("unused.v", &format!("always @(posedge clk) q <= a; {past}"));
    assert_eq!(run(&old, &unused).unwrap(), DiffVerdict::Same);
    // What this gets depends on the wires.
    let raced = version("d.v", "always @(posedge clk) q <= a & clk; assign y = q;");
    assert!(run(&plain, &raced).is_err());
    let write = "reg [0:0] m [0:1]; always @(posedge clk) begin if (clk) m[a] <= a; q <= m[a]; end";
    let write = version("f.v", write);
    assert!(run(&plain, &write).is_err());
    let reset = "always @(posedge clk or posedge a) if (a) q <= clk; else q <= 0; assign y = q;";
    let reset = version("e.v", reset);
    assert!(run(&plain, &reset).is_err());
}

#[test]
fn what_the_specification_uses_is_a_part_of_it() {
    let spec = "module s #(parameter W = p::W)(input logic clk, a);
           wire y; d dut(.*);
           right: assert property (@(posedge clk) y == W);
         endmodule";
    let design = "module d(input clk, a, output y); assign y = 1; endmodule";
    let package = "package p; parameter W = 1; endpackage";
    let why = refusal(small(spec, &format!("{package} {design}")), "package");
    assert!(why.contains("with the specification"), "{why}");
    let why = refusal(
        small(
            &spec.replace("p::W", "W0"),
            &format!("parameter W0 = 1; {design}"),
        ),
        "outside of a module",
    );
    assert!(why.contains("with the specification"), "{why}");
    let report = small(&format!("{package} {spec}"), design).unwrap();
    assert!(matches!(report.verdict, Verdict::Proved { .. }));
}

#[test]
fn known_bits_of_an_initial_value_count() {
    let spec = "module s(input logic clk);
           wire [1:0] y;
           d dut(.clk, .y);
           low: assert property (@(posedge clk) y[1] == 0);
         endmodule";
    let design = |value: &str| {
        format!(
            "module d(input clk, output reg [1:0] y); initial y[1] = {value};
               always @(posedge clk) y <= y;
             endmodule"
        )
    };
    let report = small(spec, &design("0")).unwrap();
    assert!(matches!(report.verdict, Verdict::Proved { .. }));
    let report = small(spec, &design("1")).unwrap();
    assert!(matches!(report.verdict, Verdict::Failed));
    let dir = tempfile::tempdir().unwrap();
    let version = |value: &str| {
        let path = dir.path().join(format!("v{value}.v"));
        fs::write(&path, design(value)).unwrap();
        [path.display().to_string()]
    };
    for power_up in [PowerUp::Unknown, PowerUp::Zero] {
        let options = Options {
            power_up,
            ..options()
        };
        let report = siloom_prove::diff(&version("0"), &version("1"), &options).unwrap();
        assert_eq!(report.verdict, DiffVerdict::Changed);
    }
}

#[test]
fn a_parameter_set_twice_is_refused() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("s.sv");
    let text = "module s #(parameter W = 0)(input logic clk);
           p: assert property (@(posedge clk) W == 1);
         endmodule";
    fs::write(&path, text).unwrap();
    let args = ["-G", "W=0", "-G", "W=1"].map(str::to_owned);
    let result = siloom_prove::prove(&[path], &[], &args, &options());
    assert!(refusal(result, "W").contains("set twice"));
}

/// Assertions in a version take no part in the comparison.
#[test]
fn diff_does_not_depend_on_the_assertions_of_a_version() {
    let dir = tempfile::tempdir().unwrap();
    let version = |name: &str, body: &str, check: &str| {
        let path = dir.path().join(name);
        let text = format!(
            "module m(input clk, a, output y); reg q = 0, p = 0; assign y = q;
               always @(posedge clk) begin p <= ~p; {body} end {check} endmodule"
        );
        fs::write(&path, text).unwrap();
        [path.display().to_string()]
    };
    let check = "seen: cover property (@(negedge clk) $rose(a));";
    let slow = version("slow.sv", "if (!p) q <= ~q;", "");
    let fast = version("fast.sv", "q <= ~q;", check);
    let same = version("same.sv", "if (!p) q <= ~q;", check);
    let run = |new| siloom_prove::diff(&slow, new, &options()).unwrap().verdict;
    assert_eq!(run(&fast), DiffVerdict::Changed);
    assert_eq!(run(&same), DiffVerdict::Same);
    // Nor on what they take for a clock.
    let wire = |name: &str, input: &str| {
        let path = dir.path().join(name);
        let text = format!(
            "module m(input a, b, output y); assign y = {input};
               up: cover property (@(posedge {input}) $rose({input}));
               down: cover property (@(negedge {input}) $fell({input}));
             endmodule"
        );
        fs::write(&path, text).unwrap();
        [path.display().to_string()]
    };
    let report = siloom_prove::diff(&wire("a.sv", "a"), &wire("b.sv", "b"), &options());
    assert_eq!(report.unwrap().verdict, DiffVerdict::Changed);
}

#[test]
fn diff_accepts_an_output_that_no_longer_needs_a_register() {
    let dir = tempfile::tempdir().unwrap();
    let version = |name: &str, value: &str| {
        let path = dir.path().join(name);
        let text = format!(
            "module m(input clk, a, output y); reg q = 0; always @(posedge clk) q <= a;
               assign y = {value}; endmodule"
        );
        fs::write(&path, text).unwrap();
        [path.display().to_string()]
    };
    let old = version("old.v", "q & ~q | a");
    let report = siloom_prove::diff(&old, &version("new.v", "a"), &options()).unwrap();
    assert_eq!(report.verdict, DiffVerdict::Same);
}

#[test]
fn diff_refuses_to_compare_different_clocks() {
    let dir = tempfile::tempdir().unwrap();
    let version = |name: &str, clock: &str| {
        let path = dir.path().join(name);
        let text =
            format!("module m(input c1, c2, a, output reg y); always @({clock}) y <= a; endmodule");
        fs::write(&path, text).unwrap();
        [path.display().to_string()]
    };
    let gated = version("gated.v", "posedge (c1 & c2)");
    let other = version("other.v", "posedge (c1 & ~c2)");
    let result = siloom_prove::diff(&gated, &other, &options());
    assert!(matches!(result, Err(ProveError::Interface(_))));
    let old = version("old.v", "posedge c1");
    // Nor to compare what differs between two edges.
    for body in [
        "always_latch if (c2) y = a;",
        "always @(posedge c1 or posedge c2) if (c2) y <= 0; else y <= a;",
    ] {
        let path = dir.path().join("between.sv");
        fs::write(
            &path,
            format!("module m(input c1, c2, a, output reg y); {body} endmodule"),
        )
        .unwrap();
        let between = [path.display().to_string()];
        let result = siloom_prove::diff(&between, &old, &options());
        assert!(matches!(result, Err(ProveError::Interface(_))), "{body}");
    }
    // Nor if both have a reset like that, but of different registers.
    let resets = |name: &str, first: &str, second: &str| {
        let path = dir.path().join(name);
        let text = format!(
            "module m(input c, r, a, output reg x, y);
               always @(posedge c{first}) if (r) x <= 0; else x <= a;
               always @(posedge c{second}) if (r) y <= 0; else y <= a;
             endmodule"
        );
        fs::write(&path, text).unwrap();
        [path.display().to_string()]
    };
    let edge = " or posedge r";
    let both = resets("both.v", edge, edge);
    let one = resets("one.v", edge, "");
    let result = siloom_prove::diff(&both, &one, &options());
    assert!(matches!(result, Err(ProveError::Interface(_))));
    // Another bit of the same port is another reset.
    let bit = |name: &str, first: usize| {
        let path = dir.path().join(name);
        let text = format!(
            "module m(input c, input [1:0] r, input a, output reg y); wire now = r[{first}];
               always @(posedge c or posedge now)
                 if (now) y <= 0; else if (r[{}]) y <= 0; else y <= a;
             endmodule",
            1 - first
        );
        fs::write(&path, text).unwrap();
        [path.display().to_string()]
    };
    let result = siloom_prove::diff(&bit("bit0.v", 0), &bit("bit1.v", 1), &options());
    assert!(matches!(result, Err(ProveError::Interface(_))));
    // A new name does not hide that, and is fine without it.
    let renamed = |from: &[String; 1], name: &str| {
        let text = fs::read_to_string(&from[0]).unwrap();
        let text = text.replace(
            "output reg x, y);",
            "output reg x, output y); reg z; assign y = z;",
        );
        let path = dir.path().join(name);
        fs::write(&path, text.replace("y <=", "z <=")).unwrap();
        [path.display().to_string()]
    };
    let zeroed = Options {
        power_up: PowerUp::Zero,
        ..options()
    };
    let result = siloom_prove::diff(&both, &renamed(&one, "one_renamed.v"), &zeroed);
    assert!(matches!(result, Err(ProveError::Interface(_))));
    let report = siloom_prove::diff(&both, &renamed(&both, "renamed.v"), &zeroed).unwrap();
    assert_eq!(report.verdict, DiffVerdict::Same);
    for clock in ["negedge c1", "posedge c2"] {
        let new = version("new.v", clock);
        let result = siloom_prove::diff(&old, &new, &options());
        assert!(matches!(result, Err(ProveError::Interface(_))), "{clock}");
    }
}

#[test]
fn names_of_the_specification_can_be_local_names_of_the_design() {
    let report = small(
        "// not a `define
         module s(input logic clk, a);
           logic y;
           d dut(.clk, .a, .y);
           same: assert property (@(posedge clk) y == a);
         endmodule",
        "module d(input clk, a, output y);
           struct packed { logic v; } dut;
           assign dut.v = a;
           assign y = dut.v;
         endmodule",
    );
    assert!(matches!(report.unwrap().verdict, Verdict::Proved { .. }));
}

#[test]
fn two_drivers_of_a_bus_are_a_broken_promise() {
    let spec = "module s(input logic clk, a, x, y);
           wire bus;
           assign bus = a ? x : 1'bz;
           d dut(.a, .y, .bus);
           drives: cover property (@(posedge clk) a);
           any: assert property (@(posedge clk) 1);
         endmodule";
    let design = |enable: &str| {
        format!("module d(input a, y, inout bus); assign bus = {enable} ? y : 1'bz; endmodule")
    };
    let report = small(spec, &design("!a")).unwrap();
    assert!(
        matches!(report.verdict, Verdict::Proved { .. }),
        "{:?}",
        report.reasons
    );
    let report = small(spec, &design("1'b1")).unwrap();
    assert!(matches!(report.verdict, Verdict::Failed));
}

/// The blind spots of a counter whose specification only says `promise`.
fn blind_spots(promise: &str, step: &str) -> siloom_prove::BlindSpots {
    let spec = format!(
        "module s(input logic clk, rst);
           logic [1:0] y;
           logic started = 0;
           always_ff @(posedge clk) started <= 1;
           d dut(.*);
           starts: assume property (@(posedge clk) !started |-> rst);
           says: assert property (@(posedge clk) started |-> {promise});
           two: cover property (@(posedge clk) started && y == 2);
         endmodule"
    );
    let design = format!(
        "module d(input clk, rst, output reg [1:0] y);
           always @(posedge clk) if (rst) y <= 0; else y <= y + {step};
         endmodule"
    );
    let report = small(&spec, &design).unwrap();
    let Verdict::Proved { blind_spots } = report.verdict else {
        panic!("{:?}", report.reasons);
    };
    blind_spots
}

#[test]
fn a_frozen_register_is_noticed_when_a_scenario_becomes_impossible() {
    // Frozen, `y` keeps what it powered up with. That may be 2, but nothing
    // the inputs do brings it about.
    let spots = blind_spots("y <= 3", "1");
    assert!(spots.found.is_empty(), "{:?}", spots.found);
    assert_eq!(spots.unsettled, 0);
}
