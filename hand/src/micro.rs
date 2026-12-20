//! Microcoded bit-serial engine: micro-operation format, the RV64 microprogram
//! and a frame-level model of the datapath.
//!
//! One micro-operation streams 64-bit words through the datapath once:
//!   result = alu(shift(X, mode, d), Y ^ yinv, op, cin)
//! `d` is the rotate-left amount of the shifter. SLL by s uses d = s, SRL and
//! SRA by s use d = 64 - s (s = 0 must not use SRL/SRA). The result goes to
//! `dest`, and when `ram` is set it is also the RAM address while B is the
//! write data. Flags are optional; branches test the flags of the same
//! micro-operation.

use std::collections::{BTreeMap, HashMap};

#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash, PartialOrd, Ord)]
pub enum Reg {
    A,
    B,
    R,
    T,
    Pc,
    I,
    D,
}
pub const REGS: [Reg; 7] = [Reg::A, Reg::B, Reg::R, Reg::T, Reg::Pc, Reg::I, Reg::D];

#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash)]
pub enum Y {
    Zero,
    Reg(Reg),
    Const(u64),
    /// Boot ROM word selected by SH[3:0].
    Rom,
    UartStatus,
    UartData,
    /// 1 when the latched carry is clear (unsigned borrow), else 0.
    NotCarry0,
    /// The latched carry at bit 63.
    Carry63,
    /// The RAM response presented during this micro-operation, else zero.
    Rdata,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash)]
pub enum Shift {
    /// Rotate left by d (d = 0 passes the word unchanged).
    Rot,
    Sll,
    Srl,
    Sra,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash)]
pub enum Amt {
    K(u8),
    Sh,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash)]
pub enum Op {
    Add,
    Xor,
    And,
    Or,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash)]
pub enum Dest {
    None,
    Reg(Reg),
    /// Six-bit shift amount latch, also the boot ROM index.
    Sh,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash)]
pub enum Ram {
    None,
    ReadMem,
    WriteMem,
    ReadReg,
    WriteReg,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash)]
pub enum Cond {
    Z,
    C,
    /// Signed less-than after a subtraction: C xor N.
    Lt,
    /// The RAM presents its response during this micro-operation.
    Rvalid,
}

#[derive(Clone, PartialEq, Eq, Debug, Hash)]
pub enum Flow {
    Next,
    Goto(String),
    Branch(Cond, String, String),
    DispatchOp(String),
    DispatchF3(String),
    Halt,
}

#[derive(Clone, PartialEq, Eq, Debug, Hash)]
pub struct Uop {
    pub x: Option<Reg>,
    pub y: Y,
    pub shift: Shift,
    pub amt: Amt,
    pub op: Op,
    pub yinv: bool,
    pub cin: bool,
    pub flags: bool,
    pub dest: Dest,
    pub ram: Ram,
    pub ack: bool,
    pub commit: bool,
    pub flow: Flow,
}

impl Default for Uop {
    fn default() -> Self {
        Self {
            x: None,
            y: Y::Zero,
            shift: Shift::Rot,
            amt: Amt::K(0),
            op: Op::Add,
            yinv: false,
            cin: false,
            flags: false,
            dest: Dest::None,
            ram: Ram::None,
            ack: false,
            commit: false,
            flow: Flow::Next,
        }
    }
}

/// Builder shorthand.
pub fn u() -> Uop {
    Uop::default()
}
impl Uop {
    pub fn x(mut self, r: Reg) -> Self {
        self.x = Some(r);
        self
    }
    pub fn y(mut self, y: Y) -> Self {
        self.y = y;
        self
    }
    pub fn yr(self, r: Reg) -> Self {
        self.y(Y::Reg(r))
    }
    pub fn k(self, c: u64) -> Self {
        self.y(Y::Const(c))
    }
    pub fn sll(mut self, s: u8) -> Self {
        assert!(s < 64);
        self.shift = Shift::Sll;
        self.amt = Amt::K(s);
        self
    }
    pub fn srl(mut self, s: u8) -> Self {
        assert!((1..64).contains(&s));
        self.shift = Shift::Srl;
        self.amt = Amt::K(64 - s);
        self
    }
    pub fn sra(mut self, s: u8) -> Self {
        assert!((1..64).contains(&s));
        self.shift = Shift::Sra;
        self.amt = Amt::K(64 - s);
        self
    }
    /// Shift by the SH latch, which must hold d (see module docs).
    pub fn by_sh(mut self, mode: Shift) -> Self {
        self.shift = mode;
        self.amt = Amt::Sh;
        self
    }
    pub fn sub(mut self) -> Self {
        self.yinv = true;
        self.cin = true;
        self
    }
    pub fn op(mut self, op: Op) -> Self {
        self.op = op;
        self
    }
    pub fn not_y(mut self) -> Self {
        self.yinv = true;
        self
    }
    pub fn f(mut self) -> Self {
        self.flags = true;
        self
    }
    pub fn to(mut self, r: Reg) -> Self {
        self.dest = Dest::Reg(r);
        self
    }
    pub fn to_sh(mut self) -> Self {
        self.dest = Dest::Sh;
        self
    }
    pub fn ram(mut self, r: Ram) -> Self {
        self.ram = r;
        self
    }
    pub fn ack(mut self) -> Self {
        self.ack = true;
        self
    }
    pub fn commit(mut self) -> Self {
        self.commit = true;
        self
    }
    pub fn go(mut self, l: &str) -> Self {
        self.flow = Flow::Goto(l.into());
        self
    }
    pub fn br(mut self, c: Cond, t: &str, f: &str) -> Self {
        self.flow = Flow::Branch(c, t.into(), f.into());
        self
    }
    pub fn disp_op(mut self, table: &str) -> Self {
        self.flow = Flow::DispatchOp(table.into());
        self
    }
    pub fn disp_f3(mut self, table: &str) -> Self {
        self.flow = Flow::DispatchF3(table.into());
        self
    }
    pub fn halt(mut self) -> Self {
        self.flow = Flow::Halt;
        self
    }
}

/// Source program before address assignment.
#[derive(Default)]
pub struct Source {
    pub ops: Vec<(Option<String>, Uop)>,
    /// Table name -> (entries, size); a missing entry halts.
    pub tables: BTreeMap<String, (Vec<Option<String>>, usize)>,
}

impl Source {
    pub fn at(&mut self, label: &str, op: Uop) -> &mut Self {
        self.ops.push((Some(label.into()), op));
        self
    }
    pub fn then(&mut self, op: Uop) -> &mut Self {
        self.ops.push((None, op));
        self
    }
    pub fn table(&mut self, name: &str, size: usize, entries: &[(usize, &str)]) {
        let mut v = vec![None; size];
        for &(i, l) in entries {
            v[i] = Some(l.to_string());
        }
        self.tables.insert(name.into(), (v, size));
    }
}

/// Resolved next-address field of a placed micro-operation.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Next {
    /// Go to the address.
    Goto(u16),
    /// Go to base | cond (the false target is even, the true target odd).
    Branch(Cond, u16),
    /// Go to base | index with a 32-entry (opcode) or 8-entry (funct3) table.
    DispatchOp(u16),
    DispatchF3(u16),
}

#[derive(Clone, Debug)]
pub struct Placed {
    pub op: Uop,
    pub next: Next,
    pub label: Option<String>,
}

pub struct Program {
    pub rom: Vec<Option<Placed>>,
    pub entry: u16,
    pub labels: HashMap<String, u16>,
}

/// Assign micro-addresses: dispatch tables are aligned blocks, branch targets
/// are even/odd pairs, and a trampoline fills a slot whose target is already
/// placed elsewhere.
pub fn assemble(src: &Source) -> Program {
    let n = src.ops.len();
    let mut label_of: HashMap<String, usize> = HashMap::new();
    for (k, (l, _)) in src.ops.iter().enumerate() {
        if let Some(l) = l {
            assert!(
                label_of.insert(l.clone(), k).is_none(),
                "duplicate label {l}"
            );
        }
    }
    // Resolve fallthrough to explicit targets.
    let mut ops: Vec<(Option<String>, Uop)> = src.ops.clone();
    let mut fresh = 0;
    for k in 0..n {
        if ops[k].1.flow == Flow::Next {
            let l = match &ops.get(k + 1).and_then(|o| o.0.clone()) {
                Some(l) => l.clone(),
                None => {
                    fresh += 1;
                    let l = format!(".{fresh}");
                    ops[k + 1].0 = Some(l.clone());
                    label_of.insert(l.clone(), k + 1);
                    l
                }
            };
            ops[k].1.flow = Flow::Goto(l);
        }
    }
    const SIZE: usize = 512;
    let mut rom: Vec<Option<(usize, bool)>> = vec![None; SIZE]; // (node or trampoline id, is_trampoline)
    let mut addr_of: Vec<Option<u16>> = vec![None; n];
    let mut trampolines: Vec<String> = Vec::new();
    let mut halts_needed = false;
    let place = |slot: usize,
                 target: Option<&str>,
                 rom: &mut Vec<Option<(usize, bool)>>,
                 addr_of: &mut Vec<Option<u16>>,
                 trampolines: &mut Vec<String>,
                 halts: &mut bool| {
        assert!(rom[slot].is_none(), "slot {slot} taken");
        let target = target.unwrap_or("halt");
        if target == "halt" {
            *halts = true;
        }
        let node = *label_of
            .get(target)
            .unwrap_or_else(|| panic!("unknown label {target}"));
        if addr_of[node].is_none() {
            addr_of[node] = Some(slot as u16);
            rom[slot] = Some((node, false));
        } else {
            trampolines.push(target.to_string());
            rom[slot] = Some((trampolines.len() - 1, true));
        }
    };
    let next_free_block = |rom: &Vec<Option<(usize, bool)>>, size: usize| -> usize {
        (0..SIZE / size)
            .map(|b| b * size)
            .find(|&b| rom[b..b + size].iter().all(Option::is_none))
            .expect("micro ROM full")
    };
    // Tables first, at aligned blocks.
    let mut table_base: HashMap<String, u16> = HashMap::new();
    for (name, (entries, size)) in &src.tables {
        let base = next_free_block(&rom, *size);
        table_base.insert(name.clone(), base as u16);
        for (i, e) in entries.iter().enumerate() {
            place(
                base + i,
                e.as_deref(),
                &mut rom,
                &mut addr_of,
                &mut trampolines,
                &mut halts_needed,
            );
        }
    }
    // Branch pairs, in program order.
    let mut pair_base: HashMap<usize, u16> = HashMap::new();
    for k in 0..n {
        if let Flow::Branch(_, t, f) = &ops[k].1.flow {
            let base = next_free_block(&rom, 2);
            place(
                base,
                Some(f),
                &mut rom,
                &mut addr_of,
                &mut trampolines,
                &mut halts_needed,
            );
            place(
                base + 1,
                Some(t),
                &mut rom,
                &mut addr_of,
                &mut trampolines,
                &mut halts_needed,
            );
            pair_base.insert(k, base as u16);
        }
    }
    let _ = halts_needed;
    // Remaining nodes anywhere.
    for k in 0..n {
        if addr_of[k].is_none() {
            let slot = rom
                .iter()
                .position(Option::is_none)
                .expect("micro ROM full");
            addr_of[k] = Some(slot as u16);
            rom[slot] = Some((k, false));
        }
    }
    let addr = |l: &str| addr_of[label_of[l]].unwrap();
    let mut out: Vec<Option<Placed>> = vec![None; SIZE];
    for (slot, e) in rom.iter().enumerate() {
        let Some((id, tramp)) = *e else { continue };
        out[slot] = Some(if tramp {
            Placed {
                op: u(),
                next: Next::Goto(addr(&trampolines[id])),
                label: Some(format!("->{}", trampolines[id])),
            }
        } else {
            let (label, op) = &ops[id];
            let next = match &op.flow {
                Flow::Goto(l) => Next::Goto(addr(l)),
                Flow::Branch(c, _, _) => Next::Branch(*c, pair_base[&id]),
                Flow::DispatchOp(t) => Next::DispatchOp(table_base[t]),
                Flow::DispatchF3(t) => Next::DispatchF3(table_base[t]),
                Flow::Halt => Next::Goto(slot as u16),
                Flow::Next => unreachable!(),
            };
            Placed {
                op: op.clone(),
                next,
                label: label.clone(),
            }
        });
    }
    let labels = label_of
        .iter()
        .filter(|(l, _)| !l.starts_with('.'))
        .map(|(l, &k)| (l.clone(), addr_of[k].unwrap()))
        .collect::<HashMap<_, _>>();
    Program {
        rom: out,
        entry: labels["fetch"],
        labels,
    }
}

pub const C_RAM0: u64 = 0x1_0000;
pub const C_RAM0_LEN: u64 = 0x4_2000;
pub const C_RAM1: u64 = 0xf_ff00;
pub const C_RAM1_LEN: u64 = 0x4100;

/// The RV64 microprogram.
pub fn microcode() -> Source {
    use Reg::*;
    let mut s = Source::default();
    // ---- fetch: PC < 0x80 is the boot ROM, otherwise the application RAM.
    s.at(
        "fetch",
        u().x(Pc).k(0x80).sub().f().br(Cond::C, "f_ram", "f_rom"),
    );
    s.at("f_rom", u().x(Pc).sll(62).f().br(Cond::Z, "f_rom2", "halt"));
    s.at("f_rom2", u().x(Pc).srl(3).to_sh());
    s.then(u().y(Y::Rom).to(D).go("f_half"));
    s.at("f_ram", u().x(Pc).k(C_RAM0).sub().to(T));
    s.then(
        u().x(T)
            .k(C_RAM0_LEN)
            .sub()
            .f()
            .br(Cond::C, "halt", "f_ram2"),
    );
    s.at(
        "f_ram2",
        u().x(Pc).sll(62).f().br(Cond::Z, "f_ram3", "halt"),
    );
    s.at("f_ram3", u().x(Pc).ram(Ram::ReadMem));
    s.at(
        "f_wait",
        u().y(Y::Rdata).to(D).br(Cond::Rvalid, "f_half", "f_wait"),
    );
    s.at("f_half", u().x(Pc).sll(61).f().br(Cond::Z, "f_lo", "f_hi"));
    s.at("f_hi", u().x(D).srl(32).to(I).go("regs"));
    s.at("f_lo", u().x(D).to(I).go("regs"));
    // ---- operands: rs1 -> A, rs2 -> B for every instruction.
    s.at("regs", u().x(I).sll(44).to(T));
    s.then(u().x(T).srl(59).ram(Ram::ReadReg));
    s.at(
        "r1_wait",
        u().y(Y::Rdata).to(D).br(Cond::Rvalid, "r1_got", "r1_wait"),
    );
    s.at("r1_got", u().x(D).to(A));
    s.then(u().x(I).sll(39).to(T));
    s.then(u().x(T).srl(59).ram(Ram::ReadReg));
    s.at(
        "r2_wait",
        u().y(Y::Rdata).to(D).br(Cond::Rvalid, "r2_got", "r2_wait"),
    );
    s.at("r2_got", u().x(D).to(B).disp_op("opcode"));
    s.table(
        "opcode",
        32,
        &[
            (0x00, "load"),
            (0x04, "opimm"),
            (0x05, "auipc"),
            (0x06, "opimm32"),
            (0x08, "store"),
            (0x0c, "op"),
            (0x0d, "lui"),
            (0x18, "branch"),
            (0x19, "jalr"),
            (0x1b, "jal"),
        ],
    );
    // ---- epilogues. B holds the value for rd.
    s.at("wb", u().x(I).sll(52).to(T));
    s.then(u().x(T).srl(59).to(T).f().br(Cond::Z, "next4", "wb2"));
    s.at("wb2", u().x(T).ram(Ram::WriteReg));
    s.at("next4", u().x(Pc).k(4).to(Pc).commit().go("fetch"));
    // Link in B, target in R.
    s.at("wbj", u().x(I).sll(52).to(T));
    s.then(u().x(T).srl(59).to(T).f().br(Cond::Z, "jump", "wbj2"));
    s.at("wbj2", u().x(T).ram(Ram::WriteReg));
    s.at("jump", u().x(R).to(Pc).commit().go("fetch"));
    s.at("halt", u().halt());
    s.at("mv_a", u().x(A).to(B).go("wb"));

    // ---- OP-IMM: B = I-immediate.
    s.at("opimm", u().x(I).sll(32).to(T));
    s.then(u().x(T).sra(52).to(B).disp_f3("opimm_f3"));
    s.table(
        "opimm_f3",
        8,
        &[
            (0, "addi"),
            (1, "slli"),
            (3, "sltiu"),
            (4, "xori"),
            (5, "srxi"),
            (6, "ori"),
            (7, "andi"),
        ],
    );
    s.at("addi", u().x(A).yr(B).to(B).go("wb"));
    s.at("slli", u().x(T).srl(58).f().br(Cond::Z, "slli2", "halt"));
    s.at("slli2", u().x(B).to_sh());
    s.then(u().x(A).by_sh(Shift::Sll).to(B).go("wb"));
    s.at("sltiu", u().x(A).yr(B).sub().f());
    s.then(u().y(Y::NotCarry0).to(B).go("wb"));
    s.at("xori", u().x(A).yr(B).op(Op::Xor).to(B).go("wb"));
    s.at("ori", u().x(A).yr(B).op(Op::Or).to(B).go("wb"));
    s.at("andi", u().x(A).yr(B).op(Op::And).to(B).go("wb"));
    s.at("srxi", u().x(T).srl(58).f().br(Cond::Z, "srli", "srxi2"));
    s.at(
        "srxi2",
        u().x(T)
            .srl(58)
            .k(16)
            .op(Op::Xor)
            .f()
            .br(Cond::Z, "srai", "halt"),
    );
    s.at("srli", u().x(B).sll(58).f().br(Cond::Z, "mv_a", "srli2"));
    s.at("srli2", u().yr(B).sub().to_sh());
    s.then(u().x(A).by_sh(Shift::Srl).to(B).go("wb"));
    s.at("srai", u().x(B).sll(58).f().br(Cond::Z, "mv_a", "srai2"));
    s.at("srai2", u().yr(B).sub().to_sh());
    s.then(u().x(A).by_sh(Shift::Sra).to(B).go("wb"));

    // ---- OP: funct7 in T.
    s.at("op", u().x(I).sll(32).to(T));
    s.then(u().x(T).srl(57).to(T).f().br(Cond::Z, "op0", "op_n0"));
    s.at("op0", u().disp_f3("op0_f3"));
    s.table(
        "op0_f3",
        8,
        &[
            (0, "add"),
            (3, "sltu"),
            (4, "xor"),
            (5, "srl"),
            (6, "or"),
            (7, "and"),
        ],
    );
    s.at("add", u().x(A).yr(B).to(B).go("wb"));
    s.at("sltu", u().x(A).yr(B).sub().f().go("sltiu_set"));
    s.at("sltiu_set", u().y(Y::NotCarry0).to(B).go("wb"));
    s.at("xor", u().x(A).yr(B).op(Op::Xor).to(B).go("wb"));
    s.at("or", u().x(A).yr(B).op(Op::Or).to(B).go("wb"));
    s.at("and", u().x(A).yr(B).op(Op::And).to(B).go("wb"));
    s.at("srl", u().x(B).sll(58).f().br(Cond::Z, "mv_a", "srli2"));
    s.at(
        "op_n0",
        u().x(T)
            .k(0x20)
            .op(Op::Xor)
            .f()
            .br(Cond::Z, "op20", "op_n20"),
    );
    s.at("op20", u().disp_f3("op20_f3"));
    s.table("op20_f3", 8, &[(0, "sub")]);
    s.at("sub", u().x(A).yr(B).sub().to(B).go("wb"));
    s.at(
        "op_n20",
        u().x(T).k(1).op(Op::Xor).f().br(Cond::Z, "op1", "halt"),
    );
    s.at("op1", u().disp_f3("op1_f3"));
    s.table("op1_f3", 8, &[(0, "mul"), (3, "mul")]);
    // MUL / MULHU: shift-add, high half in R, low half shifted into B.
    s.at("mul", u().to(R));
    s.then(u().k(64).to(D));
    s.at("mloop", u().x(B).sll(63).f().br(Cond::Z, "mshift", "madd"));
    s.at("madd", u().x(R).yr(A).to(R).f().go("mshift"));
    s.at("mshift", u().x(R).sll(63).to(T));
    s.then(u().x(B).srl(1).yr(T).op(Op::Or).to(B));
    s.then(u().x(R).srl(1).y(Y::Carry63).op(Op::Or).to(R));
    s.then(u().x(D).k(1).sub().to(D).f().br(Cond::Z, "mdone", "mloop"));
    s.at("mdone", u().disp_f3("mdone_f3"));
    s.table("mdone_f3", 8, &[(0, "wb"), (3, "mulhi")]);
    s.at("mulhi", u().x(R).to(B).go("wb"));

    // ---- OP-IMM-32: only ADDIW.
    s.at("opimm32", u().x(I).sll(32).to(T));
    s.then(u().x(T).sra(52).to(B).disp_f3("opimm32_f3"));
    s.table("opimm32_f3", 8, &[(0, "addiw")]);
    s.at("addiw", u().x(A).yr(B).to(B));
    s.then(u().x(B).sll(32).to(B));
    s.then(u().x(B).sra(32).to(B).go("wb"));

    // ---- LUI / AUIPC.
    s.at("lui", u().x(I).sll(32).to(T));
    s.then(u().x(T).sra(44).to(T));
    s.then(u().x(T).sll(12).to(B).go("wb"));
    s.at("auipc", u().x(I).sll(32).to(T));
    s.then(u().x(T).sra(44).to(T));
    s.then(u().x(T).sll(12).yr(Pc).to(B).go("wb"));

    // ---- JAL: J-immediate assembled in R from four fields.
    s.at("jal", u().x(I).sll(32).to(T));
    s.then(u().x(T).sra(63).to(T));
    s.then(u().x(T).sll(20).to(R)); // sign at 20..
    s.then(u().x(I).sll(44).to(T));
    s.then(u().x(T).srl(56).to(T));
    s.then(u().x(T).sll(12).yr(R).op(Op::Or).to(R)); // inst[19:12]
    s.then(u().x(I).sll(43).to(T));
    s.then(u().x(T).srl(63).to(T));
    s.then(u().x(T).sll(11).yr(R).op(Op::Or).to(R)); // inst[20]
    s.then(u().x(I).sll(33).to(T));
    s.then(u().x(T).srl(54).to(T));
    s.then(u().x(T).sll(1).yr(R).op(Op::Or).to(R)); // inst[30:21]
    s.then(u().x(R).yr(Pc).to(R));
    s.then(u().x(R).sll(62).f().br(Cond::Z, "link", "halt"));
    s.at("link", u().x(Pc).k(4).to(B).go("wbj"));

    // ---- JALR.
    s.at("jalr", u().disp_f3("jalr_f3"));
    s.table("jalr_f3", 8, &[(0, "jalr0")]);
    s.at("jalr0", u().x(I).sll(32).to(T));
    s.then(u().x(T).sra(52).to(T));
    s.then(u().x(A).yr(T).to(R));
    s.then(u().x(R).srl(1).to(R));
    s.then(u().x(R).sll(1).to(R));
    s.then(u().x(R).sll(62).f().br(Cond::Z, "link", "halt"));

    // ---- branches.
    s.at("branch", u().disp_f3("branch_f3"));
    s.table(
        "branch_f3",
        8,
        &[
            (0, "beq"),
            (1, "bne"),
            (4, "blt"),
            (5, "bge"),
            (6, "bltu"),
            (7, "bgeu"),
        ],
    );
    s.at(
        "beq",
        u().x(A).yr(B).op(Op::Xor).f().br(Cond::Z, "taken", "next4"),
    );
    s.at(
        "bne",
        u().x(A).yr(B).op(Op::Xor).f().br(Cond::Z, "next4", "taken"),
    );
    s.at(
        "blt",
        u().x(A).yr(B).sub().f().br(Cond::Lt, "taken", "next4"),
    );
    s.at(
        "bge",
        u().x(A).yr(B).sub().f().br(Cond::Lt, "next4", "taken"),
    );
    s.at(
        "bltu",
        u().x(A).yr(B).sub().f().br(Cond::C, "next4", "taken"),
    );
    s.at(
        "bgeu",
        u().x(A).yr(B).sub().f().br(Cond::C, "taken", "next4"),
    );
    // B-immediate in R.
    s.at("taken", u().x(I).sll(32).to(T));
    s.then(u().x(T).sra(63).to(T));
    s.then(u().x(T).sll(12).to(R)); // sign at 12..
    s.then(u().x(I).sll(33).to(T));
    s.then(u().x(T).srl(58).to(T));
    s.then(u().x(T).sll(5).yr(R).op(Op::Or).to(R)); // inst[30:25]
    s.then(u().x(I).sll(52).to(T));
    s.then(u().x(T).srl(60).to(T));
    s.then(u().x(T).sll(1).yr(R).op(Op::Or).to(R)); // inst[11:8]
    s.then(u().x(I).sll(56).to(T));
    s.then(u().x(T).srl(63).to(T));
    s.then(u().x(T).sll(11).yr(R).op(Op::Or).to(R)); // inst[7]
    s.then(u().x(R).yr(Pc).to(R));
    s.then(u().x(R).sll(62).f().br(Cond::Z, "jump", "halt"));

    // ---- loads: address in R.
    s.at("load", u().x(I).sll(32).to(T));
    s.then(u().x(T).sra(52).to(T));
    s.then(u().x(A).yr(T).to(R).disp_f3("load_f3"));
    s.table(
        "load_f3",
        8,
        &[
            (0, "lchk"),
            (1, "lalign2"),
            (3, "lalign8"),
            (4, "lchk"),
            (5, "lalign2"),
        ],
    );
    s.at("lalign2", u().x(R).sll(63).f().br(Cond::Z, "lchk", "halt"));
    s.at("lalign8", u().x(R).sll(61).f().br(Cond::Z, "lchk", "halt"));
    s.at("lchk", u().x(R).k(C_RAM0).sub().to(T));
    s.then(
        u().x(T)
            .k(C_RAM0_LEN)
            .sub()
            .f()
            .br(Cond::C, "lchk2", "lread"),
    );
    s.at("lchk2", u().x(R).k(C_RAM1).sub().to(T));
    s.then(
        u().x(T)
            .k(C_RAM1_LEN)
            .sub()
            .f()
            .br(Cond::C, "lmmio", "lread"),
    );
    s.at("lmmio", u().disp_f3("lmmio_f3"));
    s.table("lmmio_f3", 8, &[(3, "lduart")]);
    s.at(
        "lduart",
        u().x(R)
            .k(crate::iss::UART_STATUS)
            .op(Op::Xor)
            .f()
            .br(Cond::Z, "ldstat", "lduart2"),
    );
    s.at(
        "lduart2",
        u().x(R)
            .k(crate::iss::UART_DATA)
            .op(Op::Xor)
            .f()
            .br(Cond::Z, "lddata", "halt"),
    );
    s.at("ldstat", u().y(Y::UartStatus).to(B).go("wb"));
    s.at("lddata", u().y(Y::UartData).to(B).go("wb"));
    s.at("lread", u().x(R).ram(Ram::ReadMem));
    s.at(
        "l_wait",
        u().y(Y::Rdata).to(D).br(Cond::Rvalid, "l_got", "l_wait"),
    );
    s.at("l_got", u().disp_f3("lget_f3"));
    s.table(
        "lget_f3",
        8,
        &[(0, "lb"), (1, "lh"), (3, "ldw"), (4, "lbu"), (5, "lhu")],
    );
    s.at("ldw", u().x(D).to(B).go("wb"));
    // Move the addressed byte or halfword to the top, then shift it down.
    s.at("lb", u().x(R).sll(3).k(56).op(Op::Xor).to_sh());
    s.then(u().x(D).by_sh(Shift::Sll).to(B));
    s.then(u().x(B).sra(56).to(B).go("wb"));
    s.at("lbu", u().x(R).sll(3).k(56).op(Op::Xor).to_sh());
    s.then(u().x(D).by_sh(Shift::Sll).to(B));
    s.then(u().x(B).srl(56).to(B).go("wb"));
    s.at("lh", u().x(R).sll(3).k(48).op(Op::Xor).to_sh());
    s.then(u().x(D).by_sh(Shift::Sll).to(B));
    s.then(u().x(B).sra(48).to(B).go("wb"));
    s.at("lhu", u().x(R).sll(3).k(48).op(Op::Xor).to_sh());
    s.then(u().x(D).by_sh(Shift::Sll).to(B));
    s.then(u().x(B).srl(48).to(B).go("wb"));

    // ---- stores: S-immediate, address in R, data in B.
    s.at("store", u().x(I).sll(32).to(T));
    s.then(u().x(T).sra(57).to(T)); // inst[31:25] sign-extended
    s.then(u().x(I).sll(52).to(R));
    s.then(u().x(R).srl(59).to(R)); // inst[11:7]
    s.then(u().x(T).sll(5).yr(R).op(Op::Or).to(T));
    s.then(u().x(A).yr(T).to(R).disp_f3("store_f3"));
    s.table(
        "store_f3",
        8,
        &[(0, "schk"), (1, "salign2"), (2, "salign4"), (3, "salign8")],
    );
    s.at("salign2", u().x(R).sll(63).f().br(Cond::Z, "schk", "halt"));
    s.at("salign4", u().x(R).sll(62).f().br(Cond::Z, "schk", "halt"));
    s.at("salign8", u().x(R).sll(61).f().br(Cond::Z, "schk", "halt"));
    s.at("schk", u().x(R).k(C_RAM0).sub().to(T));
    s.then(
        u().x(T)
            .k(C_RAM0_LEN)
            .sub()
            .f()
            .br(Cond::C, "schk2", "swrite"),
    );
    s.at("schk2", u().x(R).k(C_RAM1).sub().to(T));
    s.then(
        u().x(T)
            .k(C_RAM1_LEN)
            .sub()
            .f()
            .br(Cond::C, "smmio", "swrite"),
    );
    s.at("smmio", u().disp_f3("smmio_f3"));
    s.table("smmio_f3", 8, &[(3, "sack")]);
    s.at(
        "sack",
        u().x(R)
            .k(crate::iss::UART_ACK)
            .op(Op::Xor)
            .f()
            .br(Cond::Z, "sack2", "halt"),
    );
    s.at("sack2", u().ack().go("next4"));
    s.at("swrite", u().disp_f3("swrite_f3"));
    s.table(
        "swrite_f3",
        8,
        &[(0, "sb"), (1, "sh"), (2, "sw"), (3, "sdw")],
    );
    s.at("sdw", u().x(R).ram(Ram::WriteMem).go("next4"));
    for (name, low) in [("sb", 0xffu64), ("sh", 0xffff), ("sw", 0xffff_ffff)] {
        s.at(name, u().x(R).ram(Ram::ReadMem));
        let wait = format!("{name}_wait");
        let got = format!("{name}_got");
        s.at(&wait, u().y(Y::Rdata).to(D).br(Cond::Rvalid, &got, &wait));
        s.at(&got, u().x(R).sll(3).to_sh());
        s.then(u().k(low).to(T));
        s.then(u().x(T).by_sh(Shift::Sll).to(T)); // mask
        s.then(u().x(D).yr(T).not_y().op(Op::And).to(D));
        s.then(u().x(B).k(low).op(Op::And).to(B));
        s.then(u().x(B).by_sh(Shift::Sll).yr(D).op(Op::Or).to(B));
        s.then(u().x(R).ram(Ram::WriteMem).go("next4"));
    }
    s
}

/// Value of the shifter for rotate-left amount d.
pub fn shift(x: u64, mode: Shift, d: u32) -> u64 {
    let rot = x.rotate_left(d);
    let low = if d == 0 { 0 } else { (1u64 << d) - 1 }; // bits k < d
    match mode {
        Shift::Rot => rot,
        Shift::Sll => rot & !low,
        Shift::Srl => rot & low,
        Shift::Sra => {
            let sign = if d == 0 { 0 } else { (rot >> (d - 1)) & 1 };
            (rot & low) | if sign == 1 { !low } else { 0 }
        }
    }
}

/// Frame-level model of the engine, one micro-operation per step.
pub struct Engine<'p> {
    pub prog: &'p Program,
    pub upc: u16,
    pub regs: [u64; 7],
    pub sh: u32,
    pub opcode: u32,
    pub f3: u32,
    pub z: bool,
    pub c: bool,
    pub n: bool,
    pub rom: [u64; crate::iss::ROM_WORDS],
    pub stopped: bool,
    pub steps: u64,
}

/// External memory port as seen by the engine.
pub trait Port {
    /// Issue a request; a read is answered in a later micro-operation.
    fn request(&mut self, kind: Ram, address: u64, data: u64);
    /// The response presented during the current micro-operation, if any.
    fn poll(&mut self) -> Option<u64>;
}

pub enum Event {
    Commit { pc: u64 },
    Halt,
}

impl<'p> Engine<'p> {
    pub fn new(prog: &'p Program, rom: [u64; crate::iss::ROM_WORDS]) -> Self {
        Self {
            prog,
            upc: prog.entry,
            regs: [0; 7],
            sh: 0,
            opcode: 0,
            f3: 0,
            z: false,
            c: false,
            n: false,
            rom,
            stopped: false,
            steps: 0,
        }
    }
    pub fn reg(&self, r: Reg) -> u64 {
        self.regs[r as usize]
    }
    pub fn step(
        &mut self,
        port: &mut impl Port,
        uart: &mut impl crate::iss::Uart,
    ) -> Option<Event> {
        let placed = self.prog.rom[self.upc as usize]
            .as_ref()
            .unwrap_or_else(|| panic!("empty micro address {}", self.upc));
        let op = &placed.op;
        self.steps += 1;
        let response = port.poll();
        let d = match op.amt {
            Amt::K(k) => u32::from(k),
            Amt::Sh => self.sh,
        };
        let x = op.x.map_or(0, |r| self.reg(r));
        let xs = shift(x, op.shift, d);
        let y = match op.y {
            Y::Zero => 0,
            Y::Reg(r) => self.reg(r),
            Y::Const(c) => c,
            Y::Rom => self.rom[(self.sh & 15) as usize],
            Y::UartStatus => uart.status(),
            Y::UartData => uart.data(),
            Y::NotCarry0 => u64::from(!self.c),
            Y::Carry63 => u64::from(self.c) << 63,
            Y::Rdata => response.unwrap_or(0),
        };
        let yv = if op.yinv { !y } else { y };
        let (res, carry) = match op.op {
            Op::Add => {
                let (s1, c1) = xs.overflowing_add(yv);
                let (s2, c2) = s1.overflowing_add(u64::from(op.cin));
                (s2, c1 || c2)
            }
            Op::Xor => (xs ^ yv ^ if op.cin { !0 } else { 0 }, false),
            Op::And => (xs & yv, false),
            Op::Or => (xs | yv, true),
        };
        if op.flags {
            self.z = res == 0;
            self.c = carry;
            self.n = ((xs ^ yv) >> 63) & 1 == 1;
        }
        let event = op.commit.then(|| Event::Commit {
            pc: self.reg(Reg::Pc),
        });
        match op.dest {
            Dest::None => {}
            Dest::Reg(r) => {
                self.regs[r as usize] = res;
                if r == Reg::I {
                    self.opcode = (res & 0x7f) as u32;
                    self.f3 = ((res >> 12) & 7) as u32;
                }
            }
            Dest::Sh => self.sh = (res & 63) as u32,
        }
        if op.ram != Ram::None {
            port.request(op.ram, res, self.reg(Reg::B));
        }
        if op.ack {
            uart.ack();
        }
        let cond = |c: Cond| match c {
            Cond::Z => self.z,
            Cond::C => self.c,
            Cond::Lt => self.c ^ self.n,
            Cond::Rvalid => response.is_some(),
        };
        let next = match placed.next {
            Next::Goto(a) => a,
            Next::Branch(c, base) => base | u16::from(cond(c)),
            Next::DispatchOp(base) => {
                let idx = if self.opcode & 3 == 3 {
                    (self.opcode >> 2) & 31
                } else {
                    31
                };
                base | idx as u16
            }
            Next::DispatchF3(base) => base | self.f3 as u16,
        };
        if next == self.upc && placed.label.as_deref() == Some("halt") {
            self.stopped = true;
            return Some(Event::Halt);
        }
        self.upc = next;
        event
    }
}
