//! Minimal RV64 encoder for the boot ROM and test programs.

fn r(f7: u32, rs2: u8, rs1: u8, f3: u32, rd: u8, op: u32) -> u32 {
    (f7 << 25)
        | (u32::from(rs2) << 20)
        | (u32::from(rs1) << 15)
        | (f3 << 12)
        | (u32::from(rd) << 7)
        | op
}
fn i(imm: i32, rs1: u8, f3: u32, rd: u8, op: u32) -> u32 {
    assert!((-2048..2048).contains(&imm), "I immediate {imm}");
    (((imm as u32) & 0xfff) << 20) | (u32::from(rs1) << 15) | (f3 << 12) | (u32::from(rd) << 7) | op
}
fn s(imm: i32, rs2: u8, rs1: u8, f3: u32) -> u32 {
    assert!((-2048..2048).contains(&imm), "S immediate {imm}");
    let u = imm as u32;
    (((u >> 5) & 0x7f) << 25)
        | (u32::from(rs2) << 20)
        | (u32::from(rs1) << 15)
        | (f3 << 12)
        | ((u & 31) << 7)
        | 0x23
}
/// Branch with a byte offset relative to the branch.
pub fn branch(f3: u32, rs1: u8, rs2: u8, offset: i32) -> u32 {
    assert!(
        offset % 2 == 0 && (-4096..4096).contains(&offset),
        "B offset {offset}"
    );
    let u = offset as u32;
    (((u >> 12) & 1) << 31)
        | (((u >> 5) & 0x3f) << 25)
        | (u32::from(rs2) << 20)
        | (u32::from(rs1) << 15)
        | (f3 << 12)
        | (((u >> 1) & 15) << 8)
        | (((u >> 11) & 1) << 7)
        | 0x63
}
pub fn jal(rd: u8, offset: i32) -> u32 {
    assert!(
        offset % 2 == 0 && (-(1 << 20)..(1 << 20)).contains(&offset),
        "J offset {offset}"
    );
    let u = offset as u32;
    (((u >> 20) & 1) << 31)
        | (((u >> 1) & 0x3ff) << 21)
        | (((u >> 11) & 1) << 20)
        | (((u >> 12) & 0xff) << 12)
        | (u32::from(rd) << 7)
        | 0x6f
}
pub fn lui(rd: u8, imm20: u32) -> u32 {
    ((imm20 & 0xfffff) << 12) | (u32::from(rd) << 7) | 0x37
}
pub fn auipc(rd: u8, imm20: u32) -> u32 {
    ((imm20 & 0xfffff) << 12) | (u32::from(rd) << 7) | 0x17
}
pub fn jalr(rd: u8, rs1: u8, imm: i32) -> u32 {
    i(imm, rs1, 0, rd, 0x67)
}
pub fn addi(rd: u8, rs1: u8, imm: i32) -> u32 {
    i(imm, rs1, 0, rd, 0x13)
}
pub fn sltiu(rd: u8, rs1: u8, imm: i32) -> u32 {
    i(imm, rs1, 3, rd, 0x13)
}
pub fn xori(rd: u8, rs1: u8, imm: i32) -> u32 {
    i(imm, rs1, 4, rd, 0x13)
}
pub fn ori(rd: u8, rs1: u8, imm: i32) -> u32 {
    i(imm, rs1, 6, rd, 0x13)
}
pub fn andi(rd: u8, rs1: u8, imm: i32) -> u32 {
    i(imm, rs1, 7, rd, 0x13)
}
pub fn slli(rd: u8, rs1: u8, sh: u32) -> u32 {
    i(sh as i32, rs1, 1, rd, 0x13)
}
pub fn srli(rd: u8, rs1: u8, sh: u32) -> u32 {
    i(sh as i32, rs1, 5, rd, 0x13)
}
pub fn srai(rd: u8, rs1: u8, sh: u32) -> u32 {
    i((sh | 0x400) as i32, rs1, 5, rd, 0x13)
}
pub fn addiw(rd: u8, rs1: u8, imm: i32) -> u32 {
    i(imm, rs1, 0, rd, 0x1b)
}
pub fn add(rd: u8, rs1: u8, rs2: u8) -> u32 {
    r(0, rs2, rs1, 0, rd, 0x33)
}
pub fn sub(rd: u8, rs1: u8, rs2: u8) -> u32 {
    r(0x20, rs2, rs1, 0, rd, 0x33)
}
pub fn sltu(rd: u8, rs1: u8, rs2: u8) -> u32 {
    r(0, rs2, rs1, 3, rd, 0x33)
}
pub fn xor(rd: u8, rs1: u8, rs2: u8) -> u32 {
    r(0, rs2, rs1, 4, rd, 0x33)
}
pub fn srl(rd: u8, rs1: u8, rs2: u8) -> u32 {
    r(0, rs2, rs1, 5, rd, 0x33)
}
pub fn or(rd: u8, rs1: u8, rs2: u8) -> u32 {
    r(0, rs2, rs1, 6, rd, 0x33)
}
pub fn and(rd: u8, rs1: u8, rs2: u8) -> u32 {
    r(0, rs2, rs1, 7, rd, 0x33)
}
pub fn mul(rd: u8, rs1: u8, rs2: u8) -> u32 {
    r(1, rs2, rs1, 0, rd, 0x33)
}
pub fn mulhu(rd: u8, rs1: u8, rs2: u8) -> u32 {
    r(1, rs2, rs1, 3, rd, 0x33)
}
pub fn load(f3: u32, rd: u8, rs1: u8, imm: i32) -> u32 {
    i(imm, rs1, f3, rd, 0x03)
}
pub fn ld(rd: u8, rs1: u8, imm: i32) -> u32 {
    load(3, rd, rs1, imm)
}
pub fn store(f3: u32, rs2: u8, rs1: u8, imm: i32) -> u32 {
    s(imm, rs2, rs1, f3)
}
pub fn sd(rs2: u8, rs1: u8, imm: i32) -> u32 {
    store(3, rs2, rs1, imm)
}
pub fn beq(rs1: u8, rs2: u8, offset: i32) -> u32 {
    branch(0, rs1, rs2, offset)
}
pub fn bne(rs1: u8, rs2: u8, offset: i32) -> u32 {
    branch(1, rs1, rs2, offset)
}
pub fn bltu(rs1: u8, rs2: u8, offset: i32) -> u32 {
    branch(6, rs1, rs2, offset)
}

/// Pack 32-bit instructions into little-endian 64-bit words.
pub fn words(code: &[u32]) -> Vec<u64> {
    code.chunks(2)
        .map(|c| u64::from(c[0]) | (u64::from(*c.get(1).unwrap_or(&0)) << 32))
        .collect()
}

/// programs/uart-boot.S of run_baremetal_rust_ncg2_cpu, assembled at 0x0.
pub fn uart_boot() -> [u64; crate::iss::ROM_WORDS] {
    let (t0, t1, t2, t3, t4, t5, t6, zero) = (5, 6, 7, 28, 29, 30, 31, 0);
    let error = 0x64;
    let code = [
        lui(t0, 0x200),
        lui(t1, 0x10),
        lui(t2, 0x8),
        addi(t2, t2, 0x400),
        /* 0x10 header */ ld(t3, t0, 0),
        andi(t6, t3, 2),
        bne(t6, zero, error - 0x18),
        andi(t3, t3, 1),
        beq(t3, zero, 0x10 - 0x20),
        ld(t4, t0, 8),
        beq(t4, zero, error - 0x28),
        bltu(t2, t4, error - 0x2c),
        sd(zero, t0, 16),
        addi(t2, zero, 1),
        /* 0x38 payload */ ld(t3, t0, 0),
        beq(t3, zero, 0x38 - 0x3c),
        bne(t3, t2, error - 0x40),
        ld(t5, t0, 8),
        sd(t5, t1, 0),
        sd(zero, t0, 16),
        addi(t1, t1, 8),
        addi(t4, t4, -1),
        bne(t4, zero, 0x38 - 0x58),
        lui(t1, 0x10),
        jalr(zero, t1, 0),
        /* 0x64 boot_error */ 0,
    ];
    let mut rom = [0; crate::iss::ROM_WORDS];
    for (k, w) in words(&code).into_iter().enumerate() {
        rom[k] = w;
    }
    rom
}
