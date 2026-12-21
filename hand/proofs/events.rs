use vstd::prelude::*;
#[macro_use]
#[path = "../src/grid/kernels.rs"]
mod kernels;

verus! {

// Bit i denotes i+1 ticks before the last transition. The old value
// occupies the first gap samples, then the previous history resumes.
fn history(prior: u64, gap: u64, old: bool, i: u64) -> (out: u64)
    requires i < 64
    ensures
        ((out >> i) & 1) == (if i < gap { if old { 1u64 } else { 0u64 } }
                             else { (prior >> ((i-gap) as u64)) & 1 }),
{
    let fill = if old { u64::MAX } else { 0u64 };
    assert((fill & 1) == (if old { 1u64 } else { 0u64 })) by(bit_vector)
        requires fill == (if old { u64::MAX } else { 0u64 });
    let out = shift_history!(prior,gap,fill);
    assert(i < 64 && (fill == 0 || fill == u64::MAX) ==>
      ((out >> i) & 1) == (if i < gap { fill & 1 } else { (prior >> ((i-gap) as u64)) & 1 })) by(bit_vector)
        requires i < 64, fill == 0 || fill == u64::MAX,
                 out == (if gap >= 64 {fill} else {((prior ^ fill) << gap) ^ fill});
    out
}

// A power-of-two wheel never aliases two different pending delays in
// one revolution, even when addition crosses the u64 boundary.
fn schedule(time:u64, a:u64, b:u64, mask:u64) -> (slot:u64)
    requires mask < u64::MAX, mask & (mask.wrapping_add(1)) == 0, a < b, b <= mask,
    ensures slot <= mask, slot != (time.wrapping_add(b) & mask),
{
    let slot=delivery_slot!(time,a,mask);
    assert(slot <= mask && slot != (time.wrapping_add(b) & mask)) by(bit_vector)
        requires slot == (time.wrapping_add(a) & mask),
          mask < u64::MAX, mask & (mask.wrapping_add(1)) == 0, a < b, b <= mask;
    slot
}

fn deliver(input:u8, bits:u8) -> (out:u8)
    requires input < 32,
    ensures 16 <= out < 32, out & 15 == (input ^ bits) & 15,
{
    let out = toggle_input!(input,bits);
    assert(16 <= out && out < 32 && (out & 15) == ((input ^ bits) & 15)) by(bit_vector)
       requires input < 32, out == ((input | 16u8) ^ (bits & 15u8));
    out
}
}
