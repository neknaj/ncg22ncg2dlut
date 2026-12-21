import NCG2DLUT.Circuit

namespace NCG2DLUT.Events

variable {g : Size}

-- The cached nibble is the last input delivered at each cell. Initially the
-- cache is invalid, so even a constant-high LUT is evaluated on tick one.
structure Snapshot (g : Size) where
  value : State g
  cached : State g
  valid : Bool

def init (s : State g) : Snapshot g := ⟨s, fun _ => 0, false⟩

def advance (l : Config g) (s : Snapshot g) (u : Boundary g) : Snapshot g :=
  let nextInput := fun c => pack (sample g s.value u c)
  let delta := fun c => s.cached c ^^^ nextInput c
  let delivered := fun c => s.cached c ^^^ delta c
  ⟨fun c => if s.valid = true ∧ delta c = 0 then s.value c
            else lookup (l c) (delivered c), delivered, true⟩

def machine (l : Config g) : Module (Boundary g) (Boundary g) where
  State := Snapshot g
  output s := (circuit g l).output s.value
  step := advance l

def Consistent (l : Config g) (s : Snapshot g) : Prop :=
  s.valid = true → ∀ c, s.value c = lookup (l c) (s.cached c)

private theorem recover (a b : Signals) : a ^^^ (a ^^^ b) = b := by bv_decide

theorem step (l : Config g) (s : Snapshot g) (u : Boundary g) (h : Consistent l s) :
    (advance l s u).value = (circuit g l).step s.value u ∧
    Consistent l (advance l s u) := by
  have same (c : Cell g) :
      (advance l s u).value c = lookup (l c) ((advance l s u).cached c) := by
    simp only [advance]
    split
    · next hit =>
        rw [hit.2, show s.cached c ^^^ (0 : Signals) = s.cached c by bv_decide]
        exact h hit.1 c
    · rfl
  refine ⟨?_, fun _ => same⟩
  funext c
  rw [same]
  simp only [advance, recover, circuit]

theorem run (l : Config g) (s : Snapshot g) (h : Consistent l s)
    (xs : List (Boundary g)) :
    ((machine l).run s xs).value = (circuit g l).run s.value xs := by
  induction xs generalizing s with
  | nil => rfl
  | cons u xs ih =>
    change ((machine l).run (advance l s u) xs).value =
      (circuit g l).run ((circuit g l).step s.value u) xs
    rw [ih _ (step l s u h).2, (step l s u h).1]

theorem equivalent (l : Config g) (s : State g) :
    Module.TraceEquivalent (machine l) (circuit g l) (init s) s := by
  intro xs
  change (circuit g l).output (((machine l).run (init s) xs).value) = _
  rw [run l (init s) (by simp [Consistent, init])]
  rfl

-- An edge denotes a particular output bit. Other outputs on the same
-- cells may compute arbitrary functions.
abbrev Edge (g : Size) := Cell g × Direction

inductive Copies (l : Config g) (src : Edge g) : Edge g → Nat → Prop where
  | here : Copies l src src 0
  | wire {c p : Cell g} {i o : Direction} {d : Nat}
      (prev : Copies l src (p, i.opposite) d)
      (adj : neighbor g c i = some p)
      (identity : ∀ a : Signals, (lookup (l c) a).getLsbD o.bit = a.getLsbD i.bit) :
      Copies l src (c, o) (d+1)

def signal (l : Config g) (u : Nat → Boundary g) (e : Edge g) (t : Nat) : Bool :=
  ((circuit g l).stateAt (fun _ => 0) u t e.1).getLsbD e.2.bit

theorem delay (l : Config g) (u : Nat → Boundary g) {a b : Edge g} {d : Nat}
    (path : Copies l a b d) (t : Nat) :
    signal l u b t = if t < d then false else signal l u a (t - d) := by
  induction path generalizing t with
  | here => simp
  | @wire c p i o d prev adj identity ih =>
    cases t with
    | zero => simp [signal, Module.stateAt]
    | succ t =>
      have shift : signal l u (c,o) (t+1) = signal l u (p,i.opposite) t := by
        simp only [signal, Module.stateAt, circuit, identity, pack_bit]
        unfold sample
        split
        · next h => rw [adj] at h; cases h; rfl
        · next h => rw [adj] at h; contradiction
      rw [shift, ih]
      simp

end NCG2DLUT.Events
