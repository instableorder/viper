# Weapons feel contract

What a player should find true about each weapon. Every statement is backed by
the `expect` lines of the named scenarios in `../scenarios/`, one statement per
line:

    - [firm|skill] <statement> — <file>.scn[, <file>.scn]

**firm** statements must simply hold. **skill** statements are scenario pairs in
which the outcome flips with the timing of the defence.

`tools/weapons/check_contract.py` (CTest `feel_contract`) fails on a statement
without a scenario, a missing scenario and a scenario no statement names.
MAMBA, WASP and the bombs have no scenarios yet, so they have no section.

## MERLIN

- [firm] A radar-supported head-on shot at a weaving bandit, 15 km out at launch, kills it — merlin_bvr_kill.scn
- [firm] A shot from 8 km at launch at a target flying straight kills it — w13_short_shot.scn
- [firm] A supported 25 km head-on shot kills a target that keeps flying straight — w13_long_shot_hit.scn
- [firm] On a 25 km shot, a target that turns away after midcourse drags the missile below its minimum speed — w13_long_shot_turns_away.scn
- [firm] A chase shot from 15 km at launch at a fleeing bandit misses, whether it flies straight or weaves — merlin_straight_miss.scn, merlin_weave_miss.scn
- [firm] You can crank to just inside your radar gimbal and still get the kill — w13_crank.scn
- [firm] Turning past your radar gimbal still kills a target that flies straight — w13_past_gimbal_straight.scn
- [firm] Turning past your radar gimbal on a low target breaks support before the seeker finds it (the shot is lost either way, but the control run searches far longer) — w13_past_gimbal_turn.scn
- [skill] A low target that notches your radar in midcourse gets away only if it stays on the beam; turning back lets the missile find and kill it — w13_notch_launcher_keeps.scn, w13_notch_launcher_turns_back.scn
- [firm] A low target that beams for only about 2 s does not shake the missile: it coasts, re-acquires and hits — w13_beam_2s.scn
- [firm] A low target that beams with the missile above it is lost in the notch — w13_beam_low.scn
- [firm] Beaming with only sky behind you is no defence — w13_beam_high.scn
- [firm] Chaff dropped before the seeker locks steals the lock — w13_chaff_before_lock.scn
- [firm] Chaff dropped while flying straight at the missile does not save the target — w13_chaff_straight.scn
- [firm] A target at 300 m is hit — w13_low_300m.scn
- [firm] A target hugging the ground at 30 m is missed — w13_low_30m.scn
- [firm] A friendly nearer to the missile than your target can be taken instead — w13_friendly_hazard.scn

## KESTREL

- [firm] A tail shot from 1.5 nm kills a bandit flying straight — kestrel_ir_kill.scn
- [firm] A tail shot from 1.5 nm kills a weaving bandit — kestrel_ir_kill_weave.scn
- [firm] A 7 g break at 1500 m takes the target out of the seeker's view — kestrel_fov.scn

## KESTREL decoy test variants (low and high decoy resistance)

- [firm] A single flare does not save a target in afterburner, at either resistance — w12_tail_flare_ab_low.scn, w12_tail_flare_ab_high.scn
- [firm] A single flare saves an idle target from the low-resistance seeker — w12_tail_flare_idle_low.scn
- [firm] A flare already out before lock decoys the low-resistance seeker — w12_flare_before_lock_low.scn
- [skill] Against the high-resistance seeker a flare works only if it is out before lock; the same flare after lock is ignored and you die — w12_flare_before_lock_high.scn, w12_tail_flare_idle_high.scn
- [firm] Idle, six flares and a 7 g break defeat a tail shot at either resistance — w12_tail_break_idle_low.scn, w12_tail_break_idle_high.scn
- [firm] Two flares from a beaming target decoy the low-resistance seeker — w12_beam_two_flares_low.scn
- [firm] Two flares from a beaming target do not fool the high-resistance seeker — w12_beam_two_flares_high.scn

## EEL

- [firm] A radar that stays on gets hit — w13_eel_on.scn
- [skill] Shutting the radar down about 10 s before impact makes the missile drift wide, but switching back on about 3 s before impact gets it hit — w13_eel_off_10s.scn, w13_eel_off_on.scn

## ADDER

- [firm] Switching the illuminator off half way through the flight loses the shot — w13_semi_active_off.scn

## TEST_ROUND

- [firm] The unguided round fired head-on misses a target that breaks away, the same way on every seed — test_round_head_on.scn
- [firm] The unguided round fired from the jet at 2.75 nm at launch misses a target flying straight — jet_test_round.scn
- [firm] The unguided round misses over real terrain too — theatre_test_round.scn
