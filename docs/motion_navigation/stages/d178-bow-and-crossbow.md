# D178 Bow and crossbow, stage record

Design: [D178](../decisions/0178-bow-and-crossbow.md) (§9 is the 6a plan, confirmed by the user 12-08).

## 6a Bow: making unreachable targets killable (merged 12-08)

**Goal**: turn the encounters melee used to lose into kills, and don't use the bow where melee already does well.
- The main scene is a zombie on an isolated platform. With terrain changes off, melee can't reach it.
- Creepers, skeletons and zombies serve only as controls, to check the bow isn't used where it shouldn't be.

**Work and task split** (one shared contract first, then three parallel tasks, then integration)
- **Contract** `mc2p/skills/ranged_shot.py`: `RangedProfile`, `AimRequest` / `AimSolution`, `ShotAttemptV1`. Truth values (which arrow hit whom) are not stored in this record.
- **T422 aiming**: `mc2p/skills/ballistics.py`.
  - Follows vanilla's tick order: spawns 0.1 below eye height, speed 3.0 × pull, inherits the shooter's velocity, sweeps for collisions, then applies drag and gravity.
  - Leads the target horizontally.
  - Shot-line check: block / unknown cell / another entity / out of range. It reuses `arrow_cover_block`, so there is only one block rule.
  - Single call P95 0.11 ms.
- **T423 hand and evidence**:
  - `hand.begin_draw` / `release_shot` / `abort_draw`.
  - Abort is done by switching slots. Vanilla `onUpdateSelectedSlot` → `clearActiveItem` does not fire an arrow. The old Java lease, when it ended, still called `stopUsingItem` even after the client had stopped using the item, which would have fired; that is fixed.
  - `ranged_evidence.ShotEvidence` settles hit / missed / hit something else / unattributable using only the robot's own `DamageEventV3`.
- **T424 simulator and fixtures**:
  - The simulator can now have the player draw, release, cancel, expire and switch slots.
  - Player arrows hit the first block or entity they meet, and produce a damage event and knockback.
  - Five new scenes plus three controls, each with a melee-only and a bow-carrying version.
  - Metrics: `scripts/ranged_shot_metrics.py`.
- **T425 integration**:
  - `engage/melee` and `engage/bow` are two options in the overall strategy. The option identity includes the weapon. Fixed: the selector used to keep the active option whenever the kind matched.
  - The choice is by time to first effective hit plus short-term exposure. The bow must be more than 16 ticks faster without a higher expected loss, or melee must be blocked or undecided.
  - Once chosen, the weapon is kept per target.
  - Stand: if the current spot has a clear shot it shoots from there; otherwise it moves to a nearby reachable spot with a clear shot (same solver).
  - Releases after a full draw, once the aim has taken effect. It aborts by switching slots when the shot line is blocked by an entity, when melee contact is imminent, or when the target is lost.
  - Out of arrows: melee if it can reach, otherwise `target_unreachable_no_ammo`.

**Sim** (5 seeds each):
- Platform: 0/5 → 5/5.
- Leader walking into the shot line: aborted 5/5, 0 arrows hit the leader.
- With a bow carried, the cow and the three controls never chose the bow (20/20).
- Old gauges 317/317 byte-identical.

**Fabric** (same build, melee-only vs. bow-carrying)

| Scene | Melee only | Bow carried |
|---|---|---|
| Isolated platform zombie | 0/2 (target lost at 426–432 t) | **2/2**, 111–112 t, 3/3 arrows each, 0 HP |
| Platform with a staircase | 109 t | 89–90 t (first hit 56 → 26 t) |
| Fleeing cow | 33–48 t | bow not chosen, 36–53 t |
| Leader walking into the shot line | — | 2/2 aborted without firing, then shot from the side and killed |
| One arrow only | — | arrow hit, ~196 t ends the task, 2 weapon switches |
| Controls (zombie / creeper / skeleton) | — | bow not chosen, same as melee only |

- Probe 55/55: full draw then slot switch → 0 arrows, ammo unchanged.
- Regressions pass: two zombies in a corner, low-HP retreat, cover approach, shield, follow; C1-C 12/12, C1-B 11/11, jump melee 9/9.
- Sim vs. Fabric difference: on Fabric, "one arrow only" switches back to melee and tries for a while, because exploration still treats melee as undecided. The sim ends straight away. No repeated weapon switching. Left for later tuning.

**Gate**: one new failure, `test_run_plan_executes_start_encounter_and_records_terminal_frame`. T424's `_run_plan` read `summary["scenario"]` directly and passed `record_ranged` to every encounter, which the old test fakes don't accept. Fixed by using `get` and passing it only for ranged scenes. Afterwards it matches 5d.

**Demo** (same merge, T426): the interactive demo gained `/bot fight <scene>` with 13 scenes (zombies and creepers, skeletons, mixed and retreat, bow). It reuses the scripted scenes and the shared `apply_scene_setup_step`; scripted commands are byte-identical. See [the demo delivery](../../visual-demo-delivery.md).

**Next**: 6b crossbow. Also queued: re-evaluate after a retreat and turn back to fight (D177 §8.12, user 12-08) — merged 12-09.

## 6b Crossbow groundwork (merged 12-09, T428)

- Crossbow profile (`FireMode.CHARGED`), hand `begin_load` / `load_progress` / `load_ready` / `finish_load` / `fire_loaded` / `abort_load`, shots recorded at the fire request with the bow's settlement rules (aborted loads are not shots; duplicate launches counted), sim player crossbow, five scenes (empty-crossbow pillar, preloaded + bow pillar, preloaded leader-in-line, two controls).
- Vanilla facts checked against the 1.21 jar; see D178 §10.
- Sim, hand driven directly: empty-crossbow pillar 5/5 kills, 13/13 hits, 0 duplicate launches; preloaded crossbow keeps its charge while the leader blocks, first arrow hits after the line clears. Bow outputs byte-identical.
- Fabric probe 76/76: fire request to visible arrow 2 ticks; mid-load slot switch → not loaded, arrows unchanged; charge survives a slot round trip; use ends after firing (no reload).
- Gate fix: T428 registered the crossbow layouts with `SCENE_LAYOUTS.update`, which changed three legacy byte baselines; moved to `RANGED_SCENE_LAYOUTS` like the bow scenes (old commands unchanged).

## 6b Crossbow integration (merged 12-09, T429) — D178 done

- `engage/crossbow` competes with the bow on time to first effective hit (switch + 0/25-tick load with exposure at 0.2 movement + stand + aim + flight); the 6a melee threshold is unchanged; the weapon is committed per target.
- The hand fires once after the applied aim and the clear shot are rechecked (no lease renewal, so an empty crossbow never starts loading by itself); a blocked line keeps the charge and after 10 ticks Reach takes a clear stand; after the observed unload the shot is recorded and options are reconsidered; a reload only when the 27-tick loss bound keeps the reserve.
- Sim (5 seeds): empty-crossbow pillar 0/5 → 5/5; preloaded + bow first hit 35 → 14 ticks vs bow only; leader in line 0 hits; 0 duplicate launches; 6a scenes and 322 old gauges byte-identical. Decision-frame P95 rose (bow-stand search at the unreachable-route hand-off, the same cost as the bow's aim frames).

**Fabric** (old = no crossbow option, old/new/new/old)

| Scene | Old | New |
|---|---|---|
| Empty crossbow only, isolated pillar | 0/2 (targets lost ~445 t) | **2/2**, 127–142 t, 3/3 arrows |
| Preloaded crossbow + bow, pillar | bow: first hit 47–48 t, end 107–112 t | first hit **31** t, end **93–94** t |
| Preloaded crossbow, leader in the line | bow: 49 / 112 t | held fire, kept the charge, **30–31 / 71–94** t, 0 leader hits |
| Controls | — | sword duel never uses it; skeleton: one preloaded shot then melee (first hit 7 t, 4 HP lost) |

- Regressions pass (bow only unchanged, mixed, corner pair, shield, follow; C1-C 12/12, C1-B 11/11, jump melee 9/9).
- The ranged probe's `continuous_one_tick_use` (one-tick use countdown cadence) failed intermittently on several commits, at a different case each time (mainline 76/76 in the same session, the earlier 76/76 commit then 73/76): host stalls dropping observations, not a product failure; the product checks (no launch on abort, ammo kept, charge kept) always passed.
- Gate: no new failures.

**Next**: D171 step 7 = D179 (resume following after self-defence), waiting for the user's review.
