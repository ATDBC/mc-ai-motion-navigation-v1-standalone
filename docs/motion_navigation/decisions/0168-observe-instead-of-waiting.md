# D168: when a needed cell isn't visible, go and see it instead of waiting in place (plan)

Date: 2026-11-23. Status: **approved by the user on 11-24** (advisor 171 reviewed); step 0 done (T314, §8); step 1 (T315) approved 11-24, in progress. Sources:
- D164 §16, §19, §23 item 6;
- D167 §2, §3, §5 step 4, and T307's a3;
- the user's 11-23 go-ahead to "do item 6 first".

## 1. Ideal picture (written from the product goal, without looking at the code)

What a skilled player does when information is missing:

1. **First ask which decision is blocked.** Only cells that change the next decision matter, for example the landing support for a drop and the space the body passes through on the way down. Fetch them in order of the decision they unlock: one landing cell is worth more than ten overhead cells. Underground cells beyond the landing, and overhead cells that walking doesn't need, don't hold anything up.
2. **If it's visible from here, turn and look.** Within a tick or two, turn toward the direction that reveals the most needed cells, nearest first; for a drop, check the clearance ahead first, then the landing. Look while walking.
3. **If it isn't visible from here, go where it is.** For example, walk to the ledge and look down, or step one pace past a corner. Only go to positions already known to be safe, preferably on the way to the goal, without a long detour. If the information turns up on the way, drop the observation detour immediately.
4. **Never stand still for nothing.** If neither turning nor a nearby safe position can reveal it, treat this option as unavailable for now and switch.
   - When every option is exhausted, distinguish two conclusions: "no route" (the known facts prove the goal is unreachable) and "the needed evidence couldn't be obtained";
   - Either way, conclude immediately; don't wait out the clock.

Applied to drops (D167 §6): when exploration first meets a 2–3 block drop, it walks down without stopping, or slows down briefly to get a look. A 3-block drop must be reached.

## 2. Current state and gaps

| Ideal | Current state | Gap |
|---|---|---|
| 1 Which decision is blocked | The planner records up to 128 blockers, each with a type and a source (`known_map_planner.py:1521`). Exploration flattens them into a list of positions (`exploration_search.py:1098`) and waits on all of them (`exploration_decisions.py:277`). In a3 those were mostly underground y56–59 and overhead y66–68 | The link to "which action or frontier this cell unlocks" is lost |
| 2 Turn and look | Exploration's look target is the **average position** of the needed cells (`exploration_decisions.py:417`); route-critical gaze is arbitrated by `exploration_step.py:140`. In a2 it looked down at about 72° at the landing and never saw the air in front of the ledge | When choosing a direction it doesn't consider occlusion, or which decision a cell unlocks |
| 3 Go where it's visible | **Navigation already has a landing-edge probe** (`landing_edge_probe.py`): for a strict drop it picks a corner stance, approaches, stops and looks. Navigation's information acquisition also distinguishes `occluded` and `out_of_range`, and gives `information_occluded_requires_observation_position` (`navigation_owners.py:255`). **But** a drop that is only an exploration search candidate never enters navigation's route, so the probe is never used. In a3 it stopped 0.564 blocks from the ledge; offline, standing at z=4.15 sees both cells (D167 §3) | Exploration's candidate drops don't use the existing observation action |
| 4 Don't wait for nothing | Two waits: a candidate's question cells are excluded after 10 ticks with no new information (that clock starts when the source appears, or when the route runs out before the action); when there's no route and no active route, it waits 40 ticks and then ends. a3 ended this way, a **real failure** | It doesn't distinguish "can still get it" from "can't get it", and it doesn't distinguish "no route" from "evidence couldn't be obtained" |

## 3. Who owns what (ownership audit)

| Decision | Owner | Note |
|---|---|---|
| Which cells block which decision | Planner and proofs produce typed blockers; exploration **keeps** the source | Don't flatten into a position list |
| Turn, move to observe, switch options, give up | **Exploration** | One owner |
| How to move to the observation stance, stop, and look | **Navigation** (reuse the landing-edge probe and gaze arbitration) | Executes only, doesn't decide |
| When to give up | Exploration | While navigation is moving to the stance or holds the gaze, the observation attempt must not time out |

The 10-tick and 40-tick waits each keep their own scope and stay only as a backstop.

## 4. Premises to check

- **Occlusion judgment**: the formal vision rules (D004, D035, B12) are done and must not be redesigned.
  - Known geometry is only used to **rank** attempts: which way to turn first, which stance to try first. Whether something was actually seen is still decided by formal observation;
  - A wrong "visible" only costs one wasted turn or detour. A wrong "not visible" might throw away the only way down and end the task. So uncertain cases stay in, and still get a bounded attempt;
  - Test visibility on the relevant faces or sample points, not the cell centre: the ray to the centre can be blocked while one face is exposed.
- **Why the 10-tick and 40-tick waits exist**: to avoid waiting forever. That's still true; after the change they should rarely fire.
- **Old design** (5.3 3b): the landing-edge probe, navigation's information acquisition, D152's active perception, D154's observation points. Reuse by default; write down a reason when not reusing.

## 5. Steps

0. **T314 read-only investigation**:
   - **Old designs**: the four in §4. For each, what problem it solved, whether its premises still hold, and whether exploration's candidate drops can reuse it directly.
   - **Wait census** (cheap, counted in full): group 1, no-map, T307's four real-vision scenes, and the Fabric exploration traces. For each wait, record:
     - the owner;
     - the blocked decision, and the blocker's type and source;
     - how long it waited and how it ended.
   - **Counterfactuals on representative failures** (a2, a3):
     - the requested look direction, the direction that actually won, and the first new fact;
     - if the blocked decision is re-run with that fact, does the conclusion change?
     - a3: from the recorded body state, prove the approach to the z≈4.15 stance and a safe stop, and how many ticks it takes;
     - whether the landing-edge probe can do it directly.
   - **Accuracy of occlusion from known geometry**: test faces and sample points, not the cell centre. Compare against `NativeVisionBackend`, and report false positives, false negatives and cost.
1. **Keep the blocker's source**: from search to exploration, carry the action or frontier each blocker unlocks.
2. **Choose the look direction by decision**: rank by "what it unlocks, how near, and how visible from here".
3. **Observation stance**: when it isn't visible from here, exploration decides to go and observe. Navigation does it with the existing landing-edge probe (or a generalised version of it). If the information arrives on the way, drop it immediately.
4. **Giving up and conclusions**: when there's nowhere to look and nowhere to stand, exclude the option immediately. Once everything is exhausted, report "evidence couldn't be obtained" or "no route", whichever applies.

The concrete methods for steps 1–4 are decided after step 0. Each step is committed separately with its own comparison.

## 6. Acceptance

- **Real-vision scenes** (`NativeVisionBackend`, no preloaded map):
  - a3 must arrive: it obtained the observed facts needed to go down, the approach was safe, zero damage;
  - a2: walks straight down, or slows down by no more than the number of ticks set after step 0 (compared against the paired baseline);
  - c: stops in the wall-foot target cell;
  - **new case**: the needed information arrives on the way to the observation stance, and the detour is dropped immediately.
- **Group 1, no-map**: no new failures; on open terrain no new observation detours (counted); arrival ticks don't go up.
- **Unreachable fixtures** (`sealed-body`, `sealed-goal`): end in bounded time, with the correct reason.
- **Full product metrics**: sprint ratio, stop-and-go, backtracking, direction reversals, stops, time, distance. Failures in three classes.
  - Total wait ticks are only a diagnostic: swapping 40 idle ticks for 40 ticks of fruitless walking isn't an improvement.
- **Cost**: exploration main thread P95 ≤ 5 ms (D161 §10, §11).
- **Real hardware**: exploration pairing, adding a1–a3 and c to Fabric. Check that fixture geometry matches first.

## 7. Out of scope

- Cross-height route selection (D155, the three-level slope b);
- Formal vision rules;
- A jump-down action;
- The sprint recovery split out of D167.

## 8. Step 0 results (T314, 11-24; advisor 172)

- **a3 central drop (0,3)→(0,4)** has two blockers:
  - **(0,60,4), landing support**: relevant. Visible from the platform centre and from the landing-edge probe's inner corner `(0.466, 3.581)`. Not visible from where the bot actually stood.
  - **(0,61,3), wall under the lip**: visible only by leaning out past the lip (z ≥ 4.05). It is required by `_provisional_direct_drop_query` (`known_map_planner.py:1244`), which reads a box from the source centre to the landing centre ±0.3. In the source column below the source foot, a known BLOCK is skipped and a known AIR passes. Only UNKNOWN fails. **No known value changes the verdict**, so the read is irrelevant.
  - With both cells set to their true values, the strict drop enters the known prefix.
- **a3's last 40-tick wait** was on 128 `support-surfaces:57:69` cells. The six candidate drops were already excluded at that point. Re-searching 60 times (per column: all air / all solid / truth) never found a route, so the wait could not help under that exclusion state.
- **t287-half-step** waited 589 ticks under `route_advice_extension_required`, with no watch and no missing-wait, until the 600-tick no-progress limit fired.
  - The missing cells sit under bottom slabs. Collision from below is covered by the slab (existing B07 test).
  - **But friction is read from the cell below the slab** (`physics_1_21.py:451`, `floor(y−0.500001)`), so the cell is relevant. Hidden material is D165's scope.
  - What belongs here is only the unowned hang.
- **Wait census**: 587 overlapping segments, 2476 ticks.
  - Most are navigation's `route_advice_extension_required`.
  - No-map failures at t1 are cross-height (D155).
- **Look direction** followed requests. The cells were not visible from the stance.
- **`_watch`** keeps counting while navigation walks to a stance or owns the gaze.
- **Occlusion estimate from known geometry**:

  | Method | False-negative rate | False-positive rate | Cost per cell |
  |---|---|---|---|
  | 30 face points, unknown = open | 0.61% | 6.98% | 72 µs |
  | Cell centre only | 7.5% | 5.0% | 3 µs |
  | Unknown = closed | 73–87% | — | — |

  Unknown = closed is unusable. The estimate is only used for ranking.

## 9. Revised steps (replace §5 steps 1–4)

1. **Remove a3's irrelevant read** (root cause found in code; the lead decides):
   - in `_provisional_direct_drop_query`, apply the source-column-below-foot condition before reading, so those cells are no longer dependencies;
   - keep the source and landing surfaces' own dependencies;
   - grazing the lip is still verified by the real sweep;
   - tests: "wall below the lip unknown → candidate still offered" and "actual descent space blocked → still rejected".
   - Then re-run a1–a3 and c closed-loop with formal-air config, plus group 1, fixtures and no-map.
2. **a3 approach, only if step 1's re-run still stops without seeing the landing support**: let ordinary Walk reach the landing-edge probe's inner corner and look there. A general stance search waits until a case needs it.
3. **Waits and conclusions**:
   - `_watch`'s 10 ticks count only from the moment the bot is at an observable pose and its gaze is granted;
   - when the known prefix is exhausted, exploration explicitly chooses one of: wait for the in-flight search, go observe, switch candidate, or end. No new clock;
   - report "evidence currently unobtainable" only after the safe stances tried are exhausted. Report "no route" only when known facts prove it;
   - find out why half-step's exclusion was lifted at t34 and the watch never restarted.
- **Not this item**: the half-step slab friction (D165 hidden material); cross-height (D155).

## 10. After step 1 (T315, 11-24; advisor 173)

- **T315 (`384b4ee6`, branch `claude/d168-T315`)**: the change to `_provisional_direct_drop_query` passes its four new tests.
  - **Formal vision**: a1 / a2 / a3 / c all arrive with zero damage, in 55 / 57 / 81 / 37 ticks. For a3:
    - t28: the drop is temporarily excluded;
    - t36: the bot sees (0,60,4) and the exclusion is lifted;
    - it walks down the central ledge and arrives at t75.
  - **Explicit-air-request config**: a3 takes 152 ticks and uses the western neighbour's strict drop.
  - **Regression**: 95 pairs, no lost arrival. No-map `hill-descent` goes 87 → 91 ticks.
  - **Two tests already fail on main `b2fc4e81`**, to be bisected separately:
    - `test_d139_drop_walk_off…test_delayed_five_block_drop_reaches_the_following_walk`;
    - `test_exploration_search_cache_delta…test_layer_change_discards_old_hypothetical_geometry`.
- **Step 2 dropped**: a3 arrives without it.
- **The watch pause is deferred.** Revisit it only if a trace shows gaze arbitration used up the 10 ticks and cost a viable route.
- **Step 3 is narrowed to the half-step hang**:
  - find what lifted the exclusion at t34, and what exploration expected to happen next;
  - wait only while a search is in flight or an observation attempt can still make progress;
  - once both are exhausted, try another candidate or report that the evidence is unavailable;
  - no new timer.
  - Slab traversal itself stays with D165. Don't let D165 later mask this gap.
- **Fabric before merge**: per §6, add a1–a3 and c after checking that fixture geometry matches. Simulation showed air delivery timing changes which ledge is used (support acquired at t36 vs t84). Record for each scene:
  - support acquisition tick;
  - the ledge actually used;
  - arrival;
  - damage.

## 11. half-step: cause found, fix not merged (T316, 11-24; advisor 174)

- **Cause**:
  - At t33 the central source S is excluded, and it stays excluded until t624.
  - The search's `allowed` only filters Walk edges that start at S and carry a synthetic dependency. S's first Walk edge has none locally, so it passes.
  - The whole-segment ground-traversal proof still attributes the 28 questions to S. The search keeps returning that excluded candidate, and exploration doesn't publish it.
  - The status is `complete`, so missing-wait never starts, and no new search is triggered. Nobody owns the next step.
  - Navigation's 600-tick no-progress deadline finally ends the task.
- **T316 continuation fix** (the exclusion also applies to the proof group's question source; 130 lines in `exploration_search.py`). It switches lanes and keeps trying, cycling through excluded and restored candidates until the 3500-tick gauge cap. When it stops, `close → _publish` throws `ContractViolation: world view expired`.
  - Every lane needs friction cells under slabs, and those are never visible. Restoration fires as soon as any one question cell becomes known.
  - For the product this is worse ("wander until the cap" instead of "stand for 600 ticks, then fail"). **Not merged.** The branch `claude/d168-T316` is kept as a record.
- **Handed to D165 as acceptance**. D165 must check both outcomes:
  - when hidden friction can be handled safely, the bot crosses;
  - when it can't, the bot reports "evidence unavailable" promptly.
  
  If D165 still needs it, a narrower restore rule: reopen a candidate only when new evidence changes **its first blocked traversal**. A visibility estimate is too weak to declare a cell unseeable from every stance.
- **Exclusion leak**: a known issue. No other case appeared in the census.
- **Close exception**: a separate lifecycle bug. Main takes the same path. Proposed fix: publish the closed status from the last view, without querying live geometry during shutdown. Tracked on its own.
- **D168 now contains only T315.** The last gate before merging is a Fabric pairing that includes a1–a3 and c.

## 12. Fabric pairing (11-24, `68d7ce9f` vs `7fd60458`, old-new-new-old)

- **Drop batch** (a1, a2, a3, c): elapsed ticks per round.

  | Scene | Old r1 / r4 | New r2 / r3 |
  |---|---|---|
  | a1 | 53 / 53 | 55 / 57 |
  | a2 | 55 / 55 | 55 / 55 |
  | a3 | not reached, `no_route` (318–402 ticks; 94–132 stall ticks) | **arrived, 78 / 77**; 14 stall ticks |
  | c | 35 / 35 | 35 / 35 |

  - Every run took zero damage, and all drops are walk-down drops.
  - **New a3**: walks down from the central ledge (0,63,3), 3 blocks. The front support (0,60,4) becomes known at t194 / t196, and the bot leaves the ledge at t206 / t207.
  - **Old a3**: the front support only becomes known at t206 / t207, after the candidate has already been excluded. The bot stops and ends with `no_route`.
- **Exploration batch A** (maze_03_low, maze_04_low, maze_06_low, maze_06_floating, maze_07): elapsed ticks for the two versions overlap within noise. No damage.
- **C1-B**: the only failed check is `control_frame_tail`, the same as the old version, and it already exists on main.
- **Conclusion**: `claude/d168-merge` can be merged.

## 13. Corner pause R2 (T321, 11-24)

- **Cause**: from t144 on, the fixed-route controller's forward candidate is missing four air cells for its collision check, so it picks neutral input and coasts. **Nobody requests observation of those four cells**: not exploration, not navigation. At t150 navigation happens to query them, and the bot starts moving again at t151.
  - Before D163 this didn't show up: the local completion area x≥20.0 was reached early and braking started. D163 changed the target to the real goal area x≥20.3.
- **This is not a product problem under the formal configuration**:
  - the four cells were already `visible_air` from the bot's pose at the time;
  - with `SIM_FULL_VIEW_AIR=True` (used by the gauges and Fabric T214), the test passes, with no stops;
  - the test used the module default `False`. It now uses the formal configuration.
- **Known gap**: missing cells for a fixed-route candidate don't enter any observation request. Under full-view air, visible cells come in automatically. Cells outside the field of view (to the side or behind) can still make the bot coast like this. Handle it if a real case shows up.
