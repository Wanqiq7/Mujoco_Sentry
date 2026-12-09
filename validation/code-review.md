# Post-implementation code review

Review base: `e38a0382f71e9e54c47409f90af7f0712efd10d5`.
Implementation commit reviewed: `9798d9d`.
Two independent fresh-context agents reviewed Standards and Spec in parallel,
as requested by the implement/code-review skills. Upstream vendored source
formatting and verbatim licenses were excluded from authored-style findings.

## Standards

Initial findings: one reported documented violation (withdrawn after baseline
verification), one correctness hazard and two judgment-call smells.

1. **Production slope allocation (initial P1, false positive):** review initially
   compared against firmware repository HEAD, which predates the user's existing
   uncommitted REP 103 correction. The actual pre-migration module baseline
   `8bf9b0a82d7c381a8176f5dce43021781647faf6` already uses `-LEFT_COMP/+FORWARD_COMP`.
   Restoring tracked HEAD caused two existing slope tests to fail. The user's
   actual baseline allocation is preserved, with source evidence checked and
   firmware bundle, host checks and ARM build rerun.
2. **Existing XML could diverge from contact terrain (P2):** generator now records
   exact terrain metadata. Session validates it and reports `--rebuild-xml` on
   mismatch; slope placement also requires the model's angle. Native rejection
   test prevents stale visual geometry from silently being used.
3. **Duplicated slope diagnostics:** moved gain and per-wheel compensation
   reporting into the shared Omni public diagnostics. Viewer and CSV consume it.
4. **Packed contact array ABI:** retained as a narrow documented fixed-size C
   boundary used by one native kernel. Named schema comments remain adjacent to
   the entry point; this is a discretionary readability observation, not a
   correctness or documented-standard violation.

## Spec

Initial findings: three P2 implementation defects; no unrequested scope.

1. **Diagonal acceleration/reversal:** restored vector-magnitude and direction-
   aware shaping in shared motion code. `contract_slew` failed against the old
   component-wise implementation, then passed the shared implementation.
2. **GUI profiles depended on FPS:** moved profile evaluation into each 1 ms
   simulation step, matching batch and media paths.
3. **Follow camera cancelled pan:** follow now adds chassis XYZ displacement;
   preset selection bases height on the current chassis; Big-Yaw mode adds
   heading deltas, retaining user orbit offset.

Recheck confirmed the shaping, profile and terrain fixes; its remaining preset
height/orbit observations were fixed before the final rebuild and GUI run.
Final result: all concrete correctness findings addressed. The packed-array
readability observation is retained with its ABI rationale above.
