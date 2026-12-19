# TinyONE Security Review - Background & Lessons Learned

This directory contains the security review documentation of the TinyONE
project (bare-metal firmware, cooperative TinyCTS RTOS, lwIP, uHTTP, mbed TLS,
plus the web GUI). The documentation set is shared by both targets of the
project: the BeagleBone Black / TI AM335x firmware (`tinyone`) and the NXP
FRDM-MCXN947 port (`tinyone-frdmn947`) - the report describes the AM335x
baseline, while the port-specific deltas and the findings S-135...S-142 are
documented in `mcx-port-review.md`. The consolidated result is
`security-review-report-v142.md` (rev2, 19.12.2026 - the complete documented
finding set was re-verified in an independent white-box pass; the revision and
verification-basis lines in the report header state what changed and on which
basis); the authoritative per-finding record (the findings registry with its
audit trail) is an internal document and is not part of the published set.

## Why this review exists

The primary goal was to find out **how well an LLM-based agent can perform a
complete white-box security review** of an embedded device - and what to watch
out for when running such a review. A personal motivation was to explore
**what local models on a Strix-Halo system** - orchestrated by
[ai-toolbox-cockpit](https://github.com/kyuz0/ai-toolbox-cockpit) by Donato Capitella - can achieve compared to a large cloud model.

The main working model was **GLM-5.3** (cloud). The review was developed
interactively with it, **including live tests against the running target**
(login/lockout probes, upload negatives, TLS checks, debugger-verified
corruption proofs).

## The benchmark idea

To compare models, the **same frozen source state (v1.40)** was handed to
several models under a controlled test plan (the reusable plan lives in the
private `wbt/` archive as `tinyone-security-test-plan-v1.3.md`):

- **GLM-5.3** - reference pass, interactive, incl. on-target tests
- **Qwen3.8-Flash-Next** - full passes on the local Strix-Halo system
  (Halogen and Gufo backends, roughly 5 to 8 hours per pass depending on
  backend and context window)
- **Qwen4-35B-A3B** - aborted (see below)
- **Inkling 2 Mini** - exploratory small-model pass

Deliberately **no absolute scoring numbers are published here.** Qualitatively:
**Qwen3.8-Flash-Next performed better than expected** - it found findings the
GLM-5.3 reference review had missed (two in the first comparison), and vice
versa. The two models complement each other. The cloud model is significantly
faster and was the only one driving tests directly on the device; the local
passes are static review only so far.

## Aborted run: Qwen4-35B-A3B

The Qwen4-35B-A3B pass was aborted: it produced only a handful of findings,
then repeatedly declared itself finished while files were still unreviewed and
needed manual pushes to continue (a "done / please continue" loop). Should
this model be retried, the **multi-session continuation protocol** of the test
plan v1.3 (section 10.4) will be used - the same loop-prevention rules that
already cured the incomplete-coverage behavior of the earlier Qwen3.8 runs.

## Tooling

- **Cline plugin v4.1.28** in VS Code as the agent harness
- Local inference via **ai-toolbox-cockpit** on Strix-Halo (Halogen, Gufo)

## Cumulative token usage by GLM-5.3 (as of 17.12.2026)

- Total tokens: ~1.2 b
- Prompt tokens: 26.2 m
- Completion tokens: 1.9 m
- Cache writes: 1.6 m
- Cache reads: ~1.2 b

The vast majority of the volume is cache reads - long-context reuse, not fresh
processing. That is the nature of this workload: the same tree is read many
times.

## Documents in this directory

| File | Content |
|---|---|
| `security-review-report-v142.md` | Consolidated final report for v1.42 - **rev2 (19.12.2026)**: independent white-box re-verification (DeepSeek-v4.1-Flash) of all 164 documented findings against the v1.40 baseline and both v1.42 trees; counts, statuses and code references corrected |
| `s-002.md` | S-002 (secure password reset): implementation plan - design only, not implemented |
| `s-002-psk-reset.md` | S-002: owner discussion record and design fork (documents the deferral decision) |
| `mcx-port-review.md` | Cortex-M port review (MCX-N947 vs. AM335x) |
| `s-143-syslog.md` | Design document: security event logging via syslog |
| `readme.md` | This file |

Raw round reports, benchmark plans, probes and score sheets are archived in
the private `wbt/` directory (not published). The public source export of this
directory carries the durable subset: the report, the port review, the two
S-002 design docs and this readme; the findings registry stays internal.
Revision snapshots of the report (`security-review-report-v142-pre-rev1.md`,
`security-review-report-v142-rev1.md`) are working-copy backups and stay
internal as well.

## Personal conclusion

- **Small and mid-sized models hit a wall with this data volume.** They lose
  track of which files were already reviewed, declare completion prematurely
  or stall in "done/continue" loops. This is not primarily a prompting
  problem - it is a working-memory and instruction-adherence problem.
- **Finding the right model is the first task of such an experiment.** Screen
  candidates on a small scope before spending hours of local inference; the
  right model choice outweighs any prompt tweak afterwards.
- **Process beats horsepower:** with a strict plan (per-file inventory,
  coverage evidence, multi-session protocol) even a smaller model produces a
  usable pass - without it, even a large model needs a human driver.
- **A second model pays off.** Both sides had unique findings; treating the
  second reviewer as an independent auditor added real value.
