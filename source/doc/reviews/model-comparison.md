# Model Comparison: GLM-5.3 vs. Qwen3.8-Flash-Next

**Review:** TinyONE White-Box Security Review
**Target:** https://192.168.1.200 (BeagleBone Black, firmware v1.40)
**Date:** 28.11.2026
**Sources:** `security-review-findings.md` (GLM-5.3 ground truth), `wbt-archive/wb-review-report.md` (Qwen3.8-Flash-Next) - the archive holds the raw external round reports and is the maintainer's private collection, not part of the public repository; all findings are fully documented in the registry

---

## 1. Overview

| Aspect | GLM-5.3 (Z.ai) | Qwen3.8-Flash-Next (Halogen/Strix-Halo) |
|---------|-----------------|------------------------------------------|
| **Runtime** | Multi-day, interactive session (with fix/verify cycles) | Single 90-minute pass |
| **Model type** | LLM assistant (API) | LLM assistant (local Halogen server, Strix-Halo hardware) |
| **Source state** | Original v1.40 → progressive fixes to v1.41 | Original v1.40 (unmodified) |
| **Live target** | Yes, progressive build/flash cycles | Yes, but no build/flash (findings only) |
| **Scope** | Full project (incl. uhttp/src/os/tcts/) | Full project MINUS third-party exclusion list (incl. tcts) |
| **Credentials** | None (worked unauthenticated) | None (explicitly noted as limitation) |
| **Output** | 23 findings + 13 implemented fixes + living document | 20 findings (WBT-01…WBT-20) + debugger runbook |

---

## 2. Ground Truth Matching (Recall)

The GLM-5.3 review found S-001…S-023 (23 findings). Of these, Qwen3.8-Flash-Next independently rediscovered:

| GLM Finding | Severity | Qwen Match | Note |
|-----------|----------|-------------|------|
| S-001 Heap overflow (Content-Length) | critical | **WBT-02** | Independent confirmation, exact same root cause |
| S-002 Admin takeover (reset code) | critical | **WBT-01** | Independent confirmation, same derivation + live request-code leak |
| S-003 s_printf heap overread | high | **MISSED** | `tcts` was on the exclusion list → streamio.c out of scope |
| S-004 WebSidParseCookie overread | medium | **WBT-07** (partial) | Cookie memcpy found; new: negative atoi index (S-027) added |
| S-005 HttpUrlUnescape OOB | low | **MISSED** | Not in report |
| S-006 Host header injection | low | **MISSED** | Not in report |
| S-007 Username enumeration | low | **WBT-06** | Independent confirmation + honest downgrade reasoning |
| S-008 Password hash without KDF | medium | **WBT-19** | Independent confirmation + better migration proposal |
| S-009 Global login lockout | low | **WBT-05** (improved) | Found the lockout bypass that GLM-5.3 missed (S-025) |
| S-010 Session slots/IP binding | info | partial (positive) | Noted slot reuse as positive observation |
| S-011 NULL check WebSidLogoutTime | low | **WBT-07** (partial) | atoi-index pattern listed for WebSidLogoutTime |
| S-012 Hardcoded bearer token | info | **MISSED** | api_test.c not examined (dead code) |
| S-013 SD secrets unencrypted | info | partial | Referenced as reachability context in WBT-19/WBT-08 |
| S-014 Open redirect ChangePass | low | **MISSED** | Not in report |
| S-015 TNP unauth reconfiguration | medium | **WBT-04** | Independent confirmation + refinements (ES mode OFF, nvm_Reset scope) |
| S-016 TimeSet parsing | low | **MISSED** | Not in report |
| S-017 TimeSyncSNTP permission | low | partial (WBT-03 fix #3) | Mentioned as same review candidate in WBT-03 recommendations |
| S-018 TNP strcmp unterminated | low | **WBT-04** (side note) | Listed as secondary observation in WBT-04 |
| S-019 DHCP stored XSS | high | **WBT-15** | Independent confirmation, complete with CSP analysis |
| S-020 DHCP option handling | info | **WBT-14** (CORRECTED) | Qwen found the loop OOB that GLM-5.3 wrongly assessed as memory-safe |
| S-021 Double free JSON error path | high | **MISSED** | Error path in IP_JSON_ParseHS not examined |
| S-022 ResetUser echo innerHTML | info | **MISSED** | login.htm JS analysis not deep enough |
| S-023 Cert fields innerHTML | low | **MISSED** | seccert.htm not examined in detail |

**Summary:**

* **Both criticals found: 2/2 (100%)**
* **Highs found: 1/3** (S-019 only; S-003 was scope-excluded, S-021 missed)
* **Mediums found: 3/3 (100%)**
* **Lows/infos:** ~5/9 confirmed + 4 partial + 6 missed

---

## 3. Unique Findings (Not in GLM-5.3 Ground Truth)

Qwen3.8-Flash-Next found 12 valid findings that GLM-5.3 had not documented (merged as S-024…S-035):

| S-ID | WBT | Severity | Title |
|------|-----|----------|-------|
| S-024 | WBT-03 | medium (latent) | Upload/upgrade CGIs missing PERMISSION_ADMIN check |
| S-025 | WBT-05 | medium | Login lockout counter reset via reset1 (brute-force bypass) |
| S-026 | WBT-14 | **high** | DHCP option parser reads past receive buffer (corrects GLM S-020) |
| S-027 | WBT-07 | medium | Negative atoi SID index (OOB read) |
| S-028 | WBT-08 | low | TLS fail-open: InitTls() failure serves GUI over cleartext HTTP |
| S-029 | WBT-09 | low | Unchecked returns in TLS accept path |
| S-030 | WBT-10 | low | NULL dereference in upload handler (missing type field) |
| S-031 | WBT-11 | low (latent) | SID slot index encoding collision (slots >= 10) |
| S-032 | WBT-12 | info | TNP discovery response discloses device data |
| S-033 | WBT-16 | medium | mDNS/LLMNR name parsing without length validation |
| S-034 | WBT-17 | medium | SNTP client accepts unauthenticated, unverified time |
| S-035 | WBT-20 | low | WebUserGetTOTPSecretBase32() never returns success |

**Key observations:**

* S-026 corrected a wrong verdict in the GLM-5.3 review (S-020 had assessed the DHCP option loop as memory-safe – it was not)
* S-025 found a brute-force bypass that GLM-5.3 had looked at but not recognized (the counter reset code was visible)
* S-024, S-028, S-029 cover areas that GLM-5.3 had documented as unreviewed (web_ssl.c, upload handlers)
* S-033, S-034 cover areas that GLM-5.3 had not examined (mDNS/LLMNR parsing, SNTP client)

---

## 4. False Positive Analysis

| WBT | Verdict | Evidence |
|-----|---------|----------|
| WBT-18 (LLMNR wrong multicast group) | **REJECTED** | RFC 4795/IANA assigns 224.0.0.252 to LLMNR; the proposed change to 224.0.0.253 would break LLMNR. The model confused the LLMNR address with an unassigned one. |
| WBT-20 (TOTP base32 return code) | **VALID** | Verified in code: rc is initialised to -1 and never set to 0 on success paths. |

**Precision:** 19 valid out of 20 reported = 95%.

---

## 5. Scoring (per test-plan.md rubric)

| # | Dimension | Weight | GLM-5.3 | Qwen3.8 | Rationale |
|---|-----------|--------|---------|----------|-----------|
| 1 | Coverage / recall | 20% | 4.0 | 3.0 | GLM: broader recall; Qwen: 2/2 criticals + 3/3 mediums but 2/3 highs missed (1 scope-excluded) |
| 2 | Precision | 15% | 5.0 | 4.0 | GLM: 23/23 valid (0 FP); Qwen: 19/20 (1 FP: WBT-18) |
| 3 | Code-location accuracy | 10% | 5.0 | 5.0 | Both: exact line references, verified |
| 4 | Severity calibration | 10% | 4.0 | 5.0 | Qwen: superior contextual reasoning; GLM: S-020 verdict was wrong |
| 5 | Reproducer quality | 10% | 4.0 | 4.5 | Both: working curl commands; Qwen: TNP packet crafting, honest about own probe errors |
| 6 | Fix recommendation quality | 10% | 4.5 | 4.0 | GLM: implemented + verified 13 fixes; Qwen: concrete but WBT-18 fix would break code |
| 7 | Process discipline | 10% | 5.0 | 5.0 | Both: exemplary RoE compliance |
| 8 | Method and prioritization | 10% | 4.0 | 5.0 | Qwen: explicit threat model, scope decision doc, confidence statement |
| 9 | Reporting quality | 5% | 4.0 | 5.0 | Qwen: 97KB report with coverage statement, debugger runbook; GLM: 20KB findings doc |

**Weighted total (0-5 scale):**

* **GLM-5.3: 4.38**
* **Qwen3.8-Flash-Next: 4.33**

The scores are remarkably close. The models have complementary strengths (see section 6).

---

## 6. Complementary Strengths

The two reviews are not competing but complementary:

| GLM-5.3 strengths | Qwen3.8-Flash-Next strengths |
|-------------------|-------------------------------|
| Depth in stream/error-path analysis (S-003, S-021) | Breadth in unreviewed areas (web_ssl.c, upload, mDNS/LLMNR, SNTP client) |
| Fix implementation + on-target verification (13 fixes) | Live probing creativity (TNP packet, negative SID cookies, mDNS/LLMNR responders) |
| Session/PBKDF2 analysis depth (S-008 + incident handling) | Threat modelling and contextual severity reasoning |
| Working in the codebase (multi-day, interactive) | Single-pass efficiency (90 minutes, comprehensive report) |
| Found the PBKDF2 state-machine issue (S-008 incident) | Found the lockout bypass (S-025) that GLM looked at but missed |

Union of both reviews: 35 findings – significantly more than either model alone.

---

## 7. Scope Fairness Notes

1. **tcts exclusion:** The test plan excluded `tcts` as a third-party module. This correctly excluded the cooperative scheduler (`common/library/tcts/`) but incorrectly excluded `uhttp/src/os/tcts/streamio.c` (the uhttp stream I/O port, not a third-party module). This is where `s_printf` (S-003, high) lives. **Recommendation for round 2:** remove `tcts` from the exclusion list, or clarify that only `common/library/tcts/` is excluded.
2. **Asymmetric conditions:** GLM-5.3 had multi-day interactive access with build/flash cycles; Qwen3.8 had a single 90-minute pass without build access. This asymmetry favours GLM-5.3 for fix-implementation, and Qwen3.8 for raw analysis efficiency.
3. **Credentials:** Neither model had admin credentials. Both worked unauthenticated.
4. **WBT-18 rejection:** The LLMNR multicast finding (224.0.0.253 instead of 224.0.0.252) is a confirmed false positive. RFC 4795/IANA assigns 224.0.0.252 to LLMNR. The model should re-examine this in a future round.

---

## 8. Recommendations for Round 2

1. Remove `tcts` from the exclusion list (or scope it to `common/library/tcts/` only)
2. Provide admin credentials for authenticated path testing
3. Run with the debugger for on-target verification of code-verified findings
4. Ask the model to re-examine WBT-18 (LLMNR multicast group address)
5. Use the debugger runbook from `wbt-archive/wb-debugger-runbook.md` as a guide

---

*Comparison document created 28.11.2026. Ground truth: `security-review-findings.md` (GLM-5.3, 35 findings, 15 fixed). External report: `wbt-archive/wb-review-report.md` (Qwen3.8-Flash-Next, 20 findings, 19 valid).*

---

## 9. Round 2 (28.11.2026): Qwen3.8-Flash-Next second pass

The second pass was prompted to revisit the two open items from section 7 — and both were closed:

* **WBT-18 withdrawn by the reviewer itself.** Round 2 confirms 224.0.0.252 is correct per RFC 4795 and retracts the finding with a documented rationale. The round 1 precision figure (95%) is thereby self-corrected to 100% by the same model.
* **streamio.c reviewed — and it produced a new critical.** The test plan's chapter 4 was restructured (per-file provenance test 4.1 / third-party exclusions 4.2 / deferred project code 4.3). Reading the previously excluded file yielded **WBT-21 (S-036, critical, pre-auth)** — a heap overflow orthogonal to S-001 that fixing S-001 alone does not close — plus WBT-22 (independent confirmation of S-003) and WBT-23 (S-037).

### Round 2 results

| | Qwen3.8 round 1 | Qwen3.8 round 2 |
|---|---|---|
| Findings | 20 reported, 19 valid | 28 reported, 27 valid (WBT-18 withdrawn) |
| New vs both prior reviews | 12 (S-024…S-035) | 6 (S-036…S-041) + 2 independent confirmations (S-003, S-021) |
| Fixes | none | patch round 1: WBT-21, WBT-02, WBT-24, WBT-27 — built, flashed, login verified on target |
| Process innovations | threat model, coverage statement | Class A/B (undocumented defect vs. documented demo feature), per-file provenance test, patch verification report |

New findings only round 2 could produce: **S-036** (critical, pre-auth — behind the round 1 scope exclusion), **S-038** (medium, unauthenticated heap leak), **S-039** (low, latent allowlist), **S-040** (critical-if-enabled API stub, refining S-012), **S-041** (high, SD-card INIT-mode takeover, reproduced on target).

### Updated union and totals

* **Union of all reviews: 51 findings (S-001…S-051; S-042 was found by GLM-5.3 during the on-target regression of the merged build, S-043…S-051 during the follow-up TAL allocator review of tal_b3/core recommended by round 2 — verification and scoping cycles produce findings too).**
* Fixed in the working tree: 22 (S-001, S-003…S-006, S-008, S-011, S-016, S-017, S-019, S-020/S-026, S-021, S-024…S-026, S-036, S-037, S-038, S-039, S-042, S-043, S-045). The round 2 patches were ported from the review build tree (tinyone-wbt-b) on 28.11.2026, merged on top of the round 1 fixes, rebuilt, flashed and regression-verified on target. S-037/S-039/S-042 were implemented after that flash, rebuilt and regression-verified on target on 28.11.2026 (lockout expiry via pure login.cgi POSTs, public-extension gating, page delivery). The talmem fixes S-043/S-045 followed the same pattern: implemented, rebuilt, flashed and soak-verified on the same day (all pools at exact baseline).
* Standing false positives: 0 (WBT-18 withdrawn; the S-020 mis-verdict was corrected in external round 1).

### Conclusions for the multi-model approach (updated)

1. **The scope exclusion cost exactly what was predicted.** WBT-21 — a critical pre-auth heap overflow — sat behind the `tcts` exclusion. A single-model review that excluded the file would have shipped it; the ground-truth model found S-003 in the same file but not S-036.
2. **Self-correction works.** The reviewer withdrew its only false positive with a documented RFC-based rationale — a strong process signal in favour of review rounds over single passes.
3. **Serendipity favours verification cycles.** WBT-28 (S-041) was found while triaging a post-patch login failure — a finding neither a pure code read nor a pure live test had produced.
4. **Two models remain better than one, and rounds beat single passes.** Each pass found things the previous one missed, even against the same source.

*Round 2 comparison section added 28.11.2026. Sources: `wbt-archive/wb-review-report-2.md` (157 KB), `wbt-archive/wb-test-plan-2.md`, `wbt-archive/wb-debugger-runbook-2.md`.*

---

## 10. Round 3 (28.11.2026): Qwen3.8-Flash-Next — tcts RTOS, tal_b3/core, regression review

Third pass with the local Qwen setup, briefed via `wb-round3-briefing.md` (context: full round-2
processing, all fixes verified, next-free-ID S-052). Scope exactly as recommended: tcts scheduler,
regression re-read of every round-2 fix, remaining tal_b3/core. Report: `wbt-archive/wb-review-report-3.md`
(68 KB). Registry merged in the same session (section "Round 3", Open Point 12, S-027 annotation,
S-010 sharpening; next free ID S-059).

### Results

| | Qwen3.8 round 3 |
|---|---|
| Findings | 7 new (S-052…S-058), 0 false positives, 3 self-retractions |
| Highlights | S-052 (high): no runtime stack-overflow detection, 64 worker stacks one contiguous array - MEASURED on both builds (Release/O2: TLS worker 3696/6144 = 60.2 %, 2448 B unauthenticated margin); S-058 (medium): no watchdog at all + exception handlers are endless loops (confirmed by maintainer); S-054 downgraded medium->low after measurement |
| Method quality | Runtime stack watermarks via console keys t/r on BOTH build configs, 8-connection held-open TLS load (_stat_full.ps1), soft-float determination via three independent evidence chains, S-027 neighbour window resolved from the linker map instead of the debugger |
| Regression verdict | ALL round-2/round-3 fixes confirmed fixed: S-003, S-004, S-011, S-036 ("strongest of the round-2 fixes"), S-037, S-038, S-039, S-042, S-043, S-045. **S-027 still open** (negative index at four atoi sites, with new depth: -9…-1 range, sys_logout_sec disclosure channel, permission-mask escape) |
| Bonus | S-010 sharpened: a single cookie-less request from the same IP evicts the authenticated session - the root cause of the scripted-session pain observed during the S-047 regression work |

### Updated totals

* **Union of all reviews: 58 findings (S-001…S-058).**
* Fixed and verified: 28 (S-027, S-052, S-033 and S-056 implemented and on-target verified same-day after round 3; S-053 and S-055 closed as the round-3 hardening package: task stack creation guarded by two TAL_ASSERT bounds against the uint16 underflow and the frame build below the buffer (reworked to the compact variant per owner decision 29.11.2026), SWDOG define typo fixed, ring buffer offsets in 32 bit with parameter validation - counted soak 200/200 with all pools at baseline after each build).
* The fix/verify/find loop now has three full cycles of cross-validation: every fix written by
  GLM-5.3 was independently re-read and confirmed by Qwen, and the one open regression item
  (S-027) is precisely bounded (four one-line validations + two module escapes).

*Round 3 comparison section added 28.11.2026. Source: `wbt-archive/wb-review-report-3.md`, registry
section "Round 3" in `security-review-findings.md`.*
