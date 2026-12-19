# TinyONE v1.42 – Final Security Review Report

**Target:** TinyONE firmware **v1.42 / 20261217** (BeagleBone Black / TI AM335x)
**Report date:** 17.12.2026
**Revision:** rev2, 19.12.2026: verification pass over the full documented set (164 findings: 129 detailed entries plus 35 compact rows): counts, status texts, code references and the code-reference baseline corrected, the S-041 configuration note added. *rev2:* section 7 item 7 aligned with `doc/reviews/readme.md` - the findings registry stays internal (owner decision 19.12.2026).
**Verification basis:** the pass was run as an independent white-box re-check with **DeepSeek-v4.1-Flash** (Cline agent in VS Code) on 19.12.2026, static only: every finding was re-read at its cited location in the v1.40 baseline, every claimed fix was confirmed in the v1.42 sources, and the security-fix carriers were compared byte-for-byte between the AM335x tree and the MCX-N947 tree. No build, no on-target tests - the `verified` evidence of the original rounds is unchanged and remains the on-target record of those rounds; the technical content of the findings is unchanged by this revision.
**Method:** multi-round white-box review - static source analysis plus non-destructive on-target tests (November-December 2026). Every fix listed as *verified* was exercised on the flashed image; a concluding verification pass on 09.12.2026 confirmed all fixes present, with no regression.
**Scope:** the 63-file first-party inventory of the shipped v1.42 image (firmware, network services, web layer, RTOS/TAL libraries, web GUI).
**Test credentials:** the on-target tests in this report were run with the owner-set administrator password `Pass#123`. This is not a firmware default: no password is baked into the software - the value was set by the owner specifically for the LLM-assisted test sessions (via the first-boot INIT flow) and is changed before a release build. The multi-user test accounts of the permission tests (`guest`/`user1`/`user2`) exist only behind the `IP_WEB_USER_TEST_SEED` build flag, guarded by a compile-time `#warning`, and never ship.

> This report consolidates the complete findings registry (the internal per-finding audit record; not part of the published set) into a state-of-the-version document: every finding with its status at v1.42, without process history. The registry remains the numbering authority and audit trail; the finding IDs (S-xxx) are stable and are referenced by the fix comments in the source code. Code references (file:line) are as of the v1.40 baseline tree, i.e. the code the defects were confirmed against; the corresponding fixes are annotated in the v1.42 tree, where the line numbers have shifted.

> **Deployment premise (owner note, 13.12.2026):** TinyONE is not intended to be connected directly to the internet. The reference deployment is a LAN segment (bench, lab or machine network), and the operator is responsible for the appropriate protective measures (firewall, NAT boundary, VLAN segmentation) whenever the device is operated in a wider network. The threat model of this review covers the LAN attacker, not internet-scale exposure - see section 10.3 for the deployment-boundary decision context.

**Rollup:** 164 findings were documented across the complete review series (129 detailed entries with a status tag plus 35 compact table rows), including the Cortex-M port review round and its follow-ups of 12.12.2026, S-135…S-142, the 13.12.2026 logging/bench/walkthrough rounds, S-143…S-145, the QFN05 benchmark round of 14.12.2026, S-146…S-161, the INK01 minimal booking of 15.12.2026, S-162…S-163, and the QFN06 backend-comparison round of 16.12.2026, S-164…S-172). Their status at v1.42:

| Status | Count |
|---|---|
| **Fixed and on-target verified** | **63** (57 on the AM335x target, 6 on the MCX-N947 target - the AM335x count includes the S-041 console-PIN INIT gate, closed 16.12.2026 with the complete on-target chain of registry items 72-77, its MCX confirm pass completed 17.12.2026 via the board console (registry item 91); the port-review round findings S-135, S-136, S-137, S-138, S-140 and S-142, with S-138 additionally re-verified live on the AM335x on 13.12.2026, 14/14 probe - audit item 49 - plus the S-044 allocator canaries verified on both targets and in both build variants on 13.12.2026 - audit items 52+54+55+56 - and the S-145 CRC fail-closed check on the AM335x, audit item 63, plus the round-9 S-146 TimeGet freeze fix, verified 17.12.2026 - registry items 79+80, and the round-10 S-160 GetANStr DER-bounds fix with its normal chain live-verified on both targets on 17.12.2026 - registry items 89+90) |
| Fixed, implemented and code-verified (no dedicated on-target probe documented) | 38 (21 detailed entries plus the 17 fixed compact rows; incl. the round-9 wave of 17.12.2026: S-149 cert-store robustness, S-150+S-162 read-error pair - normal-operation paths live-verified - and S-163, the dummy-auth release guard; plus the round-10 wave of 17.12.2026: S-148 SSI include traversal; S-160 moved up to the on-target verified row, registry items 89+90; and the round-11 pair of 17.12.2026: S-117 fsapi descriptor validation and S-046 allocator pool bounds, registry items 92+93) |
| Refuted or resolved without code change | 2 |
| Accepted as documented limitations (example-project scope; incl. the session-model S-141) | 6 |
| Deferred (S-002, S-062) | 2 |
| Latent - present, **not reachable in the shipped build** (S-040 and S-088 fixed in the December phase; the S-163 dummy-backend trap closed by the round-9 release guard on 17.12.2026; the QFN05/INK01 additions are S-151 and S-154; the QFN06 addition is the S-171 interrupt-re-arm trap) | 14 |
| Open, actionable - critical/high/medium security fixes and design work packages (curated in section 7, "Remaining work") | 6 (S-058, S-089 plus the round newcomer S-159 and the QFN06 newcomers S-166, S-169, S-170 - round 9 of 17.12.2026 closed S-146, S-149, S-150 and S-162; round 10 of 17.12.2026 closed S-160 and S-148) |
| Open, low severity - small fixes, hardening and documentation notes (the work-list candidates among them are curated in section 7) | 16 (S-007, S-054, S-069, S-143, S-144 plus the round newcomers S-147, S-153, S-155, S-156, S-157, S-158, S-161 and the QFN06 newcomers S-164, S-165, S-167, S-168) |
| Open, informational - info-level notes and the compact info-table rows of the review rounds, hygiene **without a live attack path** | 17 |
| **Total** | **164** |

The open tier splits into three honest sub-tiers - actionable work (6), low-severity notes (16) and informational rows (17), 14 of the 53 open entries latent - so the number cannot be misread as a mass of unfixed vulnerabilities; every count is verifiable against the status tags of the finding headings. An external testssl.sh check after the December fix phase (10.12.2026) graded the TLS surface **A+ (96/100)** with no regression: TLS 1.2/1.3 only, every cipher AEAD with forward secrecy, no known vulnerability flagged, HSTS and the security headers present.

**What remains, by severity** - 61 not-yet-fixed findings (164 minus the 101 fixed, the 2 refuted and the 6 accepted):

| Severity | Count | Composition |
|---|---|---|
| Critical | 1 | 1 deferred: S-002 (the demo reset algorithm - design fork documented: ECDSA plan in `s-002.md` + short-code PSK record in `s-002-psk-reset.md`; owner-sequenced last; the latent S-040 API stub is fixed deny-by-default; the latent S-163 dummy-backend trap is closed by the round-9 release guard - a release build with `_IP_WEB_SID_SUPPORT == 0` aborts with an #error, 17.12.2026) |
| High | 1 | 1 accepted: S-063 (update integrity is adler32 only - documented limitation). No open high item: the INIT takeover S-041 is implemented and on-target verified on both targets (closed 16.12.2026 with its complete on-target chain, MCX pass completed 17.12.2026 - console-PIN gate per the S-041 design record (internal) section 13, registry items 77+91), but compiled out in the shipped v1.42 configuration (`IP_WEBS_IGNORE_USER_BIN_CHECK 1` - see the S-041 entry and the changelog warning); the S-044 talmem canary hardening is fully verified: both targets, both build variants (13.12.2026 - soak 440/440 + new baselines + the 'y' corruption proof with debug halt and release reset on each, audit items 52+54+55+56) |
| Medium | 13 | 6 open (S-058 watchdog/exception reset, S-089 robustness at the release cut, S-159 scheduler reschedule gap, S-166 image-buffer UAF, S-169 RAM-only clock, S-170 tick deletion), 3 latent (S-047, S-080, S-087), 1 deferred (S-062); round 9 (17.12.2026) closed S-146 (on-target verified: the freeze reproduction, the iteration cap, liveness), S-149 (cert-store read robustness), S-150 and S-162 (the read-error-as-byte-count pair - normal-operation paths live-verified via the web-image update and multi-chunk downloads); the CRC-acceptance gap S-145 is fixed and on-target verified (13.12.2026, header hardening completed 17.12.2026) and the session-table exhaustion S-142 is fixed and MCX-verified (10/10 no-false-eviction, 12.12.2026) | Round 10 (17.12.2026) closed S-160 (GetANStr DER bounds, code-verified) and S-148 (SSI include traversal, code-verified).
| Low | 23 | 16 open notes (S-007, S-054, S-069, S-143 - the security event logging design, S-144 - the with-redir zero-apply gap, plus the round newcomers S-147 guest-session attribution, S-153 NVM persistence, S-155 DHCP lease bookkeeping, S-156 interface glue hygiene, S-157 CPSW filter/link status, S-158 COM semaphore re-create, S-161 ELCA reply boundary, and the QFN06 newcomers S-164 keep-alive pipelined discard, S-165 cert size-gate blindness, S-167 card-detect output driver, S-168 dead overflow flag) and 6 latent (S-031, S-079, S-093, S-151 update-path scratch, S-154 DNS byte-swap, S-171 interrupt re-arm trap); the port-review items S-135, S-136 and S-139 are fixed code-verified, the per-IP session displacement S-141 and S-091 (console without authentication, physical-access premise) are accepted as documented limitations; S-152 (drive parsing) left the open list with the S-117 fix (17.12.2026) |
| Info | 23 | 5 open note entries (S-032, S-049, S-050, S-051 and the QFN06 architectural note S-172 - flat MMU, no containment), 12 open compact rows, 5 latent compact rows, 1 accepted compact row (S-013) - informational tail, no live attack path |

Every remaining critical and high item carries a completed software-only design; the actionable mediums are the design work packages of section 7.

All pre-authentication memory-corruption paths of the review are closed in v1.42 (S-001/S-021/S-036, the upload and image bounds S-064/S-070, the RX clamp S-082, the ELCA chain implantation S-059), and the December fix phase closed the TNP list hardening (S-115), the mount bounds (S-116) and the systemic output encoder (S-073) on the flashed working image. The highest-severity item, S-002 (demo reset algorithm), is deferred with its design fork documented (ECDSA plan in `s-002.md`, short-code PSK record in `s-002-psk-reset.md`, 12.12.2026); the formerly highest-severity open item S-041 (INIT mode on user.bin removal) is closed: fixed and on-target verified on the AM335x since 16.12.2026 - console-gated first-user setup per the S-041 design record (internal) section 13 (registry item 77); the talmem canaries (S-044) are fully verified on both targets in both build variants (13.12.2026, audit items 52+54+55+56). The Cortex-M port review (12.12.2026) verified the complete fix wave on the MCX-N947 target both by tree diff and live - the port-specific findings S-135…S-139 with their handling are documented in the registry and `mcx-port-review.md` (the port-review fixes S-135, S-136, S-137 and S-138 are fixed and MCX-verified; S-138 is now also live-verified on the AM335x bench target - 13.12.2026, 14/14 probe, audit item 49 - and wave 5 re-verified 6/6 in the same round). The QFN05, INK01 and QFN06 benchmark rounds (14.-16.12.2026) added S-146…S-172 - none of them reopens a pre-authentication memory-corruption path: the newcomers are a session-triggered NULL-deref freeze (S-146), permission-gated read leaks (S-160), a hardware-failure-triggered read path (S-162), latent build traps (S-151, S-154, S-163, S-171), race-triggered read paths (S-166), a tick-accounting manipulation (S-170) and low/hygiene rows.

For reference, all 164 findings by severity class: 5 critical-class (incl. 2 latent: the disabled API layer and the dummy auth backends S-163), 17 high (incl. 1 refuted, 1 accepted, 1 fixed on the MCX target - the port-review stack undersizing S-137), 49 medium (incl. the MCX S-140 transfer-wait bound, fixed code-verified, the session-table S-142, fixed and MCX-verified, the round newcomers S-146, S-148, S-149, S-150, S-159, S-160, S-162 and the QFN06 newcomers S-166, S-169, S-170), 51 low (incl. the round newcomers S-147, S-151…S-158, S-161 and the QFN06 newcomers S-164, S-165, S-167, S-168, S-171), 42 info (incl. the QFN06 architectural row S-172).

Severity levels: **critical** = RCE/Auth bypass | **high** = memory corruption/DoS/info leak | **medium** = security function weakened | **low** = hygiene | **info** = note

Status vocabulary: **fixed+verified** (fix in the shipped image, exercised on target) | **fixed** (fix implemented and code-verified, no dedicated on-target probe documented) | **open** | **latent** (present, unreachable in this build) | **accepted** (documented limitation) | **deferred** | **refuted-resolved**. Every finding heading carries a status tag in square brackets - `[fixed, verified]`, `[fixed]`, `[open]`, `[latent]`, `[accepted]`, `[refuted]` - so resolved items are recognisable at a glance.

## Contents

| § | Section | What you find here |
|---|---------|--------------------|
| 1 | [Critical Findings](#1-critical-findings) | 5 findings: 2 fixed and verified, 2 fixed (S-040, deny-by-default stub; S-163, the always-accept dummy auth backends - closed by the round-9 release guard, 17.12.2026), 1 deferred (S-002, the reset algorithm - production design ready) |
| 2 | [High Findings](#2-high-findings) | 17 findings: 15 fixed (incl. all pre-auth overflow paths, the upload/image checks, the ELCA hardening, the redirect validation, the TNP list hardening, the mount bounds, the output encoder, the S-044 allocator canaries and the S-041 INIT-takeover gate - closed 16.12.2026, verified on the AM335x), 1 refuted (S-061), 1 accepted (S-063) |
| 3 | [Medium Findings](#3-medium-findings) | 49 findings: 36 fixed (incl. S-072 nonce deletion, S-083 TX-path package, S-071 TOTP enrolment state machine, S-065 permission table, S-145 the user-database CRC and header handling, and the round-9 wave S-146, S-149, S-150, S-162 and the round-10/11 waves S-148, S-160, S-117, S-046), 6 open (S-058, S-089, S-159 and the QFN06 newcomers S-166, S-169, S-170), 3 latent, 3 accepted (incl. the TNP mechanism S-015 and the S-081 RX re-arm residual), 1 deferred (S-062) |
| 4 | [Low Findings](#4-low-findings) | 51 findings: 27 fixed (incl. S-023 cert-field escaping, S-088 MQ/wait-list, S-014 via S-074, S-009 per-IP lockout, S-134 constant-time login, S-152 drive parsing via S-117), 16 open (S-007, S-054, S-069, S-143, S-144 + the QFN05 newcomers S-147, S-153, S-155, S-156, S-157, S-158, S-161 + the QFN06 newcomers S-164, S-165, S-167, S-168), 6 latent (S-031, S-079, S-093 + S-151, S-154, S-171), 1 resolved-theoretical (S-048), 1 accepted (S-091) |
| 5 | [Info Findings](#5-info-findings) | 42 entries (7 full + 35 compact): 19 fixed (incl. S-020, S-121 with the S-113 ride-along, S-012 by file removal, S-101 syslog client), 17 open, 5 latent, 1 accepted (S-013) - hygiene and design notes |
| 6 | [Positive Findings](#6-positive-findings) | 16 observations about what the review found to be solid - three of them with corrections/qualifications |
| 7 | [Remaining Work](#7-remaining-work) | the fix backlog in 9 priority groups: triage, small verified fixes, design work packages, owner-sequenced production items, MCX port follow-ups, documented mechanisms, hygiene decisions, ride-along items, benchmark-round newcomers |
| 8 | [Hardening Improvements](#8-hardening-improvements-v142-vs-the-v140-baseline) | what changed beyond pure bug fixing, grouped by theme: login/DoS resistance, output encoding, availability, cryptography, filesystem integrity, RTOS/driver robustness - the answer to "it works, why change it" |
| 9 | [Project Heritage](#9-project-heritage) | where the security posture comes from: the Ethernut lineage of uhttp, the 35C3 motivation behind the TinyES3/TinyELCA sibling projects, the ELCA client connection, the platform roadmap - and why an LLM-based review was run |
| 10 | [Adoption Notes](#10-adoption-notes-what-a-product-builder-must-decide) | what a product builder must decide: the deliberate example simplifications (reset demo, SD storage, console) and the build flags that must never ship enabled |
| 11 | [Appendix A: OWASP Top 10:2025 Mapping](#11-appendix-a-owasp-top-102025-mapping) | the registry cross-mapped to the current OWASP edition: what changed in 2025, category-by-category coverage with registry references, and the honest list of threat classes the Top 10 does not cover for a bare-metal web device |

---

## 1. Critical Findings

### S-001 (critical) – Heap buffer overflow via Content-Length (uint16 truncation) [fixed, verified]

* **Code:** `web_json.c:162-175` + `streamio.c:175-235`
* **Description:** `IP_JSON_ParseHS` truncated the Content-Length to 16 bits (`wLen = (uint16_t)req_length`), allocated the data buffer with only `wLen` bytes, but passed the **full** length to the copy primitive. With `Content-Length >= 65536` the shared web heap was overwritten with attacker-controlled data. Reachable unauthenticated via `POST /cgi-bin/login.cgi` (every client automatically receives a SID); other callers: `totp.cgi`, the ELCA client CGI, the (inactive) API.
* **Fix:** validate `req_length` (upper bound -> 413), `size_t` without truncation, destination size as a parameter to `StreamUpdateBufferJson`, checked in the copy loop.
* **Status:** **fixed and on-target verified (24.11.2026)** - length check (`WEB_JSON_MAX_BODY_SIZE`, 32 kB, defined in `ipweb.h`), `size_t` allocation, destination-size parameter (web_json.c, streamio.c/h). An 8311-byte body is cleanly rejected with `{"err":-3}`, the 8191-byte boundary is processed normally, the device remains stable. The error-path double free (S-021) was fixed with it.

### S-002 (critical) – Unauthenticated admin takeover via password reset [deferred]

* **Code:** `web_user.c:397-430` (`CreateResetCodeByRequest`), `web_login.c:499-572` (reset1/reset2)
* **Description:** the reset code is the **byte reversal** of the nonce that the request code prints to any unauthenticated caller who names a valid user - the response already contains 100 % of the derivation input, so nothing secret remains. A successful reset additionally zeroes the TOTP secret and clears `USER_MODE_TOTP` (2FA silently removed); a valid reset1 does not consume the login-error budget, so the brute-force lock does not slow the attack down; and the exported helper `WebUserGetResetCode` is defective (passes a NULL nonce) - the shipped reversal derivation is the only working path. Unauthenticated LAN attacker, HTTPS port, needs only the user name `admin`.
* **Fix:** keyed derivation (`resetCode = HMAC-SHA256(deviceSecret, requestCode)`, constant-time compare, device secret from the HW RNG, never exported); short validity period for the request code; regenerate the nonce after every failed attempt; count reset attempts against the lockout; require TOTP re-enrolment instead of silently clearing it.
* **Status:** **deferred with a documented design fork (12.12.2026)** - the unauthenticated request-code delivery was confirmed live (24.11.2026); the demo character of the algorithm is documented in the code itself, but with the source published it is fully reproducible. Two schemes sit side by side after the design session: the ECDSA challenge-response plan (`reviews/s-002.md`, ~88-character token for the mail/paste workflow) and the short-code record (`reviews/s-002-psk-reset.md`, per-customer build-PSK from the owner's signing-key slot material, 16 speakable hex characters for the voice-and-paper workflow, fail-closed empty in the open-source base; MAC binding open). Owner sequencing: to be implemented last, after the Cortex-M platform work is complete; the scheme choice is the first implementation-day decision. Implementing it closes S-007 and S-104 with it.

### S-036 (critical) – StreamUpdateBufferJson copied the buffered remainder (pre-auth heap overflow) [fixed, verified]

* **Code:** `streamio.c:175-250`, called from `IP_JSON_ParseHS()` (`web_json.c`)
* **Description:** the copy primitive clamped neither the copy length to the requested count nor to the destination capacity: whenever more body bytes were already buffered in `strm_ibuf` (up to 1460 bytes from a single `_recv`) than the caller requested, the `memcpy` wrote past the destination. The precondition is trivial - headers and body in one TCP segment leave the body prefix in the buffer. Pre-auth: `IP_JSON_ParseHS()` is the first call in `Login()` before the lockout check and before any credential is examined. Orthogonal to S-001: it still overflows when allocation and declared length agree.
* **Fix:** clamp inside the primitive (`strm_siz > siz` -> `siz`), advance `strm_ipos` by the consumed amount, reject a body that overruns the declared length.
* **Status:** **fixed and on-target verified (28.11.2026)** - merged with the S-001 destination-size parameter. The error path (minimal invalid body -> clean `err:-3`) and the 32 kB body boundary (32768 processed, 32769 rejected before allocation) were exercised on target, device stable.

### S-040 (critical if enabled - latent, not compiled in this build) – API bearer check is a stub that always succeeds [fixed]

* **Code:** `mod_api.c:181-187` (weak `APICheckBearer`), dispatch `uhttpd.c:594-607`
* **Description:** `APICheckBearer` is a weak stub returning 0 (= token valid) and **no strong definition is part of any build** - the stub is what gets linked (v1.40 still carried a strong definition in the never-built `api_test.c:243`; the file was removed in v1.42). The `:api/` dispatcher sits in the not-authorised branch, making the stub the only gate: with `IP_WEB_API_SUPPORT` enabled, any TLS client reaches every registered endpoint with no session, token or credentials.
* **Fix:** default-deny (`return -1`) or drop the weak symbol so the link fails until a real check exists; build-time guard so `_IP_WEB_API_SUPPORT == 1` cannot link against the stub.
* **Status:** **fixed (11.12.2026)** - the weak stub returns -1 now (default-deny, `mod_api.c:181-191`): revived without a real bearer check, the API addon fails safe instead of granting - the revival recommendation of this entry, implemented. Still no live issue in the shipped build (empty units); code-verified, no live path. **Owner decision (09.12.2026):** `api_test.c` (never part of the build) will be removed with the next tree cleanup (closes S-012).

### S-163 (critical if enabled - latent, inert in this build) – The dummy auth backends compile into an always-accept login when `_IP_WEB_SID_SUPPORT == 0` [fixed]

* **Code:** `web_sid_dummy.c:51` (`#if (_IP_WEB_SID_SUPPORT == 0)` guards the entire body; `WebSidCheckUserPass()` returns 1 for every user/password pair, `WebSidSetNewPass()`/`WebSidLoginInitSet()` return 0 = success, `WebSidLoginBlocked()` returns 0 = never blocked), `web_login_dummy.c:49` (same guard, the `sys_login_*` handlers answer without any credential check); both are registered project files in both trees (`tiny-one.emProject`, `tinyone-frdmn947.emProject`)
* **Description:** the shipped build selects `_IP_WEB_SID_SUPPORT == 1` and the real `web_sid.c`/`web_login.c` (the user database, S-145) provide authentication - the dummy units compile empty, which is why this is latent and not a live bypass. One configuration flip away, the project links a backend that accepts every credential pair and every password change with no lockout; unlike a deleted template, both dummy files ship as registered project members. Same always-accept-stub class as S-040; the INK01 round filed it as High "no authentication", measured against the shipped build it is a build trap. (INK01-040 + INK01-041; booked 15.12.2026.)
* **Fix:** a build-time guard that refuses a release build with `_IP_WEB_SID_SUPPORT == 0` (mirroring the S-040 guard recommendation), or an explicit opt-in demo configuration that cannot be reached by a one-line flip; at minimum strip the dummy files from the default project files.
* **Status:** **fixed (17.12.2026, round 9, registry item 83)** - both dummy backends carry a release-build guard: `_IP_WEB_SID_SUPPORT == 0` in a build without `__DEBUG__` aborts with an #error (the S-044 release-gate class in talmem.c); debug/demo builds keep the example's demo capability and the shipped configuration never triggers the guard. Still no live issue in the shipped build - the one-line-flip trap is closed.

---

## 2. High Findings

### S-003 (high) – Heap overread/info leak in s_printf (vsnprintf truncation) [fixed]

* **Code:** `streamio.c:440-461`
* **Description:** `s_printf` allocated 1024 bytes, called `vsnprintf(buf, 1023, ...)` and passed the **return value** unchecked to `_out` - for formatted output longer than 1023 characters, `vsnprintf` returns the length the output *would* have had, so up to `length-1023` bytes of adjacent heap were appended to the client response (memory disclosure). Reachable via table-style outputs and any long `%s` value.
* **Fix:** clamp the `vsnprintf` result to the buffer size and handle errors.
* **Status:** **fixed (24.11.2026)** - `s_printf` limits the result to 1022 characters and handles errors (`streamio.c`); confirmed unchanged in the regression passes of the later review rounds.

### S-019 (high) – Stored XSS via DHCP host name in the DHCP client table [fixed]

* **Code:** `ip_dhcpserver.c:377-400` (`cgi_dhcps_table`) + `DecodeOptions`
* **Description:** the DHCP host name (option 12, freely chosen by the DHCP client) was stored in the lease table and rendered **unfiltered as HTML** into `dhcps_table.cgi` (`<td>%s</td>`); the GUI inserts the rows via `innerHTML` and the CSP allows `script-src 'unsafe-inline'` - an attacker on the L2 segment had script execution in the admin's authenticated context (session hijacking, administrative actions). The ClientID output was affected in the same way.
* **Fix:** HTML-escape all data-driven outputs; alternatively validate the host name to `[A-Za-z0-9-]` on intake; remove CSP `unsafe-inline` (nonce-based).
* **Status:** **fixed (24.11.2026)** - `HtmlEscape()` in `ip_dhcpserver.c`; HostName/ClientID are escaped before output, the ClientID copy is bounded. This closed one instance of the systemic encoder gap - the open remainder is S-073.

### S-021 (high) – Double free/memory leak in the IP_JSON_ParseHS error handling [fixed, verified]

* **Code:** `web_json.c` (error branch freed `pTokens` locally while `pJSON->pTokens` kept pointing at it)
* **Description:** on parse errors (invalid JSON at `login.cgi`/`totp.cgi`, reachable without a login) the caller's `IP_JSON_Delete` freed the memory a **second time** - heap corruption or crash; on stream errors (connection aborted with an open Content-Length) `pData` leaked - pool exhaustion/DoS.
* **Fix:** NULL the pointers after freeing; free `pData` in the stream error path.
* **Status:** **fixed and on-target verified (24.11.2026)** - as part of the S-001 fix; five consecutive invalid-JSON requests produced correct error responses with the device stable (pre-fix, the double free would have corrupted the heap).

### S-026 (high) – DHCP option parser reads past the receive buffer [fixed, verified]

* **Code:** `ip_dhcpserver.c:844-950` (`DecodeOptions()`), reached from `DHCPTask()`
* **Description:** the loop bound was only checked at the loop head; an option length byte was never validated against the remaining datagram size, so an option header near the end with a large length made `memcpy` read up to ~250 bytes past the 576-byte `RxBuffer` into adjacent statics (`TxBuffer`, options, lease table) - leaked bytes could end up in the lease table (info disclosure). Sub-defects: option 53 read a byte without a length check; options 50/51 copied 4 bytes unconditionally.
* **Fix:** bounds-aware option handlers (`len <= End - Options` before copying, copy `MIN(len, sizeof(dest)-1)`), abort on malformed options.
* **Status:** **fixed and on-target verified (28.11.2026)** - a malformed option 12 (length 250 vs ~10 bytes of data) is clamped, a valid OFFER served, the device stable; the valid unicast DISCOVER/OFFER/REQUEST/ACK path verified.

### S-041 (high as deployed) – Deleting SD0:/etc/user.bin drops the device into first-user INIT mode [fixed, verified on both targets]

* **Code:** `web_user.c:519-536` (`UserDBRead()` failure -> `nMustInitDB`), `web_login.c:416` (INIT branch), `web_user.c:601-615` (`WebUserFirstUserSet`)
* **Configuration note (v1.42):** the PIN gate is compiled out in the shipped configuration - `incprj/ipweb_conf.h` sets `IP_WEBS_IGNORE_USER_BIN_CHECK 1`, which makes `WebSidLoginInit()` report the INIT state without a PIN and `WebUserInit()` skip the PIN generation (only a `#warning` remains). Owner reason: field updates without terminal access. The v1.42 changelog documents the switch with the explicit warning that the first-user setup is network-reachable again while it is active; this report documents the implemented gate, so the shipped configuration must be read against this note.
* **Description:** the absence of the credential store is treated as a first boot, not as tampering. With SD-card write access: delete `SD0:/etc/user.bin`, power-cycle - the first `login.cgi` POST installs an arbitrary admin password (full admin permission, TOTP off: a silent 2FA downgrade). The legitimate operator only sees "Incorrect username or password", indistinguishable from an honest typo. A stealthier variant (rename the file aside, take over, rename it back) leaves the owner's password working while the attacker keeps a valid full-admin session.
* **Fix:** separate first boot from tampering - if `nvm.bin` exists but `user.bin` does not, refuse INIT mode, set a persistent tamper flag and require an explicit physical action for first-user setup; loud INIT banner and log entry; a CRC failure must not be treated as a first boot.
* **Status:** **Fixed and on-target verified on both targets (closed 16.12.2026 on the AM335x, owner decision option A, registry audit item 77; MCX confirm pass completed 17.12.2026 via the board console, registry item 91):** the INIT mode requires a boot-bound setup PIN printed on the serial console - a 6-digit TRNG code (rotated and re-printed on every failed entry), verified by `set_pin.cgi` through the user-layer constant-time check; only a session that has passed the PIN gate (RAM flag `nSetupAllowed`, bound to the session id and its IP) may install the first admin password via `WebSidLoginInitSet()`, so the raw `login.cgi` POST of the original takeover is gated too, and every failed attempt counts into the per-IP lockout. The implementation record with the design deviations is `s-041.md` section 13, the on-target checklist is registry audit item 72. Physical tamper protection stays deferred by owner decision (RF-7). **First on-target pass (16.12.2026, evening, AM335x):** the PIN form, the wrong-PIN rotation + lockout, the PIN + password provisioning with login and the same-boot fail-closed are confirmed live; the boot print placement was reworked from the owner's feedback (banner at the end of the boot log in main.c plus the 'p' console reprint key, no separator - audit item 73); remaining: the raw-POST negative and the MCX run. **Second pass (16.12.2026, late night):** the rework is confirmed on the AM335x (banner at the boot-log end, flow runs very well); remaining: **none on the AM335x - its checklist is complete** (the raw-POST rejection and the RF-5 no-leak negative grep verified live from the bench, registry items 75+76; the 'p' reprint key owner-confirmed); remaining is only the MCX round - deferred until the board is back in operation (no relation to the change, registry item 74). **Closed (16.12.2026, registry item 77):** the owner decided option A - fixed and on-target verified on the AM335x; the deferred MCX confirm pass stays on record as the open cross-target formality. **MCX pass (17.12.2026):** completed via the board console - the setup-PIN gate was exercised end-to-end on the MCX-N947, the p-Key PIN reprint verified (registry item 91); VCOM-over-USB is not available on this board, the UART/debug terminal carries the console. S-041 is fixed and verified on both targets.

### S-043 (high) – xrealloc()/realloc() copied the NEW size out of the OLD block [fixed, verified]

* **Code:** `talmem.c:844` (`xrealloc`), `:736` (`realloc`): `memcpy(new, p, size)`
* **Description:** on a growing realloc the copy length was the requested *new* size, so the copy read past the end of the old allocation and placed adjacent heap content into the new block. The old size was available in the block header 16 bytes before the pointer.
* **Fix:** copy `min(new, old)` using the header size.
* **Status:** **fixed and on-target verified (28.11.2026)** - new helper `MEMGetUsedSize()` returns the usable size of a valid in-use block (0 for an invalid pointer); realloc/xrealloc copy `min(new, old)`; a 200-request soak left every pool at its exact baseline, zero leak.

### S-044 (high, hardening) – talmem has no canaries: the pool detects, but does not contain, heap corruption [fixed, verified]

* **Code:** `talmem.c` overall design (`mem_hdr_t`, MEMMalloc/MEMFree)
* **Description:** the 16-byte header carries no guard word between itself and the user data and no trailer canary at the block end; `dObject` only guards the FREE path. A heap overflow therefore silently corrupts the neighbour header, and on free the corrupted `dSize` flows into the address arithmetic (`pMem + pMem->dSize`, `pPrev->dSize += ...`) - controlled-write territory within, and via corrupted sizes beyond, the pool. The pool does not bound the blast radius of heap corruption; it provides after-the-fact observability only.
* **Fix:** block-end canary in the alignment padding (implemented) - `MEM_CANARY 0x5AA5C0DE` in the last 4 bytes of every allocated block, planted in `MEMMalloc`, verified in `MEMFree` before any merge arithmetic, side-checked in `MEMGetUsedSize` (a corrupted block reports 0 so realloc detects it before copying); reaction as an explicit branch per the S-052/S-056 policy (debug halt, release reset, no print) - deliberately not `TAL_ASSERT`, which would compile away under `TAL_NO_ASSERT` (owner decision 13.12.2026, audit item 53).
* **Status:** **fix implemented (13.12.2026, `reviews/s-044.md` section 12)** - all six design decisions resolved per their recommendations; two additions found by verifying the design against the current code (the canary is planted by `MEMMalloc` when a block is carved - the initial pool block included; `MEMAdd` only records the pool bounds - and the S-045 reject budget includes the canary); only `requested % 16 == 0` allocations grow, by exactly 16, inside the fixed pool regions. Byte-identical in both trees. **Verified on the AM335x (13.12.2026, audit item 52):** soak 440/440 with every pool back at its pre-soak baseline (new canary-build anchors, Web 5760 - the rounding-shift signature against the obsolete 5440), mDNS/LLMNR 8/8, and the console corruption proof (main.c `term_RxCallback` case 'y': canary read-back 0x5AA5C0DE, clean free silent, trampled canary -> TAL_FATAL halt with `MEMFree` in the frame). The release reset check (9.4) is verified as well (13.12.2026, audit item 54: the same 'y' on the Release build - phase A passes cleanly in the release build too, the trampled canary resets the target immediately, the console shows the ROM bootloader output and the debugger detaches). **Verified on the MCX-N947 too (13.12.2026, audit item 55):** the same 'y' proof (`p=200656A0`, halt in the explicit branch, no `TAL_FATAL` frame), soak 440/440 with pool delta 0, mDNS/LLMNR 8/8 on the first run, and new MCX baselines (Heap 280704 / FS 32 / lwIP 6624 / Web 5792 / mbedTLS 40608 - the memory-tight 512 KB target carries the canary utilization shift with 10.5 KB Heap headroom). The MCX release reset check (9.4) is verified as well (13.12.2026, audit item 56: phase A passes cleanly in the MCX release build too, the trampled canary resets the Release target immediately and the IDE reports the lost J-Link connection). **S-044 is fully closed: plan section 9 verified on both targets in both build variants.**

### S-052 (high) – No runtime task stack-overflow detection in the RTOS [fixed, verified]

* **Code:** `tcts.c:314-332` (`GetStackFreeCount`, diagnostic only), `tcts.c` `TaskSchedule()` (the live-SP check: `dSP = OS_GetCurrentSP(); if (dSP < RunningTask->pStackStart) ...`), `tcts_arm.c:286-293` (`OS_GetCurrentSP()`; the context switch at `:355-390` is unchanged), `ipweb.c:150` (`ClientStack[]`)
* **Description:** the 0xCC stack watermark was diagnostic-only - no check existed at context-switch time, in the tick, or in a fault handler, so an overflow silently corrupted whatever the linker placed below the stack. Aggravating factor: the 64 web-worker stacks are one contiguous static array with no gap, so an overflow in worker *i* landed in worker *i+1*'s saved registers and locals - another TCP connection's execution context, possibly an authenticated session.
* **Fix:** compare the outgoing task's `StackPtr` against the stack start in the switch path and treat a violation as fatal (one comparison per switch); option: an unmapped page or at least a gap below each stack; report a real high-water mark instead of the prefix scan.
* **Status:** **fixed and on-target verified (28.11.2026)** - a live-SP check runs before every context switch (release builds reset via the S-056 policy); also ported to and confirmed on Cortex-M. Not escalated further: the measured margin on the RAM Release build is 2448 B free per TLS worker under load. The optional MMU gap and the diagnostic high-water mark remain as hardening ideas.

### S-059 (high) – ELCA RPC replies were completely unbound: a LAN attacker could implant the certificate chain [fixed, verified]

* **Code:** `elca_client.c:700-742` (`HandleGetReq()`), request builders and reply consumers; protocol fields in `elca_rpc.h`
* **Description:** replies were validated only against the 28-byte header size - no magic/`SizeVer`/`Func` echo checks, the `XID` was never even set in the requests, the reply `Len` was not validated against the datagram, and the reply source address was never compared against the requested server; the received certificate chain had no cryptographic verification. Combined with the spoofable TNP discovery (an attacker on the LAN can answer as "TinyELCA" and *become* the destination address), an unauthenticated LAN host could install an attacker-chosen TLS certificate chain at boot - no reply race needed.
* **Fix:** protocol binding (random per-request `XID`, magic/`Func` echo, `Len` vs. datagram, source check) plus verification of the received chain against the pinned root CA (`cert_CheckPeerCert()`, already present without callers).
* **Status:** **fixed and on-target verified (30.11.2026)** - binding checks in `HandleGetReq()` (the TinyELCA server echoes the XID, all checks stay active) plus chain verification against the pinned root CA; debugger-triggered enrollment with the real server, the freshly issued certificate externally verified against the extracted pinned root. Residual detail, handled with S-066: the GUI install path (`cert.cgi` mode `newcrt`) rejected all two-cert chains pre-fix (fail-safe, likely never exercised).

### S-061 (high - refuted, resolved) – RNG wrapper width hypothesis [refuted]

* **Code:** `talcpu.c:65-73`, `:204-240`, `:1239-1270`
* **Description/Resolution:** the hypothesis that the RNG wrapper emitted 8 bytes per 32-bit hardware read (entropy loss in session IDs, salts, reset nonces and TOTP seeds) was **refuted**: the AM335x TRNG has a 64-bit output register pair refreshed per READY event - confirmed by three independent reference implementations (NetBSD, Linux `omap-rng`, RTEMS BBB BSP); the project's register struct matches the TRM map exactly, so 64 fresh bits are returned per poll. The suggested 32-bit double-read fix is obsolete; the stale "32-bit" function-header comment was corrected.
* **Status:** **resolved as experimental clarification** - no code defect. The related failure-handling hardening (error bit never checked, unbounded waits) remains open as S-062.

### S-063 (high - accepted as a documented limitation) – Firmware/web update integrity is adler32 only; no signature [accepted]

* **Code:** `xbin.c:90-121` (`xbin_Check`), `xbin.h:61-83` (the header carries reserved fields and a header CRC, but no signature or signature-error slot is used), `fs_xfile.c` (`xfile_Check`)
* **Description:** both image checkers accept magic + adler32 - recomputable by anyone; no signature, hash chain or anti-rollback exists, although the header reserves space and an error code for it. Together with the remaining permission gaps (S-065, S-066) any authenticated session can install arbitrary persistent firmware; chained with S-002 the path is fully unauthenticated.
* **Fix:** sign header+payload (ECDSA-P256/Ed25519 via PSA; the ELCA key infrastructure could carry the trust anchor), verify before activation, reject mismatched `dProductID`, add a monotonic version.
* **Status:** **accepted by owner decision for this example project** - image signing exists in another project of the owner but cannot be published here; kept as the documented hardening recommendation to revisit later.

### S-064 (high) – xbin_Check/xfile_Check discarded the buffer size (OOB read) [fixed, verified]

* **Code:** `xbin.c:96-109`, `fs_xfile.c:365-447`
* **Description:** both checkers began with `(void)ImageSize;` and hashed `dDataTotalSize` bytes taken from the attacker's own image header - a small upload whose header claimed `dDataTotalSize = 0xFFFFFFFF` made `adler32()` read far past the 2 MiB upload buffer (data abort, device reset).
* **Fix:** validate `ImageSize` against the header size and bound the hashed length (`dDataTotalSize`, resp. `dDataCompSize` in the compressed branch) before checksumming.
* **Status:** **fixed and on-target verified (05.12.2026)** - guards in both checkers; the compressed-branch attack (probe `evil.bin`, `dDataCompSize = 0xFFFFFFFF`, recomputed header CRC) and the uncompressed-branch attack (`evil2.bin`, total-size overflow) are both rejected cleanly at the new bounds with the device fully responsive; valid images pass unchanged. Note: these bounds protect the *check* path - the *mount* side remains open as S-116.

### S-070 (high) – Shared global upload buffer: concurrent uploads corrupt the heap [fixed, verified]

* **Code:** `web_cgi.c` (file-scope `static uint8_t *UploadBuffer`), `Upload` handler
* **Description:** `UploadFile()` yields between socket reads on the cooperative scheduler, so a second concurrent `upload.cgi` request saw the non-NULL buffer and wrote into the same 2 MiB scratch - interleaved image data - and whichever request finished first freed the buffer while the other still copied into it: use-after-free in the heap pool. Any authenticated session, two parallel POSTs.
* **Fix:** allocate the buffer per request (and free unconditionally), or guard with a busy flag.
* **Status:** **fixed and on-target verified (05.12.2026)** - the shared static is removed; the 2 MB buffer is a per-request local, allocation failure answers 503. Two parallel uploads both completed with "Web upload OK", both CRCs intact, device responsive. Port note (MCX-N947, SD_TEMP mode): the same race class exists via the shared temp file name `SD0:/temp/upload.bin` - a busy guard or a session-specific temp name is the right fix there if that path ever runs in parallel.

### S-073 (high) – No HTML output encoder in the web stack: the systemic XSS gap [fixed, verified]

* **Code:** `web_ssi.c:588-594` (`sys_up_name` and the `sys_fw1/fw2/web1/web2` name family), upload filename handling in `web_cgi.c`, rendering site `webpage/htdocs/main/uperr.htm`
* **Description:** the web and uhttp layers contain no escaping helper - only a URL **decoder**. Every SSI substitution writes its value through `s_printf`/`s_puts` unescaped. Attacker-controlled instance: the multipart upload filename, rendered into the update error page that any failed upload reaches; the image-header `DataName` fields feed the same family. `HttpOnly` blocks cookie theft, but same-origin script can POST to every CGI with the victim's cookie and fetch the TOTP page - combined with S-071 (the TOTP secret is printed into the page) a single XSS converts a password into a complete second factor. Known instances of the gap: the DHCP host name (S-019, fixed at its site), certificate subject fields (S-023, low, open), TNP discovery fields (S-115, high, open), the upload filename (this entry).
* **Fix:** one output encoder applied at the SSI substitution boundary (escaped by default, explicit opt-out); restrict the upload filename to a conservative character set.
* **Status:** **fixed and on-target verified (10.12.2026)** - the S-115 helper was promoted to the public `WebHtmlEscape()` and applied at every non-constant SSI value: the image-slot names, `sys_location`, `sys_login_user`, the TNP fields; constants, numerics and the base32 TOTP seed are the explicit opt-out. The upload filename is additionally charset-restricted ([A-Za-z0-9._ -]) at the multipart parse choke point, so `sys_up_name`, the console print and `LastUpdateName` are safe by construction. S-023 stays documented-optional (client-side is its clean fix); S-112 is a JSON sink with its own entry. **Verified on target (10.12.2026)**: an upload named `<img src=x onerror=alert(1)>.bin` renders on the error page as the sanitized `_img src_x onerror_alert_1__.bin` - the raw tag never reaches the response; location, slot names and the user name render unchanged.

### S-074 (high) – CRLF injection and reflected XSS through the redirect helpers [fixed, verified]

* **Code:** `responses.c:392-466` (`HttpSendRedirection` / `HttpSendRedirectionCookie` - target written into the `Location` header and the body unvalidated), callers in `web_login.c`, `web_cgi.c` (net_set, upgrade, ...), `ip_dhcpserver.c`; port-80 TLS redirector `uhttpd.c:883`
* **Description:** the redirect helpers write their target into the `Location` header and the redirect body without filtering. `HttpArgReadNext` URL-decodes arguments, so `%0d%0a` in a `redir`/`redir_ok`/`redir_err` parameter arrives as real CR/LF. Three instance classes: (a) authenticated CGI handlers echo the user-supplied target - response splitting plus attribute break-out in the `href` body (the CSP permits `unsafe-inline`); (b) the TCP-80 TLS redirector puts the unescaped request URL into the target - **unauthenticated**, so a crafted request line splits the 307 response on the cleartext port; (c) the free-text `redir` variant additionally allows an absolute-URL open redirect after authenticated actions. Modern browsers strip CR/LF from `Location`, which limits the splitting impact to non-browser clients - the defect structure (unvalidated second output channel) stands.
* **Fix/Status:** **fix implemented (10.12.2026)** - central target validation in both redirect helpers (`responses.c`): origin-form only (leading `/`, no protocol-relative `//`), the S-006 `https://` upgrade target excepted, and the target is cut at the first quote/CR/LF - response splitting closed on the authenticated CGI instances and on the pre-auth port-80 redirector. Residual (accepted, low): an authenticated-only absolute `https://other-host` open redirect; the durable fix remains the page-table redesign. **Verified on target (10.12.2026)**: all four probe cases green - CRLF target cut with no injected header, `//evil.example` degrades to `/`, normal target unchanged, port-80 redirector clean.

### S-115 (high) – Stored XSS from unauthenticated TNP discovery packets in the device list pages [fixed, verified]

* **Code:** `web_ssi.c:117-199` (`TNPTable`: `TNPInfo.Name` at `:179`, `Location` at `:187`, `MDNSName` inside `href="//%s"` at `:163`), data source `ip_tnp.c:123-165` (`Add2List`, fixed-size memcpy without termination), receive path `ip_tnp.c:632-664` (magic/version checked only); pages `home/index.htm`, `home/jump.htm`
* **Description:** a single unauthenticated UDP datagram to port 54321 (`TNP_SETUP_RESPONSE`) stores `Name`/`Location`/`MDNSName` verbatim in the TNP device list; when the administrator opens the device list, the fields are written unescaped into the page - the CSP permits `script-src 'self' 'unsafe-inline'`, so an inline handler executes in the device origin with the admin's session (full takeover). The page even re-broadcasts a TNP request, so the victim's own page load refreshes the poisoned list. The unterminated fixed-size copies additionally feed out-of-bounds reads. This is a second network-sourced stored-XSS instance next to S-019 and an instance of the systemic encoder gap S-073 - it needs no DHCP lease and no session at all.
* **Fix:** force termination after every `memcpy` from the packet (`dst[sizeof(dst)-1] = 0`); HTML-escape all dynamic SSI values (the S-073 substitution-boundary encoder covers this site); reject names containing `<`, `>`, `"` or non-printables at parse time.
* **Fix/Status:** **fix implemented (10.12.2026)** - parse-time rejection of packet fields containing `<`, `>`, `"` or control characters before `Add2List` (the copies terminate since S-094), plus output-side HTML escaping of Name, Location and the mDNS href in `TNPTable`. The TNP setup-in path and the `sys_up_name` sink remain with S-015/S-073. **Verified on target (10.12.2026)**: three UDP datagrams (safe control, `<script>` in Name, quote-breakout in MDNSName) - the control is listed, neither payload reaches the rendered page.

### S-116 (high) – xfile_Mount/xfile_open trust image FAT offsets: arbitrary heap read served as web content [fixed, verified]

* **Code:** `fs_xfile.c:458-539` (`xfile_Mount` discards the size - `(void)ImageSize;` at `:467` - and hashes `dDataTotalSize` unbounded at `:492`), `xfile_open` `:95-147` (unbounded FAT walk `while (pDir[i].dFilename != 0)`, `dFilename`/`dData` as raw 32-bit image offsets), `xfile_read` `:179-202` (`memcpy` with attacker-chosen base and length), compressed branch `:487` (`uncompress` with unchecked `dDataCompSize`). Latent twin: `fs_romfs.c:122-137` (source is the vendor linker symbol, not attacker data - becomes live only through the unsigned update path, S-063).
* **Description:** after the magic and the two adler32 checksums pass - all attacker-computable - every structure offset comes from the image and is used unchecked: the FAT walk has no entry-count bound, `dData` is an arbitrary offset, `dFilelength` the copy length. A crafted image therefore (a) reads past the image heap buffer during the walk, and (b) makes any requested URL serve memory at `pImageBuffer + <attacker u32>` for an attacker length - on the 32-bit target that is a wrap-around arbitrary-address read exposed through the web server (hard fault/crash when unmapped). Reachable via `upload.cgi` (granted admin session, or the S-002 bypass) **and via the boot-time mount**: `xfile_Mount` runs for `SD0:/etc/web1.bin|web2.bin` on every boot without calling `xfile_Check` first, so the S-064 check-side bounds protect the upload path only. The compressed branch over-reads via the unchecked `dDataCompSize` (zlib does not overflow the destination, so it is an over-read, not an overwrite). No signature stops a crafted image (S-063).
* **Fix:** keep the image size with the mount and validate every field before use (`dFilename`, `dData`, `dFilelength` must satisfy `off + len <= image size`); bound the FAT walk by `(image size - sizeof(header)) / sizeof(FAT entry)`; require `sizeof(header) + dDataCompSize <= image size` in the compressed branch; run `xfile_Check` on the boot path too. Testable with an evil-FAT probe (one entry with `dData = 0xFFFFF000`, recomputed header adler32), analogous to the `evil.bin` probes of S-064.
* **Fix/Status:** **fix implemented (10.12.2026)** - `xfile_Mount` keeps the image size, bounds the header-declared sizes before any hash, and validates the whole FAT region (name terminator, `off + len` bounds, terminator entry) before accepting the image; `xfile_open` bounds its walk; the compressed branch checks `dDataCompSize` against the image. Activation is atomic in `fs_UpgradeWeb`: a rejected image is not activated and the previous web is remounted. **Verified on target (10.12.2026)**: the evil-FAT image passes Check and uploads (`Web upload OK`), the upgrade is rejected (`Web upgrade ERROR`, error redirect), the index file is not switched and the running web keeps answering HTTP 200 before and after.

---

## 3. Medium Findings

### S-004 (medium) – Heap overread in WebSidParseCookie [fixed, verified]

* **Code:** `web_sid.c:349-370`
* **Description:** the cookie parser copied 32 SID bytes (`memcpy(pSessionID, pStart, SID_LEN)`) without checking that 32 characters actually follow after `sid=` - a cookie at the end of the header read up to 32 bytes past the heap allocation (crash potential, no direct data outflow).
* **Fix:** copy only the actually available characters, zero-fill the rest.
* **Status:** **fixed and on-target verified (24.11.2026)** - short/empty/overlong sid cookies behave as before (303), valid sessions 200; the S-001/S-021 re-checks passed on the same build.

### S-008 (medium) – Password hash without KDF stretching [fixed, verified]

* **Code:** `web_user.c:357-386` (`CreateHashBySalt`)
* **Description:** the hash was a single-pass SHA-256(salt||pass) with an 8-byte salt - with physical SD-card access, offline brute-forcing was trivially fast (online attacks were already limited by the lockout).
* **Fix/Status:** **fixed and on-target verified (24.11.2026)** - PBKDF2-HMAC-SHA256 via PSA, iteration count configurable (`IP_WEB_USER_PBKDF2_ITER`, default 4096), all callers fail closed. A transient bad-state bug in the first fix version (wrong PBKDF2 input order -> all-zero hashes -> any password accepted) was reproduced, corrected and re-verified live (wrong password -> `err:-1`, valid login works). Residuals: memcmp comparison (minor timing channel); existing password hashes must be re-set once after the update.

### S-015 (medium) – Unauthenticated device reconfiguration via TNP/TNE (UDP) [accepted]

* **Code:** `ip_tnp.c:449-487` (`TNP_SETUP_SET`)
* **Description:** with ES mode active, the UDP handler accepts a setup packet that changes IP/mask/gateway/location, can trigger `resetcfg` (NVM reset) and reboots the device. The only check is the MAC address - broadcast by the protocol itself in every discovery response. No authentication; the shipped web image config carries `TNPES = 1`, so the path is live by default in this configuration.
* **Fix direction (owner-confirmed):** a time window - TNP setup changes accepted only for 1-2 minutes after power-on (recovery use case: power-cycle then reconfigure, optionally a terminal key to re-open the window), after which `TNP_SETUP_SET` is ignored; the read-only discovery path stays active. This also bounds the S-069 residual: a `TNPES = 1` riding in a rebuilt web image no longer keeps the write path permanently armed.
* **Status:** accepted as the documented recovery mechanism (owner confirmation 12.12.2026) - the time-window hardening is confirmed as the next maintenance candidate.

### S-024 (medium, latent) – Upload/upgrade CGIs missing the PERMISSION_ADMIN check [fixed, verified]

* **Code:** `web_cgi.c` (`Upload()`, `Upgrade()`)
* **Description:** the two most dangerous handlers (firmware replacement, web image activation) ran for any authenticated session, without the permission guard used by all configuration CGIs - a loaded trap for any multi-user deployment.
* **Status:** **fixed and on-target verified (28.11.2026)** - `PERMISSION_ADMIN` checks in both handlers; the admin regression (web update) passed.

### S-025 (medium) – Login lockout counter reset via reset1 (brute-force bypass) [fixed, verified]

* **Code:** `web_login.c` (`WebSidErrorCntSet(0)` in the reset1 branch)
* **Description:** a successful reset1 (no credentials required) cleared the global login error counter, so interleaving reset1 with wrong-password attempts kept the 3/60 s lockout below its threshold indefinitely.
* **Status:** **fixed and on-target verified (28.11.2026)** - the counter call is removed from the reset1 branch; 2 wrong -> reset1 -> 3rd wrong = `err:-2` (blocked). The re-verification surfaced the lazy-expiry defect now fixed as S-042.

### S-027 (medium) – Unvalidated (negative) SID slot index in atoi parsing [fixed, verified]

* **Code:** `web_sid.c` - `atoi(Hex)` index pattern in four functions, plus the permission/user getters
* **Description:** the parsed slot index was only checked against the upper bound; a cookie beginning with `-1` reached `SIDList[-1]` - an out-of-bounds read into the CGI handler pointer table and the bottom of another worker's stack (the write side was impractical). Non-digit pairs silently map to index 0 (collision, see S-031).
* **Status:** **fixed and on-target verified (28.11.2026)** - lower bound `nIndex >= 0` at all four atoi sites plus defense-in-depth in `WebSidGetPermission()`/`WebSidGetUser()`; the negative window (-9..-1) is fully closed, five probes answered 303 with the device stable.

### S-033 (medium) – mDNS/LLMNR name parsing without length validation [fixed, verified]

* **Code:** `ip_mdns.c:387-390` (mDNS), `:482-486` (LLMNR)
* **Description:** the name scan walked until a zero byte with no reference to the received datagram size, the length counter was a uint8_t (wrap-around) and the question loop was bounded only by the attacker-chosen QDCOUNT - OOB reads into adjacent statics on two permanently listening UDP ports.
* **Status:** **fixed and on-target verified (28./29.11.2026)** - both handlers bound every scan/loop step to the datagram end and drop unterminated names; valid A-queries still answered on both ports, 10/10 malformed probes dropped per port, device stable, 200-request soak with all pools at baseline.

### S-034 (medium) – SNTP client accepts an unauthenticated, unverified time value [fixed, verified]

* **Code:** `ip_sntp.c:199-246` (`IPSntpTimeGet`)
* **Description:** the reply is not bound to the request - the originate timestamp is never compared (the request even carries all zeros), mode/version are unvalidated and there is no sanity window; the RFC 4330 client checks are marked ToDo in the source. A forged UDP/123 reply (or a spoofed DHCP-provided NTP server - no reply race needed) jumps the clock: TOTP as the second factor breaks, X.509 validity is evaluated against attacker-influenced time. Basic checks (stratum 0, leap indicator, source port) do exist.
* **Fix:** require originate-timestamp match + server mode + a sanity window on the step size.
* **Fix/Status:** **fix implemented (11.12.2026)** - the request carries a hardware-RNG nonce in the transmit timestamp, the reply must answer in server mode with that nonce in the originate field, and steps over 14 days are rejected once the clock reads 2000+ (an unset clock accepts any step). **Verified on target (11.12.2026)**: the manual sync completed with `SNTP: Client sync... OK` through the new nonce path; the time kept its plausible value.

### S-038 (medium) – UriUnescape() returned NULL for a non-absolute request-URI (unauthenticated heap leak) [fixed, verified]

* **Code:** `utils.c:87-96`, called from `uhttpd.c:365/366`
* **Description:** a request line whose URI did not begin with `/` made `UriUnescape()` return 0 **after** the `xstrdup()` allocation - the buffer's only reference was lost; each such request leaked heap from the web pool (unauthenticated exhaustion), and a downstream `strcmp` could NULL-deref once a session existed.
* **Status:** **fixed and on-target verified (28.11.2026)** - origin-form check (400 Bad Request) in `HttpParseHeader()` before anything is allocated; `UriUnescape()` never returns NULL, the anti-traversal filter preserved (byte-identical output verified for 34 test URIs).

### S-045 (medium, latent) – Integer overflows in the allocator size paths [fixed, verified]

* **Code:** `talmem.c:134` (alignment round-up wraps a size near UINT32_MAX into a tiny allocation), `:782` (calloc/xcalloc multiply `nobj * size` unchecked)
* **Description:** latent while all network-facing sizes are bounded, but a trap for any future call site with an attacker-influenced `n * sizeof(x)`.
* **Status:** **fixed and on-target verified (28.11.2026)** - MEMMalloc rejects sizes that would wrap, calloc/xcalloc reject overflowing element counts; 200-request soak with every pool at its exact baseline.

### S-046 (medium, latent) – Allocator magic/ID checks are best-effort only [fixed, code-verified - pool-bounds check, audit item 93; the canary evidence of S-044 covers the overflow path]

* **Code:** `talmem.c:269-283` (MEMFree object and ID validation)
* **Description:** after a freed block is coalesced and re-allocated, a stale header of the old block lies in user-data territory; a double free of the stale pointer passes the `OBJ_IN_USE` check whenever the user data coincidentally contains the magic value, and values 0-15 pass the list-ID filter. The magic is a tripwire for honest bugs, not an adversary.
* **Fix:** largely mitigated by the S-044 canaries; an additional pool-bounds check in MEMFree (is the pointer inside the owning pool?) would reject forged pointers outright.
* **Status:** **fixed, code-verified (round 11, 17.12.2026, registry item 93)** - `MEMFree` rejects a pointer outside the owning pool's recorded start/end before the canary check derives a read address from the untrusted `dSize`, and `MEMAdd` maintains those bounds (talmem.c). The earlier "open" note is superseded.

### S-047 (medium, latent) – mod_ssi.c: static varname buffer shared across all sessions/tasks [open, latent]

* **Code:** `mod_ssi.c:188` (`static char *varname` in `HttpSsiEchoHandler`)
* **Description:** the SSI echo handler runs per connection task, but the variable-name buffer is a single static pointer - a task switch inside the handler lets two sessions interleave through the same pointer (cross-session data mixing, interleaved xrealloc). Path analysis and debugger verification showed the shipped pages use only the `<%...%>` syntax, which is served by a per-session path; the static-buffer path is reached only via the classic `<!--#echo-->` syntax, which no shipped page uses (breakpoint never fired across full sessions).
* **Fix:** make the buffer per session (part of HTTPD_SESSION).
* **Status:** open (latent) - live only if a future page uses classic SSI syntax.

### S-053 (medium, latent) – OS_TaskCreate() stack-alignment correction is wrong; uint16_t size can underflow [fixed, verified]

* **Code:** `tcts_arm.c:496-544`
* **Description:** the alignment correction subtracted a fixed 8 from a `uint16_t` stack size without a lower bound - a misaligned buffer below 8 bytes wraps to ~65528 and the 0xCC fill writes ~64 KB past the buffer; small buffers could also fail to hold the initial switch/call frames. Latent in this codebase (all stacks aligned, sizes multiples of 8). A related `OS_SWDOG_STACK_SIZE`/`OS_SWWD_STACK_SIZE` name mismatch made the documented watchdog-stack override a compile error.
* **Status:** **fixed and on-target verified (28.11.2026)** - two TAL_ASSERT size guards (must cover the frames before subtraction, unconditionally) in all architecture ports (ARM/Cortex-M), name mismatch fixed; boots and soaks clean on ARM, confirmed on both Cortex-M boards by the owner. The Nios port still carries the unguarded pattern (deferred until that target is used).

### S-056 (medium) – TAL_FATAL() hung the device forever; asserts and debug output compiled into the release build [fixed, verified]

* **Code:** `taldebug.h:75-83`, `taldebug.c:112-130`
* **Description:** neither `TAL_NO_ASSERT` nor `TAL_NO_DEBUG` was defined anywhere, `dDebugMask` started at 0xFFFFFFFF (every diagnostic live on the console, including DHCP transaction IDs and peer addresses) and `TAL_FATAL()` printed (leaking build paths) and then spun in `while(1)` - any assertion in an attacker-influenced path converted a recoverable error into a dead device. The lazy `DebugInit` sequence was racy and the timestamp `snprintf` result was used unclamped.
* **Status:** **fixed and on-target verified (28.11.2026)** - TAL_FATAL halts for the debugger in debug builds and resets via `tal_BoardReset()` in release; release prints nothing (no build-path disclosure); preprocessor defines adjusted; `DebugInit` idempotent; the snprintf result validated. Boot assertions pass, mDNS/LLMNR 8/8, 200/200 soak, pools at baseline.

### S-058 (medium) – No watchdog is active; every CPU exception handler except IRQ is an endless loop [open]

* **Code:** `Sitara_Startup.s:188-198/256-257` (`undef/abort/fiq` handlers are `b .`), `tcts.c` (`OS_SWDogStart` has no caller), `talboard.c:298-328` (the AM335x hardware watchdog is armed only inside `tal_BoardReset()`)
* **Description:** the device has no watchdog of any kind - neither the RTOS software watchdog nor the SoC hardware WDT is started - and a data/prefetch abort, undefined instruction or FIQ lands in a silent `b .` loop. The hardware watchdog driver is compiled in and unused. The switch-time stack check (S-052) and the TAL_FATAL reset (S-056) close the known code paths, but any other hang remains unrecoverable without a power cycle.
* **Fix:** (1) start the hardware WDT early in `main()` and feed it from the idle/stat task (`OS_SWDogStart()` provides the complete machinery in one call); (2) make the abort/undef handlers trigger a reset instead of spinning; (3) route TAL_FATAL through the same path.
* **Status:** open (owner decisions 28.11.2026: exception-handler fix release-only, register-dump rejected, a 32-bit reset-cause code in the RTC scratchpad parked as an alternative; watchdog activation postponed for production builds).

### S-062 (medium) – Entropy driver has no path to report a hardware RNG failure; unbounded hardware waits [deferred]

* **Code:** `talcpu.c:235` (unbounded RDY wait), `:222-224` (clock-enable wait), `:1239-1270` (`tal_CPURngHardwarePoll` always returns TAL_OK), `mbedtls_psa_support.c:245-264` (entropy quality bridge)
* **Description:** every RNG read is gated with `do {} while (!RDY)` - no timeout, no error return - and no failure channel exists upward through `mbedtls_platform_get_entropy`, which additionally reports the entropy quality estimate (`estimate_bits = 8 * output_size`) unconditionally. A hardware fault silently degrades every security-relevant random value (session IDs, salts, reset nonces, TOTP seeds, the ELCA XID challenge); the FRO-shutdown alarm `RNG_STATUS_ERR` is defined and never read. The entropy width itself is verified correct (see S-061).
* **Fix:** read and act on `RNG_STATUS_ERR`, bound the waits with a retry limit and an error return, propagate the failure, report honest entropy quality; have the security-relevant callers refuse to mint secrets when the poll fails.
* **Status:** open - **deferred by owner decision (05.12.2026)** pending the clarification of the externally adopted RNG code's origin; the hardening items remain valid candidates for a later round.

### S-065 (medium) – Permission model is enforced in only a handful of handlers [fixed, verified]

* **Code:** the CGI dispatch of the uhttp request handler (central check since 12.12.2026); the CGI registration lists in `web_cgi.c`, `web_login.c`, `ip_dhcpserver.c` and `elca_client.c` carry the tiers
* **Description:** the session carries a permission mask, but each handler had to test it itself; only the five core mutating CGI handlers did. The ungated remainder included `cert.cgi` (S-066) and the stat/monitor CGIs, which serve task names, stack usage and heap statistics to user-level sessions (information disclosure). Latent in the shipped single-admin build; live the moment a second user is added.
* **Fix/Status:** **fix implemented and verified on target (12.12.2026)** - the CGI registration entries are the permission table now: every registration carries its required-permission tier (`CGI_PERM_PREAUTH` / `CGI_PERM_ANY_SESSION` / `CGI_PERM_ADMIN` or a permission-bit mask, mod_cgi_func.h), and the dispatcher enforces `(session_perm & required) == required` centrally, denying unregistered names by default (303 -> /403.htm, the in-handler denial shape). The six read-only diagnostic CGIs stay readable for every session per owner decision (the shipped product has only the admin user); the nine mutating/privileged CGIs are admin-only; login.cgi is the pre-auth tier (the former hardcoded dispatcher exception became a table entry). The in-handler checks remain as a second belt, and the local `PERMISSION_ADMIN` copies are unified via the shared constant. Verified with the owner's build+flash (three-user matrix: guest, user1, admin): read tier 200 for all three, uniform 303 -> /403.htm on every admin-tier CGI for non-admin sessions (including the previously argument-dependent handlers), deny-by-default for unregistered names even for admin, the login works through the pre-auth tier, the no-cookie session gate unchanged, and the wave-4 regression probe green on the same image.

### S-066 (medium) – cert.cgi performs privileged certificate operations without a permission check [fixed, verified]

* **Code:** `elca_client.c` (`cgi_cert` - no reference to `req_sid_perm` anywhere in the file)
* **Description:** any authenticated session can request the CSR identity readout, submit an arbitrary PEM chain (parsed fields reflected back) and start the certificate install - a mutating, reboot-triggering operation. The staged chain is still pinned against the root CA (S-059 fix), so the gap is the reconfiguration/reboot surface, not CA trust.
* **Fix/Status:** **fix implemented (10.12.2026)** - admin gate at the top of `cgi_cert` (the S-024 pattern; the admin value 0xFFFFFFFF is used directly because `PERMISSION_ADMIN` is a local define of web_cgi.c). Latent in the single-admin build, enforceable once non-admin users exist. **Verified on target (10.12.2026)**: cert.cgi answers the admin normally with the gate in place (error JSON on an unknown mode, no bounce).

### S-067 (medium) – Device configuration is rendered as a printf format string [fixed, verified]

* **Code:** `web_ssi.c:226/242/258` - `s_printf(hs->s_stream, etc_ShortNameGet());` and the longname/location equivalents
* **Description:** three SSI handlers pass configuration strings as the FORMAT argument of `s_printf`; a value containing `%n` is an arbitrary write, `%s`/`%x` leak memory - no stack protector, no ASLR. No CGI handler writes these values directly today, which keeps the base severity at medium. However: the TNP setup packet writes the attacker-controlled `Location` into the same configuration store (S-015), and `sys_location` prints it as a format string - in the ES profile this is a chain from unauthenticated UDP to a `%n` write, which raises the practical severity considerably.
* **Fix/Status:** **fix implemented (10.12.2026)** - literal `"%s"` formats at all three SSI sites, each commented S-067. Also defuses the TNP escalation chain (TNP `Location` -> `sys_location` as a `%n` write - see the registry cross-references). **Verified on target (10.12.2026)**: login.htm renders the long and short device name unchanged.

### S-068 (medium) – ELCA pre-shared key ships as the documentation placeholder "UseyourownPSK" [accepted]

* **Code:** `elca_client.c:102-104` (fallback `#define PRE_SHARED_KEY`), consumed by the PBKDF2 transport key derivation; no override in any build configuration
* **Description:** every unit shares the compile-time PSK from the published source, so the CSR transport encryption provides no confidentiality against anyone holding the source - and if the PC-side CA treats the PSK as client authentication, anyone can submit CSRs. The fallback's name is the instruction: integrators are expected to define their own key.
* **Status:** **accepted as the documented open-source example mechanism** (owner decision 05.12.2026). Recommendation kept: make the build fail or warn when `PRE_SHARED_KEY` is not explicitly defined. Since the S-059 fix the enrollment chain is verified against the pinned root CA regardless of PSK knowledge, so the PSK protects CSR confidentiality only. One open verification on the CA side: whether the server treats the PSK as an authenticator.

### S-071 (medium) – TOTP secret is regenerated on every page view and printed into the page [fixed, verified]

* **Code:** `web_login.c:234-245` (`sys_login_totp`), `web_user.c:1058-1083` (regeneration when TOTP is inactive), `webpage/htdocs/main/sectotp.htm`
* **Description:** every view of the enrollment page silently replaces the seed (a partially completed enrolment stops working; page and database disagree because persistence happens only on enable), prints the raw base32 seed into the HTML and re-serves it into the DOM on every subsequent view - readable by any injected script (see S-073/S-115), proxies and caches. Related: `WebUserGetTOTPSecretBase32()` never returns success (S-035), and the secret is only 80 bits (S-119).
* **Fix:** generate once, persist, mark as "pending enrolment" with an expiry, and serve the seed only in the response to the explicit enrolment action.
* **Status:** **fix implemented (11.12.2026)** - enrolment state machine: seed generated once by the explicit `totp.cgi` "enrol" action, persisted immediately (PENDING bit + `UserDBWrite`), served in that one response only; the page view serves the state (`sys_login_totp_pending`), never the seed; enable verifies against the persisted seed (reload- and reboot-safe); RAM-TTL (10 min) drives the GUI hint only; no user.bin format change (the version field is never validated by `UserDBRead`, so a struct change would brick existing databases). Code-verified; on-target verification with the next build via `s071-totp-enrolment-probe.ps1` plus the owner's authenticator enrolment. **On-target note (11.12.2026):** the first probe run exposed a regression of the fix itself - `WebUserIsValid()` reported the raw Mode byte and the login dispatch (equality comparisons) skipped the password check with PENDING set (`err:0` without a granted session, lockout after a started enrolment). Fixed by normalizing the semantic login mode at the source; the fix self-heals devices already in the pending state. Equality audit: web_login.c:418/442 are the only equality consumers. **On-target verified (11.12.2026, probe, on the regression-fix build):** no seed on any page view, one-time secret in the enrol response, pending state 0->1, regeneration on re-enrol, login grants the session with a persisted PENDING (self-healed device). The enable flow was verified by the owner (11.12.2026 - authenticator enrolment completed successfully), closing the full verification. Cosmetic rework after the owner's GUI review: the start/hint blocks use the `.content` layout with the single button centered, shown blocks fall back to the CSS table-cell display (`display=""`) instead of an inline block override that had collapsed the spacing below the buttons, and the info blocks replicate the house pattern of secusers.htm (Eric-Meyer reset: all spacing via `<br>` elements, `<br><br>` cadence between lines with the first line starting directly - owner-tuned final state -, trailing `<br/>`, no custom overrides).

### S-072 (medium) – Login transmits base64(password); the nonce mechanism is generated but never verified [fixed, verified]

* **Code:** `web_login.c:411-413/583-585`, `web_sid.c:418-446` (`WebSidCreateNonce` - no consumer anywhere), `webpage/htdocs/login.htm`
* **Description:** the client sends `btoa(password)` and the server decodes and hashes it in place; the per-session nonce is exposed via SSI and created on several login paths, but no code path ever reads or verifies it. The wire credential is a deterministic, replayable encoding of the password; all protection rests on TLS alone.
* **Fix:** either delete the nonce machinery or implement the challenge-response (`SHA-256(SHA-256(password) + nonce)`, bound to the session entry, single-use, short TTL).
* **Status:** **fixed (11.12.2026) - owner decision (11.12.2026): delete the dead nonce machinery** (the challenge-response upgrade was rejected). Removed: `WebSidCreateNonce()` + `StrNonce` + `SID_NONCE_LEN` (web_sid.c), the declaration (web_sid.h), the `sys_nonce` SSI handlers and registrations in web_login.c and web_login_dummy.c, three login-path creations and the uhttpd redirect-path creation; no page in `webpage/` references `sys_nonce` (verified). The base64(password) wire format remains - TLS-protected, reworked with S-002 (HMAC password storage makes a plaintext-equivalent challenge-response moot there). **Verified on target 11.12.2026** (`s-wave4-probe.ps1`): login.htm renders with no nonce reference, the login POST answers `{"err":0}`, the no-cookie admin request takes the 303 -> login.htm redirect - the uhttpd branch that used to create a nonce works without it.

### S-075 (medium, latent) – Reversed strstr arguments made the public-extension allowlist ineffective [fixed, verified]

* **Code:** `uhttpd.c` - `strstr("bmp:css:gif:ico:jpg:js:png:svg", mt->media_ext)`
* **Description:** the code asked "is `media_ext` a substring of the literal" instead of "is it one of these tokens", so single characters and the empty string passed the anonymous-file gate. Latent: no shipped web-root file has such an extension.
* **Status:** **fixed** - cured by the S-039 rework in v1.41: `ExtIsPublic()` with token-exact matching and sentinels; an empty extension is no longer treated as public either. **Verified on target (10.12.2026)**: `/js/system.js` unauthenticated -> 200, while `/index.htm`, an unknown extension and an extension-less path unauthenticated -> 303 (session-gated) - the extension-less case is this entry's own root cause, now gated through the txt fallback.

### S-076 (medium) – JSON parsers write a NUL one byte past the token at the end of the buffer [fixed, verified]

* **Code:** `web_json.c` - `pStart[wLen] = 0;` with jsmn reporting `end` as an exclusive offset
* **Description:** for a string token ending on the final input byte, the terminator was written one byte beyond the allocation - pre-auth reachable through `login.cgi`, and the more reliable variant of the overflow family because it needs no integer trickery.
* **Fix:** return a length alongside the pointer, or allocate `Len + 1`.
* **Status:** **fixed and on-target verified (10.12.2026)** - cured by the v1.41 rework (the `Len+1` allocation, now annotated S-076 in the code); the raw `IP_JSON_Parse` (no callers) carries the documented buffer contract. Boundary probe archived (`s076-token-boundary-probe.ps1`): the trailing-token case (`end == Len`) answers cleanly, session intact, device stable.

### S-077 (medium) – HttpParseHeader accepts an unbounded Content-Length [fixed, verified]

* **Code:** `uhttpd.c` - `req_length = atol(buf)` with no upper bound
* **Description:** the announced body length drives the argument- and body-reading loops of the CGI handlers without a limit - the original third leg of the pre-auth overflow family, now defense-in-depth since the JSON layer is bounded (S-001 fix).
* **Fix:** bound `req_length` to a documented maximum and reject with 413 before any handler runs.
* **Fix/Status:** **fix implemented (10.12.2026)** - documented sanity ceiling `HTTP_MAX_BODY_SIZE` (4 MiB, twice the 2 MB upload buffer) checked in `HttpParseHeader` right after the `atol`; above it: 413 before any handler runs, the header strings the parse loop allocated are freed and NULLed on that path (the two callers tear down differently). Uploads unaffected; the per-consumer bounds stay primary. **Verified on target (10.12.2026)**: 413 with `Connection: close` on both callers (no 307 on port 80), the boundary 4194303 passes the parse, login regression unchanged, device stable.

### S-080 (medium, latent) – lwIP port correctness rests on undocumented invariants [open, latent]

* **Code:** `sys_arch_tcts.c` (the "try" operations wait with infinite timeout; the thread factory silently creates nothing on an unmatched (prio, stacksize) pair; freed semaphores still report valid), `lwipopts.h` (`SYS_LIGHTWEIGHT_PROT=0`, `LWIP_COMPAT_MUTEX=1`)
* **Description:** the "try" operations can park callers lwIP documents as non-blocking, `sys_thread_new` returns success while creating nothing (the network would die without a diagnostic), and mutexes are binary semaphores without priority inheritance. All safe only while no interrupt enters lwIP and the configuration stays unchanged - invariants that exist nowhere in writing.
* **Fix:** zero-timeout waits returning the contract codes; a named stack table with loud failure; document the no-lwIP-from-ISR rule (or enable `SYS_LIGHTWEIGHT_PROT`).
* **Status:** open (latent).

### S-081 (medium) – RX buffer returned to the DMA before the consumer has read it (torn frames) [accepted]

* **Code:** `ethernetif.c:762-771` (RX interrupt re-arms the descriptor), `:1342-1359` (task-side copy from it)
* **Description:** the interrupt posts the descriptor pointer into the mailbox and re-arms it three lines later - handing the 1536-byte buffer back to the DMA while the task still reads length and payload from a buffer the MAC may already be refilling: torn payloads and length/buffer mismatches under sustained flood (bounded downstream by checksum validation). Refactoring artefact: the copy moved into the task, the release did not.
* **Fix:** post the descriptor index instead of the pointer and move the re-arm into the consumer after the copy.
* **Status:** **accepted as documented residual (owner decision 11.12.2026, two failed on-target attempts).** The deferred-re-arm fix direction is incompatible with the CPDMA interrupt/acknowledgment cycle on this platform: attempt 1 (re-arm in the consumer) left the RX DMA stalled permanently once it outpaced the consumer (no ping); attempt 2 (head-pointer restart in the consumer) caused an endless RX interrupt loop that starves the cooperative scheduler (device hung). Both reverted; the residual - the theoretical torn-frame window requires a 256-packet consumer lag and surfaces as checksum errors and retransmissions - is accepted (owner: keep the hands off this path).

### S-083 (medium) – TX path: interrupt-context spin, negative ALE index, unbounded chain copy [fixed, verified]

* **Code:** `ethernetif.c:806-809` (TX ISR can enter `while(1)` in interrupt context), ALE table walks (a full table turns the negative error value into a write to an arbitrary forwarding-table row), TX slot pbuf chain copy without a total bound
* **Description:** a MAC status anomaly can spin the TX interrupt with the scheduler stopped (only a watchdog could recover, S-058); a flooded ALE table turns the next multicast join into an arbitrary forwarding-row write; the pbuf chain copy into the TX slot lacks a total-length check against the 1536-byte buffer (safe today only because all TX paths are MTU-bounded).
* **Fix:** count the anomaly, drop the descriptor and return in the ISR; sign-check the ALE index in both callers; bound the total against `ETH_MAX_BUFF_LEN`.
* **Status:** **fixed (11.12.2026)** - all four parts: the TX ISR counts the anomaly (`TxAnomalyCount`) and drops the descriptor through the normal cleanup instead of `while(1)` in interrupt context; both ALE callers sign-check the index (the negative `ERR_VAL` of a full table can no longer write an arbitrary forwarding-table row); the pbuf chain copy is bounded against `ETH_MAX_BUFF_LEN`; the TX interrupt is masked across claim-and-fill (busy-check race closed, re-enabled on every exit path). TX runs on every packet of the probe regression; the anomaly counter and the 1024-MAC ALE flood are desk-only. **Verified on target 11.12.2026** (`s-wave4-probe.ps1`): the full probe traffic (TLS logins, page set, CGI posts) ran over the patched TX path with the device stable.

### S-084 (medium) – TCP initial sequence numbers are a deterministic counter; no ISN hook configured [fixed, verified]

* **Code:** `lwipopts.h` (no `LWIP_HOOK_TCP_ISN` anywhere in the project configuration); lwIP fallback advances a process-wide counter by the tick count
* **Description:** with no hook, the ISN is predictable - the classic precondition for off-path TCP injection against exactly the sessions that matter (web administration, TNP). Switched off by omission rather than by decision.
* **Fix:** define `LWIP_HOOK_TCP_ISN` as an RFC 6528 construction over the four socket addresses plus a per-boot secret from the RNG.
* **Fix/Status:** **fix implemented (11.12.2026)** - `tcp_isn_hook()` in ipstack.c (wired via lwipopts.h): ISN = M + HMAC-SHA256(32-byte per-boot hardware-RNG secret, four-tuple), M in ~4 us steps; dependency satisfied via S-061/S-085; the secret lives only in the PSA key store (one-shot `psa_mac_compute`, the Mbed TLS 4.x API). **Verified on target (11.12.2026)**: three fresh TLS logins - three complete hook round trips, all handshakes succeeded; the ISN spread via Wireshark remains the optional desk confirmation.

### S-085 (medium) – LWIP_RAND() reseeds srand() from a tick counter and the MAC address [fixed, verified]

* **Code:** `ipstack.c:932-948` (`xrand`), wired to `LWIP_RAND` in `lwipopts.h`
* **Description:** the seed is `uptime << 16 | last two MAC bytes` - both broadcast by the device on every segment - re-seeded on every call so the generator never advances; `rand()` is process-global and shared with any other caller. Consumed by the lwIP core for DNS transaction IDs and ephemeral ports: predictable TXIDs enable spoofed DNS replies against the device's own resolver (the device resolves names; DHCP-provided NTP servers are enabled).
* **Fix:** back `LWIP_RAND` with the PSA RNG (already used for session IDs); that also removes the `srand()` side effect.
* **Fix/Status:** **fix implemented (11.12.2026)** - `xrand()` is now a hardware-RNG wrapper (`tal_CPURngHardwarePoll`); the observable seed and the `srand()` side effect are gone, and the trusted source for the S-084 ISN hook is in place. **Verified on target (11.12.2026)** (regression): the full probe session ran over the normal socket paths without anomaly.

### S-087 (medium, latent) – Mutex performs no owner check on release [open, latent]

* **Code:** `tcts.c:2546-2602/2634-2655`
* **Description:** the acquire side distinguishes unowned/recursive/foreign; the release side checks none of it - a stray signal decrements the counter and, at zero, assigns ownership to whichever task sits at the front of the wait FIFO. This mutex is wired onto mbedTLS and protects the PSA crypto state. Latent while all current callers pair lock/unlock correctly.
* **Fix:** return an error when the caller is not the owner.
* **Status:** open (latent).

### S-089 (medium) – iperf benchmark service listens on TCP/5001 in every build, ungated and unauthenticated [open]

* **Code:** `iperf.c` (server, 4 static slots, no read timeout, one shared 4 KB buffer, unchecked socket setup), started from `main()` only in `PROJECT_SUPPORT_IPERF` builds (build gate added 12.12.2026, with a `#warning` marker)
* **Description:** the benchmark service is a permanent unauthenticated attack surface; four idle but open connections permanently occupy all client slots and sockets (slot exhaustion), and the accept-error path can spin the task on the cooperative scheduler.
* **Fix:** compile the service out of production builds, or gate it behind a build flag and an authenticated configuration; per-client buffers and a receive timeout.
* **Status:** open - the build gate exists since 12.12.2026 (`PROJECT_SUPPORT_IPERF` in `project.h`, `#warning` marker in `main()`): production images compile the service out, the bench keeps it per the owner decision (verified on the bench build: the warning fires, TCP/5001 listens); the robustness items (receive timeout, per-client buffers, setup checks) remain open.

### S-090 (medium) – term_printf transmits the vsnprintf would-be length, not the length it wrote [fixed, verified]

* **Code:** `terminal.c` (`PrintfBuffer[128]`, `term_printf`), attacker-influenced call site via the upload filename
* **Description:** the unclamped `vsnprintf` return value is passed to `tal_COMSendBlock` - output longer than 127 characters sends bytes past the static buffer out of the UART, and a failed `vsnprintf` (-1) casts to a 64 KB over-read. The trigger is remote (a long multipart filename); the disclosure is physical (UART-only in this build). The TX-ring wait also stalls the calling web task.
* **Fix/Status:** **fix implemented (10.12.2026)** - `term_printf` clamps the vsnprintf result to the buffer and to zero on encoding errors (`terminal.c`), and `tal_COMIsOpen` is NULL-tolerant (`talcom.h`), covering every caller of the macro. **Verified on target (10.12.2026)**: a 130-char upload filename prints clamped to exactly 127 bytes - the cut `\r\n` makes the following print run on in the same terminal line, no garbage, no crash; the upload is rejected cleanly.

### S-112 (medium) – Reflected JSON injection via the request argument name in time_get.cgi [fixed, verified]

* **Code:** `web_cgi.c:651-656` (`TimeGet`, unknown-argument branch - `s_printf(hs->s_stream, "\"%s\":\"---\"", pArg)`)
* **Description:** `HttpArgReadNext()` URL-decodes both argument name and value, and for an argument the handler does not recognise the raw decoded **name** is emitted as a JSON object key without escaping - quotes, braces and control characters pass through, so a same-origin injection or a lower-privileged user controls the JSON structure the GUI renders via `JSON.parse`. Kept out of reflected-XSS territory only by `Content-Type: Unknown` plus `X-Content-Type-Options: nosniff`. No JSON encoder exists anywhere in the web layer.
* **Fix:** do not echo unknown argument names, or JSON-escape them (`"`, `\`, < 0x20); better: one json_escape helper for all s_printf-based JSON output.
* **Fix/Status:** **fix implemented (10.12.2026)** - the branch answers a fixed `"unknown":"---"` key; the attacker-controlled name never reaches the response. **Verified on target (10.12.2026)**: the injected name never appears; the response is `{"unknown":"---","date":...}`, the known-argument regression intact.

### S-113 (medium) – Session cookie has no Secure attribute; every cleartext response sends HSTS max-age=0 [fixed, verified]

* **Code:** `web_sid.c:407` (`WebSidCreateCookie` - format string `"%s%s; HttpOnly; SameSite=Lax; Path=/"`), `responses.c` (`HttpSendStreamHeaderTop` emits `Strict-Transport-Security: max-age=0` on every non-TLS response)
* **Description:** the session id is also transmitted on the unencrypted listener, and every plain-HTTP response carries `max-age=0`, which **actively clears any HSTS state the browser holds for the device origin** - an on-path attacker can always downgrade the user to `http://<device>` and harvest the session cookie (and the base64 password of the login form whenever TLS init failed, S-028).
* **Fix/Status:** **fixed and on-target verified (10.12.2026)** - `Secure` on TLS-issued session cookies (new shared constructor `WebSidCookieAttr()`, the S-037 per-connection check pattern), no HSTS header on cleartext responses, and the logout clearing cookie shares the same attribute set (S-121 ride-along). On target (probe archived): port-443 `Set-Cookie ...; Secure`, port-80 307 without any HSTS line (pre-fix live: `max-age=0`), fresh session HTTP 200.

### S-114 (medium) – CGI body-argument loop never terminates when the body is shorter than Content-Length [fixed, verified]

* **Code:** `uhttpd.c:174-204` (`HttpArgReadNext` decrements `*avail` only after a successful read), callers `web_cgi.c` (`NetSet`, `Upgrade`), `web_login.c` (`Logout`)
* **Description:** a Content-Length larger than the body actually sent (keep the socket open after a short body) leaves `*avail` unchanged while the read returns NULL - the handler loops forever (one xmalloc/xfree plus a blocking read per iteration) and never closes the socket: each crafted request permanently consumes one web client task, and repetition exhausts the task pool (with no watchdog, S-058). `logout.cgi` needs only a session id, not a granted session. Related to but distinct from S-077 (missing upper bound): the missing piece here is the error exit. The negative-length variant is already clamped (v1.41).
* **Fix/Status:** **fixed and on-target verified (10.12.2026)** - `HttpArgReadNext` zeroes `*avail` on EOF/broken connections and on allocation failure, terminating every one of the ten caller loops at the choke point. On target: three forged-Content-Length attacks (granted sessions) leave the task table at baseline and the device fully responsive - pre-fix, one such request froze the entire device (demonstrated live: ping 100 % loss, power cycle required). Premise corrections from the live tests: the dispatcher requires a *granted* session for every CGI except `login.cgi` (authenticated-only, not 'SID-only'), and the pre-fix impact was a device-wide freeze, not just task consumption. Severity medium -> high is a triage candidate.

### S-117 (medium, latent) – The fsapi file-descriptor layer accepts a negative or unused descriptor [fixed, code-verified]

* **Code:** `fsapi.c:244-427` - all six wrappers guard only `fd < MAX_OPEN_FILES`; `_open` returns -1 on every failure path
* **Description:** no `fd >= 0` test and no slot-in-use test. `FileDescList[-1]` aliases the adjacent file-system list, so `_close(-1)` closes another task's file and then clears the list pointer - every subsequent `_open()` in the process fails until reboot (configuration, certificate and web-image access dead); a free slot (double close) is a NULL deref in all six wrappers. Latent: every current caller checks `_open`'s result.
* **Fix:** `if ((fd < 0) || (fd >= MAX_OPEN_FILES) || (NULL == pFS)) return -1;` in all six wrappers; stop the drive scan on `'\0'` and terminate `Drive` unconditionally.
* **Status:** **fixed, code-verified (round 11, 17.12.2026)** - all six wrappers guard `fd >= 0`, the upper bound and a non-NULL `pFS`, and the drive-prefix scan terminates `Drive` unconditionally (fsapi.c). Recorded because the API used to accept the exact value its own `_open` produces on failure.

### S-118 (medium) – SD-card driver busy-waits without timeout while holding the FatFs volume mutex [fixed, verified]

* **Code:** `fatfs_diskio.c:185/207` (status polls on ISR-set flags), `ff_mutex_take` with `OS_WAIT_INFINITE`
* **Description:** if the MMCSD controller raises neither completion nor timeout (card pulled mid-command, dirty contacts), the wait loops spin forever while holding the FatFs volume mutex - every task touching the filesystem blocks forever behind the first hanger; with no watchdog (S-058) the device stays dead until power-cycled. File reads are triggered by network requests (web image, configuration), so the precondition is a faulty card but the blast radius is device-wide. A bounded software counter exists in the third wait of the same function - the bound was intended. Additional minors: no `STA_NODISK` test, no sector/count validation against the card capacity.
* **Fix:** bound both wait loops (the existing counter is the model) and return a media error on expiry; test `STA_NODISK`; compute cache lengths in `size_t`.
* **Fix/Status:** **fix implemented (11.12.2026)** - both loops bounded with flag hygiene on expiry; `STA_NODISK` and the `pdrv` gates already exist; the `size_t` casts stay on this 32-bit target. **Verified on target (11.12.2026)**: the upfw.htm slot-name read pulled the fw name live from the SD card post-boot - the bounded loops carried a real read with no false expiry (the card-pull trigger remains deliberately unprobed on the owner's card).

---

### S-145 (medium) – UserDBRead accepts a CRC-corrupted user database as valid: the only integrity check of the credential store does not fail closed [fixed]

* **Code:** `web_user.c` `UserDBRead()` (the CRC-mismatch case returns the positive read count instead of -1) and `WebUserInit()` (treats only `rc == -1` as failure)
* **Description:** a full-size read with an adler32 mismatch leaves `rc` positive, so `WebUserInit()`'s `-1` check falls into the valid branch - a CRC-corrupted `user.bin` is silently loaded as the user database while the device continues with `nMustInitDB = 0`. Depending on which fields rotted: every login dies against garbage hashes, or the `Mode`/`dPermission`/username fields silently change (a corruption-driven privilege change; TOTP mode against a garbage secret locks the admin out). The honest causes are live in the field - SD wear, a power loss mid-write - and the result is a silent third state, neither INIT mode nor an error. For the latent write-primitive scenario this sharpens S-041: a file-write primitive is a takeover on two paths today (a crafted database with a correct, trivially computed adler32 - the S-063 no-signature class - or a corrupted write that this bug accepts as valid). Found in the S-041 boot-chain walkthrough (13.12.2026, audit item 60); the s-041.md premise had assumed the CRC case enters INIT - a documented doc-vs-code divergence.
* **Fix:** set `rc = -1` on CRC mismatch (one branch) or check `rc == 0` in `WebUserInit()`; with the S-041 design (decision 4) every `UserDBRead()` failure then lands in the console-code-gated INIT flow instead of being accepted silently. ~1-3 lines, rides naturally with the S-041 implementation.
* **Status:** **fixed** (13.12.2026; medium - the adler32 is the credential store's only integrity check and it is effectively absent; the honest-corruption path is live, the takeover amplification is latent with the S-041 write primitive). **Fix implemented (13.12.2026, audit item 62):** the CRC-mismatch branch of `UserDBRead()` returns -1 (web_user.c, byte-identical in both trees) - a corrupted store enters the first-user setup exactly like a missing one, and the re-provisioning then overwrites the corrupt file (the case repairs itself). The owner explicitly accepts the interim state: the ungated first-POST-wins of that setup IS S-041 (open, owner-confirmed as the next implementation) - strictly better than the silent garbage state of the live bug. Code-verified; the on-target check rides with the next rebuild (flip a byte in user.bin, reboot, expect the INIT login page instead of failing logins). **On-target verified (13.12.2026, audit item 63):** after the rebuild, a valid database logs in unchanged (regression clean); the owner flipped the byte at offset 0x20 from 0x00 to 0x01 on the SD card (inside the admin-user field region - the textbook silent-third-state byte the old code would have accepted without anyone noticing), rebooted - and the device entered the first-user setup and asked for a new password; the re-provisioning rewrote user.bin (self-repair confirmed). **Header hardening (17.12.2026, round 9, registry item 83):** `USER_MAGIC` and `USER_SIZEVER` are validated after the CRC check - a CRC-intact but foreign or incompatible-format file fails closed into the first-user setup as well; every legitimate store has carried both header values since the beginning, and the ordinary login passes on the final round-9 build (registry item 85).

### S-146 (medium) – TimeGet dereferences HttpArgReadNext without a NULL check (session-triggered device freeze) [fixed, verified]

* **Code:** `web_cgi.c` `TimeGet` argument loop (`pArg = HttpArgReadNext(hs, &Avail); if (strcmp(pArg, "date") == 0)` - no NULL test); the provider `uhttpd.c:176-215` returns NULL when the allocation fails or the stream read returns <= 0
* **Description:** a POST whose Content-Length exceeds the bytes actually sent makes the stream read fail, `HttpArgReadNext` returns NULL and the very first `strcmp` dereferences it - on this platform (no fault isolation, the S-058/S-159 class) a device-wide freeze until power-cycle, repeatable by any session holder. The S-114 fix closed the loop bound but left the NULL deref; the sibling `TimeSet` shows the intended pattern. The most actionable newcomer of the QFN05 round. (QFN05-008; verified in the current tree - unchecked at web_cgi.c:610-613, the checked pattern at :783 - live in v1.40 and still live in v1.42.)
* **Fix:** `if (pArg == NULL) break;` after every `HttpArgReadNext` call (shared helper), plus a bounded iteration count - the natural ride-along of the S-041 argument-loop work.
* **Status:** **fixed and on-target verified (17.12.2026, round 9, registry items 79+80)** - the loop breaks on NULL before the first strcmp and carries the bounded iteration count `TIME_GET_MAX_ARGS` (32); the probe suite answered the freeze reproduction (Content-Length 200 announced, 4 bytes sent, TCP half-close) with `HTTP/1.1 200` + the partial JSON `{}` instead of freezing, the 100-argument flood capped at exactly 32 `unknown` fields, the liveness re-check green - probe archived re-runnable (internal). The sweep confirmed TimeGet was the only unchecked `HttpArgReadNext()` call site in both trees.

### S-148 (medium) – SSI include file= bypasses the web root entirely; virtual= has no traversal check [fixed]

* **Code:** `mod_ssi.c:96-128` (`HttpSsiIncludeHandler` - the `file=` branch builds the path with an empty prefix, `virtual=` concatenates onto `HTTP_ROOT` with no `..` filter); `mod_ssi.c:310-317` (unchecked `_filelength`)
* **Description:** an SSI `include file="SD0:/etc/user.bin"` opens any volume the fsapi layer knows, verbatim, and streams it into the response - the user database with hashes and reset nonces, `config.txt`, `SD0:/certs/device.key`. The precondition (attacker-controlled content in the served web image) is satisfiable through the update path whose integrity is adler32-only (S-063 class); v1.40 exposure was session-presence upload (S-024), since the S-065 permission table the upload/upgrade CGIs are ADMIN-tier, so the v1.42 chain needs an admin session or the S-144 zero-apply residue. (QFN05-028; verified in the current tree, live in v1.40 and v1.42.)
* **Fix:** canonicalise and require the result to stay inside `HTTP_ROOT`; reject or root-prefix the `file=` branch; restrict `exec` to an allow-list; reject `_filelength < 0`.
* **Status:** **fixed 17.12.2026 (fix round 10, audit item 87):** both classic include forms run through the shared traversal-checked web-root helper SsiIncludePath, the included-file length is validated before the read buffer is sized, and the exec command stays name-dispatched through the registered CGI table (no allow-list needed - resolved by reading the dispatch code). Fixed, code-verified; the on-target confirmation rides with the next bench build.

### S-149 (medium) – cert_Init writes one byte before the buffer when _read fails; the getters report success for missing material [fixed]

* **Code:** `cert.c:130-155` (`ReadCount = _read(fd, DeviceKey, Length); DeviceKey[ReadCount++] = 0;` - result untested, same pattern for `ChainCert`); `cert.c:261-296` (`cert_Get_DeviceKey`/`cert_Get_ChainCert` return 0 with `*buflen = 0` whenever the file could not be opened or read)
* **Description:** a failed read returns -1; the untested post-increment stores the terminator at `DeviceKey[-1]` - a silent one-byte corruption of whatever static object precedes the 2048-byte buffer, triggered by an SD fault at boot. The getters simultaneously report success for empty material, which is what let the TLS stack start with empty credentials in v1.40 (the S-028 fail-closed gate now catches the listener side). (QFN05-031; verified in the current tree, live in v1.40 and v1.42.)
* **Fix:** `if (ReadCount > 0)` guard, fail the getters on size 0, have `InitTls()` verify both sizes before parsing.
* **Status:** **fixed (17.12.2026, round 9, registry item 83)** - the reads are guarded (no more `DeviceKey[-1]`/`ChainCert[-1]` write, size incl. NUL exactly as before), the getters fail with -1 on empty material and `InitTls()` checks both getter results before the parses - the empty-credential boot class can no longer reach the parser with unset pointers. Code-verified; on-target regression live on the final round-9 build (17.12.2026, registry item 85): the HTTPS listener is up - the guarded reads, the getters and the InitTls result checks all ran at boot with the present material. The failure paths stay hardware-triggered.

### S-150 (medium) – fs.c ReadBuffer uses a failed or short read as a byte count [fixed]

* **Code:** `fs.c:115-138` (`BytesRead = (uint32_t)_read(...); Index += BytesRead; Size -= BytesRead; while (Size != 0)`); callers `Mount` (:147-173) and `SDMountCallback`
* **Description:** `_read` returning -1 wraps `Index` and the next iteration writes at `pBuffer + 0xFFFFFFFF` - heap corruption with file content; a zero return leaves `Size` unchanged and the loop spins in `OS_TaskYield()` forever. Reached by a media fault, FAT corruption or a race with the concurrent upload of the same image file; the corrupted buffer is the web root, so every served page can be poisoned. (QFN05-038; verified in the current tree, live in v1.40 and v1.42.)
* **Fix:** `int n = _read(...); if (n <= 0) break;`, a fully-read check, reject the mount on incomplete reads, cap the image size before `xmalloc` - the INK01 sibling S-162 (mediatypes.c first chunk) rides with this fix.
* **Status:** **fixed (17.12.2026, round 9, registry items 81+82)** - ReadBuffer aborts on a read error or EOF-before-size and reports it; both mount paths reject a failed or empty length probe before the allocation and never mount a partially read image (the card-mount path falls back to the ROMFS root); the image-size cap is implemented as the length sanity check (no legitimate ceiling is known for this product). Code-verified, the normal-operation paths live-verified on the AM335x (the owner's web-image update mounts the new image through the guarded chain); the failure paths stay hardware-triggered.

### S-159 (medium) – TinyCTS on ARMv7-A never reschedules from the tick: one busy loop freezes every task [open]

* **Code:** `tcts.c:1808-1853` (`OS_TimerCallback` services the tick counters, the wait list and the user timers - no `TaskSchedule()`/`ContextSwitch()` call), `talcpu_arm.h:57-60` (empty IRQ enter/exit macros for `RTOS_TCTS`), `Sitara_Startup.s` (`irq_handler` returns to the interrupted task; the documented `CTL_TASKING` reschedule hook is defined nowhere in the tree)
* **Description:** the scheduler is strictly cooperative - a context switch happens only at voluntary OS calls. Any unbounded loop in any task (the mDNS QNAME counter class, the RNG RDY poll, a `TAL_ASSERT` spin) stops every other task including the tcpip thread; only ISRs keep running. This is the amplifier that turns each wedge finding into a permanent field outage, and it calibrates the S-080 mailbox race to latent (no mid-statement interleaving is possible in this image - it becomes severe the moment preemption is ever enabled). (QFN05-071; verified in the current tree, live in v1.40 and v1.42.)
* **Fix:** either implement the documented reschedule-on-ISR-exit hook (which then makes real critical sections mandatory in the lwIP glue and the TX path first), or keep the cooperative model deliberately and pair it with watchdog supervision (S-058) plus bounded retries in every open-ended poll.
* **Status:** open (booked 14.12.2026; architectural amplifier, paired with S-058 in priority).

### S-160 (medium) – GetANStr() parses certificate DER with no bound and can leak heap bytes into the cert.cgi reply [fixed]

* **Code:** `elca_client.c:428-531` (`GetANStr`): `:438` `memset(pBuffer, 0, sizeof(BufferSize))` clears 4 bytes (the size of the `size_t` parameter, not the buffer), `:440-450` the `55 1D 11 04` scanner reads up to 3 bytes past `DataSize`, `:465-476` the record walk is bounded only by the attacker-controlled length bytes - nothing compares against `raw.p + raw.len`; reached from `cgi_cert` mode `newcrt` via `CheckNewChainCRT`/`CRTDecode`
* **Description:** a certificate whose extension header sits near the end of the DER makes the loop read hundreds of bytes past the buffer and copies up to ~255 of them into the JSON reply as `srv_id_an` - a repeatable read primitive for adjacent heap content. The 4-byte `memset` and the unterminated `GetSubjectTag` copy are secondary defects of the same function. v1.40 exposure was any session; the S-065/S-066 gates now require ADMIN for cert.cgi, so the current exposure is an authenticated admin or an admin-browser cross-origin POST. (QFN05-078; verified in the current tree, live in v1.40 and v1.42.)
* **Fix:** explicit end pointer, validate every length against the remaining bytes, terminate after each append, call-site `sizeof` for the memset, force-terminate `GetSubjectTag`.
* **Status:** **fixed 17.12.2026 (fix round 10, audit item 86):** the DER parser is fully bounded now (explicit end pointer, per-record validation, whole-buffer memset, force-terminated subject tag reader). Fixed, code-verified; the on-target confirmation rides with the next bench build (natural probe: a crafted chain via cert.cgi newcrt, admin-gated since S-066).

### S-162 (medium) – MediaTypeHandlerBinary streams the first _read() result unvalidated [fixed]

* **Code:** `mediatypes.c:153-166` (first chunk: `got = _read(fd, data, READ_DATA_SIZE);`, the `data[0]/data[1]` gzip-magic test, then `s_write(data, 1, got, hs->s_stream)` - `got` is never tested; the follow-up loop at `:169-171` is `if (got > 0)`-guarded, only the first chunk is not; identical lines in both trees)
* **Description:** `_read()` returning -1 (SD transfer failure, card removal, fsapi error) makes `s_write(data, 1, (size_t)-1, ...)` stream an unbounded out-of-bounds heap read to the connected client until the task faults - a file-content disclosure primitive on the static-file download hot path, hardware-triggered rather than packet-triggered; a return below 2 reads the gzip-magic bytes from uninitialized pool heap, so the `Content-Encoding: gzip` header can flip from garbage. Same read-error-as-byte-count class as S-150 (open) and S-109 (latent), but a distinct function on a distinct entry path - booked as its own root cause. (INK01-012; verified in the current tree of both targets and the v1.40 baseline, live in v1.40 and v1.42.)
* **Fix:** guard the first chunk exactly like the loop (`if (got > 0)`; magic check only when `got >= 2`; abort the transfer with an error response on `got <= 0`), clear or bound the allocation - the natural ride-along of the S-150 fix.
* **Status:** **fixed (17.12.2026, round 9, registry items 81+82)** - the first chunk is guarded exactly like the follow-up loop (abort with an error response on <= 0, close/flush/free), the gzip magic check requires two or more delivered bytes, and the previously unchecked read-buffer allocation is guarded. Code-verified, the normal-operation download paths live-verified on the AM335x (multi-chunk transfers up to 41 KB serve intact); the failure path stays hardware-triggered (media fault on the download hot path).

### S-166 (medium) – The mounted web-image buffer is freed while reader tasks may still be copying out of it [open]

* **Code:** `common/src/fs.c:283-305` (`SDUnMountCallback` frees `pWebImageBuffer` behind a NULL test), the upgrade path `fs.c:586-587` (`UnMount(); Mount(fd);`), reader `fsapi/src/fs_xfile.c:179-202` (`xfile_read`'s only guard is `pImageBuffer != NULL`, memcpy from `pFCB->pData` inside it) - all three unchanged in v1.42.
* **Description:** the document-root image buffer is freed from the card-detect task and from the web upgrade handler while other web-server tasks can be inside `xfile_read` - the NULL test is taken before the copy, so freed pool memory can be served as file content (use-after-free read; the S-044 canaries do not catch a read of not-yet-reused memory). Triggers: an upgrade running concurrently with page fetches, or card removal during active reads (interacts with S-167/V-19). (QFN06-045; verified in the v1.40 baseline and the current tree, live in v1.40 and v1.42.)
* **Fix:** mount-generation counter or reader count with an unmount barrier; minimally re-validate `pImageBuffer` after the copy.
* **Status:** open (booked 16.12.2026).

### S-169 (medium) – The board RTC hooks are empty macros: the clock is RAM-only, re-derived from the network at every boot [open]

* **Code:** `tal_b3/board/b3/inc/talboard.h:167-170` (`/* No support RTC support */` - all three `tal_BoardRTC*` macros expand to nothing), writers `ip_sntp.c:339-340`/`:419-420` (`OS_UnixtimeSet` plus the no-op RTC call). Unchanged in v1.42.
* **Description:** every time source the device has - SNTP, the time CGI - writes a RAM-only clock: each reboot restarts from the compiled-in epoch and re-derives the time from the DHCP-named SNTP server before the first TLS handshake or time-windowed check. Qualifies S-034 (the RFC 4330 validation is the only protection, on every boot) and S-053's era-rollover scenario (it lands on every boot until the first sync); certificate validity is unavailable during the post-boot window (fail-closed TLS per the S-028 fix until the first successful sync). (QFN06-073; verified in the v1.40 baseline and the current tree, live in v1.40 and v1.42 - corrects the persistence assumption of S-034.)
* **Fix:** populate the board's RTC hooks (the B3 carries no battery-backed RTC - then document the property and surface "time not yet synchronised"), or persist the last known time in NVM as the boot floor.
* **Status:** open (booked 16.12.2026).

### S-170 (medium) – IRQ dispatch runs interrupt-masked and the tick is credited one per entry, so a busy LAN peer deletes clock time [open]

* **Code:** `prj/Sitara_Startup.s:207-234` (the IRQ entry keeps CPSR I - and F if masked - unchanged through the whole C dispatch), `talcpu.c:107-121` (`SysTickTimer` credits one `OS_TimerCallback()` per entry against the 1-bit `DMTIMER_INT_OVF_IT_FLAG`) and `:1282-1302` (`CPU_IRQHandler`). All unchanged in v1.42 (the startup file is byte-identical).
* **Description:** the tick's AINTC priority number is decorative - the tick handler waits behind any other interrupt handler a LAN peer can keep re-entering (the Ethernet RX handler's trip count is attacker-set), and because the 1-bit overflow flag collapses N elapsed ticks into one credit, every millisecond spent inside another handler is deleted from `dSystemTick`, `dUnixtime` and every timeout counted off them: a LAN peer bends the clock and with it all time-windowed decisions (TOTP, certificate validity, login-block windows) by keeping the receive path busy. Distinct from S-159 (scheduler entry, not tick accounting); drift magnitude is measurement item V-29. (QFN06-075; verified in the v1.40 baseline and the current tree, live in v1.40 and v1.42.)
* **Fix:** count the timer's overflow register / counter delta instead of the flag, let the tick preempt, re-check the masking decision for the dispatch path.
* **Status:** open (booked 16.12.2026).

## 4. Low Findings

### S-005 (low) – OOB read in HttpUrlUnescape [fixed]

* **Code:** `utils.c:48-64` - a `%` at the end of the string read one byte past the terminator.
* **Status:** **fixed (24.11.2026)** - the decoder checks that two characters are available after `%`, otherwise takes it literally.

### S-006 (low) – Host header injection / open redirect [fixed, verified]

* **Code:** `uhttpd.c` (`TlsRedirHandler` - the redirect URL was built from the `Host` header; live: `Host: evil.example` -> `Location: https://evil.example/`)
* **Status:** **fixed and on-target verified (24.11.2026)** - new API `HttpRegisterRedirectHost()`: the redirect target is chosen against the own IP (per request, DHCP-safe) and registered names (case-insensitive, port-tolerant); unknown hosts fall back to the own IP.

### S-007 (low) – Username enumeration via reset1 [open]

* **Code:** `web_login.c:499-522` - a valid user returns the request code (err 0), an invalid user `err:-4`; usernames can be confirmed this way. Login distinguishes invalid-user and wrong-password only by timing (PBKDF2 runs for valid users).
* **Fix:** uniform error responses, per-user dummy PBKDF2 for unknown users.

### S-009 (low) – Global login lockout (DoS against the admin) [fixed, verified]

* **Code:** `web_sid.c:117-119` - the lockout counter is global (not per user/IP), 3 failures -> 60 s block for everyone; reachable unauthenticated. The brute-force limit is ~4,320 attempts/day; conversely any LAN host can keep the admin locked out.
* **Fix:** count per SID slot (the SID already binds to a source IP) or a small per-IP table.
* **Status:** **fix implemented (11.12.2026)** - an 8-entry per-IP table replaces the global counter: 3 failures -> 60 s per source IP, expiry evaluated on every check, oldest-first eviction, correct login clears the counter. The API gained the session parameter (19 call sites); the global fallback was removed (TCP+TLS logins need a real source address; the global counter was itself the admin-DoS surface; owner decision 11.12.2026: 8 entries, no global fallback). Code-verified; on-target verification with the next build via `s009-per-ip-lockout-probe.ps1`. **Verified on target 11.12.2026**: `err:-1, -1, -2` over three wrong passwords (the third triggers the per-IP block), correct password rejected with `err:-2` while blocked (the block applies before the password check), `err:0` after the 60 s expiry - the counter/block/expiry cycle proven live; the cross-IP property is structural (table keyed by client address). The wave-4 regression probe passed unchanged on the same build.

### S-011 (low) – Missing NULL check in WebSidLogoutTime [fixed]

* **Code:** `web_sid.c:886` - `req->req_sid[0]` without the NULL check the sibling functions have.
* **Status:** **fixed (24.11.2026)** - `(hs != NULL) && (req_sid != NULL)` before the access.

### S-014 (low) – Open redirect in ChangePass [fixed, verified]

* **Code:** `web_login.c:810-848` - the `redir` POST parameter controls the 303 target. Authenticated context, low relevance; closes together with the central redirect validation of S-074.
* **Status:** **fixed and verified with S-074 (10.12.2026; closed 11.12.2026)** - the central validation covers this caller, verified with the shared `s-bundle-smallfixes-probe.ps1`. The surviving absolute-`https://` open redirect is the shared S-074 residual (accepted, low, authenticated-only; durable fix = page-table redesign, tracked in S-074) - no separate S-014 work remains.

### S-016 (low) – TimeSet parses date/time without format/length validation [fixed]

* **Code:** `web_cgi.c` - `pDate[0..9]`/`pTime[0..7]` were indexed without checks; too-short strings overread a few heap bytes and fed garbage into mktime (admin-only, robustness).
* **Status:** **fixed (24.11.2026)** - `CheckDateTime()` validates length and digit format exactly as the GUI sends it; invalid formats are rejected with 303 to /403.htm.

### S-017 (low) – TimeSyncSNTP without permission check [fixed]

* **Code:** `web_cgi.c:941-974` - the only setting handler without a `dPermission` check.
* **Status:** **fixed (24.11.2026)** - `TimeSyncSNTP` checks `PERMISSION_ADMIN` like all other setting handlers.

### S-018 (low) – strcmp on a possibly non-terminated TNP field [fixed]

* **Code:** `ip_tnp.c:462` - `strcmp(pTNPSetupIn->Location, "resetcfg")`: the fixed packet field is not guaranteed NUL-terminated; a fully filled packet lets strcmp read past the stack variable.
* **Fix:** bounded compare or force termination immediately after `recvfrom`.
* **Fix/Status:** **fix implemented (10.12.2026)** - `strncmp` bounded to the fixed packet field; match semantics unchanged. Code-verified, deliberately not live-probed (the SET path is the destructive S-015 mechanism).

### S-023 (low) – Certificate subject fields unescaped via innerHTML [fixed]

* **Code:** `elca_client.c` (cert.cgi JSON output) + `seccert.htm` - the subject fields of the installed certificate are emitted unfiltered and inserted client-side via `innerHTML`. Attack path requires control over the certificate contents (compromised CA or manipulated ELCA exchange) - defense in depth.
* **Fix:** server-side HTML/JSON escaping or client-side `textContent`; closes together with the systemic encoder (S-073).
* **Status:** **fixed (11.12.2026)** - all 18 subject/issuer fields of the `newcrt` chain preview (`srv_id_*`/`int_id_*`: CN/AN/O/OU/C/NB/NA/I/S for both certificates) go through the S-073 encoder via the new `CertJsonField()` helper (`elca_client.c`); the `reqcsr` fields are self-composed constants and stay unescaped by design. A live attack proof needs a CA-signed malicious certificate (`CheckNewChainCRT` validates the chain) - the escaping is defense-in-depth; benign branch regression with the next build (`s-wave4-probe.ps1`).

### S-028 (low) – TLS fail-open: InitTls() failure silently serves the GUI over cleartext HTTP [fixed, verified]

* **Code:** `web_ssl.c:482-519` (on failure `gRedirectHTTPtoHTTPS` stays 0, the plain HTTP server starts unconditionally; the readiness flag is also set before the init result - the cleartext GUI then transports the base64 login password)
* **Description:** if the certificate chain or device key cannot be loaded, the device silently degrades to a cleartext web server on port 80 that still accepts real credentials and session cookies; the degradation is not surfaced to the operator.
* **Fix:** fail closed (no login/CGIs on port 80 when TLS is unavailable), set the TLS flag only after a successful init, surface the condition persistently.
* **Status:** **fix implemented (12.12.2026).** Fail-closed by default: the `gWebsTlsOk` gate (set only after a successful InitTls, covering the boot window too) routes the port-80 dispatch to the new `TlsErrorPageHandler` - the fixed 503 error page, no GUI, no credentials, no sessions; the TLS accept task no longer spawns with a dead context and `IP_WEBS_SSLStart()` returns the honest result (main.c ignores it - verified). Bench builds keep the cleartext fallback under `IP_WEBS_TLS_FAIL_OPEN` (the public build-config name; the internal `_IP_WEBS_TLS_FAIL_OPEN` wrapper follows the house pattern since 12.12.2026) with a #warning. On-target check with the next build: cert removed -> 503-only on port 80 + 443 dead; cert restored -> normal. ELCA interplay (owner question): the enrollment retries never touch the TLS state, and a successful enrollment ends in the ELCA client's own device reboot - the boot-time gate opens on exactly that reboot, so the recovery is automatic and no extra hook is needed. **Verified on target (12.12.2026, 3/3):** cert deleted -> port 80 serves only the fixed 503 (GET / and a credential POST alike - no login, no cookie), port 443 refuses connections; the ELCA retry loop stayed benign in the background. **Recovery live-proven the same afternoon:** the ELCA client enrolled new certificates, rebooted the device itself and the gate opened on the fresh boot (port 80: 307 -> https, not the 503; wave-5 collection regression 6/6, login over TLS err:0).

### S-029 (low) – Unchecked returns / missing NULL checks in the TLS accept path [fixed, verified]

* **Code:** `web_ssl.c:293/319/435-436/246` - `mbedtls_ssl_setup()` return ignored, error path frees a partially initialised context, the lwIP debug socket accessor dereferenced without a NULL check, CA chain configured despite VERIFY_NONE.
* **Fix:** check every return value, guard the pointers, drop the debug accessor in the production path.
* **Fix/Status:** **fixed and on-target verified (11.12.2026)** - the `mbedtls_ssl_setup()` return is checked, the exit path no longer resets a partially initialised context, and the accept-path dereference is NULL-guarded since S-037; logins and page loads over TLS ran through the reworked path without anomaly. (Classification aligned 12.12.2026, owner decision - the body previously said "partially fixed"; the remaining `lwip_socket_dbg_get_socket()` accessor in the responses.c header path is tracked separately as latent S-111.)

### S-030 (low) – NULL dereference in the upload handler when the multipart form lacks the type field [fixed, verified]

* **Code:** `web_cgi.c` upload path - `Info->pType` remains NULL if the field is absent and is dereferenced later.
* **Fix:** validate that all required multipart fields were present before using them.
* **Fix/Status:** **fix implemented (10.12.2026)** - `Upload()` rejects a body without the type field (`Info.Error = 5`), `fs_Upload()` is never reached with `pType == NULL`. **Verified on target (10.12.2026)**: the typeless upload is answered with the error redirect, no crash, device stable.

### S-031 (low, latent) – SID slot index encoding collides for slots >= 10 [open, latent]

* **Code:** `web_sid.c` - the index is written with `sprintf("%02X")` (hex) but parsed with `atoi()` (decimal); same root as S-027. Slot indices >= 10 encode as "0A".."0F" and silently parse as 0 - a collision with slot 0. Latent while `SID_LIST_CNT` is 8.
* **Fix:** parse with the base it was written with, or drop the index-in-cookie design (see S-027).

### S-035 (low) – WebUserGetTOTPSecretBase32() never returns success [fixed, verified]

* **Code:** `web_user.c:1058-1083` - `rc` is initialised to -1 and never set to 0; success is only recognisable via the output buffer. Masked today because the only caller ignores the return value; the "ISALREADYENABLED" magic string can be mistaken for a secret.
* **Fix:** set `rc = 0` on success, distinct return code for "already enabled", make the caller check the result. Related: S-071 (the seed is regenerated and printed per view).
* **Fix/Status:** **fix implemented (10.12.2026)** - `rc = 0`/`1` in the getter, and the caller pre-empties and checks the buffer, closing the uninitialised-stack-bytes variant too. **Verified on target (10.12.2026)**: sectotp.htm renders the seed unchanged.

### S-037 (low) – lwip_socket_dbg_get_socket() dereferenced unchecked in the stream I/O path [fixed, verified]

* **Code:** `streamio.c:91-92/114-115` plus the same pattern at `responses.c:186`, `web_ssl.c:435`, `ip_dhcpserver.c:1162` - five sites on the hot path of every connection.
* **Status:** **fixed and on-target verified (28.11.2026)** - NULL checks at all five sites (clean -1 on the hot paths, verified-socket flag for the header emission, validated socket before the TLS client task, skipped poke in the DHCP port hack); page delivery through the modified paths unaffected.

### S-039 (low, latent) – strstr() used as the public-extension allowlist [fixed, verified]

* **Code:** `uhttpd.c:564-578` - substring semantics instead of token matching; an empty extension also passed.
* **Status:** **fixed and on-target verified (28.11.2026)** - `ExtIsPublic()` with token-exact matching and sentinels; empty and partial extensions rejected; public extensions served without session, gated pages unchanged.

### S-042 (low) – Lazy lockout expiry: the 60 s login block was only lifted when login.htm was served [fixed, verified]

* **Code:** `web_sid.c` - the expiry ran only inside `WebSidLoginBlockedTime()` (SSI rendering); `Login()` checked the bare flag, so pure login.cgi clients stayed blocked indefinitely.
* **Status:** **fixed and on-target verified (28.11.2026)** - the expiry is evaluated in `WebSidLoginBlocked()` itself; 3 wrong attempts -> 65 s of pure login.cgi POSTs -> `err:0`.

### S-048 (low) – s_puts(NULL) if the SSI variable lookup returns NULL [refuted]

* **Code:** `mod_ssi.c:194-195` (`s_puts(value)` after the handler call), `streamio.c` (unconditional dereference)
* **Status:** **resolved as theoretical** - the registered lookup is the default handler, which returns the variable name and can never return NULL; no custom handler is registered anywhere. For the `<%...%>` path an unknown variable is sent unprocessed, no `s_puts(NULL)`.

### S-054 (low, down from medium) – Interrupt depth is charged to the interrupted task's stack [open, known limitation]

* **Code:** `Sitara_Startup.s:200-254` (the IRQ entry switches to system mode without touching SP, so every C ISR runs on the interrupted task's stack), `tiny-one.ld` (mode stacks never entered)
* **Description:** measured on the shipping build: the 28-byte IRQ trampoline is the only mode-stack use; the FIQ/SVC/ABT/UND stacks are never entered. What remains is the unbounded, unattributed ISR depth on every task stack - bounded in practice by the S-052 switch-time check, which also catches ISR-induced overflow.
* **Status:** open as a documented limitation (owner decision: measured, not escalated).

### S-055 (low, latent) – tal_MISCRingAdd()/Get() truncate the element byte offset to uint16_t [fixed, verified]

* **Code:** `talmisc.c:166/206` - the byte offset was computed in int and truncated to 16 bits; for rings > 64 KB the memcpy lands up to 64 KB outside the buffer. Latent: the project's rings are small; `tal_MISCRingSetup()` validated nothing.
* **Status:** **fixed** - 32-bit offsets plus NULL/zero parameter validation in the setup.

### S-057 (low, latent) – Media-type entry dereferenced before the NULL check [fixed, verified]

* **Code:** `uhttpd.c` - `GetMediaTypeEntry()` can return NULL, but `mt` is dereferenced three times before the check 80 lines later. Not reachable today (the `txt` fallback is in the built-in table); the deregistration path contains additional latent traps (static entries, flag clearing).
* **Fix:** move the NULL check directly after the lookup; keep `MTFLAG_INITIAL` on static entries.
* **Fix/Status:** **fix implemented (10.12.2026)** - all three dereference sites guarded (`mt != NULL`); the old post-block NULL test becomes the reachable 404 path, covering both the latent fallback case and the deregistered-`txt` hazard. **Verified on target (10.12.2026)** (regression): the page set serves unchanged through the guarded dispatcher; the NULL case remains unreachable (the latent rating).

### S-060 (low) – strlen() walks over unterminated network certificate data [fixed, verified]

* **Code:** `elca_client.c:1181` (GetInter reply CRT field) - the 1024-byte field is not guaranteed NUL-terminated and the receive buffer was not zeroed.
* **Status:** **fixed and on-target verified (30.11.2026)** - the RPC receive buffer is zeroed after allocation at both call sites; exercised live in the verified enrollment run (S-059).

### S-069 (low, down from high) – Security-relevant device configuration lives inside the replaceable and served web image [open, hardening]

* **Code:** `etc.c:104` (`ETC_CONFIG_FILE "XFILE:/etc/config.txt"`), `fs.c:249` (document root is the same mount), `webpage/htdocs/etc/config.txt` (ships `TNPES = 1`)
* **Description:** the runtime configuration - including the switch that arms the unauthenticated TNP setup path (S-015) - is part of the uploadable web image and simultaneously inside the served document root, kept from anonymous reads only by the extension exemption. Two residual concerns: content and configuration share one upload artifact (a routine web-content update silently rewrites `config.txt`, including keys the GUI does not expose), and the non-exposure rests on the single layer of the extension list.
* **Fix (hardening):** move the runtime config to `SD0:` (e.g. `SD0:/cfg/config.txt`, outside the served root and the upload artifact, with build defaults as fallback) so web updates carry web content only. The S-015 time window bounds the armed path in the meantime.
* **Status:** open as documented hardening (downgraded high -> low by owner discussion).

### S-078 (low) – WebServer busy-waits at the connection limit [fixed]

* **Code:** `ipweb.c:366-369` - `while (nNumThreads >= _MAX_WEB_CLIENT_TASKS) OS_TimeDly(10);` before `accept()`: slow-loris-style clients that hold connections spin the accept loop and degrade the whole web interface (and burn CPU on the cooperative scheduler).
* **Fix:** block on a semaphore freed by a finishing client task instead of polling.
* **Status:** **fix implemented (12.12.2026) - both pools:** the survey found the identical poll in the TLS accept loop (web_ssl.c) next to the known plain-HTTP one (ipweb.c); both accept tasks block on a counting semaphore now, signalled by each finishing client task at its exit, and the while-hull re-checks the counter (semaphore = wake-up, counter = ground truth). No externally visible delta - stays code-verified per the convention. Pool sizes: the owner's build-config call (`IP_WEB_MAX_HTTP_TASKS`, `IP_WEB_TLS_MAX_HTTP_TASKS`; recommendation HTTP 4, TLS 8 - browsers fetch up to 6 assets in parallel). **Gate test (12.12.2026):** the live pool-gate probe found and closed a wake-up race - the signal fires before the finished task's OS_TaskExit, the woken accept saw the TCB still in use and dropped the queued connection; a one-tick grace in the wake path fixes it (the old 10-tick poll had masked the race for years). Re-test green: a queued request waits while the pool is full and completes promptly after a release (303 in 790 ms). Both pool defines set to 4 by the owner.

### S-079 (low, latent) – ARM critical-section macros do not save the interrupt state (port trap) [open, latent]

* **Code:** `tcts_arm.c:114-130` - `ExitCritical` clears the IRQ/FIQ masks unconditionally instead of restoring the CPSR found by `EnterCritical`: nested critical sections end the outer protection. Latent: no nesting exists in the tree, and the per-task CPSR save confines this to a trap.
* **Fix:** return the saved CPSR from `EnterCritical` and take it as a token in `ExitCritical`.

### S-082 (low, down from medium) – DMA-reported frame length was never bounded against the receive buffer [fixed, verified]

* **Code:** `ethernetif.c` RX path - the length from the DMA-written descriptor was not checked against the 1536-byte slot before the copy. Downgraded medium -> low (latent, hardware-bounded: 11-bit length fields, 2016-byte subsystem cap, sliver reset default); hardening implemented anyway.
* **Status:** **fix implemented and functionally verified (05.12.2026)** - the clamp in `low_level_input` bounds `len` against `ETH_MAX_BUFF_LEN` (the reference-implementation pattern); a full web-image upload through the clamped path behaved unchanged.

### S-086 (low) – IP fragment reassembly enabled with no fragment-count or rate limit [fixed, verified]

* **Code:** `lwipopts.h` - no `IP_REASSEMBLY` tuning (lwIP default on), `MEMP_MEM_MALLOC=1` routes reassembly to the shared heap: crafted non-first fragments pressure the application heap (memory-exhaustion DoS). Non-trivial volume; consequence is a restart rather than a compromise.
* **Fix:** set `IP_REASSEMBLY=0` if fragments are not needed, or bound the reassembly pool explicitly.
* **Fix/Status:** **fix implemented (11.12.2026)** - `IP_REASS_MAX_PBUFS 10` pinned and documented in `lwipopts.h`. Review-correction: the default bound already applied, so this makes the defence explicit and merge-proof rather than tightening it. **Verified on target (11.12.2026)** (regression): normal traffic flows unchanged.

### S-088 (low, dead code) – OS_MQCreate clears the wrong structure size; AddTaskToWaitList ordering [fixed, verified]

* **Code:** `tcts.c:3199-3223` - `memset(pMQ, 0, sizeof(OS_MBOX))` into an `OS_MQ` leaves `pMboxGroup` uninitialized (every post would write through a garbage mailbox); the wait-list marks the idle task before the exemption guard. The message-queue API has no callers outside the RTOS itself (dead code today).
* **Fix:** correct the memset to `sizeof(OS_MQ)` or delete the unused MQ API; move the idle-task guard above the state assignment.
* **Status:** **fixed (11.12.2026) - fix, not delete, per owner decision (11.12.2026; flexPTP heritage):** `OS_MQCreate` clears `sizeof(OS_MQ)` (the wrong `sizeof(OS_MBOX)` left `pMboxGroup` as stale garbage for every `OS_MQPost` to dereference), and `AddTaskToWaitList` exempts the idle task before the state assignment. The wait-list path runs on every task wait. **Verified on target 11.12.2026** (`s-wave4-probe.ps1`): the build boots into the normal task set, and boot plus probe run exercised every task wait through the patched wait-list path - no queue/exception output on the terminal, device fully responsive.

### S-091 (low) – Console command dispatcher has no authentication [accepted]

* **Code:** `main.c` (`term_RxCallback`: h/c/f/r/t/m/v/1, `x` = unconditional reboot)
* **Description:** anyone who can write to the console can reboot the device and read firmware version, memory layout, task names, stack watermarks and IP parameters. Accepted on the physical-access premise - the console is UART-only in this build; the premise is a property of the enclosure, not the code: a board-level exposure or a future VCOM enable turns `x` and `m` into remotely reachable operations without any source change.
* **Status:** **accepted by owner decision (05.12.2026)** - revisit if VCOM is ever enabled in production.

### S-092 (low) – DHCP client wrapper hygiene [fixed, verified]

* **Code:** `ip_dhcp.c:126-142` (iface guard `>` instead of `>=` - an OOB write once a second interface exists), `:98-105/211` (bound callback without NULL test in the registration window), `:273-274` (per-netif DHCP data unchecked), `:359` (the DHCP-disabled build cannot compile). All latent in the one-interface default configuration.
* **Fix:** `>=`, NULL tests, correct the `#else` prototype, size `DhcpInUse` from `ETH_MAX_IFACE`.
* **Fix/Status:** **fix implemented (11.12.2026)** - all four items in `ip_dhcp.c` (the `>=` outlier guard, the callback and `netif_dhcp_data` NULL tests, the `#else` prototype, the `DhcpInUse` sizing). **Verified on target (11.12.2026)**: the module is in the shipped image and every externally exercised path works (the client itself is idle on this static-IP deployment).

### S-093 (low, latent) – Condition-variable emulation relies on undocumented RTOS semantics [open, latent]

* **Code:** `mbedtls_psa_support.c` (`MbedCondWait`/`MbedCondBroadcast`)
* **Description:** the emulation is correct only because the counting semaphore latches a signal raised before the wait - nothing in the file states that requirement; broadcast wakes exactly one waiter (documented assumption: at most one waiter in these use cases).
* **Fix:** state the latching requirement at `MbedCondInit`; assert the single-waiter assumption.

### S-094 (low) – Non-terminated name/location copies leak adjacent statics into HTTP responses [fixed, verified]

* **Code:** `fs.c:408/415` (`Fw1Name`/`Fw2Name` memcpy of exactly 20 bytes into equal-sized arrays), `etc.c` (`Location` memcpy of exactly 16 into `char[16]`), SSI output reads until NUL
* **Description:** both the firmware names (attacker-chosen image header fields) and the NVM location fill their destinations exactly with no terminator; an image whose `DataName` contains no zero byte leaks `.bss` beyond the array into the response. Class sites of the same family: the TNP-init copies (`ip_tnp.c:529-530` - 17-byte reads from the 8-byte name literal and the 16-byte location buffer).
* **Fix:** copy `sizeof(dst) - 1` and terminate, or fixed-width writers at the output sites; fold in the ip_tnp.c call sites.
* **Fix/Status:** **fix implemented (10.12.2026)** - every copy of the class now copies one byte less and terminates: the four upload-path image-name copies and both SD-card read paths (`fs.c`), the NVM location (`etc.c`), and the TNP self-registration copies plus the `Add2List` packet-field copies for name/location/mDNS (`ip_tnp.c` - the latter close the unterminated-LAN-packet variant). The `s_puts` output sites in web_ssi.c are safe by construction now. **Verified on target (10.12.2026)**: a crafted valid image with an unterminated 20-byte DataName renders as exactly 19 characters with clean markup after the fw2-slot upload (probe `s094-crafted-image-probe.ps1`); name/version regression unchanged on both update pages.

### S-134 (low) – Username enumeration via login response timing [fixed, verified]

* **Code:** `web_sid.c` (`WebSidCheckUserPass` - the salted hash is computed only after the username matched a user DB entry), `web_login.c` (the uniform `err:-1` answer)
* **Description:** the login error code does not reveal username existence (existing user with wrong password and unknown user both answer `err:-1`), but the response time does: the hash computation runs only for an existing username (~620 ms measured on the target) and is skipped for an unknown one (~350 ms) - the ~270 ms difference is a remote username oracle, rate-limited by the S-009 per-IP lockout. Latent in the shipped single-admin build (the only username is the hardcoded, publicly documented "admin"); live the moment real multi-user operation starts - the same latent-until-multiuser family as S-065 was. Self-found 12.12.2026 during the fix-phase Q&A, live-probed on the target.
* **Fix:** constant-time path for unknown usernames - compute a hash against a fixed dummy salt when no username matches, so both paths take the hash cost.
* **Fix/Status:** **fix implemented and verified on target (12.12.2026, two iterations)** - the hash cost is now paid on every name match regardless of the login mode (the mode check used to run before the hash, making TOTP users in the normal path as fast as unknown names), and unknown names pay the same cost against a fixed dummy salt; both login paths restructured identically, zero behavior change. The first probe round caught a dispatch-level gap (the login handler's `WebUserIsValid()` early-exit skips the password functions for unknown names) - closed by an exported timing-equalizer call in the invalid-user branch. **Verified with the third build (12.12.2026)**: 877 ms vs. 861 ms average response time over five measurement cycles - 17 ms noise against the pre-fix ~270 ms, with the per-cycle successful logins doubling as the login regression. Re-confirmed on the release build: ~390 ms absolute level (debug: ~870 ms), 14 ms class difference - still converged, so the property is not a debug-build artifact. The S-002 rework must preserve the constant-time property.

### S-143 (low) – No security event log: the dormant RFC 3164 client is the documented A09 answer, activation is a product decision [open]

* **Code:** `ip_syslog.c` (complete dormant UDP syslog client - `IP_SYSL_ServerSet`/`IP_SYSL_Output`/`IP_SYSL_Printf`), `etc.c` (`ETC_IP_SYSLOG` slot), `ip_default.h` (`IP_DEFAULT_OPT_SYSL=1`: compiled in, zero callers)
* **Description:** the device keeps no security event log; the stat pages are diagnostics, not alerting - the A09 gap of the OWASP mapping (section 11.2). The firmware already carries a complete RFC 3164 client (thread-safe, outbound-only, 1 KB static buffer, an etc-config slot for the server address) that never runs: nothing calls `IP_SYSL_ServerSet`, so every output call is a no-op. The client stems from an old bench experiment (`IP_SYSL_Printf` as "printf without a terminal", owner). Remote syslog is the right pattern for a constrained device - off-device evidence, no flash wear, survives device compromise - but plain UDP is readable, forgeable, suppressible and replayable by a LAN attacker, which is documented as a limitation of the design.
* **Recommendation:** activate for products per the design document `s-143-syslog.md` [internal]: boot wiring etc -> `IP_SYSL_ServerSet`; the security event catalog (login success/failure with source IP, lockout trip, permission denial, upload/update start and finish, session-table pressure, the fatal-error policy); a per-message sequence number (server-side gap detection); a periodic heartbeat (absence detection - the observability twin of the S-058 watchdog); a client-side rate limit; the server address admin-gated via the web (`net_set`, never TNP); the server stamps its own receive time (S-034 caveat). TLS syslog (RFC 5425) is the documented production option; UDP stays the bench transport. Precondition closed: the client's latent defects are fixed under S-101 (13.12.2026).
* **Status:** open (13.12.2026, owner decision to document the design; activation is a product decision - see the adoption note in section 10.3).

### S-144 (low) – Incomplete action-CGI requests with a redirect target apply zero defaults (net_set/time_ntp_set/dhcps_set) [open]

* **Code:** `web_cgi.c` `NetSet`, `web_cgi.c` `TimeNTPSet`, `ip_dhcpserver.c` `cgi_dhcps_set` (all three byte-identical in both trees)
* **Description:** the S-138 fix closed the *no-redir* variant of the incomplete-request class (explicit 400 instead of idling to the keep-alive timeout); the *with-redir* variant applies the configuration with zero defaults instead of failing closed. `net_set.cgi` with only a `redir` argument sets the static IP 0.0.0.0, writes the NVM and reboots (the device comes back unreachable); `dhcps_set.cgi` disables the DHCP server and reboots; `time_ntp_set.cgi` wipes the NTP server and refresh to 0. None of the three apply paths validates argument completeness - in contrast to the same family's validating members (time_set requires redir+date+time plus the S-016 format check, time_zone_set uses -1 sentinels, upgrade requires redir_ok+redir_err and no-ops unless buffer is 1 or 2, upload is Error-gated). All three sit behind `PERMISSION_ADMIN` and the production UI posts complete forms, so the gap is an admin-tier footgun, not a privilege escalation. Found while designing the with-redir probe of the 13.12 bench round (audit item 49); the destructive members were deliberately never driven on the bench target.
* **Fix:** mirror the TimeSet pattern - require the action arguments before the apply path (NetSet: `ip=auto` or `ip_addr`+`ip_mask` present; DhcpsSet: `ip_start` present; TimeNTPSet: at least one of `ntp_ip`/`ntp_refresh`/`sync`) and answer the explicit 400 on incomplete requests, like the S-138 else-branch.
* **Status:** open (13.12.2026, booked from the bench round; pre-existing behavior, not an S-138 regression). The validating members' guards are live-verified on the AM335x: time_set and time_zone_set reject redir-only bodies with 400, upgrade with no buffer redirects to redir_err without activating or rebooting (audit item 49).

### S-147 (low) – Guest sessions keep stale identity fields and are attributed to admin [open]

* **Code:** `web_sid.c` - `CreateSID()` never initialises `nUserIndex`/`dPermission`; invalidation clears only `dIPAddr`/`nAccessGranted`
* **Description:** every guest session (the server issues one automatically) reports user index 0 - the administrator - as its identity in the SSI layer and the login logic (TOTP lookup), and a recycled slot can carry the previous user's `dPermission`. The permission gate reads `nAccessGranted`, so the stale fields are not read pre-auth - hence low - but the wrong attribution is live on every login-page render and invites future logic to trust it. (QFN05-010; verified, live in v1.40 and v1.42.)
* **Fix:** set `nUserIndex = -1; dPermission = 0;` in `CreateSID` and both invalidation paths; return NULL/0 from the getters unless `nAccessGranted == 1`.
* **Status:** open (booked 14.12.2026).

### S-151 (low, latent) – Update path: shared static header scratch and unchecked file I/O [open, latent]

* **Code:** `xbin.c:71` (`static XBIN_HEADER Xbin` used by `xbin_Copy` with every `_read`/`_write` result ignored); `fs.c:99-100` (`static XFILE_HEADER Xfile; static XBIN_HEADER Xbin` used by the image name/version getters)
* **Description:** the header scratch is module-global in code that runs from more than one task (status-page renders versus the update CGI), and the unchecked I/O means a partial read leaves header fields uninitialised before they are used as lengths - a non-crafted route into the S-064-class over-read. Needs a fault or a precise task interleave, hence latent. (QFN05-041; verified, live in v1.40 and v1.42.)
* **Fix:** local header variables, check every `_read`/`_write` against the requested size, validate the header before using any length field.
* **Status:** open, latent (booked 14.12.2026).

### S-152 (low) – fsapi._open drive parsing reads past the string and can leave the drive name unterminated [fixed, code-verified - with S-117, 17.12.2026]

* **Code:** `fsapi.c:162-185` - the scan loop tests only for `:` and the buffer bound, never for `'\0'`; `Drive[DriveLen] = 0` is executed only in the colon branch
* **Description:** a colon-less path copies up to 8 bytes past the terminator and exits with `DriveLen == 8` and no terminator, after which `FindFSByDriveName` runs `strcmp` over an unterminated stack buffer. Bounded (<= 8 bytes over-read, the garbage comparison fails) - and it is also what makes the S-148 escape require the volume-qualified form (`SD0:/...`), since relative paths never resolve a volume. (QFN05-043; verified, live in v1.40 and v1.42.)
* **Fix:** stop at `'\0'` (explicit error for colon-less paths), terminate `Drive` in every branch, compare with a fixed maximum volume-name length.
* **Status:** **fixed, code-verified (with S-117, round 11, 17.12.2026)** - fsapi.c breaks at `*name == 0` and sets `Drive[DriveLen] = 0` unconditionally, so an unterminated drive name can no longer reach `FindFSByDriveName()`; the changelog carries the fix under S-117.

### S-153 (low) – NVM persistence: short-read CRC bypass, no locking across the writer tasks, silent failure [open]

* **Code:** `nvm.c:134-163` (`WriteNVM` - unkeyed Adler-32, unchecked `_write`/`f_mkdir`, void return) and `:172-248` (`ReadNVM` - `dCRC32` initialised to 0, recomputed only after the full header check)
* **Description:** a short read leaves `dCRC32` at 0, so a stored header claiming `dCRC32 == 0` passes the integrity test and the 0xFF-filled tail is accepted - a prepared card sets arbitrary network settings for the cost of matching the unkeyed checksum. Several tasks write the record (the ADMIN-tier config CGIs since S-065 and the unauthenticated `TNP_SETUP_SET` of S-015); a torn write on the next boot reverts the whole configuration to defaults, and settings changes silently fail to persist without a card. Same-store cousin of S-145 (user.bin), which stays the credential-side fix. (QFN05-044; verified, live in v1.40 and v1.42.)
* **Fix:** mutex around read-modify-CRC-write (or one writer task), CRC over the exact stored range, reject short reads, return a status so callers can report "not saved".
* **Status:** open (booked 14.12.2026).

### S-154 (low, latent) – IP_DNS_GetHostByName returns a byte-swapped address when the lookup fails [open, latent]

* **Code:** `ip_dns.c:153-173` - `addr` holds the resolver in host order and is overwritten with network order only on success, then unconditionally returned as `ntohl(addr)`
* **Description:** every failure path (no resolver, NXDOMAIN, timeout, unreachable server) returns `ntohl(<resolver>)` instead of 0 - a failure indistinguishable from a successful resolution, connecting to e.g. `10.1.168.192` for resolver `192.168.1.10`. No in-tree caller today (the header declaration is the only reference), hence latent; the blocking `gethostbyname` also has no bounded timeout for future callers. (QFN05-049; verified, live in v1.40 and v1.42.)
* **Fix:** separate variables per byte order, return 0 on every failure path; prefer the callback resolver with a bounded timeout.
* **Status:** open, latent (booked 14.12.2026).

### S-155 (low) – DHCP server lease bookkeeping: unauthenticated pool exhaustion and nonsense lease data [open]

* **Code:** `ip_dhcpserver.c:718-811` (`FindFreeIP` - one pool entry per distinct MAC, no rate limit, 0 when full -> NAK), `:755-761` (remaining lease time without a clamp -> unsigned underflow), `:1215-1219` (DHCP_RELEASE parsed but ignored), option 50 range-checked then discarded, `IP_DHCP_ServerStop()` is a stub
* **Description:** roughly `PoolSize` DISCOVER packets with random client hardware addresses occupy the lease pool (<= 255 entries) and every later client is refused - an unauthenticated availability attack on the device's own DHCP service; the bookkeeping also serves nonsense data (underflowed remaining times, ignored releases). (QFN05-052; verified, live in v1.40 and v1.42.)
* **Fix:** rate-limit or authenticate lease-affecting messages, clamp the remaining time, honour DHCP_RELEASE, return a status from `IP_DHCP_ServerStop()`.
* **Status:** open (booked 14.12.2026).

### S-156 (low) – Interface glue hygiene: atoh() maps unparsable input to 255.255.255.255, IP_IF_Stop() never stops, hostnames stored by pointer [open]

* **Code:** `ipstack.c:407-412` (`atoh` = `ntohl(inet_addr(...))`, no status - `INADDR_NONE` becomes the broadcast address), `:737-745` (`IP_IF_Stop` calls `netif_set_down` only, never removes the netif, returns -1 on every path), `:794-800` (`IP_IF_HostnameSet` stores the caller's pointer)
* **Description:** a mistyped gateway/mask/DNS/NTP address in `net_set.cgi`, the DHCP pool start or any `[NETWORK]` key of `config.txt` silently becomes 255.255.255.255 - a self-DoS, and for the NTP destination a clock handed to the whole segment (the S-034 primitive without any attacker). `IP_IF_Stop` is a non-functional lifecycle API (no caller today); the hostname pointer is safe with the current file-static caller but the contract is undocumented. The interface arrays are read and written across contexts without a lock (S-153 family). (QFN05-057; verified, live in v1.40 and v1.42.)
* **Fix:** `inet_pton` with an explicit status so parsers can reject bad input; implement or delete `IP_IF_Stop`; copy hostnames; document the cross-context rules.
* **Status:** open (booked 14.12.2026).

### S-157 (low) – CPSW multicast filter failures are swallowed; gigabit link is reported as "no link" [open]

* **Code:** `ethernetif.c:1114-1126` (`igmp_mac_filter` discards the filter results and returns `ERR_OK` unconditionally), `:1063-1089` (every leave rebuilds the whole 1024-entry ALE table), `:913-917` (the 1000 Mbps branch of `cpsw_GetLinkStatus` never assigns `LinkStatus`), `:1168`/`:1194` (`netif->flags` assigned twice)
* **Description:** ALE exhaustion or a failed write makes group joins fail silently - the device stops receiving its own multicast with no diagnostic and no retry; a leave storm is an O(1024) rebuild per event in the tcpip context with a filter-empty window; a gigabit-capable PHY partner yields a permanently down interface on this 10/100 MAC (latent hardware hazard). (QFN05-061; verified, live in v1.40 and v1.42.)
* **Fix:** propagate `ERR_MEM` on filter failure so lwIP can react, delete only the affected ALE entry on leave, assign `LinkStatus` in the gigabit branch, drop the redundant flags assignment.
* **Status:** open (booked 14.12.2026).

### S-158 (low) – The COM RX-readiness semaphore is deleted and re-created while the UART ISR signals the same object [open]

* **Code:** `talcom.c:486-487` (`tal_COMClearOverflow`) and `:546-547` (`tal_COMOpen`): `OS_SemaDelete(&pDCB->RxRdySema); OS_SemaCreate(...)` as a "reset the counter" idiom; producer `talcpu_com.c:99` (`OS_SemaSignalFromInt` per received byte); the DCB mutex excludes tasks, not the ISR
* **Description:** a byte landing in the delete/create window is lost (the terminal notices only after its 100 ms poll - the 16-byte RX ring makes overruns ordinary events); in the re-init interleaving a waiter can be left on a kernel list whose semaphore owner is gone. Bounded by `OS_SemaDelete` semantics (waiters are drained and marked, nothing is freed, no poisoning) - not a use-after-free. (QFN05-069; verified, live in v1.40 and v1.42.)
* **Fix:** do not recycle a live kernel object - add a flush/counter-reset primitive, take the producer down around the pair, or derive readiness from the already IRQ-protected ring use-count.
* **Status:** open (booked 14.12.2026).

### S-161 (low) – ELCA reply boundary: CRTLen == CRT_SIZE leaves CRTData unterminated; the receive buffer is never cleared [open - receive buffer now zeroed (S-060), CRT boundary open]

* **Code:** `elca_client.c:1175-1176` (`if (CRTLen > CRT_SIZE) GOTO_END(-1); memcpy(CRTData, ..., CRTLen);` - the `>` admits exactly-1024 with no terminator), `:1053`/`:1221` (`pRxMsg = xmalloc(...)` with no `memset` - only `pTxMsg` is cleared)
* **Description:** an exactly-sized enrolment reply fills `CRTData` without a NUL, so `cert_ELCACallback`'s `strlen` (cert.c:234) walks into the adjacent static `InterData` and writes the intermediate twice into `chain.crt` (content corruption); a header-sized reply leaves the uninitialised pool heap in `CRTLen`/`CRT` and can persist it to the chain file. Both need a peer answering the enrolment RPC (S-059 covers the unauthenticated reply), hence low. (QFN05-080; verified, live in v1.40 and v1.42.)
* **Fix:** `>= CRT_SIZE` (or copy `CRT_SIZE - 1` and terminate), `memset` the receive buffer before `recvfrom`, validate `Header.Len` against the received byte count.
* **Status:** open (partially addressed) - the receive buffer is zeroed before both `recvfrom` calls since the S-060 fix (elca_client.c, 17.12.2026), so the uninitialised-pool variant is closed; the `CRTLen > CRT_SIZE` boundary at elca_client.c:1222 still admits an exactly-sized, unterminated chain and stays open.

### S-164 (low) – The keep-alive loop reset discards pipelined request bytes instead of rewinding to the request boundary [open]

* **Code:** `uhttp/src/uhttpd.c:649-661` in the v1.40 baseline (`:806-818` in v1.42, unchanged): between keep-alive iterations the handler zeroes `sp->strm_ipos`/`sp->strm_ilen`/`strm_ibuf[0]` under the in-source comment that it "cannot be said [to be] the right solution"; the fields are the only record of valid data in `strm_ibuf` (`os/tcts/streamio.c:181-224`).
* **Description:** a client that pipelines the next request behind the current one in the same segment loses those bytes when the iteration ends - the outcome is a dropped or half-read request (malfunction, not a privilege decision on the wrong resource; the request gate is re-run per iteration). The counter-piece of S-102 (there: loop state not reset; here: stream state over-reset). (QFN06-011; verified in the v1.40 baseline and the current tree, live in v1.40 and v1.42.)
* **Fix:** keep the unconsumed tail inside the stream abstraction (memmove to the front, then set the fields) and expose a rewind primitive instead of zeroing.
* **Status:** open (booked 16.12.2026).

### S-165 (low) – Certificate material is read behind a silent size gate that `cert_Check()` cannot see [open]

* **Code:** `common/src/cert.c:134`/`:148` (`if (Length < sizeof(...))` - files of 2048 bytes or more are skipped silently), `:168-196` (`cert_Check()` tests only existence). Unchanged in v1.42.
* **Description:** an empty or oversized `SD0:/certs/device.key`/`chain.crt` leaves the unit without key material while `cert_Check()` reports "present": TLS stays dead and the Elca re-enrolment starts instead. The fail-open half is closed by the S-028 fix (`gWebsTlsOk`); the residual is the diagnostic gap and the silent `>= 2048` skip (2048 bytes is a tight budget for a leaf + intermediate PEM chain). Sibling of the unchecked-read defect S-149 in the same function. (QFN06-036 plus the 025 residue; verified in the v1.40 baseline and the current tree, live in v1.40 and v1.42; booked low - report: medium - the exploitable consequence is contained by the S-028 gate in v1.42.)
* **Fix:** report the skip, have `cert_Check()` test content, treat the oversized case like the missing-file case.
* **Status:** open (booked 16.12.2026).

### S-167 (low) – The SD card-detect input is initialised with its output driver enabled [open, consequence pending V-19]

* **Code:** `tal_b3/board/b3/src/fatfs_diskio.c:139-159` - `InitCardDetect` sets `HWREG(SOC_GPIO_0_REGS + GPIO_OE) |= (1<<6)` under the comment "configured as an output", while the same pin is read through `GPIO_DATAIN` at `:165-177` as the presence callback of the whole mount/unmount state machine. Unchanged in v1.42.
* **Description:** the card-detect pin is configured as a GPIO output while the driver reads it as the presence input - either removal is never detected (and writes to a removed card are then reported as successful), or detection works only by accident of the pad/pull configuration; the comment contradicts the read. Electrical behaviour unresolved statically (measurement item V-19; gates the removal half of S-166). (QFN06-046; verified in the v1.40 baseline and the current tree, live in v1.40 and v1.42.)
* **Fix:** clear the OE bit for the detect pin, correct the comment, verify removal detection on target.
* **Status:** open (booked 16.12.2026).

### S-168 (low) – The UART receive-overflow flag is written with the value that means "no overflow" [open]

* **Code:** `tal_b3/cpu/ti/am335x/src/talcpu_com.c:100-105` (ISR overflow branch: `pDCB->bRxOverflow = TAL_OK;`), test at `:92`, `TAL_OK = 0 = TAL_FALSE` (`taltypes.h:51`/`:101-102`). Unchanged in v1.42.
* **Description:** the overflow branch clears the flag it intends to set - a full 16-byte RX ring drops console input with no report, `GetRxData()` can never return the overflow codes, and the recovery in `TermTask` plus `tal_COMClearOverflow()` are unreachable dead code; every other interrupt identity (overrun, framing, parity, break) falls into a do-nothing default branch. (QFN06-070; verified in the v1.40 baseline and the current tree, live in v1.40 and v1.42.)
* **Fix:** dedicated boolean (`TAL_TRUE`) for the overflow flag; service/clear the UART error statuses.
* **Status:** open (booked 16.12.2026).

### S-171 (low, latent trigger) – An interrupt nobody claims is re-armed instead of stopped [open, latent]

* **Code (project-side caller contract; the vendor file `StarterWare/system_config/armv7a/am335x/interrupt.c` is read for context only, per test-plan section 6.2):** `interrupt.c:95-99` (`IntDefaultHandler` returns without touching the source, while `IntUnRegister`'s comment promises an infinite loop), `:280-285` (`IntSpurIrqFlagGet` exists, nothing calls it), `talcpu.c:1299-1300` (`CPU_IRQHandler` writes `INTC_CONTROL = 1` unconditionally). Unchanged in v1.42.
* **Description:** a source enabled at the AINTC without a working handler - or the interrupt `cpu_COMClose()` switches on (S-128/S-129 family) - becomes a self-sustaining storm: nothing is acknowledged, the dispatcher re-arms unconditionally and never consults the spurious flag. No in-tree trigger today (the closest, a closed COM port, is latent per S-128); the comment-versus-behaviour mismatch makes it a trap for future enablement. (QFN06-076; verified in the v1.40 baseline and the current tree, live in v1.40 and v1.42.)
* **Fix:** consult the spurious flag, stop re-arming on the default handler, fix the comment.
* **Status:** open, latent (booked 16.12.2026).

---

## 5. Info Findings

### S-020 (info) – DHCP option handling [fixed]

* The ClientID copy (`ip_dhcpserver.c:921`) copied `Len` instead of `CopySize` - a latent buffer bug, **fixed (24.11.2026)** together with S-019. The original "option parsing is memory-safe" verdict was wrong: the option loop ignored the remaining length (see S-026, fixed and verified). `DHCP_RELEASE` is not implemented ("must be tested with a PC").

### S-022 (info) – Reset user name echo via innerHTML in login.htm [fixed, verified]

* `webpage/htdocs/login.htm:264` - `document.getElementById("tr3_user").innerHTML = ResetUser;` Theoretical self-XSS only: the echo happens for existing user names, which cannot contain HTML special characters, and there is no URL-parameter prefill. No reflected-XSS vector. Recommendation (optional): `textContent` instead of `innerHTML`.
* **Status:** **fix implemented (12.12.2026)** - `textContent` instead of `innerHTML` for the `tr3_user` echo (login.htm, S-022 marker in place); the theoretical self-XSS residual is gone. Code-verified; on-target note: the served SD web image still carries the old page (a firmware flash does not update the served image, S-069) - the check rides with the next web-image update. **Verified on target (12.12.2026, evening):** the owner updated the served web image - the page now carries the `textContent` line.

### S-032 (info) – TNP discovery response discloses device data [open]

* `ip_tnp.c` (`SendResponse()` broadcast): any LAN host receives MAC, IP configuration, device name, mDNS name and firmware version from an unauthenticated discovery request. Mostly by design (TNE tooling), but it is also the recon source that makes the MAC "gate" of S-015 worthless and feeds version disclosure. Fix option: restrict the response to a setup window, or accept as documented behaviour.

### S-049 (info) – IRQ-off window scales with the free-list length [open]

* `MEMFree` walks the whole free list with interrupts disabled (address-ordered coalesce search, O(n)); with heavy fragmentation the IRQ-off window grows linearly. No hard real-time requirements on this system - design note.

### S-050 (info) – tal_MEMInfoGet clears the peak watermark on read [open]

* `tal_MEMClrUsedRawMemoryMax` runs inside the getter: read-clears-peak. A GUI memory page that is polled never shows true lifetime maxima (confirmed live: a second stat_mem call immediately showed lower peaks). Surprising side effect, cosmetic.

### S-051 (info) – realloc(p, 0) / xrealloc(p, 0) leak p [open]

* Freeing on a zero-size request instead of returning the block is a documented behaviour difference to some libc variants - harmless at the current call sites, noted as API hygiene.

### Compact info / hygiene entries

| ID | Status | Description |
|----|--------|-------------|
| S-010 | open | Sessions are bound to the source IP, only 8 slots: clients behind a shared IP displace each other. `WebSidCreateCookie()` runs on every failed SID check and reuses the entry of that source IP, so a single cookie-less request from the same IP logs the logged-in client out. Qualification: the reuse protects only against *single-source* flooding - an attacker holding >= 8 source IPs can still occupy every slot and lock out all new sessions, including the admin. |
| S-012 | fixed (removed) | `api_test.c` bearer token hardcoded as `"password"`. The file was never part of the build and was removed entirely (owner decision 09.12.2026, **executed and verified 12.12.2026** - zero hits under the tree); no real `APICheckBearer` exists anywhere in the tree - the linked implementation is the weak stub (see S-040). |
| S-013 | accepted | `device.key` and `etc/user.bin` unencrypted on the SD card (documented; physical-premise category, same as S-091). |
| S-095 | fixed (verified 12.12.2026) | Error pages declared a Content-Length one byte short (`responses.c`) - harmless today because error responses force connection close; would have desynchronized a keep-alive response. **Fixed:** the length is computed from the rendered output (`strlen(body) - 2 + 2*strlen(text)`); **verified on target**: a bogus-method 501 declares `Content-Length: 108` and serves exactly 108 body bytes (the old expression would have declared 107). |
| S-096 | latent | `HttpDecodeBase64` indexes its 96-entry table with `(int)*sp - 32`; on ARM `char` is unsigned, so bytes 0x80-0xFF read up to 128 bytes past the table - the only caller's validator (`mod_auth_basic`) is never registered. |
| S-097 | fixed (verified 12.12.2026) | HTTP version parse evaluated `buf[5]`/`buf[6]` after a bare `HTTP/` unconditionally - the version nibble came from uninitialized heap; bogus keep-alive decisions, no memory corruption. **Fixed:** a bare "HTTP/" is treated as HTTP/0.9 now (uhttpd.c); well-formed requests keep their exact previous parse. **Verified** (`s-wave5-probe.ps1`): the bare-"HTTP/" request answers with a sane 307, the HTTP/1.1 control identically. |
| S-098 | fixed (12.12.2026) | `HttpRegisterCgiFunction(NULL)` on an unregistered URI registered a NULL handler instead of reporting an error - API trap, latent in this build. **Fixed:** a NULL handler for an unregistered URI is rejected (mod_cgi_func.c); NULL stays valid as the remove-request for existing registrations. |
| S-099 | fixed (verified 12.12.2026, by S-065) | `HttpCgiFunctionHandler` returns success when no CGI function matched - `cgi-bin/<unknown>.cgi` yields an empty 200 instead of a 404, hiding misregistrations. **Closed by S-065:** the central deny-by-default dispatcher answers unregistered CGI names with 303 -> /403.htm before the no-match success path can produce the empty 200 - verified live in the S-065 three-user probe (unregistered names denied for every session including admin). **Re-asserted** (`s-wave5-probe.ps1`): anonymous 303 -> /login.htm (authenticate first), logged-in 303 -> /403.htm - both deny routes live. |
| S-100 | fixed (12.12.2026) | `HttpRegisterRedir` frees the old target before the `xstrdup` of the new one - allocation failure leaves a NULL `loc_redir` linked into the list. **Fixed:** the override path swaps only after the copy succeeded; the old target survives allocation failures (mod_redir.c). |
| S-101 | fixed (13.12.2026) | `ip_syslog.c` formatted with unclamped `vsnprintf` returns and `IP_SYSL_Output` could never report success - latent, neither formatting entry point had callers. Same shape as S-090. **Fixed:** the caller-supplied tag is clamped (its would-be length could push the pointer arithmetic past the buffer and underflow the final `vsnprintf` size - the negative-size write of QFN01-053), the send lengths are clamped in both paths (read-side OOB into the UDP frame), embedded control characters are scrubbed before the send (log-injection guard), and `IP_SYSL_Output` returns 0 on success. Code-verified - the client stays dormant until the S-143 activation; the file is byte-identical in both trees now. |
| S-102 | open (latent) | Keep-alive loop state (`err`, `nMustRedir`, `nSIDEntry`, `pCookie`) is not reset between iterations and `pCookie` stays dangling after `xfree` - unreachable today because every redirect path forces connection close. |
| S-103 | fixed (verified 12.12.2026) | `ChangePass` silently does nothing when `redir` is absent and passes NULL `pOldPass`/`pNewPass` into `WebSidSetNewPass` (the callee checks - robustness issue, not a crash). **Fixed:** an incomplete change-pass request is answered with a 400 error page (web_login.c). **Verified:** the no-redir request answers with the explicit 400. |
| S-104 | open | Reset-code comparison aliases source and destination buffer (same buffer in and out; the size happens to be safe, the pattern is fragile) and `strcasecmp` is not constant-time. |
| S-105 | fixed (removed, 12.12.2026) | `tiny-one.emProject` referenced two include paths absent from the tree (`../common/library/tlsf/v246/src`, `../usbd_vcom/inc`) - build hygiene, no security impact. **Removed by the owner and verified (12.12.2026, zero hits).** |
| S-106 | open | `MEM_SIZE` is a dead knob (`MEM_CUSTOM_ALLOCATOR=1` routes `mem_malloc` to the application pool); the header's own tuning notes still point at it. |
| S-107 | fixed (12.12.2026) | Allocator debug flags were armed (`MEM_DEBUG`/`MEMP_DEBUG` ON, gated only by the commented-out `LWIP_DEBUG`) - one uncomment away from allocator traffic on the serial console. **Fixed:** both flags are `LWIP_DBG_OFF` now (lwipopts.h). **Extended (owner review 12.12.2026):** the debug type mask `LWIP_DBG_TYPES_ON` is closed as well - the whole debug block is deny-by-default at every layer. |
| S-108 | fixed (12.12.2026) | Commented-out cleartext password prints sat inside the live password-change handler (`web_login.c`) - debug scaffolding that survived into the shipped tree; uncommenting leaked both passwords to the console. **Fixed:** both commented argument dumps deleted (the ChangePass password print and the identical Logout scaffolding), grep-clean. |
| S-109 | open | `ini_read` treats a driver read error as data - an uninitialized stack byte is stored and stale bytes fill the buffer with a success-looking count (bounded, no overflow). |
| S-110 | open | `etc_Init` parses `system.shortname`/`longname` into statics that no getter ever returns (the getters return `PROJECT_NAME` constants) - dead-but-live-looking code that misleads later audits. |
| S-111 | open (latent) | The TLS check in the response-header path dereferences `lwip_socket_dbg_get_socket()`/`sock->conn` unchecked (`responses.c:183-190`) - latent, no send-after-close path exists in this build; same unchecked callee as S-037 (the fixed stream-I/O instance). |
| S-119 | fixed (verified 12.12.2026) | TOTP secret was 10 bytes = 80 bits; RFC 4226 requires at least 160 bits (`web_user.c`, `CreateTOTP`) - the only gap in the positive TOTP implementation note. **Fixed:** `TOTP_SIZE` 10 -> 20 with the base32 guard and caller buffer adjusted (32 characters); the user.bin size/version header rejects existing files by design - one-time re-init. Phone compatibility (owner question, OTP Auth app): 160-bit secrets are the RFC 6238 standard case, any compliant app enrolls them. **Verified on target:** the enrolment serves an exactly 32-character secret (live-measured), and the owner scanned the QR with OTP Auth and logged in with a generated code - the full chain is live-proven. |
| S-120 | fixed (verified 12.12.2026) | `CreateSID()` keeps its nonce buffer in a function-`static` shared by all web client tasks (`web_sid.c`) - concurrent logins race on the buffer (S-047 class). **Fixed:** the nonce buffer is a per-call stack array now. **Verified:** login err:0 through the stack-nonce path. |
| S-121 | fixed | `Logout` writes the clearing cookie as the literal `"sid=0; HttpOnly; Path=/"` without the `SameSite=Lax` that `WebSidCreateCookie()` sets - one constructor for both, please. **Fixed (10.12.2026, with S-113):** the logout clearing cookie uses the shared `WebSidCookieAttr()` constructor - `SameSite=Lax` and `Secure` on TLS included. Verified on target: the logout 303 carries the full attribute set and the old session is dead afterwards. |
| S-122 | open (latent) | `mod_auth_basic.c` is not wired into this build (`HttpRegisterAuthBasic()` never called) - if it is ever enabled: `xstrdup(req_realm)` leaks per rejected request and the credential comparison is a plain `strcmp`. |
| S-123 | fixed (12.12.2026) | `Rfc1123TimeString()` indexes `wkdays[tm->tm_wday]`/`months[tm->tm_mon]` without range checks and returns a file-`static` buffer shared by every connection task (S-047 class). **Fixed:** range-checked indices with a defined fallback (rfctime.c); the static return buffer stays by design - on the cooperative scheduler every caller uses it before any yield (documented at the site, S-047 family). |
| S-124 | fixed (verified 12.12.2026) | `parse_digits()` has no digit limit - `*val *= 10` overflows `int` (UB) on a long digit run; sees attacker data via the request's `If-Modified-Since` header - garbage `time_t` into `mktime()`, attacker-influenced mtime comparison, no memory corruption. **Fixed:** the digit run is capped at nine digits (rfctime.c, in-build tcts variant; the os/win twin stays out-of-build). **Verified:** the digit-flood header answers with a regular 200. |
| S-125 | fixed (verified 12.12.2026) | `IP_IF_MACGet()` is the only interface getter without a `pNetIf[iface] != NULL` test; callers include the status page and TNP. **Fixed:** the NULL test with a zero-fill fallback, matching the sibling getters (ipstack.c). **Verified:** the MAC SSI renders (90:59:AF:5B:08:31). |
| S-126 | open (latent) | `htoa()` leaves the `ip_addr_t` `type` field uninitialised (`ipstack.c:422-429`) - harmless while IPv6 is off, 16 bytes of uninitialised stack into the caller's buffer once enabled. |
| S-127 | open | `fatfs_seek()` ignores the `f_lseek()` result, returns the *requested* position and casts a possibly negative offset to `DWORD` (`fs_fatfs.c:281-304`); `MemoryCardRemoved()` unmounts while files may still be open (physical access). |
| S-128 | open | `cpu_COMClose()` comments "Disable the IRQ" and then calls `IntSystemEnable()` (`talcpu_com.c:434-435`) - closing a serial port leaves the UART interrupt enabled in the AINTC. |
| S-129 | open | UART IRQ handlers pass `DCBArray[]` straight to `IRQHandler()` without a NULL check (`talcpu_com.c:154-166`) - window between the AINTC enable in `cpu_COMOpen()` and the `DCBArray` store. |
| S-130 | open | `tal_COMSendBlock()` byte-fallback waits `while (0 == tal_MISCRingGetFreeCount(...))` **while holding TxSema**, unbounded (`talcom.c:706-749`) - a stalled transmitter blocks every logging task; `tal_COMSendString()` passes `strlen` through as a `uint16_t` length. Extends the S-090 side note. |
| S-131 | open | `OS_TaskChangePriority()` changes `RunningTask->nPrio` without re-linking into the priority-ordered ReadyList (effective only on next enqueue); `TaskListRemove()` dereferences `pTaskList` before its NULL test and examines the head node's links instead of the removed node (`tcts.c:1552-1559`, `:568-597`). |
| S-132 | open | `tal_BoardGetMACAddress()` always returns `TAL_ERROR` (the local `Error` is never set to `TAL_OK`) - no caller can detect failure; with `USE_IP_DEFAULT_MAC_ADDR` every unit silently gets the compiled-in default MAC (`talboard.c:263-286`). |
| S-133 | open | `tal_LEDSet()`/`tal_LEDClear()` update `LedStatus[]` for channels the board `#if`s have no hardware behind - harmless, recorded for completeness. |

### S-172 (info) – No memory protection anywhere: flat 1:1 MMU, all domains manager, no execute-never [open, informational]

* **Code:** `prj/Sitara_Startup.s:126-159` - flat one-to-one translation table (`libarm_mmu_flat_initialise_level_1_table`), all sixteen domains set to manager (`0xFFFFFFFF` to `c3`), SDRAM write-back cacheable, no execute-never section, alignment checking off. The startup file is byte-identical between the v1.40 baseline and the v1.42 tree.
* **Description:** there is no containment layer between a memory-corruption primitive and code, other tasks' registers or peripheral registers - any write finding in this registry runs to its architectural maximum. This is the missing premise behind the "not claimed as code execution" stance of the review series (it removes the argument, not the exploit), and it is what makes S-058's terminal halt the end of every memory-safety finding. Recorded as info: an architectural property of the example, not itself a defect. (QFN06-079; verified in the v1.40 baseline and the current tree.)
* **Fix (direction):** per-domain access control with at least supervisor/user separation and execute-never for data regions - a platform project, out of scope for a review finding.
* **Status:** open, informational (booked 16.12.2026).

---

## 6. Positive Findings

* TLS configuration excellent (testssl.sh 96/A+; TLS 1.2+1.3, ECDSA P-256, forward secrecy)
* Security headers complete (HSTS, CSP, XFO, XCTO, Referrer-/Permissions-Policy); HTTP(80) redirects to HTTPS - **correction:** sending `max-age=0` on the cleartext port actively clears the browser's HSTS state (downgrade enabler); the header should be omitted on cleartext instead (see S-113)
* Session cookie: `HttpOnly; SameSite=Lax`; SID entropy from the hardware TRNG; 3-minute timeout; IP binding
* Login lockout present (3 attempts / 60 s) and effective in the reset2 brute-force path
* TOTP: HMAC-SHA1, 30 s window with -30 s tolerance, disabling only with the password - **qualified:** the 10-byte secret was 80 bits, below the RFC 4226 minimum of 160 bits; **lifted with S-119 (12.12.2026)** - the secret is 160 bits now
* `UriUnescape` neutralizes path traversal (`..`); multipart upload with buffer limits (error instead of overflow)
* Header parsing with a fixed limit - overlong header lines are truncated instead of overflowing
* CGI handlers (NetSet, TimeSet, TimezoneSet, TimeNTPSet) consistently check `PERMISSION_ADMIN` before settings are written; otherwise 303 to /403.htm
* SNTP server: fixed packet size, no processing of payload data - no parser attack surface
* TNP/UDP: packet length, magic, size and version are checked before the handler runs
* Web GUI: no `document.cookie` access (HttpOnly SID stays invisible to JS), no `eval`/`document.write`, no URL parameter processing; all state-changing actions are POSTs - CSRF covered by POST-only plus `SameSite=Lax`
* Session table: slots are bound to the client IP and reused, so single-source anonymous flooding cannot trivially exhaust the 8 slots - **qualified:** the protection does not hold against >= 8 distinct source IPs (see S-010)
* Upload buffers are bounds-checked; the DHCP lease pool is clamped and kept inside the /24
* The user database format was designed with integrity and version fields from the start (`dCRC32`, `dSizeVersion`): a foreign or old-format file is rejected by the size/version header (the S-119 one-time re-init worked exactly as designed), and the S-145 fix was a one-branch wiring correction - the format itself needed no change
* One consistent fatal-error pattern everywhere (S-052/S-056: debug halt for the debugger, release reset, no print in either build) - the allocator canary (S-044) slotted into it without a new reaction mechanism, and the item-53 design rule keeps such checks independent of compile-away macros
* The concluding verification pass (09.12.2026) confirmed every fix present in the shipped tree, with no regression - including the JSON body bound, the ELCA binding and chain pinning, the allocator hardening, the stack check on every context switch, the DHCP option bounds and the RX frame clamp

---

## 7. Remaining Work

The fix backlog derived from this report, in owner-confirmed priority order (references point to the entries above; design documents live under `reviews/`):

1. **Triage of the untriaged round (S-112…S-133).** The first-reading candidates are done and verified: **S-115** (unauthenticated TNP stored XSS) and **S-116** (mount-side FAT offsets) were implemented and on-target verified on 10.12.2026 with the probes `s115-tnp-xss-probe.ps1` and `s116-evil-fat-probe.ps1`. The remaining untriaged rows are the low/info hygiene tail.
2. **Small verified-fix candidates:** the backlog of this section is now implemented and verified - S-077 (Content-Length ceiling with 413) and S-094 (terminating copies incl. the ip_tnp.c call sites) were implemented and on-target verified on 10.12.2026 with the probes `s077-body-cap-probe.ps1`, `s094-name-termination-probe.ps1` and `s094-crafted-image-probe.ps1` (the latter uploaded a crafted image with an unterminated DataName to the empty fw2 slot - it renders as exactly 19 characters and will be wiped with the planned SD cleanup). (Earlier on 10.12.2026: S-076, S-113, the S-121 ride-along and S-114 were implemented and on-target verified - S-114's live demonstration escalated its impact to a device-wide freeze. The four-fix bundle S-066, S-067, S-074 and S-090 was implemented in the same build and fully on-target verified with the probes `s-bundle-smallfixes-probe.ps1` and `s090-clamp-probe.ps1`; S-074 carries an accepted residual - the authenticated absolute https:// open redirect, durable fix = page table - and S-014 is closed with it on 11.12.2026: the surviving absolute-https shape is the shared S-074 residual, tracked there.) (11.12.2026, wave 4 "quick wins": S-040 deny-by-default API stub, S-023 certificate-field escaping via the S-073 encoder, S-088 MQ create + wait-list ordering - fix, not delete, per owner: flexPTP heritage, S-083 TX-path package - ISR spin, ALE sign-checks, chain bound, claim-and-fill masking, and the S-072 nonce machinery deletion per owner decision; implemented and on-target verified on 11.12.2026 via `s-wave4-probe.ps1` - S-072/S-083/S-088 on-target verified, S-040 and S-023 remain code-verified with no live attack path.)
3. **Design work packages:** S-065 (central per-CGI permission table - implemented 12.12.2026 as tier-carrying registration lists plus a central dispatcher check with deny-by-default; on-target verified 12.12.2026 with the three-user matrix guest/user1/admin), S-071 (TOTP enrolment - implemented 11.12.2026 as a state machine, on-target verified the same day - probe plus the owner's authenticator enrolment - and re-exercised 12.12.2026 by the S-119 160-bit end-to-end pass; the S-072 login nonce machinery was deleted on 11.12.2026, owner decision), S-081 (RX re-arm - fix direction refuted on target after two failed attempts, re-booked as accepted residual, owner decision 11.12.2026), S-084/S-085 (ISN hook, `LWIP_RAND` -> PSA RNG), S-089 (iperf gating - build flag added 12.12.2026; robustness items remain), S-058 (watchdog + exception-handler reset, release-only work package per owner decision - postponed to the end of the fix phase, owner decision 11.12.2026). The output encoder S-073 was implemented on 10.12.2026 (its verification state is in the rollup).
4. **Owner-sequenced production items (last, after the Cortex-M platform work):** S-002 (production reset algorithm - design ready in `s-002.md`; the S-134 constant-time login path was fixed 12.12.2026 - this rework must preserve it), S-041 (tamper-safe INIT mode - **CLOSED 16.12.2026, fixed and on-target verified on the AM335x** (owner decision option A, registry item 77): the console-PIN gate is complete, byte-identical in both trees, the MCX confirm pass runs when the board is back; measure E - the `nvm.bin`-present "tamper suspected" message - stays deferred, `s-041.md` section 13), S-044 (talmem canaries - **verified on the AM335x 13.12.2026**, audit item 52: implemented after the completed bring-up per the 12.12 decision, byte-identical in both trees; the verification passed soak 440/440 + pool delta 0, the new baselines and the console corruption proof with the fatal halt live; the release reset check is verified 13.12.2026 - audit item 54, immediate reset on the Release build; the MCX round is verified 13.12.2026 - audit item 55: 'y' proof, soak 440/440 + pool delta 0, new MCX baselines - and the MCX release reset check is verified too, audit item 56; **S-044 is fully closed: both targets, both build variants, the complete plan section 9**).
5. **MCX port review follow-ups:** S-135 and S-136 are fixed and MCX-verified (the S-094 image-name NUL termination applied to the deliberately diverged MCX fs.c; the web-image entry points hard-locked with explicit errors per owner decision Option A - no misleading success, and no boot degradation via a leftover web1.bin). Alongside them: S-139 (MCX ethernetif data_tmp - fixed 12.12.2026 as the owner's cleaner variant, static buffer plus clamp; code-verified, rides with the next rebuild). From the same port-review round, fixed and MCX-verified: S-137 (the stack undersizing that caused the bring-up crash - TLS client 6144, RX 3072) and S-138 (the no-redir action-CGI family, nine explicit 400 branches in both trees; the AM335x bench re-verification ran 13.12.2026 - S-138 live 14/14, the tier-4 redirect-target asserts added to the s065 probe, wave 5 re-verified 6/6, audit item 49). From the same-day follow-ups: S-140 (the S-118-class SD transfer wait in the MCX SDK host, bounded to 5000 ms, fixed and MCX-verified). From the Release smoke round: S-141 and S-142 (shared-code web_sid.c session-model findings) - S-142 is fixed (priority eviction in FindSIDEntry, code in both trees, MCX live regression 10/10 no-false-eviction on 12.12.2026; an AM335x ride-along is possible with the next rebuild), S-141 is accepted as a documented limitation (kick-not-share is the defensive choice inside the per-IP model). The port review itself is documented in `mcx-port-review.md`.
6. **Documented mechanisms with pending hardening:** S-015 (TNP time window - fix direction confirmed; currently accepted as the documented recovery mechanism), S-062 (RNG failure handling - deferred, origin clarification pending), S-069 (runtime config outside the web image - open hardening). (S-034, the SNTP origin check, is closed and verified with wave 3.)
7. **Hygiene decisions pending:** removal of `api_test.c` (closes S-012; S-040 is already closed by the deny-by-default stub), device password change, SD-card wipe, and the GitHub staging set - a filtered export directory outside the working tree, assembled together with the v1.43 release after the fix phase completes: public go the report and the port review (`mcx-port-review.md`), plus since 12.12.2026 the two S-002 design docs (`s-002.md`, `s-002-psk-reset.md`) - the findings registry stays **internal** (owner decision 19.12.2026, aligned with `doc/reviews/readme.md`; the older GitHub snapshot is not republished) - the deferral story is part of the public record and section 10 references both as the product-builder path (owner decision 12.12.2026); the completed design records live in the private design archive (`wbt/design-archive/`, since 16.12.2026): `s-044.md` migrates into the public set with the next export (the `make-github-export.ps1` pull phase ships it from the archive), while `s-041.md` stays internal by owner decision of 17.12.2026 - the fix is publicly documented through this report alone; `s-143-syslog.md` stays internal until S-143 is decided. References to internal records are marked `internal`. The raw round-reports, bench directories and probe archives stay internal, and the upload of the new report waits until the critical/high items S-002 and S-041 are fixed in the same release (S-044 left the blocker list on 13.12.2026 - fixed and verified on both targets; S-002 deferred since 12.12.2026 - the deferral counts as blocking until the replacement algorithm ships), so the public set never documents an attack path that the public firmware still has (owner plan 11.12.2026). The export is built by `make-github-export.ps1` (workspace root - internal, git-ignored tool since 12.12.2026): it enforces the staging rules mechanically (wbt-* and VCS data excluded, reviews/ pruned to report + port review + the two S-002 design docs, manifest with an eyeball list of every copied root entry written next to the target) and refuses to build while any of the remaining critical/high blockers (S-002, S-041) is open or deferred unless `-Force` is given - the regular export run at the v1.43 moment needs no override.
8. **Latent/ride-along items (the 14 latent findings of the census):** S-031, S-047, S-079, S-080, S-087, S-093, S-096, S-102, S-111, S-122, S-126 plus the round newcomers S-151, S-154 and S-171 (S-046 and S-117 left the latent list with the round-11 pool-bounds and descriptor fixes, 17.12.2026) - to be fixed whenever their files are touched for other reasons (census update 17.12.2026: QFN05 added S-151/S-154 and QFN06 added S-171; S-163 left the latent list on 17.12.2026 with the round-9 release-build guard). The remaining open informational rows are the hygiene candidates curated above; the fixed, accepted and latent compact rows are no longer swept into the informational tier (census 12.12.2026; S-098 left the latent list with the wave-5 registration-API fix; S-101 left it on 13.12.2026 with the syslog-client fix - the dormant RFC 3164 client is clean for the S-143 activation).

9. **QFN05/INK01/QFN06 benchmark-round newcomers (S-146…S-172, booked 14.-16.12.2026):** **round 9 (17.12.2026) closed the first code wave** - S-146 (the NULL-check helper audit: fixed and on-target verified - the freeze reproduction, the iteration cap at exactly 32 and the liveness re-check all green, registry items 79+80), S-150 + S-162 (the read-error-as-byte-count pair: fixed, code-verified, normal-operation paths live-verified via the owner's web-image update and the multi-chunk download smoke, items 81+82), S-149 (cert-store read robustness incl. the InitTls getter checks) and S-163 (release-build guard for the dummy auth backends) plus the S-145 header hardening (`USER_MAGIC`/`USER_SIZEVER` validated after the CRC check), all booked as registry item 83. Remaining from the newcomer set: S-159 pairs with S-058 (the cooperative-scheduler amplifier); S-148 (SSI include traversal) and S-160 (GetANStr DER overread) were closed by round 10 (see below); the QFN06 platform newcomers pair up naturally: S-170 (tick deletion) and S-171 (interrupt re-arm trap) ride with the S-058/S-159 platform-hardening decision; S-166 (image-buffer UAF) and S-167 (card-detect misconfiguration) are one storage race pair - an unmount reader barrier fixes both halves and V-19 measures the trigger; S-169 (RAM-only clock) rides with the S-034/S-053 time documentation; S-165 (silent cert size gate) remains open next to the fixed S-149 core; S-164 (pipelined-request discard) waits for the keep-alive rework next to S-102; S-168 (dead overflow flag) is a two-line console fix; S-172 (no memory protection) is the informational containment note for the platform project. The remainder (S-147, S-151…S-158, S-161) are documented in the registry with their provenance and enter the normal fix queue. Round 10 (17.12.2026, audit items 86+87) closed S-160 (GetANStr DER bounds, code-verified) and S-148 (SSI include traversal, code-verified); their on-target confirmations ride with the next bench build.

---

## 8. Hardening Improvements (v1.42 vs the v1.40 baseline)

This section is the answer to the recurring question "why change this - it works": the consolidated record of everything the review phase changed **beyond pure bug fixing**, grouped by hardening theme instead of by finding number. Every entry carries its finding ID - the status, verification evidence and provenance of each item live in the entries above and in the registry. Some entries were demonstrably reachable defects (the S-114 device freeze, the S-115 stored XSS, the S-116 evil-FAT walk), others are defense-in-depth for attack paths that were never live on this device (S-040, S-023); the per-finding tags (verified / code-verified, latent) carry that distinction.

**How the process works** (for the auditor, in one paragraph): findings enter the registry from white-box review rounds and external benchmark passes and stay there as the numbering authority - each with an ID, a severity class and its provenance. Every finding then takes exactly one of four paths, each as an explicit owner decision with date: fix now, defer with a plan, accept as a documented limitation, or refute with evidence. What is fixed is implemented in one tree, gets a changelog line, and is verified on the flashed device with an archived, re-runnable probe whenever the attack path is live on the bench; fixes without a live path are code-verified and tagged as such (the `[fixed, verified]` vs `[fixed]` distinction in the finding headings). Every day of work ends in a numbered audit-trail item in the registry (1-72 at this report's date) and in the rollup - and the rollup is honest by construction: the counts sum to the registered findings (172 at this report's date), and every number is verifiable against the status tags of the finding headings.

**Authentication, sessions and login DoS resistance**

* The login lockout counts **per source IP** now - 3 failures block the attacker's own address for 60 s, an 8-entry table with oldest-first eviction; the global counter, which any LAN host could weaponize to keep the admin locked out, is gone (S-009, verified live: err:-1/-1/-2 over three wrong passwords, the correct password rejected while blocked, err:0 after the expiry).
* The dead login nonce machinery is removed - it was generated and served on five code paths but never verified by anything (S-072, verified live).
* The session cookie is hardened: HttpOnly, SameSite=Lax, Secure on TLS connections; the logout clearing cookie reliably replaces the session cookie; cleartext responses no longer actively clear the browser's HSTS state for the device (S-113, S-121).
* The reset-code path no longer bypasses the brute-force error counter (S-025); the certificate CGI is admin-gated like its sibling handlers (S-066); configuration strings are no longer used as printf format strings (S-067); console output is clamped to the transmit buffer (S-090).
* Fail-safe defaults: the unused API layer's weak bearer stub rejects instead of accepting - a revived addon without a real check can no longer grant access (S-040, the latent critical, closed deny-by-default).
* Every CGI now carries its required permission tier at its registration site and the dispatcher enforces it centrally, deny by default for unregistered names - future CGI registrations can no longer forget their gate, and the denial is uniform (303 -> /403.htm) regardless of request shape. The read-only diagnostics stay readable for every session as a deliberate owner decision; the mutating and privileged CGIs are admin-only; the per-handler checks remain as the second belt (S-065, verified with the guest/user1/admin matrix).
* The login response no longer reveals whether a username exists: the salted password hash runs on every name match regardless of the login mode, and unknown usernames pay the same cost against a fixed dummy salt - the uniform error code is now backed by a uniform response time (S-134, self-found during the fix phase, verified live: 17 ms average difference vs. ~270 ms before, five measurement cycles).

**Output encoding and input validation (defense-in-depth)**

* One shared HTML encoder (`WebHtmlEscape`) now sits between every non-constant SSI value and the page - the image slot names, the device location, the login user name, the TNP device list - and the upload filename is restricted to a safe charset at the multipart parse (S-073).
* Unauthenticated TNP discovery packets with HTML-dangerous content are rejected before they enter the device list, and the list escapes what it renders (S-115, live-proven with crafted discovery packets).
* The certificate chain preview escapes all 18 subject/issuer fields before the GUI inserts them via innerHTML (S-023).
* Redirect targets are validated centrally - origin-form only, cut at the first CR/LF/quote - closing response splitting and reflected XSS on every CGI handler and the pre-authentication port-80 redirector (S-074, live-proven; S-014 closed with it).
* The JSON parser keeps its token terminator inside the parse buffer (S-076); unknown CGI argument names are not echoed into responses, uploads without a type field are rejected, the TOTP getter result is checked before printing, media-type entries are checked before every dereference (S-112, S-030, S-035, S-057).

**Availability and resource exhaustion**

* The CGI argument reader terminates on broken connections instead of spinning - one crafted request used to freeze the entire device (S-114, live-demonstrated: HTTPS dead, ping 100 % loss).
* The announced request body is capped at 4 MB and rejected with 413 before any handler runs (S-077, live-proven).
* The Ethernet TX path no longer spins in the interrupt on an unexpected descriptor (anomaly counter + normal cleanup), bounds the pbuf chain copy against the descriptor buffer, and masks the TX interrupt across claim-and-fill (S-083, verified live).
* The SD driver's wait loops are bounded - no more infinite spin under the volume mutex (S-118, verified via a live SD read); the IP fragment reassembly queue has an explicit bound (S-086); every upload allocates its own buffer and answers 503 on exhaustion (S-070).
* The iperf benchmark service is build-flag-gated with a compile-time warning marker - it stays available for bench measurements, but production images compile it out and the gate cannot silently ship (S-089, verified: the warning fires in the build log, TCP/5001 listens on the bench).
* The session table never refuses a new visitor: when all 8 slots are in use it evicts the oldest anonymous entry first (then the oldest by last access) instead of refusing the newcomer (S-142, MCX-verified with a 10/10 no-false-eviction regression).

**Cryptography and randomness**

* TCP initial sequence numbers follow RFC 6528 now: a per-boot hardware-RNG secret hashed with HMAC-SHA256 over the connection four-tuple, replacing the process-wide tick counter (S-084, verified over TLS logins).
* The lwIP random source draws from the hardware RNG instead of a tick-counter/MAC seed, and no longer disturbs the C library random state (S-085).
* The SNTP client binds every reply to a request nonce from the RNG and rejects oversized time steps - spoofed or replayed time is dead (S-034, verified with a live sync).
* The ELCA enrollment validates the CA server reply before use (magic, protocol version, XID, claimed length, source address) and verifies the received chain against the pinned root CA before accepting it (S-059, S-060); the TLS setup result is checked instead of silently serving on (S-029).

**Filesystem and image integrity**

* Uploaded images are validated before any header access and the CRC walks are bounded against the real upload size (S-064, live-proven with crafted images in both the compressed and the uncompressed branch); the web image mount validates the FAT of the image it serves, and the web upgrade only activates an image that mounts - a rejected image never switches the index, the previously active image is remounted instead (S-116, live-proven with an evil-FAT image).
* Every fixed-width name and location copy leaves room for a terminator - the image header names, the NVM location, and the TNP fields fed from LAN packets (S-094, live-proven).
* The user database fails closed on corruption: a CRC mismatch is treated exactly like a missing file (S-145, on-target verified with a one-byte corruption) - the store's integrity check can no longer silently accept a corrupted database, and the recovery (fail-closed first-user setup, console-gated once S-041 lands) is visible instead of silent.

**RTOS and driver robustness**

* The message-queue create clears the right structure size and the idle task is exempted before the wait-list state is assigned (S-088, flexPTP heritage deliberately kept - fix, not delete, per owner decision).
* The received frame length reported by the DMA is bounded against the receive buffer (S-082); the DHCP client wrapper gained its missing index, NULL and prototype fixes (S-092, verified live).

**Allocator hardening (added 13.12.2026)**

* Every allocated block carries a 32-bit canary in its alignment padding (`0x5AA5C0DE`) - planted at allocation, verified at every free before any free-list merge arithmetic, and side-checked by `MEMGetUsedSize` so realloc detects corruption before copying. The reaction is the S-052/S-056 fatal policy as an explicit, flag-independent branch (debug halt for the debugger, release reset, no print) - deliberately not `TAL_ASSERT`, which a build flag could compile away. No header growth, no pointer shift; only already-aligned requests grow, by exactly 16 bytes, inside the fixed pool regions. Verified on both targets in both build variants (soak 440/440 with stable pool baselines, the console corruption proof via the case 'y' bench hook, the release reset) - the pre-auth heap-overflow class of the registry now has an always-on tripwire (S-044).

Earlier v1.41/v1.42 fixes in the same spirit, from the registry's earlier rounds: the s_printf result clamp (S-003), the escaped DHCP client-table output (S-019), the up-front request-buffer cap rejection (S-036), the public-extension allowlist rework with token-exact matching (S-039, S-075), the login-block expiry evaluated on every check so a POST-only client cannot stay blocked forever (S-042), and the web_sid NULL-check family (S-004, S-011).

---

## 9. Project Heritage

This section records where the security posture of the project comes from - the origin story behind the review and the fix phase.

**MicroHTTP Library.** The web server core of this project originates from the [Ethernut](https://www.ethernut.de/en/documents/uhttplib.html) project. Since then the server has grown far beyond its origin - Ethernut's uhttp had neither TLS (Mbed TLS is used here) nor session-based login functionality; the session and login machinery that this report hardens (S-009, S-071) was built in this project. The lineage stays visible to this day: the server still identifies itself as uHTTP in every response.

**The 35C3 motivation.** At the end of 2018, the CCC talk "Smart Home - Smart Hack" (35C3) inspired the owner to do better in the embedded area. Two sibling projects were born from this, both open source and built on the same BeagleBone Black + TinyCTS building blocks:

* [TinyES3](https://emb4fun.de/projects/tes3/index.html) - an Embedded Secure Signing Server with an encrypted key storage (EKS) that signs embedded firmware files; it was built on the TinyONE software plus session ID and TLS support.
* [TinyELCA](https://emb4fun.de/projects/telca/index.html) - an Embedded Local Certification Authority, a kind of "Let's Encrypt for the intranet", which automates certificate issuance for local servers.

The ELCA client of this device (`elca_client.c`, hardened in this fix phase under S-059/S-060) is the client side of that ecosystem: it requests the device certificate from a TinyELCA. The signing infrastructure of TinyES3 is a natural future option for signed firmware and web images in this project.

**Platforms.** The BeagleBone Black is the owner's reference board for all tests; the port to the FRDM-MCXN947 (Cortex-M) is the next platform step - version 1.40 already runs there. This is the "Cortex-M platform work" that the sequencing of the remaining big items in section 7 refers to.

**Why this review exists.** With the arrival of capable large language models, the owner wanted the project reviewed accordingly: the v1.42 review was performed as a multi-round white-box analysis with external AI models (see the review round sections in the findings registry) and consolidated into this report. The fix phase documented in section 8 is the consequence.

---

## 10. Adoption Notes: What a Product Builder Must Decide

TinyONE is a hardened reference implementation and a development base - not a turnkey
product. The example deliberately simplifies certain decisions to stay readable, and
this chapter lists what anyone building a real product on this base must review and
decide for themselves. Every point references its finding - the status, evidence and
provenance live in the entries above and in the registry.

### 10.1 Credential and crypto decisions

* **The password reset (S-002):** the shipped reset algorithm is a deliberate demo - it
  exists to show that a password-reset mechanism is needed, and with the source public
  it is fully reproducible (that is the S-002 critical). A product must replace it with
  one of the two documented schemes: the ECDSA challenge-response plan
  (`reviews/s-002.md`, ~88-character token for the mail/paste workflow) or the
  per-customer build-PSK scheme (`reviews/s-002-psk-reset.md`, 16 speakable characters
  for the voice-and-paper workflow); both carry the inherited obligations (S-007 uniform
  errors, S-104 constant-time compare, S-134 equal-timing username handling, S-009
  lockout feeding, nonce rotation).
* **The ELCA enrollment PSK (S-068):** the placeholder ships in the source by design -
  every deployment must replace it with its own PSK.
* **Update integrity (S-063):** the example checks firmware and web images with
  adler32 only (accepted limitation). A product must sign its updates - the TinyES3
  Embedded Secure Signing Server described in section 9 (an encrypted key storage
  whose key slots hold the per-customer signing keys) is one proven path.
* **Reset-PSK derivation:** if the short-code scheme is chosen, the per-customer build
  secret comes from the operator's signing-key material; the open-source base stays
  fail-closed (no PSK = no reset).

### 10.2 Storage and physical decisions

* **Unencrypted SD storage (S-013):** `user.bin` and `device.key` sit unencrypted on the
  card - the accepted physical premise of the example. A product with a higher bar
  needs encrypted storage or a secure element.
* **The first-boot INIT path (S-041):** deleting `SD0:/etc/user.bin` re-enters the
  first-user INIT mode - the owner chose the SD card because it was the simplest option
  for the example. The re-entered mode is console-gated since 16.12.2026: the setup
  requires the boot-bound PIN from the serial console (`s-041.md` - internal, archived in the private design archive
  design doc; section 13 is the implementation record). A product additionally weighs
  the storage decision itself (or the deferred hardware gate).
* **The serial console (S-091):** no authentication - physical premise; a product may
  lock the UART or add console authentication.
* **The SD-card "bad day" (S-145/S-041):** the credential store can be lost to honest
  card failures - SD wear, a power loss mid-write, a torn sector. The device answers
  fail-closed: a CRC failure is treated exactly like a missing file (S-145, fixed
  13.12.2026) and lands in the first-user setup instead of silently running a corrupted
  database. The recovery is re-provisioning, not a restore - the old password and the
  TOTP secrets are gone, and the setup is console-gated since 16.12.2026 (the operator reads the setup PIN from the serial terminal; S-041 closed: fixed and on-target verified on the AM335x, 16.12.2026). A product with higher
  availability requirements needs the A/B-slot store pattern (write primary, verify,
  then backup; highest-valid-generation-wins) or more reliable media - rejected for
  this example (`s-041.md` chapter 3, internal) but the documented production option.

### 10.3 Network and service decisions

* **Deployment boundary (owner note, 13.12.2026):** TinyONE is not intended to be
  connected directly to the internet - the reference deployment is a LAN segment
  (bench, lab or machine network), and the operator is responsible for the
  appropriate protective measures (firewall, NAT boundary, VLAN segmentation)
  whenever the device is operated in a wider network. The threat model of this
  review covers the LAN attacker, not internet-scale exposure; the items below
  inherit that premise.
* **TNP recovery (S-015):** accepted as the documented recovery mechanism; the
  time-window hardening is the confirmed maintenance candidate.
* **Session table (S-010):** 8 IP-bound slots with displacement semantics - the capacity
  is a deployment decision.
* **Web client pools:** `IP_WEB_MAX_HTTP_TASKS` and `IP_WEB_TLS_MAX_HTTP_TASKS` are
  build-config defines; the trade-off is documented with S-078 (browsers fetch up to
  6 assets in parallel per host - small pools serialize page loads into waves).
* **Remote security event log (S-143):** the firmware carries a complete but dormant
  RFC 3164 syslog client (`ip_syslog.c`, config slot `ETC_IP_SYSLOG`); a product decides
  whether to activate it for the A09 observability gap. The activation design (event
  catalog, sequence numbers, heartbeat, admin-gated server address, the TLS-syslog
  option) is documented in `s-143-syslog.md` [internal]; the client's latent defects are
  fixed (S-101, 13.12.2026), so activation has no code precondition left.

### 10.4 Build flags that must never ship enabled

All four carry a compile-time `#warning` marker (the established gate discipline):

* `IP_WEB_USER_TEST_SEED` - the multi-user test accounts
* `IP_WEBS_TLS_FAIL_OPEN` - the cleartext GUI fallback for bench debugging (S-028;
  product builds are fail-closed)
* `PROJECT_SUPPORT_IPERF` - the benchmark service (S-089; compile out for production)
* `IP_WEBS_IGNORE_USER_BIN_CHECK` - the field-upgrade escape hatch that compiles out the first-user setup PIN (S-041; owner decision for updates without terminal access). While it is set, the first-user setup is reachable from the network again - remove it after the upgrade (the v1.42 changelog carries the same warning)

### 10.5 Parameter tuning

Lockout (3 attempts / 60 s), the password policy and the session timeout are deployment
tuning knobs - review them against the product's threat model.

## 11. Appendix A: OWASP Top 10:2025 Mapping

*Added 13.12.2026. The OWASP Top 10:2025 is the current edition of the list (owasp.org redirects to the 2025 release as of December 2026). This appendix maps the registry to it for communication purposes - customers and auditors commonly ask which OWASP categories a review covers. The registry itself remains the authority: it is organised by findings with per-finding verification evidence, and nothing in this appendix changes a status. Finding IDs below are representative; each is listed once, in its primary category.*

### 11.1 What changed in the 2025 edition (and why it fits this firmware better)

Two categories are new in 2025, one was dropped:

* **A03 Software Supply Chain Failures** (new) - absorbs the old A06:2021 "Vulnerable and Outdated Components" and extends it to the build and distribution chain. Maps directly to the vendored-stack situation of this project (lwIP, mbedTLS, the vendor SDK middleware, the in-house TAL).
* **A10 Mishandling of Exceptional Conditions** (new) - replaces A10:2021 SSRF, which is not applicable to this device (it fetches no URLs). The category names CWE-636 "Not Failing Securely", CWE-476 NULL dereference and CWE-252 unchecked return as anchors - in effect the robustness backlog of an embedded C firmware. A large share of the v1.42 fix waves lands exactly here.
* Security Misconfiguration moved from position 5 to 2; Injection dropped from 3 to 5.

### 11.2 Mapping table

| OWASP 10:2025 | Registry findings (representative) | Where this review stands |
|---|---|---|
| A01 Broken Access Control | S-006, S-010, S-014, S-015, S-017, S-024, S-027, S-040, S-041, S-065, S-066, S-075, S-141, S-142 | The central permission table (S-065) is fixed and live-verified in all three roles (admin, user1, guest - including deny-by-default and the session gate); the session table S-142 is fixed and regression-proven (no false eviction); the INIT-mode takeover S-041 is closed with its console-PIN gate (on-target verified, registry items 72-77), and the round-10 wave closed the S-148 SSI include traversal (fixed and code-verified, registry item 87). No open anchor remains in this row. |
| A02 Security Misconfiguration | S-007, S-009, S-042, S-056, S-069, S-089 | Release builds no longer carry asserts and debug output (S-056); lockout expiry and the per-IP lockout are fixed (S-042, S-009); the TLS fail-open fallback is bench-gated and product builds are fail-closed (S-028 flag note, section 10.4). Open: S-089 (iperf in every build), S-007, S-069 (residual notes). |
| A03 Software Supply Chain Failures | S-062, S-080, S-084, S-085, S-086, S-093, S-140 | The stack is fully vendored. Vulnerable-in-place patches are documented per finding (e.g. the S-140 transfer bound in the SDK SDMMC host, visible on the next SDK merge); the lwIP port invariants are recorded (S-080, S-093). Deferred: S-062 (entropy driver error path). No SBOM exists - named as an adoption decision (section 10). |
| A04 Cryptographic Failures | S-008, S-034, S-068, S-072, S-084, S-085 | Password hashing KDF (S-008), the base64-login and dead-nonce gap (S-072), ISN and LWIP_RAND weakness (S-084, S-085) and the unverified SNTP time (S-034) are fixed; the ELCA PSK placeholder (S-068) is accepted as the documented open-source mechanism. |
| A05 Injection | S-005, S-018, S-019, S-022, S-023, S-026, S-033, S-067, S-073, S-074, S-076, S-077, S-112, S-114, S-115 + the S-103 argument-validation sweep family | The largest single block of the registry, and closed as a class in v1.42: the HTML output encoder (S-073), redirect validation (S-074), the parser bounds (S-026, S-033), the format-string config render (S-067), the unbounded Content-Length (S-077), the JSON NUL write (S-076) and the whole S-103 sweep with the S-138 no-response closure (S-138 live-verified on both targets, 13.12.2026). |
| A06 Insecure Design | S-015, S-091, S-141 | The documented design decisions, each with written rationale: the TNP/TNE reconfiguration mechanism (S-015) and the unauthenticated console under a physical-access premise (S-091) are accepted; the one-session-per-source-IP model is accepted with the kick-not-share rationale (S-141) - displacement is the defensive choice inside that model. |
| A07 Authentication Failures | S-002, S-025, S-035, S-071, S-113, S-119, S-121, S-134 | Lockout handling (S-025), the TOTP enrolment state machine (S-071, S-119, S-121), the TOTP secret accessor (S-035), the session-cookie flags (S-113) and the constant-time login (S-134) are fixed and verified. The category anchor is S-002, the unauthenticated reset takeover - deferred with a documented production design fork and the single highest-value remaining item (section 7); the demo derivation is publicly disclaimed on the project webpage - the attack path is already-public knowledge, the replacement is a manufacturing decision (owner assessment, audit item 65). |
| A08 Software or Data Integrity Failures | S-063, S-064, S-070, S-094, S-116, S-135, S-136 | The upload and update chain: parser bounds fixed (S-064), the image mount hard-locked on both platforms (S-116, S-135, S-136), the shared upload buffer eliminated (S-070), the name/location copies terminated (S-094, verified with a crafted image). Remaining: S-063 - adler32 without a signature, accepted for this example build, with the reserved XBIN_ERROR_SIG slot documented as the production decision (section 10). |
| A09 Security Logging and Alerting Failures | S-143 (open - design documented) | The category now has its own finding: S-143 documents the gap and the activation design for the dormant RFC 3164 client (`s-143-syslog.md`) - remote syslog as the A09 answer for a constrained device, with the honest UDP limitations (readable, forgeable, suppressible on the LAN), a heartbeat as the observability twin of S-058, and the TLS-syslog option. The client's latent defects (the S-090-class truncation and the negative-size tag write) are fixed under S-101. |
| A10 Mishandling of Exceptional Conditions | S-011, S-028, S-029, S-030, S-037, S-038, S-051, S-055, S-057, S-056, S-090, S-092, S-118, S-138, S-140, S-144, S-145 + the December robustness fix waves (S-119…S-133 family) | The new 2025 category collects the largest share of the v1.42 fixes: the TLS fail-open (S-028, literally CWE-636), the unchecked-return and NULL families (S-029, S-030, S-011, S-037, S-055, S-057, S-090, S-092 and the wave-4/wave-5 members), the SD busy-wait deadlock class (S-118, S-140), the global fatal-error policy (S-056) and the no-response CGI family (S-138) with its open with-redir sibling (S-144: incomplete requests apply zero defaults instead of failing closed) and the user-database CRC acceptance (S-145, fixed and on-target verified 13.12.2026: the CRC mismatch now fails closed like a missing file - audit items 62+63). The category's open anchor is S-058: no watchdog is active and the exception handlers are endless loops - the highest-value remaining robustness item. |

> **Mapping note for the benchmark rounds (added 15.12.2026):** the QFN05 and INK01 rounds added S-146…S-163. The representative newcomers per category: A10 collects the robustness core (S-146 the session-triggered NULL-deref freeze, S-149 the cert_Init one-byte write, S-150 the short-read-as-count, S-159 the cooperative-scheduler reschedule gap, S-162 the first-chunk read); A01 the S-148 SSI include/file traversal; A07 the S-163 always-accept dummy backend (a latent build-configuration trap, the S-040 class); A04 the S-154 byte-swapped resolver residual; A08 the S-151 update-path scratch and - shared with A10 - the S-160 certificate-parsing overread; the remaining low/hygiene rows (S-147, S-152, S-153, S-155, S-156, S-157, S-158, S-161) spread over A02/A05/A06/A10 according to their mechanism - the registry remains the per-finding authority.

> **Mapping note addendum (added 16.12.2026, QFN06 round):** the backend-comparison round added S-164…S-172. A10 collects the platform robustness core (S-164 the pipelined-request discard, S-168 the dead overflow flag, S-171 the interrupt re-arm trap); S-166/S-167 are the storage race pair (image-buffer UAF, card-detect misconfiguration) - A05/A06-adjacent; S-169/S-170 bend the clock (A08-adjacent misuse of time sources); S-165 extends the broken TLS diagnostic path (A02/A07); and S-172 (no memory protection, flat all-manager MMU) has no OWASP category at all - it lands squarely in the white-box remainder of 11.3.

### 11.3 What the list does not cover - the white-box remainder

The OWASP Top 10 is written for internet-facing, three-tier web applications. Three threat classes of this firmware have no OWASP category, yet they carry a large share of the registry's severity:

* **Memory safety (about 30 findings)** - heap overflows and overreads, allocator arithmetic, DMA bounds, stack sizing: S-001, S-003, S-004, S-021, S-036, S-043, S-044, S-045, S-046, S-060, S-081, S-082, S-083, S-101, S-117, S-135, S-137, S-139, S-149, S-150, S-160, S-162, S-166 and neighbours. CWE-787/120/125/190 territory, barely visible inside the list's categories. No checklist review finds these - they are the core argument for the white-box approach of this review. The December fix phase closed most of this class (S-001, S-003, S-004, S-021, S-043, S-045, S-101, and the fix rounds 9+10 of 17.12.2026 closed S-149, S-150, S-162 and S-160 as well) and hardened it structurally with the allocator canaries (S-044, verified on both targets).
* **RTOS and platform layer (about 13 findings)** - critical sections, mutex ownership, stack watermarks, queue bookkeeping: S-049, S-050, S-052, S-053, S-054, S-079, S-087, S-088, S-093, S-159, S-170, S-171, S-172.
* **Resource-exhaustion DoS (about 7 findings)** - S-077, S-078, S-086, S-142, S-137, S-146 and the slow-TLS-handshake probe class (wave 5). The list dropped DoS years ago; on a device with 512 KB of RAM, reachable from the LAN, it is a headline threat.

### 11.4 Verdict

All applicable categories of the OWASP Top 10:2025 are covered by the registry, most of them with fixes verified on target - and the 2025 edition fits a bare-metal web device notably better than the 2021 edition, because the new A10 names precisely the robustness class on which this review spent most of its fix waves. The registry nevertheless remains the deeper instrument: it is organised by findings and per-finding verification evidence, not by communication categories, and it covers the three embedded-specific threat classes above, which the Top 10 does not model at all.

---

> **Consolidation state (updated 17.12.2026):** this report consolidates all 164 documented findings of the registry (129 detailed entries plus 35 compact rows; S-001…S-172, including the Cortex-M port review round S-135…S-142, the S-143 logging design round, the 13.12.2026 bench round with S-144, the S-041 boot-chain walkthrough round with S-145, the QFN05 benchmark round of 14.12.2026 with S-146…S-161, the INK01 minimal booking of 15.12.2026 with S-162…S-163 and the QFN06 backend-comparison round of 16.12.2026 with S-164…S-172) into the state of v1.42. The findings registry (internal audit record, not part of the published set) remains the numbering authority and audit trail with per-finding provenance and verification history. The round-9 fix wave of 17.12.2026 (S-146, S-149, S-150, S-162, S-163 plus the S-145 header hardening, registry items 79-83) and the round-10 fix wave of the same day (S-160 and S-148, registry items 86+87) are reflected in the status tags and the rollup tables above; round 10 is on-target verified on both targets (registry items 89+90).
