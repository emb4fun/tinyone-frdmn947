# TinyONE – White-Box Security Review: Findings

**Date:** 24.11.2026 | **Target:** https://192.168.1.200 (TinyONE, BeagleBone Black) | **Method:** White-box (source code analysis) + non-destructive live tests
**Language:** English
**Review tool:** This white-box security review was conducted in November 2026 using the AI assistant **GLM-5.3** (Z.ai), together with the project maintainer (build & flash, live target testing, ground-truth decisions).
**External review round:** November 2026 – **Qwen3.8-Flash-Next** (Halogen server on a Strix-Halo machine), independent 90-minute white-box pass; valid findings merged as S-024…S-035, see section "External Review Round".

> **Continuation note (for future sessions):** This is a *living document* – the finding numbering is **never restarted**. Next free finding ID: **S-059**. Before adding new findings, read this document first (it is the current state of the review); continue format and severity scale from here. For fixes: comment the code with the S-ID (as before), update `security-review-findings.md`, and add a `changelog.txt` bullet. The file name stays unchanged; version binding happens via the status lines (dates) and the changelog.txt.

> **About referenced files:** The full external round reports, test plans, debugger runbooks
> and probe scripts are kept in the maintainer's private review archive (`wbt-archive/`,
> repository root), which is **not part of the public repository**. Every reference to
> `wbt-archive/` in this document points into that internal archive - all findings, decisions
> and verification results are fully documented in this registry itself.

**Rollup:** 58 findings – **28 fixed and on-target verified**; the remainder is resolved without code change (experimental clarification, latent code paths not compiled), accepted by maintainer decision, or documented as known limitations and hardening recommendations. Every finding carries its individual status and date in this registry.

Severity levels: **critical** = RCE/Auth bypass | **high** = memory corruption/DoS/info leak | **medium** = security function weakened | **low** = hygiene | **info** = note

---

## Critical Findings

### S-001 (critical) – Heap buffer overflow via Content-Length (uint16 truncation)
* **Code:** `ipweb\src\web_json.c:162-175` + `uhttp\src\os\tcts\streamio.c:175-235`
* **Description:** `IP_JSON_ParseHS` truncates the Content-Length to 16 bits (`wLen = (uint16_t)hs->s_req.req_length`), allocates the data buffer with only `wLen` bytes, but calls `StreamUpdateBufferJson(..., hs->s_req.req_length, ...)` with the **full** length. The copy loop does not know the destination size. With `Content-Length >= 65536` the heap is overwritten with attacker-controlled data (up to several tens of KB).
* **Reachability:** `POST /cgi-bin/login.cgi` with a valid SID – every unauthenticated client automatically receives a SID with the first request (303 + Set-Cookie). **No login required.** Other callers: `totp.cgi`, ELCA client CGI, API (`api_test.c`, currently inactive).
* **Reproducer (do not execute without a debugger!):**
  ```
  curl -sk -c jar https://192.168.1.200/login.htm -o NUL
  curl -sk -b jar -X POST -H "Content-Length: 65546" --data-binary @big64k.json https://192.168.1.200/cgi-bin/login.cgi
  ```
  where big64k.json contains more than 65536 bytes of JSON.
* **Fix:** (a) validate `req_length` (e.g. > 16 KB -> HTTP 413), (b) `wLen` as `size_t` without truncation, (c) pass the destination size to `StreamUpdateBufferJson` and check it in the copy loop.
* **Status:** **Fix implemented (24.11.2026):** Length check (IP_WEB_JSON_MAX_LEN) + size_t allocation + destination size as parameter in StreamUpdateBufferJson (web_json.c, streamio.c/h). Additionally fixed: double free/memory leak in the error handling (S-021). **Verified on target (24.11.2026):** A body of 8311 bytes (> 8192) is cleanly rejected with `{"err":-3,"msg":"error"}`, the boundary case of 8191 bytes is processed normally, the device remains stable.

### S-002 (critical, LIVE confirmed) – Unauthenticated admin takeover via password reset
* **Code:** `ipweb\src\web_user.c:397-430 (CreateResetCodeByRequest)`, `web_login.c:499-572 (reset1/reset2)`
* **Description:** The reset code is the **byte reversal** of the nonce shown in the request code: `CreateResetCodeByRequest` outputs `pResetNonce[7]..[0]` in hexadecimal, while the request code shows `pResetNonce[0..7]`. The request code is delivered without authentication (WebSidCheck is not included in the reset1 branch).
* **Live evidence (24.11.2026):**
  ```
  POST /cgi-bin/login.cgi {"mode":"reset1","user":"admin"}
  -> {"err":0,"msg":"none","code":"9BE3-827E-FB79-B7A6"}
  ```
  The corresponding reset code would be: `A6B779FB7E82E39B` (nonce reversed). With `reset2` (user/pass/code) the admin password could be overwritten without authentication. **reset2 was deliberately NOT executed.**
* **Assessment:** The algorithm is documented by the author as a demo ("in reverse order ... an own algorithm should be used"). However, with the source code published, "security by obscurity" does not apply -> critical for production use.
* **Fix:** Reset code as HMAC-SHA256(deviceSecret, nonce) with a device-specific secret; reset activation only on the device itself (terminal/bootloader) or a signed reset token; additionally, output of the request code only after authenticated confirmation.
* **Status:** Unauthenticated request code delivery confirmed live. **Confirmed by the project owner (24.11.2026):** The reset function is deliberately implemented as a functional demo; a better algorithm is intended for production use (e.g. HMAC with a device-specific secret). The finding remains documented as a production-relevant requirement; no further PoC needed. A production-grade implementation plan (ECDSA challenge-response) is available as `s-002.md`. **Owner sequencing (28.11.2026):** S-002 and S-041 are deliberately implemented last - the owner wants all Cortex-M changes running first (NXP MCX-N947 / i.MXRT1060), then the remaining security features on the finished platform base.

---

## High Findings

### S-003 (high) – Heap overread/info leak in s_printf (vsnprintf truncation)
* **Code:** `uhttp\src\os\tcts\streamio.c:440-461`
* **Description:** `s_printf` allocates 1024 bytes, calls `vsnprintf(buf, 1023, ...)` and passes the **return value** unchecked to `_out(sp, buf, rc)`. For formatted output longer than 1023 characters, vsnprintf returns the length the output *would* have had -> `_out` reads up to ~length-1023 bytes beyond the end of the buffer and sends heap data to the client (memory disclosure).
* **Possible paths:** `api_v1_get` outputs URL arguments (up to 1280 bytes each, `HTTP_MAX_ARG_SIZE`) with `%s`; various SSI/CGI outputs with variable strings. Must be checked per call.
* **Fix:** `rc = vsnprintf(...); if (rc > 1023) rc = 1023;` plus error handling; check all %s calls for length limits.
* **Status:** Reachability confirmed (TimeGet, authenticated). **Fix implemented (24.11.2026):** s_printf limits the result of vsnprintf to 1022 characters and handles errors (streamio.c). **Independently confirmed by external round 2 (WBT-22, 28.11.2026),** including the comparison with the correct `vasprintf` form of the Nut port.

### S-019 (high) – Stored XSS via DHCP host name in the DHCP client table

* **Code:** `ipapi\src\ip_dhcpserver.c:377-400 (cgi_dhcps_table)` + `DecodeOptions:876-884`
* **Description:** The DHCP host name (option 12, up to 255 bytes) is freely set by the DHCP client, stored in `IPList[].HostName` and output **unfiltered as HTML** in `dhcps_table.cgi` (`<td>%s</td>`, truncated to 31 characters). The web GUI (`system.js:66/73`) inserts the rows via `innerHTML` into `dhcp.htm`; the CSP allows `script-src 'unsafe-inline'`. An attacker in the L2 network can set e.g. `<img src=x onerror=alert(1)>` (28 characters) as the host name – the code runs in the admin's authenticated context (session hijacking / administrative actions possible). The ClientID output (`0x%02X:%s`) is affected in the same way.
* **Prerequisite:** DHCP server active (only when the own DHCP client is off) + attacker in the same L2 network + admin opens the DHCP table.
* **Fix:** HTML escaping (& < > " ') for all data-driven outputs; alternatively validate the host name to `[A-Za-z0-9-]` on intake; remove CSP `unsafe-inline` (nonce-based).
* **Status:** Code confirmed. **Fix implemented (24.11.2026):** `HtmlEscape()` in ip_dhcpserver.c, HostName/ClientID are HTML-escaped before output; ClientID copy limited to `CopySize` (S-020).

### S-021 (high) – Double free/memory leak in the IP_JSON_ParseHS error handling

* **Code:** `ipweb\src\web_json.c` (old state: error branch `xfree(pTokens)` without `pJSON->pTokens = NULL`)
* **Description:** On parse errors (invalid JSON at login.cgi/totp.cgi) `pTokens` was freed locally while `pJSON->pTokens` still pointed to it. The caller (`Login`, `ManageTOTP`) calls `IP_JSON_Delete` and frees the memory a **second time** (heap corruption/crash, reachable without authentication, since login.cgi can be used without a login). On stream errors (connection aborted with an open Content-Length) `pData` was leaked (pool exhaustion/DoS). Noticed while reviewing the S-001 fix.
* **Status:** **fixed (24.11.2026)** as part of the S-001 fix: pointers are set to NULL after freeing, pData is freed in the stream error path. **Verified on target:** 5x invalid JSON at login.cgi -> correct error responses, device stable (before, the double free would have corrupted the heap). **Independently confirmed by external round 2 (WBT-27, 28.11.2026);** the cleanup block (free + pointer clear) is in the tree, the patched login path was exercised on target.

---

## Medium Findings

### S-004 (medium) – Heap overread in WebSidParseCookie
* **Code:** `ipweb\src\web_sid.c:349-370`
* **Description:** `memcpy(pSessionID, pStart, SID_LEN=32)` without checking whether 32 characters actually follow after `"sid="` in the cookie header. `Cookie: sid=` at the end of the header reads up to 32 bytes beyond the heap allocation of the cookie header. No direct data outflow (only a memcmp comparison), but crash potential depending on the allocator.
* **Fix:** Determine the available length (`strnlen`), limit the copy, fill the rest with zeros.
* **Status:** **Fix implemented (24.11.2026):** `WebSidParseCookie` copies only the actually available characters (the rest stays 0, behavior towards invalid SIDs unchanged). **Verified on target (fixed build):** responses identical to the baseline (empty/short/overlong sid cookies -> 303), valid session -> 200, re-checks S-001 (oversized body -> err:-3) and S-021 (invalid JSON -> err:-3) passed, device stable.

### S-008 (medium) – Password hash without KDF stretching
* **Code:** `ipweb\src\web_user.c:357-386 (CreateHashBySalt)`
* **Description:** Single-pass SHA-256(salt||pass) with an 8-byte salt; no iterations (PBKDF2/Argon2). With physical access (SD card: `SD0:/etc/user.bin` unencrypted + CRC(adler32)), offline brute-forcing with a GPU is trivially fast. Online attacks are limited by the lockout (3 attempts/60 s).
* **Status:** **Fix implemented (24.11.2026):** `CreateHashBySalt` now uses PBKDF2-HMAC-SHA256 (PSA, already enabled via `PSA_WANT_ALG_PBKDF2_HMAC`), the iteration count is configurable via `IP_WEB_USER_PBKDF2_ITER` in ipweb_conf.h (default 4096, aligned with the proven ELCA configuration; fine-tuning after runtime measurement on target pending). Migration: after the update, existing password hashes no longer match, the admin password must be set once again (reset path or delete user.bin -> first-time setup). user.bin remains unencrypted (deliberately accepted, see S-013).
* **Incident (24.11.2026, fixed):** The first version of the fix passed the salt before the cost to the PBKDF2 state machine (tf-psa-crypto requires the cost first) -> `PSA_ERROR_BAD_STATE` -> all-zero hash. Since the password was also set while the derivation failed, all-zero hashes were stored, and the device temporarily accepted **any** password (auth bypass, reproduced live). Correction: correct input order (cost->salt->password), return value + terminal diagnostics in `CreateHashBySalt`, all callers fail-closed (login fails on a hash error; nothing is stored when setting a password fails). **Verified on target (24.11.2026):** wrong password -> `{"err":-1}` (bypass closed), PBKDF2 share of the login time measurable (~240 ms at 4096 iterations vs. ~0.5 s TLS baseline), login with the valid password works, device stable.
* **Note:** Hash comparison via memcmp (not constant-time) – minor timing side-channel relevance over the network.

### S-015 (medium) – Unauthenticated device reconfiguration via TNP/TNE (UDP)

* **Code:** `ipapi\src\ip_tnp.c:449-487 (TNP_SETUP_SET)`
* **Description:** With ES mode active (`etc_IPTnpIsES()`), the UDP handler accepts a setup packet which changes IP/mask/gateway/location, can trigger `resetcfg` (NVM reset) and reboots the device. The only check is the MAC address – but this is broadcast to the network in every TNP response and is public in the host name (`tiny<MAC suffix>.local`). No authentication/secret.
* **Assessment:** A deliberate recovery feature (TNE, documented). In a production network, however, an unauthenticated remote configuration path.
* **Fix:** ES mode off by default; activation only temporarily (time window after boot or via terminal); challenge/secret in the setup packet.

---

## Low Findings

### S-005 (low) – OOB read in HttpUrlUnescape
* **Code:** `uhttp\src\utils.c:48-64` – a `%` at the end of the string reads `ptr1[1]`/`ptr1[2]`, including 1 byte beyond the terminator. Robustness issue.
* **Status:** **Fix implemented (24.11.2026):** `HttpUrlUnescape` checks before decoding that two characters are available after `%`; otherwise `%` is taken literally (behavior for valid escapes unchanged).

### S-006 (low, LIVE confirmed) – Host header injection / open redirect
* **Code:** `uhttp\src\uhttpd.c:681 (TlsRedirHandler)` – the redirect URL is built from the `Host` header.
* **Live evidence:** `GET http://192.168.1.200/ -H "Host: evil.example"` -> `Location: https://evil.example/`
* **Status:** **Fix implemented (24.11.2026), option B (whitelist):** New library API `HttpRegisterRedirectHost()` in uhttp (uhttpd.c/h, max. 4 names, heap copies via xstrdup); `TlsRedirHandler` determines the redirect target via `GetRedirectHost()`: live comparison against the own IP (`IP_IF_AddrGet(0)`, per request, DHCP-safe) and registered names (strcasecmp, port suffix cut off, comparison additionally with an appended `.local` suffix, the original host remains unchanged) – unknown hosts fall back to the own IP. Registration in main.c (EthernetInit): `tiny` + `tiny5b0831`. **Verified on target (24.11.2026):** `evil.example`/`attacker:8080` -> fallback `https://192.168.1.200/`; `tiny.local`, `tiny5b0831.local`, `tiny`, IP are preserved (case-insensitive, port-tolerant); login/JSON regression unaffected.

### S-007 (low) – Username enumeration via reset1
* **Code:** `web_login.c:499-522` – a valid user returns the request code (err 0), an invalid one `err:-4`. Usernames (e.g. "admin") can be confirmed this way.

### S-009 (low) – Global login lockout (DoS against the admin)
* **Code:** `web_sid.c:117-119` – the lockout counter is global (not per user/IP), 3 failures -> 60 s block for everyone. Remotely blocking the admin is possible; conversely the brute-force limit is ~4,320 attempts/day.

### S-011 (low) – Missing NULL check in WebSidLogoutTime
* **Code:** `web_sid.c:886` – `req->req_sid[0]` without a NULL check (other functions do check). Currently most likely unreachable (SSI pages require a valid SID), defensive gap.
* **Status:** **Fix implemented (24.11.2026):** `WebSidLogoutTime` now checks `(hs != NULL) && (hs->s_req.req_sid != NULL)` before accessing the SID.

### S-014 (low) – Open redirect in ChangePass
* **Code:** `web_login.c:810-848` – the `redir` parameter from the POST controls the 303 target. Authenticated context, low relevance.

### S-016 (low) – TimeSet parses date/time without format/length validation
* **Code:** `web_cgi.c:728-733` – `pDate[0..9]`/`pTime[0..7]` are indexed without checks. Too-short strings lead to a heap overread (a few bytes) and garbage values in mktime. Admin-only reachable; robustness issue.
* **Status:** **Fix implemented (24.11.2026):** New function `CheckDateTime()` validates length and digit format (dd.mm.yyyy / hh:mm:ss, exactly the format sent by the web GUI), `TimeSet` rejects invalid formats with 303 to /403.htm (no more overread, no more garbage time values).

### S-017 (low) – TimeSyncSNTP without permission check
* **Code:** `web_cgi.c:941-974` – in contrast to NetSet/TimeSet/TimeNTPSet this handler does not check `dPermission` (only an SNTP sync can be triggered, low impact).
* **Status:** **Fix implemented (24.11.2026):** `TimeSyncSNTP` now checks `PERMISSION_ADMIN` like all other setting CGI handlers (otherwise 303 to /403.htm).

### S-018 (low) – strcmp on a possibly non-terminated TNP field
* **Code:** `ip_tnp.c:462` – `strcmp(pTNPSetupIn->Location, "resetcfg")`: the Location field in the fixed packet is not guaranteed to be NUL-terminated; if the rest of the packet is completely filled, strcmp reads beyond the stack variable. The packet length check (Size == sizeof) is otherwise correct.

### S-020 (info) – DHCP option handling
* `ip_dhcpserver.c:921`: `memcpy(MsgRxOptions.ClientID, Options, Len)` copied `Len` instead of `CopySize` (was harmless at the time, since Len <= CLIENT_ID_SIZE=255 and the destination is 256 bytes – a latent error in case the buffer were reduced) – **fixed (24.11.2026)**. `DHCP_RELEASE` is not implemented ("Must be tested with a PC"). ~~With a missing remaining length, option parsing stays within the 576-byte RX buffer -> memory-safe.~~ **Correction (24.11.2026, external review):** this verdict was wrong for option headers positioned near the end of the datagram – the option loop ignores the remaining length and `memcpy` reads up to ~250 bytes past the 576-byte `RxBuffer` into adjacent statics. See **S-026** (WBT-14). The ClientID clamp issue above remains valid and was fixed with S-019.

### S-022 (info) – Reset user name echo via innerHTML in login.htm
* **Code:** `webpage\htdocs\login.htm:264` – `document.getElementById("tr3_user").innerHTML = ResetUser;`
* **Assessment:** Purely theoretical self-XSS: the echo only happens for an existing user name (err==0), and existing user names cannot contain HTML special characters; there is no URL parameter prefill (`getParameter()` in system.js is never called). No reflected-XSS vector. Recommendation (optional): use `textContent` instead of `innerHTML`.

### S-023 (low) – Certificate subject fields unescaped via innerHTML
* **Code:** `elca_client.c:1436-1439 (cert.cgi JSON output)` + `seccert.htm:168-171`
* **Description:** The subject fields CN/AN/O/OU of the installed certificate are output server-side unfiltered as JSON and inserted client-side via `innerHTML`. Attack path requires control over the certificate contents (compromised CA or manipulation of the ELCA exchange). Defense in depth: server-side HTML escaping (analogous to `HtmlEscape`) or client-side `textContent`.
* **Status:** Documented; fix optional (recommendation: with the next web GUI update).

---

## Info Findings

| ID | Description |
|----|-------------|
| S-012 | `api_test.c` bearer token hardcoded as `"password"` (line 254). `ATInit()` is never called -> inactive dead code in the current build. Remove/disable before shipping. **Refined by external round 2 (WBT-26):** no real `APICheckBearer` exists anywhere in the tree — the linked implementation is a weak stub that always succeeds and the `:api/` dispatch sits in the not-authorised branch; see **S-040**. |
| S-013 | `device.key` and `etc/user.bin` unencrypted on the SD card (documented). |
| S-010 | Sessions are bound to the source IP, only 8 slots: several clients behind a shared IP (NAT) displace each other (forced logout). The SID entropy itself is OK (15 bytes TRNG = 120 bits). **Mechanism sharpened (round 3, 28.11.2026):** the displacement is not limited to a competing *login* — `WebSidCreateCookie()` runs on **every** failed SID check (`uhttpd.c:579`, `:609`), and `CreateSID()` (`web_sid.c:295-305`) reuses the entry belonging to that source IP and sets `nAccessGranted = 0` with a fresh random SID. A single cookie-less request from the same source IP therefore logs the logged-in client out. Observed live: a scripted client and a browser on one workstation cannot coexist — each cookie-less request from one kills the other's session. Related: `/login.htm` answers 303 → `/login.htm` whenever the caller has no valid SID, because the `login.htm` exemption at `uhttpd.c:588` sits in the valid-SID branch only (first contact is one redirect hop by design). |

---

## Positive Findings

* TLS configuration excellent (testssl.sh 96/A+; TLS 1.2+1.3, ECDSA P-256, forward secrecy)
* Security headers complete (HSTS, CSP, XFO, XCTO, Referrer-/Permissions-Policy); HTTP(80) redirects to HTTPS, HSTS correctly max-age=0 there
* Session cookie: `HttpOnly; SameSite=Lax`; SID entropy from hardware TRNG; 3-minute timeout; IP binding
* Login lockout present (3 attempts / 60 s) and effective in the reset2 brute-force path
* TOTP: HMAC-SHA1, 30 s window with -30 s tolerance, 10-byte TRNG secret, disabling only with the password
* `UriUnescape` neutralizes path traversal (`..`), multipart upload with buffer limits (Info->Error instead of overflow)
* Header parsing with a fixed limit (HTTP_MAX_REQUEST_SIZE=256) – overlong header lines are truncated instead of overflowing
* CGI handlers (NetSet, TimeSet, TimezoneSet, TimeNTPSet) consistently check `PERMISSION_ADMIN` before settings are written; otherwise 303 to /403.htm
* SNTP server: fixed packet size (Size == sizeof(SNTP_PACKET)), no processing of payload data -> no parser attack surface
* TNP/UDP: packet length, magic, size and version are checked before the handler runs
* Web GUI: no `document.cookie` access (HttpOnly SID stays invisible to JS), no `eval`/`document.write`, no URL parameter processing; all state-changing actions are POSTs -> CSRF covered by POST-only + `SameSite=Lax` session cookie; dynamic outputs originate exclusively from own CGIs with bounded formats
* Session table: slots are bound to the client IP and reused, so anonymous request flooding cannot trivially exhaust the 8 session slots (external review observation)
* Upload buffers are bounds-checked (chunked writes against tracked size, error flag on short writes); the DHCP lease pool is clamped to `DHCP_IP_MAX_SIZE` and kept inside the /24 (external review)

---

## Open Points (next steps)

1. ~~S-001 fix~~ – implemented **and verified on target** (24.11.2026); ~~S-021~~ – verified (5x invalid JSON, device stable)
2. ~~S-002 takeover PoC~~ – confirmed as a demo by the owner, no PoC needed; production recommendation documented
3. ~~S-003~~ – fix implemented (24.11.2026, streamio.c s_printf); ~~S-019~~ – fix implemented (HtmlEscape in ip_dhcpserver.c); ~~S-021~~ – fixed together with S-001
4. ~~web_cgi.c permission check~~ – positive, exception see S-017 (TimeSyncSNTP)
5. ~~ip_tnp.c, ip_sntpserver.c, ip_dhcpserver.c~~ – completed (S-015, S-018, S-019, S-020; SNTP server and DHCP option parsing memory-safe); open: `web_ssl.c`, `elca_client.c`
6. ~~Web GUI JS~~ – completed (24.11.2026): no document.cookie/eval, no URL parameter processing, CSRF covered by POST-only + SameSite=Lax; remaining findings S-022 (info) and S-023 (low) documented
7. ~~Firmware version~~ – completed (24.11.2026): boot message shows v1.41 (build Nov 24 2026), identical with the source state (project.h: PROJECT_VER_* = 1.41). Device and source are in sync.
8. ~~External review round findings S-024…S-035~~ – S-024/S-025/S-026 **fixed and verified (28.11.2026)**; S-027…S-035 documented, prioritization pending.
9. **External review round 2 findings S-036…S-041:** documented (see section "External Review Round 2"). **S-036 (WBT-21) and S-038 (WBT-24) fixed in the working tree (28.11.2026)** — patches ported from the round 2 build tree `tinyone-wbt-b`, merged on top of the round 1 fixes (S-003/S-005/S-006 preserved); the round 2 refinements of the S-001 fix are also in (negative Content-Length clamp in uhttpd.c, `WEB_JSON_MAX_BODY_SIZE` 32 kB in ipweb.h, `wLen+1` allocation, unified WBT-27 cleanup block in web_json.c). **The merged image was rebuilt and flashed (28.11.2026); the on-target regression passed:** login/PBKDF2 OK, WBT-27 path (`abc` body -> clean `err:-3`, device stable), 32 kB body boundary (32768 processed, 32769 rejected before allocation), WBT-24 origin-form (400 without slash, 307 with slash, traversal routing unchanged), S-025 lockout (3rd wrong after reset1 = `err:-2`). **S-042 (new, found during this regression): lazy lockout expiry — see finding.** **S-037, S-039 and S-042 fixed and on-target verified (28.11.2026):** login OK, lockout expiry via pure login.cgi POSTs confirmed (65 s -> `err:0`), public extensions still served without session, page delivery unaffected. S-040, S-041 open. WBT-18 withdrawn by the reviewer. Next free ID: **S-052** (see point 11).
10. **S-041 tamper-safe INIT mode:** software-only design available as `reviews/s-041.md` (console-gated first-user setup, no hardware change) – implementation candidate for the next maintenance round; physical tamper protection deferred by owner decision.
11. **TAL allocator review (tal_b3/core):** S-043…S-051 documented (see section "TAL Allocator Review"). **S-048 resolved as theoretical, S-047 downgraded to latent and debugger-verified (28.11.2026)** — BP2 (web_ssi.c:1221) fired per session exactly as predicted (A: 6 hits, SID 00CC9D3E…; B: 1 hit, SID 00891290…; same reused hs slot, separate SIDs), BP1 (mod_ssi.c:191) never fired: the static varname path is not used by shipped pages. Remaining debugger items from the round 2 runbook: WBT-14 - positive path live-verified 28.11.2026 (unicast DISCOVER/OFFER/REQUEST/ACK, lease table correct), WBT-14 fully verified and closed (28.11.2026): positive path (DISCOVER/OFFER/REQUEST/ACK) and negative path (malformed option 12, length 250 vs ~10 bytes: no crash, hostname clamped to SHORT, valid OFFER) - the S-026 guards demonstrably work. WBT-16: crash-probe performed 28.11.2026 (10 malformed mDNS queries to UDP/5353 + 10 to LLMNR/5355, no crash, device fully responsive - benign OOB read confirmed); only the optional BP walk-observation and the actual fix remain open. Side notes: one-session-per-source-IP confirmed live (S-010); the apparent statmem.htm 404 was a wrong request path - the pages live under /main/ (device and repo content consistent, no web update needed). S-043 and S-045 implemented and on-target verified (28.11.2026, talmem.c - 200-request soak, all pools at exact baseline); S-044 (canary hardening, ~30 lines) remains the recommended defence-in-depth investment. Next free ID: **S-059**.
12. **Round 3 (tcts / tal_b3 core / regression):** S-052…S-058 documented (see section "Round 3"). **S-053 confirmed latent by the maintainer (28.11.2026):** all task stacks are 8-byte aligned and the sizes are multiples of 8, so the alignment path in `OS_TaskCreate()` is never taken in this build. **S-027 re-checked: still not fixed** (see its status line). Regression pass over all round-2 fixes: S-003/S-004/S-011/S-036/S-037/S-038/S-039/S-042/S-043/S-045 confirmed fixed. **D-2 and D-7 measured (28.11.2026)** — idle table, mode-stack table (`User/System 112/1024`, `IRQ 28/512`, FIQ/SVC/ABT/UND all 0) and an under-load table on the shipping **`RAM Release` (`-O2`)** build: **8 × `WebClientTls` at 3696/6144 = 60.2 % (2448 B free)** for a TLS handshake plus one static-file GET; the same test at `-O0` gave 5400/6144 = 87.9 %, so optimisation removes 31.6 % (`.text` 867 KB → 395 KB). **S-052 is therefore not escalated** — it stays "high, mitigation missing", with 2448 B as the measured unauthenticated margin. **D-4 answered without the debugger:** `sizeof(switch_frame_t)` = **40 B** — the build is soft-float (soft-float helpers in both maps, 28-byte IRQ trampoline, inert `arm_fpu_type`), so the FPU block is compiled out; §5 of the round 3 report was corrected accordingly, as was S-054, which is **downgraded medium → low** (the mode stacks are never entered; the C ISRs run on the interrupted task's stack instead). An initial concern that the `RAM Release` configuration might drop `INITIALIZE_STACKS`/`RTOS_TCTS` was **tested and retracted** — the maintainer built and flashed it unchanged and the 28-byte IRQ trampoline in Release proves the definitions are inherited. **D-3 was answered without the debugger** — the build tree contains a current linker map (`source/prj/RAM Debug/tiny-one.map`, 28.11.2026) that resolves the static layout (see the S-027 status line); the map is a reusable source of ground truth for address/size questions and for `_MAX_WEB_CLIENT_TASKS`/`__STACKSIZE_*` values. D-5 (negative-SID live probe) is now optional and was not approved; D-6 (breakpoint on `TAL_FATAL`) not executed. **S-058 was merged into the registry after the maintainer confirmed it (28.11.2026): no watchdog is active.** Round 4 candidates: `talcom.c` blocking TX loops without timeout (`talcom.c:662`, `:720`), `talcan.c`, the `lwip_port` glue around `lwip_socket_dbg_get_socket()`. **Round 3 is closed (28.11.2026); the deep CGI/SSI stack sample was dropped and D-5/D-6 were not executed — see the report's §9 closure summary.**

---

## External Review Round (Qwen3.8-Flash-Next, November 2026)

An independent white-box review was performed with the AI assistant **Qwen3.8-Flash-Next**
(Halogen server on a Strix-Halo machine): a single 90-minute pass against the original
v1.40 sources and the live target, findings only (no fixes). The complete report, the
generalized test plan and a debugger runbook are kept under `wbt-archive/`
(`wb-review-report.md`, `wb-test-plan.md`, `wb-debugger-runbook.md`). All valid findings
are merged into this document as **S-024…S-035**. Full mapping of the 20 reported findings:

| WBT | Merged as | Note |
|-----|-----------|------|
| WBT-01 | S-002 | duplicate, independently confirmed (request-code leak live, derivation in code) |
| WBT-02 | S-001 | duplicate, independently confirmed |
| WBT-03 | S-024 | new |
| WBT-04 | S-015 (+ S-018 side note) | duplicate + refinements: `resetcfg` clears network/time config only (credentials survive); ES mode verified OFF on target |
| WBT-05 | S-025 | new |
| WBT-06 | S-007 | duplicate |
| WBT-07 | S-004 + S-011 + S-027 | duplicate + new negative-index extension |
| WBT-08 | S-028 | new |
| WBT-09 | S-029 | new |
| WBT-10 | S-030 | new |
| WBT-11 | S-031 | new |
| WBT-12 | S-032 | new |
| WBT-13 | S-019 (fix note: drop CSP `unsafe-inline`) | duplicate, recorded there |
| WBT-14 | S-026 | new – CORRECTS the earlier "memory-safe" verdict in S-020 |
| WBT-15 | S-019 | duplicate |
| WBT-16 | S-033 | new |
| WBT-17 | S-034 | new |
| WBT-18 | **rejected** | LLMNR multicast group 224.0.0.252 is correct per RFC 4795/IANA; the proposed change to 224.0.0.253 would break LLMNR. **Withdrawn by the reviewer in round 2 (28.11.2026)** — the round 1 rejection is formally closed |
| WBT-19 | S-008 | duplicate; its migration idea (verify-old/re-hash-new on login) is better than the hard cutover used in v1.41 |
| WBT-20 | S-035 | new, verified in code |

### S-024 (medium, latent) – Upload/upgrade CGIs missing the PERMISSION_ADMIN check
* **Code:** `web_cgi.c:1266 (Upload())`, `web_cgi.c:1339 (Upgrade())`; sinks in `common/src/fs.c` (`fs_Upload`, `WebUpload`, `FwUpload`, `fs_UpgradeWeb/Fw` -> SD card, reboot). Contrast: the configuration CGIs all check `PERMISSION_ADMIN` (see S-017).
* **Description:** the two most dangerous handlers (firmware replacement, web image activation) run for ANY authenticated session without the permission guard used elsewhere. Latent in the shipped build (single-admin construction: multi-user block is `#if 0`, no user-creation API), but a loaded trap – enabling multi-user without adding the guard ships a persistent firmware-replacement vulnerability.
* **Fix:** add the standard guard at the top of both handlers; better: a central per-CGI permission table in the dispatcher.
* **Status:** **Fix implementiert (28.11.2026):** `PERMISSION_ADMIN`-Check in `Upload()` und `Upgrade()` (web_cgi.c), analog zu NetSet/TimeSet etc. Admin-Regression bestanden (Web-Update erfolgreich durchgefuehrt).

### S-025 (medium) – Login lockout counter reset via reset1 (brute-force bypass)
* **Code:** `web_login.c:507` (`WebSidErrorCntSet(0)` in the reset1 branch), counter in `web_sid.c:117`.
* **Description:** a successful `reset1` for a valid user (no credentials required) clears the global login error counter. Interleaving `reset1` with wrong-password attempts keeps the counter below the threshold indefinitely – the 3/60 s lockout (see S-009) provides no protection against a determined online guesser. Global-block behaviour observed on target.
* **Fix:** do not touch the login error counter from the recovery path; track failures per (user, source address); one authoritative block state.
* **Status:** **Fix implementiert (28.11.2026):** `WebSidErrorCntSet(0)` aus dem reset1-Zweig entfernt (web_login.c). **On-Target verifiziert:** 2x falsch -> reset1 -> 3. falsch = `err:-2` (BLOCKED). Vor dem Fix waere der 3. Versuch `err:-1` gewesen. **Re-verified on the merged build (28.11.2026):** identical result. **Refinement found during re-verification:** the 60 s expiry of the block is *lazy* — it is only evaluated when login.htm is served (SSI `sys_login_blocked_time`), login.cgi alone never lifts the block; see **S-042**.

### S-026 (high) – DHCP option parser reads past the receive buffer
* **Code:** `ip_dhcpserver.c:844-950 (DecodeOptions())`, reached from `DHCPTask()` (`:1197`).
* **Description:** the loop bound `End` is only checked at the loop head; an option length byte is never validated against the remaining datagram size. An option header near the end of the datagram with a large length makes `memcpy` read up to ~250 bytes past the 576-byte `RxBuffer` into adjacent statics (`TxBuffer`, `MsgRxOptions`, `IPList`); leaked bytes can end up in the lease table (info disclosure). Sub-defects: option 53 reads a byte without a length check; options 50/51 copy 4 bytes unconditionally. **This corrects the earlier "memory-safe" verdict in S-020.**
* **Fix:** make every option handler bounds-aware (`len <= End - Options` before copying, copy `MIN(len, sizeof(dest)-1)`), abort on malformed options.
* **Status:** **Fix implemented + live verified (28.11.2026):** `DecodeOptions()` komplett mit Bounds-Checks ueberarbeitet (ip_dhcpserver.c) - jedes Options-Handler prueft Laengenbyte und Datenbereich gegen `End`. **Live verified (28.11.2026):** with the DHCP server temporarily enabled (pool 192.168.1.90-99, 2 min lease), a crafted unicast DISCOVER was answered with a correct DHCPOFFER (yiaddr=192.168.1.90) and the following REQUEST with a DHCPACK; the lease appeared in dhcps_table.cgi with correct MAC, IP, remaining lease time and the hostname from option 12 - the rewritten parser handles real DHCP packets end-to-end - confirmed from BOTH sides: the device serial terminal logged the complete exchange (Discover/Offer/Request/Ack, matching transaction ID 0xDEADBEEF), which also documents the DHCP module message logging as a positive observability feature. **Negative test passed (28.11.2026):** a DISCOVER whose option 12 declared length 250 with only ~10 bytes remaining was processed without a crash; the lease table shows the hostname clamped to the actually available bytes (SHORT) - no OOB copy, no garbage, the server answered with a valid OFFER and continued normally. WBT-14/S-026 is now fully verified on target (positive and negative path).

### S-027 (medium) – Unvalidated (negative) SID slot index in atoi parsing
* **Code:** `web_sid.c` – `atoi(Hex)` index pattern in `WebSidCheck()`, `WebSidCheckAccessGranted()`, `WebSidInvalidate()`, `WebSidLogoutTime()`.
* **Description:** the parsed slot index is only checked against the upper bound (`nIndex < SID_LIST_CNT`). A cookie beginning with `-1` yields `atoi("-1") == -1` -> `SIDList[-1]` out-of-bounds read; non-digit pairs silently map to 0 (index collision, see S-031). Extends S-004/S-011.
* **Fix:** require two decimal digits and validate `0 <= nIndex < SID_LIST_CNT`; ideally look sessions up by the full random SID instead of an encoded index.
* **Status:** open (documented, not fixed). **Round 3 re-check (28.11.2026): still not fixed** at all four sites (`web_sid.c:489`, `:552`, `:693`, `:922` — upper bound only). New detail: the reachable negative range is `-9 … -1` (only two cookie characters reach `atoi`); `WebSidLogoutTime()` feeds the out-of-bounds `dLastAccessTimeSec` into the `sys_logout_sec` SSI variable (`web_login.c:358-366`), which prints it — a disclosure channel if the precondition at `web_sid.c:926` can be met; and `WebSidCheck()` can *return* a negative index (`web_sid.c:512`), which `WebSidGetPermission()`/`WebSidGetUser()` (`web_sid.c:717-727`, `:738-751`, same missing lower bound) would use as the permission mask. The `memcpy` half of this finding class **is** fixed via S-004, so the entry is now partially fixed. **Neighbour layout resolved from the linker map (28.11.2026, no debugger needed):** `sizeof(sid_t) = 72`, `SID_LIST_CNT = 8`, `SIDList` at `0x8013ff40`; the reachable window below it (9 × 72 = 648 B) contains `ListTable` (32 CGI handler pointers, `0x8013febc`), `UploadBuffer`, `wServerPort`, `nNumThreadsMax`, `nNumThreads` and the **bottom of `ClientStack[31]`** (the deepest frames of web worker 31). So the OOB read touches the CGI handler pointer table and another worker's stack; the write side (`:501-502`, `:509`) would land in the same window but requires the OOB memory to equal both the attacker IP and the 32-byte SID, so it is not practically reachable — severity stays medium. **Fix implemented (28.11.2026):** lower bound `nIndex >= 0` added at all four `atoi()` sites (WebSidCheck, WebSidCheckAccessGranted, WebSidInvalidate, WebSidLogoutTime) plus defense-in-depth lower bounds in `WebSidGetPermission()` and `WebSidGetUser()` (web_sid.c, 6 one-line guards). The negative window (-9…-1) is fully closed; garbage-to-0 collisions remain gated by the 32-byte StrSID comparison. **On-target verified (28.11.2026, new build):** all five probes answered 303 with the device fully stable - negative index (-1, -9), upper bound (99), garbage (ab), and signed (+1); the negative window is demonstrably closed.

### S-028 (low) – TLS fail-open: InitTls() failure silently serves the GUI over cleartext HTTP
* **Code:** `web_ssl.c:482-519` (InitTls() failure -> `gRedirectHTTPtoHTTPS` stays 0; the plain HTTP server is started unconditionally; the TLS server task is created even when `IP_WEBS_SSLStart()` returns -1).
* **Description:** if the certificate chain or device key cannot be loaded, the device silently degrades to a cleartext web server on port 80 that still accepts real credentials and session cookies. The fallback itself is documented ("Without these files, only HTTP is supported"), but the degradation is not surfaced to the operator.
* **Fix:** fail closed (no login/CGIs on port 80 when TLS is unavailable), surface the condition persistently (LED/terminal/GUI banner).
* **Status:** open (documented, not fixed).

### S-029 (low) – Unchecked returns / missing NULL checks in the TLS accept path
* **Code:** `web_ssl.c:293, :319, :435-436, :246`.
* **Description:** `mbedtls_ssl_setup()` return ignored; the error path resets/frees a partially initialised context; `pSock = lwip_socket_dbg_get_socket(...)` is dereferenced without a NULL check in the production accept path; the CA chain is configured despite `VERIFY_NONE`.
* **Fix:** check every return value, guard pointers, drop the debug accessor in the production path.
* **Status:** open (documented, not fixed).

### S-030 (low) – NULL dereference in the upload handler when the multipart form lacks the `type` field
* **Code:** `web_cgi.c` upload path (`Info->pType` remains NULL if the field is absent; later dereferenced).
* **Description:** a multipart POST without a `type` field leaves `pType == NULL` -> NULL dereference (crash) in the upload handler.
* **Fix:** validate that all required multipart fields were present before using them.
* **Status:** open (documented, not fixed).

### S-031 (low, latent) – SID slot index encoding collides for slots >= 10
* **Code:** `web_sid.c` – `sprintf("%02X", nIndex)` (hex) vs. `atoi()` (decimal) parse; same root as S-027.
* **Description:** slot indices >= 10 encode as "0A".."0F", which `atoi` parses as 0 – a silent collision with slot 0. Latent while `SID_LIST_CNT` is 8; becomes real for any configuration with 10 or more slots.
* **Fix:** parse the index with the same base it was written with, or drop the index-in-cookie design entirely (see S-027).
* **Status:** open (documented, not fixed).

### S-032 (info) – TNP discovery response discloses device data
* **Code:** `ip_tnp.c` (`SendResponse()` broadcast).
* **Description:** any LAN host receives MAC, IP configuration, device name, mDNS name and firmware version from an unauthenticated discovery request. Mostly by design (TNE tooling), but it is also the recon source that makes the MAC "gate" of S-015 worthless and feeds version disclosure.
* **Fix:** consider restricting the response (e.g. to a setup window), or accept as documented behaviour.
* **Status:** open (documented).

### S-033 (medium) – mDNS/LLMNR name parsing without length validation
* **Code:** `ip_mdns.c:387-390 (HandleMDNSRequest())`, `:482-486 (HandleLLMNRRequest())`.
* **Description:** the name scan walks until a zero byte with no reference to the received datagram size (`Size` is overwritten before use); `bNameLen` is a uint8_t (wrap-around possible); the mDNS question loop is bounded only by the attacker-chosen QDCOUNT (up to 65535 iterations). OOB read into adjacent statics. Live reachability confirmed: both responders answered on UDP/5353 and UDP/5355.
* **Fix:** pass the datagram end into the handlers and bound every name scan and loop; drop queries with unterminated names.
* **Status:** **Fix implemented (28.11.2026), on-target verified (28.11.2026):** both handlers reject datagrams shorter than the DNS header, scan the name with a 16-bit counter bounded by the end of the received datagram (fixes the uint8 wrap-around), drop queries with unterminated names, and bound the type/class reads and every question step; the attacker-chosen QDCOUNT loop is implicitly bounded, every iteration must consume datagram bytes below the datagram end. Verification on the new build: valid A-queries still answered correctly on both ports (mDNS via multicast 224.0.0.251: Flags 0x8400, ANCount 1, own IP in the answer; LLMNR unicast: Flags 0x8000, ANCount 2), 10/10 unterminated-name queries dropped on each port, the 256-byte datagram without a single 0x00 dropped, 1/5/11-byte datagrams survived, device fully responsive (HTTPS 303) before and after, 200-request soak with all five pools back at their exact baseline (zero leak). Probe script: `wbt-archive/mdns-s033-probe.ps1`. **Live crash-probe passed (28.11.2026):** 10 malformed mDNS queries (name label without 0x00 terminator, no zero bytes in the name region, packet ends after the label) to UDP/5353 plus 10 more to UDP/5355 (LLMNR) - the device survived both runs fully responsive (HTTPS alive before and after): the unbounded name scan terminates on adjacent static memory in practice (benign OOB read, no DoS). The optional debugger observation of the walk is documented in the round 2 runbook.

### S-034 (medium) – SNTP client accepts an unauthenticated, unverified time value
* **Code:** `ip_sntp.c:199-246 (IPSntpTimeGet())`.
* **Description:** the reply is not bound to the request (originate timestamp never compared), mode/version are unvalidated, and there is no sanity window. A forged UDP/123 reply can jump the clock: TOTP as the second factor breaks (denial of the second factor), and X.509 validity is evaluated against a wrong time. Basic checks (stratum 0, leap indicator, port) do exist.
* **Fix:** require originate-timestamp match + server mode + sanity window; see also the TOTP documentation note that the clock must be correct.
* **Status:** open (documented, not fixed).

### S-035 (low) – WebUserGetTOTPSecretBase32() never returns success
* **Code:** `web_user.c:1058-1083` (verified in code).
* **Description:** `rc` is initialised to -1 and never set to 0; success is only recognisable via the output buffer. Masked today because the only caller (`sys_login_totp()`, `web_login.c:234-245`) ignores the return value; future callers will mis-handle enrolment, and the "ISALREADYENABLED" magic string can be mistaken for a secret.
* **Fix:** set `rc = 0` on success, use a distinct return code for "already enabled" instead of the magic string, make the caller check the result.
* **Status:** open (documented, not fixed).

---

## External Review Round 2 (Qwen3.8-Flash-Next, 28.11.2026)

A second pass with the same reviewer model, prompted to revisit the two open items from round 1:
the rejected WBT-18 (LLMNR multicast group) and the previously excluded `uhttp/src/os/tcts/streamio.c`.
The test plan's scope chapter (section 4) was restructured for this round into a per-file provenance
test (4.1), genuine third-party exclusions (4.2) and deferred project code (4.3). The complete
report is kept under `wbt-archive/` (`wb-review-report-2.md`, `wb-test-plan-2.md`,
`wb-debugger-runbook-2.md`). Round 2 re-reviewed all round-1 findings, **withdrew WBT-18 with a
documented RFC-based rationale**, applied a patch round (WBT-21, WBT-02, WBT-24, WBT-27 — built,
flashed, legitimate login verified on target) and reported eight new findings WBT-21…WBT-28.
New findings are merged below as **S-036…S-041**; WBT-22 and WBT-27 are independent confirmations of
S-003 and S-021. The round also introduced a Class A/B distinction (undocumented defect vs.
documented demonstration feature, based on the project documentation at emb4fun.de).

| WBT | Merged as | Note |
|-----|-----------|------|
| WBT-18 | — | **withdrawn by the reviewer** — round 2 confirms 224.0.0.252 is correct (RFC 4795); the round 1 rejection is formally closed |
| WBT-21 | **S-036** | new, **critical** — pre-auth heap overflow in StreamUpdateBufferJson, in the previously excluded file |
| WBT-22 | S-003 | duplicate, independently confirmed; adds the comparison with the correct vasprintf form of the Nut port |
| WBT-23 | **S-037** | new — extends the S-029 NULL-check pattern to 5 sites |
| WBT-24 | **S-038** | new — UriUnescape NULL return (unauthenticated heap leak) |
| WBT-25 | **S-039** | new — strstr allowlist (latent) |
| WBT-26 | **S-040** | new, critical-if-enabled — refines S-012: no real bearer check exists at all, dispatch sits in the not-authorised branch |
| WBT-27 | S-021 | duplicate, independently confirmed; cleanup block patched and exercised on target |
| WBT-28 | **S-041** | new, **high** — SD-card user.bin deletion -> INIT-mode admin takeover; reproduced on target |

### S-036 (critical) – StreamUpdateBufferJson copies the buffered remainder instead of the requested count (pre-auth heap overflow)

* **Code:** `uhttp\src\os\tcts\streamio.c:175-250`, called from `IP_JSON_ParseHS()` (`web_json.c`)
* **Description:** the copy loop clamped neither the copy length to the requested count nor the buffered remainder: whenever more body bytes were already buffered in `strm_ibuf` (up to 1460 bytes from a single `_recv`) than the caller requested (`Content-Length`), the `memcpy` wrote past the destination. The precondition is trivial — headers and body in one TCP segment leave the body prefix in the buffer. Pre-auth: `IP_JSON_ParseHS()` is the first call in `Login()` before the lockout check and before any credential is examined; `login.cgi` needs no login. **Orthogonal to S-001:** it still overflows when allocation and requested length agree — fixing S-001 alone does not close it.
* **Fix:** clamp inside the primitive (`if (strm_siz > siz) strm_siz = siz;`, merged with the S-001 destination-size parameter); the report additionally recommends advancing `strm_ipos` by the consumed amount and rejecting a body that overruns the declared length.
* **Status:** **Fix implemented (28.11.2026):** built and flashed in the round 2 patch round, legitimate login verified on target; the report's patch test also exposed a **latent reliability path** (any legitimate body whose final segment tail exceeds the declared length overran by the tail size, e.g. a 3000-byte body by 20 bytes) — also closed by the clamp. **Tree sync completed (28.11.2026):** the full patch version from the round 2 build tree (`tinyone-wbt-b`) is now in this working tree — `cap` semantics (never write more than the caller owns, reject `cap < siz`), NULL checks, copy clamped to min(buffered, requested, cap) and `strm_ipos` advanced by the consumed amount, so leftover buffered bytes are no longer re-read on keep-alive connections. This replaces the earlier S-001 `data_size` parameter. **On-target regression (28.11.2026, merged build):** legitimate 30-byte login OK; a 32768-byte body is processed normally (field-extraction error), a 32769-byte body is rejected before any allocation. Note: on the over-limit path the declared body is never read, so the server responds and closes while ~32 kB remain unread — the connection reset can overtake the error response (curl reports a reset instead of `err:-3`); cosmetic, no security impact. A body-drain or an early `Connection: close` would polish it.

### S-037 (low) – lwip_socket_dbg_get_socket() dereferenced unchecked in the stream I/O path

* **Code:** `uhttp\src\os\tcts\streamio.c:91-92, 114-115` (same pattern: `responses.c:186`, `web_ssl.c:435` = S-029, `ip_dhcpserver.c:1162`)
* **Description:** five sites dereference the lwIP debug accessor without a NULL check; `_recv`/`_send` sit on the hot path of every connection. Extends the S-029 pattern. Secondary: a socket with an SSL context but without `StreamInitSsl()` silently fakes a disconnect instead of reporting the misconfiguration.
* **Fix:** NULL check at every site; better: store the SSL context pointer alongside the stream at accept time and stop reaching into lwIP internals via the debug hook.
* **Status:** **Fix implemented (28.11.2026):** NULL checks at all five sites — `_recv`/`_send` (streamio.c, fail cleanly with -1), header emission (responses.c, `is_ssl` only set on a verified socket), TLS accept path (web_ssl.c, the socket structure is now fetched and validated before the client task is created; on failure the existing memory-error cleanup frees everything and closes the socket), and the DHCP port hack (ip_dhcpserver.c, poke skipped on a NULL structure). **On-target verified (28.11.2026):** normal page delivery through the modified `_recv`/`_send` hot paths unaffected (login, pages and CSS all 200/303 as expected).

### S-038 (medium) – UriUnescape() returns NULL for a non-absolute request-URI (unauthenticated heap leak)

* **Code:** `uhttp\src\utils.c:87-96`, called from `uhttpd.c:365/366`
* **Description:** a request line whose URI does not begin with `/` (e.g. `GET login.htm HTTP/1.1`) makes `UriUnescape()` return 0 **after** the `xstrdup()` allocation — the buffer's only reference is lost, and teardown frees NULL. Each such request leaks `strlen(uri)+1` bytes from the `XM_ID_WEB` pool — unauthenticated heap exhaustion. Downstream `strcmp(req->req_url, ...)` can additionally NULL-deref once a session exists. Related to, but distinct from S-005 (OOB read in the same function, already fixed).
* **Fix:** reject non-origin-form URIs with 400 Bad Request in the caller before allocating; make `UriUnescape()` never return NULL. The `.`/`/` anti-traversal collapsing must be preserved (the report verified byte-identical output for 34 test URIs, including traversal payloads).
* **Status:** **Fix implemented (28.11.2026):** patch taken over from the round 2 build tree (`tinyone-wbt-b`) — origin-form check (400 Bad Request) in `HttpParseHeader()` before anything is allocated (uhttpd.c), `UriUnescape()` rewritten to never return NULL, with the anti-traversal filter applied unconditionally and byte-identical output for absolute paths (utils.c). **On-target verified (28.11.2026, merged build):** `GET login.htm` (no leading slash) -> 400 Bad Request; `GET /login.htm` -> 307 Temporary Redirect; traversal payload routing unchanged.

### S-039 (low, latent) – strstr() used as the public-extension allowlist

* **Code:** `uhttp\src\uhttpd.c:564-578`
* **Description:** `strstr("bmp:css:gif:ico:jpg:js:png:svg", mt->media_ext)` tests for a substring, not a token; an empty `media_ext` also passes (`strstr(haystack, "")` returns the haystack). No currently registered extension (`pdf, js, jpg, ico, html, htm, gif, css, cgi, bmp` plus the `txt` fallback) is a substring, so the check happens to behave — but a future registration silently bypasses the session check.
* **Fix:** token-exact matching with sentinels (`":ext:"` in `":bmp:css:gif:ico:jpg:js:png:svg:"`).
* **Status:** **Fix implemented (28.11.2026):** new helper `ExtIsPublic()` in uhttpd.c — token-exact match with sentinels (`":bmp:css:gif:ico:jpg:js:png:svg:"`), empty and partial extensions rejected; the registered extension set is unchanged, so the served behaviour is identical. **On-target verified (28.11.2026):** /js/system.js unauthenticated -> 200 (public extension served), /index.htm -> 303 (gated), /login.htm -> 200 (special case intact).

### S-040 (critical if enabled — currently not compiled, latent) – API bearer check is a stub that always succeeds, :api/ dispatch in the not-authorised branch

* **Code:** `uhttp\addon\src\mod_api.c:181-187` (weak `APICheckBearer`), dispatch `uhttpd.c:594-607`
* **Description:** `APICheckBearer` is a weak stub returning 0 (= token valid), and **no strong definition exists anywhere in the tree** — the stub is what gets linked. The `:api/` dispatcher sits in the `nMustRedir` (not-authorised) branch, making the stub the only gate: with `IP_WEB_API_SUPPORT` enabled, any TLS client reaches every registered endpoint with no session, token or credentials. Refines S-012: the hardcoded demo token in `api_test.c` is not the real risk — no real check exists at all.
* **Fix:** default-deny (`return -1`) or drop the weak symbol so the link fails until a real check exists; build-time guard so `_IP_WEB_API_SUPPORT == 1` cannot link against the stub; move the dispatch or document token-only auth.
* **Status:** open (latent — `IP_WEB_API_SUPPORT` is undefined in this build, `mod_api.c`/`web_api.c` compile to empty units).

### S-041 (high as deployed) – Deleting SD0:/etc/user.bin drops the device into first-user INIT mode (full admin takeover, no credential)

* **Code:** `web_user.c:519-536` (`UserDBRead()` failure -> `nMustInitDB = 1`), `web_login.c:416` (INIT branch), `web_user.c:601-615` (`WebUserFirstUserSet`)
* **Description:** the absence of the credential store is treated as a first boot, not as tampering. With SD-card write access: delete `SD0:/etc/user.bin`, power-cycle -> the device comes up in INIT mode and the first `login.cgi` POST installs an arbitrary admin password (`dPermission = 0xFFFFFFFF`, `USER_MODE_NORMAL` = TOTP off — a silent 2FA downgrade). The legitimate operator only sees "Incorrect username or password" — indistinguishable from an honest typo. A stealthier variant (rename the file aside, take over, rename it back) leaves the owner's password working while the attacker keeps a valid full-admin session.
* **Fix:** separate first boot from tampering — if `nvm.bin` exists but `user.bin` does not, refuse INIT mode, set a persistent tamper flag and require an explicit physical action; require physical presence for first-user setup; loud INIT banner and log entry; monotonic commissioning counter in `nvm.bin`; a CRC failure must not be treated as a first boot.
* **Status:** open (design decision documented). **Reproduced on target (28.11.2026)** while triaging the post-patch login failure — the card's `user.bin` had been deleted; the pre-existing accounts, salts and TOTP seeds were lost in the process (the report notes this as a change of the review baseline). **Design available (28.11.2026):** a software-only fix closing the network path is planned in `s-041.md` – console-gated first-user setup (TRNG one-time code on the serial terminal, required together with the first password; no hardware change). Physical tamper protection deliberately deferred by the owner. See Open Point 10. **Owner sequencing (28.11.2026):** S-002 and S-041 are deliberately implemented last - the owner wants all Cortex-M changes running first (NXP MCX-N947 / i.MXRT1060), then the remaining security features on the finished platform base.

### S-042 (low) – Lazy lockout expiry: the 60 s login block is only lifted when login.htm is served

* **Code:** `web_sid.c:837-840` (`WebSidLoginBlocked()` returns the flag only) vs. `web_sid.c:851-869` (`WebSidLoginBlockedTime()` evaluates the expiry); callers: `web_login.c:396` (`Login()` -> flag only) and `web_login.c:195-202` (SSI `sys_login_blocked_time`, embedded in login.htm line 14)
* **Description:** the 60 s timeout is evaluated only inside `WebSidLoginBlockedTime()`, which is only called when the SSI variable is rendered — i.e. when login.htm is actually served. `Login()` checks the bare flag. A client that only POSTs to login.cgi (curl, API, automation) therefore stays blocked indefinitely after 3 failed attempts. **Verified on target (28.11.2026):** still `err:-2` more than 3 minutes after the block while only login.cgi was called; immediate `err:0` right after one login.htm page fetch (the SSI evaluation cleared the block, `Seconds = 0`). Browser users self-heal (the page load triggers the expiry); non-GUI clients do not. An attacker on the LAN can use this to lock out any API-based administration until someone loads the GUI or the device reboots. Found during the on-target regression of the merged build — the earlier S-025 verification never re-logged-in after the block, so the lazy expiry went unnoticed in all three review rounds.
* **Fix:** evaluate the expiry in `WebSidLoginBlocked()` itself (run the same `OS_TEST_TIMEOUT` check there and clear `nLoginBlocked`/`nLoginErrorCnt` on expiry), so every check site benefits; `WebSidLoginBlockedTime()` stays as is for the SSI display.
* **Status:** **Fix implemented (28.11.2026):** the expiry is now evaluated in `WebSidLoginBlocked()` itself (same `OS_TEST_TIMEOUT` check as in `WebSidLoginBlockedTime()`), so every check site — including `login.cgi` — lifts the block after 60 s without the login page ever being loaded. **On-target verified (28.11.2026):** 3 wrong attempts -> block; then 65 s of pure login.cgi POSTs without any page fetch -> login `err:0`. Before the fix this exact sequence stayed `err:-2` indefinitely.

---

## TAL Allocator Review (tal_b3/core, 28.11.2026)

Prompted by the round 2 external report (section 6.4.3: *"talmem.c first — it is the allocator behind xmem.h and therefore behind WBT-02, WBT-21, WBT-22 and WBT-24: what the pool can and cannot detect determines the blast radius of all four"*), a focused **read-only** review of the project's central dynamic memory management was performed with GLM-5.3 (no changes applied). Scope: `tal_b3/core/src/talmem.c` (905 lines) + `talmem.h` + the pool wiring (`xmempool.c`, `xmem.h`) and the only live `xrealloc` caller (`mod_ssi.c`). The StarterWare part of tal_b3 is out of scope (third-party, per plan section 4.2).

**Architecture:** first-fit free list with address-ordered coalescing, 16-byte header (`pNext`, `dSize`, `dListID`, `dObject`), 16 pools (HEAP is the root; FS 64 kB / lwIP 256 kB / WEB 256 kB / mbedTLS 2 MB are carved from it at boot via `xmempool.c`), double locking (semaphore in the public wrappers, IRQ-off in the core), magic markers `OBJ_IN_USE`/`OBJ_IS_FREE`.

**Positive observations:**

* Header layout verified at init (`sizeof(mem_hdr_t) != 16` refuses to start).
* ID validation in every public wrapper (xmalloc/xcalloc/xrealloc/xstrdup, tal_MEM*).
* `free(NULL)`/`malloc(0)` semantics clean; xrealloc preserves the old pointer on allocation failure.
* Pool separation is real defense in depth: a WEB-pool overflow cannot directly reach TLS key material or lwIP structures.
* Per-pool accounting with a peak watermark; observable via the memory info CGI (`web_cgi.c:1273`) and the boot terminal output (`main.c:719`).
* The coalesce logic (head/tail/middle/three-way merges) was traced through all adjacency cases — no logic error found.
* The immediate double free is detected via the magic marker (exactly the S-021 class).

**Verdict on the round 2 hypothesis:** the pool detects honest double frees and makes exhaustion observable, but it **does not contain heap corruption** — there is no canary before or after the user data, and a neighbour header corrupted by an overflow flows unchecked into the free/coalesce pointer arithmetic. Fixing WBT-02/WBT-21/WBT-22/WBT-24 at the call sites (done) was therefore the right priority; the canary hardening below (S-044) would add defence in depth for the next bug of that class. Findings S-043…S-051:

### S-043 (high) – xrealloc()/realloc() copy the NEW size out of the OLD block

* **Code:** `talmem.c:844` (xrealloc) and `:736` (realloc): `memcpy(new, p, size)`
* **Description:** on a growing realloc the copy length is the requested *new* size, so the copy reads past the end of the old allocation and places adjacent heap content into the new block. Same defect class as S-003/WBT-22 (length used instead of capacity). The old size is available in the block header 16 bytes before `p`.
* **Reachability today:** exactly one live caller (`mod_ssi.c:191`, `HttpSsiEchoHandler`) — there the leaked tail is immediately overwritten by the following `memcpy`, so no data escapes today; the libc `realloc` wrapper additionally serves any third-party code.
* **Fix:** copy `min(new, old)` using the header size (small, safe change).
* **Status:** **Fix implemented (28.11.2026):** new helper `MEMGetUsedSize()` (talmem.c) returns the usable size of a valid in-use block (0 for an invalid pointer); realloc and xrealloc now copy min(new, old) - a growing realloc can no longer read past the old allocation, and an invalid old pointer copies nothing (MEMFree still rejects it). **On-target verified (28.11.2026, new build):** device boots, login/PBKDF2 OK, 200-request soak completed with every pool Used value back at its exact baseline (Web 5440 = 5440, zero leak) - the new reject guards and the min-copy path cause no regressions.

### S-044 (high, hardening) – No overflow/underflow detection: talmem has no canaries

* **Code:** `talmem.c` overall design (`mem_hdr_t`, MEMMalloc/MEMFree)
* **Description:** the 16-byte header carries no guard word between itself and the user data, and there is no trailer canary at the block end. `dObject` only guards the FREE path. A heap overflow (the pre-fix S-001/WBT-21 class) therefore silently corrupts the neighbour header; on free, the corrupted `dSize` flows into address arithmetic (MEMFree: `(uint32_t)pMem + pMem->dSize`, `pPrev->dSize += ...`, `pPrev->pNext = ...`) — controlled-write territory within and, via corrupted sizes, beyond the pool. This is the direct answer to the round 2 question: the pool does NOT bound the blast radius of heap corruption, it only provides after-the-fact observability.
* **Fix (recommendation, next maintenance round):** front guard word between header and data plus a rear canary (4-8 bytes, checked and terminal-reported in MEMFree) — about 30 lines, ~8 bytes per block, negligible runtime cost; turns silent corruption into a loud event.
* **Status:** open (design recommendation documented). **Design plan created (`s-044.md`, 28.11.2026):** architecture analysis complete - one allocator (xmempool is a statistics wrapper, so a single change point in talmem.c covers all pools), underflow already covered by the dObject magic (only the overflow side is missing), recommended design is a block-end canary in the alignment padding (no header growth, +16 B only for requested%16==0 allocations inside the fixed pool regions), ~15-25 lines in talmem.c, always-on including release, reaction via TAL_ASSERT consistent with S-052/S-056. Six open decisions and the verification plan (new pool baselines + debugger corruption probe) are documented in the plan. Owner start: pending (after the Cortex-M changes are running, per the S-002/S-041 sequencing).

### S-045 (medium, latent) – Integer overflows in the size paths

* **Code:** `talmem.c:134` (`dSize = (dSize + 15) & ~15` — wraps for dSize near UINT32_MAX into a tiny allocation) and `:782` (`dSize = nobj * size` in xcalloc — no overflow check, unlike standard calloc implementations)
* **Reachability today:** latent — all network-facing sizes are bounded (32 kB JSON body, 2 MB upload, fixed token counts), but the API is a trap for any future call site with attacker-influenced `n * sizeof(x)`.
* **Fix:** reject `dSize > (UINT32_MAX - 15 - sizeof(mem_hdr_t))` before aligning; reject `nobj != 0 && size > SIZE_MAX/nobj` in the calloc wrappers.
* **Status:** **Fix implemented (28.11.2026):** MEMMalloc rejects dSize > UINT32_MAX - MEM_ALIGN - sizeof(mem_hdr_t) before doing anything; calloc/xcalloc compute the element multiplication only when nobj <= SIZE_MAX/size, otherwise the request fails with NULL. **On-target verified (28.11.2026, new build):** device boots, login/PBKDF2 OK, 200-request soak completed with every pool Used value back at its exact baseline (Web 5440 = 5440, zero leak) - the new reject guards and the min-copy path cause no regressions.

### S-046 (medium, latent) – Magic/ID checks are best-effort only

* **Code:** `talmem.c:269-283` (MEMFree object and ID validation)
* **Description:** after a freed block is coalesced and re-allocated, a stale header of the old block lies inside user-data territory. A double free / use-after-free of the stale pointer passes the `OBJ_IN_USE` check whenever the user data coincidentally contains the magic value; the `dListID >= 16` check filters most garbage, but values 0-15 pass and thread a block with attacker-influenced `dSize` into a pool's free list. Combined with S-044 (overflow undetected) this is the free-list corruption chain: overflow -> corrupted header -> free passes -> coalesce writes with garbage sizes. The magic is a tripwire for honest bugs, not an adversary.
* **Fix:** largely mitigated by the S-044 canaries; an additional pool-bounds check in MEMFree (is p inside the owning pool's address range?) would reject forged pointers outright.
* **Status:** open (documented; S-044 first).

### S-047 (medium, live – to confirm with debugger) – mod_ssi.c: static varname buffer shared across all sessions/tasks

* **Code:** `uhttp/src/modules/mod_ssi.c:188` (`static char *varname` in `HttpSsiEchoHandler`), used at `:191-195`
* **Description:** the SSI echo handler runs per connection task (8 TLS + plain HTTP client tasks exist), but the variable-name buffer is a single static pointer shared by all of them. A task switch inside the handler (e.g. blocking on the allocator semaphore under contention) lets session B's SSI processing interleave with session A's: both write through the same `varname` pointer, values of one session can be attributed to the other (cross-session data mixing), and the interleaved xrealloc frees buffers the paused task still references. The final buffer is also never freed (one-time small leak per boot). `HttpSsiHandler` is registered LIVE for .htm/.html (`ipweb.c:467-468`), so every GUI page runs through this code.
* **To confirm:** with the debugger — can two sessions be inside `HttpSsiEchoHandler` simultaneously (dispatch order, yield points, semaphore contention)?
* **Fix:** make the buffer per-session (part of HTTPD_SESSION/HTTP_STREAM) instead of static.
* **Status:** open (documented, not fixed). **Path analysis correction (28.11.2026):** the shipped pages use only the `<%...%>` syntax, which is served by `HttpSsiProcessFile` (per-session `xmalloc` buffer, mod_ssi.c:312) -> `HttpSsiParseExt` (web_ssi.c) -> the SSIList handlers writing directly to the session stream — that path is per-session clean and reentrant-safe. `HttpSsiEchoHandler` with the static buffer is reached only via the classic `<!--#echo var="..."-->` syntax, which no shipped page uses (verified by grep over htdocs). Downgraded from live to **latent**: the multi-task race becomes live only if a future page uses classic SSI syntax. **Debugger-verified (28.11.2026):** BP at web_ssi.c:1221 (match line) fired exactly as predicted per page and session: session A (/login.htm) 6 hits, all with req_sid 00CC9D3E...; session B (fresh admin login, /index.htm) 1 hit, req_sid 00891290... — the SAME reused connection-slot hs address, but strictly separated session data. BP1 at mod_ssi.c:191 (the static varname path) never fired throughout. Side observations: one-session-per-source-IP confirmed live (each new bootstrap from the same IP evicts the previous SID, corroborating S-010), and the initially suspected "outdated device web content" turned out to be a path error on the reviewer side: the GUI pages live in subdirectories (/main/statmem.htm etc.), device and repo web content are consistent - no web update needed.

### S-048 (low, to verify) – s_puts(NULL) if the SSI variable lookup returns NULL

* **Code:** `mod_ssi.c:194-195` (`value = (*ssivar_handler)(hs, varname); s_puts(value, ...)`), `streamio.c:452-457` (s_puts dereferences unconditionally; `HTTP_ASSERT` compiles to nothing in at least one build variant, `compiler.h:53`)
* **Description:** if the registered SSI variable handler returns NULL for an unknown variable name, `s_puts(NULL)` -> `strlen(NULL)` -> crash. Not reproducible today: all shipped pages only reference registered variables, and the web content is admin-controlled. One debugger/terminal check clarifies the lookup's NULL case.
* **Status:** **resolved as theoretical (28.11.2026):** the registered lookup is the default `HttpSsiVarHandler` (mod_ssi.c:446-450), which simply returns the variable name — it can never return NULL, and nobody calls `HttpRegisterSsiVarHandler` to install a different one. For the `<%...%>` path an unknown variable makes `HttpSsiParseExt` return -1 and the command is sent unprocessed (mod_ssi.c:378-379) — no `s_puts(NULL)`. Only a custom handler returning NULL could trigger the crash; none exists. No debugger check needed.

### S-049 (info) – IRQ-off window scales with the free-list length

* `MEMFree` walks the whole free list with interrupts disabled (address-ordered coalesce search, O(n)). With heavy fragmentation the IRQ-off window grows linearly. No hard real-time requirements on this system — design note.

### S-050 (info) – tal_MEMInfoGet clears the peak watermark on read

* `tal_MEMClrUsedRawMemoryMax` runs inside the getter: read-clears-peak. A GUI memory page that is polled never shows true maxima. Surprising side effect, cosmetic. **Live confirmed (28.11.2026):** a second stat_mem.cgi call immediately showed lower peaks (FS 32->0, lwIP 14320->10304, Web 7968->6480, mbedTLS 58768->58144) — the auto-reloading GUI page (5 s interval) never shows true lifetime maxima; the Heap peak reads 0 despite Used 2.9 MB because the boot-time terminal output clears it once after pool slicing.

### S-051 (info) – realloc(p, 0) / xrealloc(p, 0) leak p

* `size == 0` returns NULL early without freeing `p` (POSIX would free). Minor API wart, consistent with the size==0 guards in the wrappers.

**On-target verification (28.11.2026, no debugger):** using the memory statistic CGI (`stat_mem.cgi`, the `tal_MEMInfoGet` caller) as the observability window: after 200 mixed requests (10 GUI pages, keep-alive, one admin session) every pool Used value returned exactly to its baseline (Web: 5440 bytes before AND after — zero leak in the request path, corroborating the WBT-24 fix against the real allocator accounting). The HEAP pool spans almost the whole 512 MB DDR3 (Size 534,483,600); the WEB pool never exceeded ~8 KB concurrent usage during the soak (Peak 7968). The stat_mem.cgi before/after Used-delta is a reusable leak regression probe.

---

## Round 3: tcts RTOS, tal_b3/core remainder, regression review (28.11.2026)

**Round status: CLOSED 28.11.2026.** Findings S-052…S-058 merged, regression pass complete, runtime stack measurements taken on both build configurations. No source code was changed by this review — every finding below is documented for the team to fix. Full report: `wbt-archive/wb-review-report-3.md` (closure summary in its §9).

Third white-box round (report: `wbt-archive/wb-review-report-3.md`). Scope: (1) the RTOS port that actually runs on the target — `tcts.h`, `tcts.c`, `tcts_arm.c` (tcts.c includes the ARM port at `tcts.c:296-301`), plus the linker map `source/prj/RAM Debug/tiny-one.ld`; (2) the remaining `tal_b3/core` files `tal.c`, `talcom.c`, `talmisc.c`, `taldebug.c`; (3) a regression pass over every round-2 fix marked with a `WBT-nn`/`S-nnn` comment. Live activity was non-destructive only (`/login.htm`, `/style.css`, `/favicon.ico`, `/foo`); the optional negative-SID probe was not executed.

Target facts established in this round: Cortex-A8 / VFPv3-D32 (`tiny-one.emProject:13,15`), 512 MB SDRAM, MMU section present (`tiny-one.ld:59-69`), exception mode stacks 512 B each (`tiny-one.ld:16-20`), web worker stacks 6 kB (`project.h:98,102`), web listener stacks 768 B (`project.h:97,101`). The console menu `term_RxCallback()` (`main.c:682-730`) offers `r` (runtime stack info), `t` (task info), `m` (memory info) — this is the only stack-watermark observability on the device, and per S-021 the console is unauthenticated.

### S-052 (high) – No runtime task stack-overflow detection in the RTOS; the 0xCC watermark is diagnostic-only

* **Code:** `tcts.c:314-332` (`GetStackFreeCount()`), `tcts.c:1450-1473` (`OS_GetStackInfo()`), `tcts_arm.c:520-521` (the one-time `0xCC` fill), `tcts_arm.c:355-390`/`:405-430`/`:460-485` (context switch saves/restores `RunningTask->StackPtr` with no limit comparison).
* **Description:** the sentinel exists only for reporting. There are two identically named static helpers (`tcts.c:314` and a second copy in the ARM port at `tcts_arm.c:209`/`:234`), and **every** call site of both is a diagnostic printer: `tcts.c:1271` and `tcts.c:1468` inside `OS_OutputTaskInfo()` (console key `t`, `main.c:711-714`) and `tcts_arm.c:245-265` inside `OutputRuntimeStackInfo()` (console key `r`, via `OS_OutputRuntimeStackInfo()` at `tcts.c:1235`). No check exists at context-switch time, in the tick or software-watchdog task, or in a fault handler. A stack overflow in any task is therefore silent and corrupts whatever the linker placed below that stack. Secondary weakness: the scan runs upward from the low end and stops at the first non-`0xCC` byte, so it reports a contiguous untouched prefix, not a high-water mark.
* **Reachability today:** any stack-consuming path in any task. Aggravating factor on this target: the attacker-reachable worker stacks are one contiguous static array — `static uint64_t ClientStack[_MAX_WEB_CLIENT_TASKS][TASK_IP_WEB_CLIENT_STK_SIZE/8]` (`ipweb.c:150`), `_MAX_WEB_CLIENT_TASKS = IP_WEB_MAX_HTTP_TASKS = 32` (`ipweb_conf.h:44`; the `4` at `ipweb.c:53` is only the fallback without `ipweb_conf.h`), confirmed by the linker map: `.bss.ClientStack 0x8010fea8 0x30000` (32 × 6144 B) and the same 0x30000 block for `web_ssl.o` at `0x80143868` (`IP_WEB_TLS_MAX_HTTP_TASKS = 32`, `ipweb_conf.h:45`) — **64 worker stacks**, each adjacent to the next with no gap, so an overflow in worker *i* lands in worker *i+1*'s saved registers and locals — another TCP connection's execution context, possibly an authenticated session.
* **Fix:** (1) compare the outgoing task's `StackPtr` against `pStackStart` in the switch path and treat a violation as fatal (one comparison per switch); (2) the CPU has an MMU — leave one unmapped page below each task stack, or at minimum insert a gap between the `ClientStack[]` elements; (3) report a real high-water mark (lowest observed SP per task) instead of the prefix scan.
* **Status:** **Fix implemented (28.11.2026), on-target verified (28.11.2026).** **D-2 + D-7 measured 28.11.2026.** On the shipping **`RAM Release` (`-O2`)** build, 8 concurrently held HTTPS connections each show `WebClientTls` **3696/6144 = 60.2 % (2448 B free)** for a TLS handshake plus one static-file GET; the same test on the `RAM Debug` (`-O0`) build gave 5400/6144 (87.9 %), so optimisation accounts for a 31.6 % reduction (`.text` 867 KB → 395 KB). **No escalation**: the worker is below the ~80 % line, so S-052 stays "high, mitigation missing" rather than "imminent". The number still bounds the exposure — **2448 bytes is the entire margin** between an unauthenticated TLS request and the neighbouring worker's stack, and nothing in the RTOS detects spending it. Idle snapshot for reference: highest `mDNS` 392/768 (51 %), `WebServerTls` 328/768, `[IdleTask]` 104/768. New sub-observation from the measurement: `WebClient`/`WebClientTls` never appear in an idle table because those tasks are created per connection and leave the task list on connection close (`OS_TaskExit`, `tcts_arm.c:330`/`tcts.c:1596`), and each creation re-fills the stack with `0xCC` (`tcts_arm.c:521`) — so the watermark is per-connection and the 64 attacker-reachable stacks are **structurally unobservable** unless sampled while connections are held open. **Caveat on the margin (28.11.2026):** 2448 B is what a *static-file* GET leaves; the deeper authenticated handler path (SSI rendering + JSON CGIs) was **not measured** — the scripted sample is blocked by S-010 and the browser-driven sample was dropped by the owner — so 2448 B is an upper bound on the remaining margin, not a proven worst case. The verdict is unaffected: the finding is that nothing detects spending the margin, whatever its exact size. **Fix implemented (28.11.2026):** switch-time stack check added in `TaskSchedule()` (tcts.c): the live SP of the outgoing task is read by the new port function `OS_GetCurrentSP()` (implemented in `tcts_arm.c`, ARM asm - the only CPU-specific part) and compared against `pStackStart`. Per owner architecture decision the weak default does NOT live in the portable core (the real function arrives there via the port include); instead each other port (cm, cm0plus, nios, riscv) carries its own weak default (returns `UINTPTR_MAX`, check inactive) in its port file until it provides the real 3-liner. The core-side draft is parked by the owner under `#if 0` in tcts.c as a reference. Violation action follows the owner TAL_FATAL pattern: `__DEBUG__` -> immediate halt for the debugger, no print (per owner decision: the debug build runs under debugger control, the halt position with its locals shows everything; a print would run on the corrupted stack with IRQs disabled and could even halt inside the UART code instead of at the overflow); Release -> immediate `tal_BoardReset()` (no print - nobody reads the console and the reset is faster than the UART could send it). **On-target verified (28.11.2026, new build):** 200-request soak completed with every pool Used value back at its exact baseline (Web 5440 = 5440, zero leak), session stable, timing identical to previous builds - the check runs at every context switch without any observable cost and without false positives. The gap between the ClientStack elements and the MMU-page variant of the recommendation remain future hardening. **Cortex-M activation (28.11.2026):** `tcts_cm.c` and `tcts_cm0plus.c` now provide the strong `OS_GetCurrentSP()` as well (`mov %0, sp` - both ports run their tasks on the main stack pointer), so the switch-time stack check is active on Cortex-M targets too; `tcts_nios.c` and `tcts_riscv.c` keep the weak default (check inactive there). Activation on the owner's Cortex-M boards (NXP MCX-N947, i.MXRT1060) is pending his next Cortex-M build.

### S-053 (medium, latent) – `OS_TaskCreate()` stack-alignment correction is wrong; `uint16_t` size can underflow into a 64 KB memset

* **Code:** `tcts_arm.c:496-544` — correction at `:504-515`, fill at `:521`, initial frame at `:570-571`.
* **Description:** three problems. (a) The pointer is rounded up by `pad = (8 - (addr & 7)) & 7` (1..7 bytes) but the size is always reduced by 8 — wastes up to 7 bytes, not dangerous. (b) `wStackSize` is `uint16_t`: a misaligned pointer with a size below 8 wraps `wStackSize -= 8` to ~65528, and `memset(pStack, 0xCC, wStackSize)` then writes ~64 KB past the buffer before the initial call/switch frame is built tens of kilobytes outside it. There is no lower-bound validation and no check that the buffer can hold `call_frame_t` + `switch_frame_t` (8 + 40 B in this soft-float build; 8 + 108 B if the FPU frame were enabled) plus a usable application stack. (c) The initial SP comes from `&pStack[wStackSize]`, so if `wStackSize % 8 != 0` the task starts with a misaligned SP, violating AAPCS (LDRD/STRD/PUSH/POP behaviour on ARMv7-A).
* **Reachability today:** latent — **confirmed by the maintainer (28.11.2026, D-1)** that all task stacks are 8-byte aligned and the sizes are multiples of 8. All stacks here use `OS_STACK()` (`tcts.h:320/325`, aligned 8/16) or a `uint64_t` array (`ipweb.c:150`). Live for any project that passes a `char[]` buffer or a non-multiple-of-8 size.
* **Related defect in the same area:** `tcts.c:152` guards `#if !defined(OS_SWDOG_STACK_SIZE)` but `tcts.c:153` defines `OS_SWWD_STACK_SIZE`, which is what `tcts.c:197` uses — a project that configures the watchdog stack through the documented symbol gets a compile error instead of an override.
* **Fix:** compute `pad` explicitly, reject `wStackSize < pad + MIN_TASK_STACK`, subtract `pad` (not 8), and round `wStackSize` down to a multiple of 8; fix the `OS_SWDOG_STACK_SIZE`/`OS_SWWD_STACK_SIZE` name mismatch.
* **Status:** **Fix implemented (28.11.2026), on-target verified (28.11.2026); reworked to the compact variant (owner decision 29.11.2026, no over-engineering):** OS_TaskCreate() keeps the classic correction (round the start up, subtract a fixed 8) and guards it with two TAL_ASSERT checks: inside the misaligned branch the size must cover 8 + the initial switch and call frame before the subtraction runs (closes the uint16_t underflow into the ~64 KB memset), and unconditionally the size must cover the frames (closes the frame build below the buffer for small stacks, aligned or not; sizeof-based, so an FPU frame variant is covered automatically). Both checks fail loudly via TAL_FATAL (debug: halt for the debugger, release: reset). Owner-accepted residuals of the compact form: up to 7 bytes of stack are sacrificed on a misaligned start (fixed 8 instead of the exact consumption), and a caller with a non-multiple-of-8 size still starts the task with a misaligned SP (AAPCS) - not the case in this codebase, all stack sizes are multiples of 8 per D-1. The OS_SWDOG_STACK_SIZE/OS_SWWD_STACK_SIZE name mismatch in tcts.c is fixed (define and usage now match the guard). The identical change is in tcts_arm.c, tcts_cm.c and tcts_cm0plus.c (Cortex-M per owner hint). Verification of the first implementation on the ARM target (28.11.2026): every task was created through the guarded code at boot and all services came up, mDNS/LLMNR probe 8/8, counted authenticated soak 200/200 HTTP 200, all five pools at their exact baseline; a short re-verification of the reworked variant is pending the next build. `tcts_nios.c:331` still carries the unguarded pattern, deferred until a Nios target is used; `tcts_riscv.c` does not have it.

### S-054 (low, down from medium) – Interrupt depth is charged to the interrupted task's stack; the exception-mode stacks are never used

* **Code:** `tiny-one.ld:16-21` (`__STACKSIZE_ABT__/FIQ__/IRQ__/SVC__/UND__ = 512`, `__STACKSIZE__ = 1024`), placement at `tiny-one.ld:247-337` (`.stack_irq`, `.stack_fiq`, `.stack_svc`, `.stack_abt`, `.stack_und` directly adjacent, no guard region); `tcts_arm.c:73-94` (externs), `tcts_arm.c:228-272` (diagnostic print, console key `r`).
* **Description (corrected 28.11.2026 after reading the IRQ entry and measuring):** the C interrupt code does **not** run on a dedicated kernel stack. `Sitara_Startup.s:200-254` (`irq_handler`) pushes `{r0-r3, r12, lr}` + `spsr` = 28 bytes onto the IRQ stack, then `mrs r14,cpsr / orr r14,#MODE_SYS / msr cpsr,r14` (`:222-224`) switches to **system mode without touching SP** — and system mode has no banked SP, so it continues on the **interrupted task's stack**. Every C ISR (Ethernet RX/TX, timers, UART, OS tick) therefore runs on top of whatever the interrupted task was already using, unbounded and unattributed, with no guard region below any task stack. The four mode stacks this finding originally targeted (`FIQ`, `SVC`, `ABT`, `UND`) are **never entered**: `crt0.s:161-164` starts the app in system mode (`SUPERVISOR_START` undefined) and `tcts_arm.c:104,108-110,582` keeps every task in system mode (`CPSR_VALUE = ARM_MODE_SYS`). Related sizing: the two network listener tasks are 768 B (`project.h:97,101`); after the call frame (8 B) and switch frame (**40 B — the build is soft-float, so `MCU_USE_CORTEX_FPU` is not defined and the FPU block is compiled out**) roughly 720 B of application stack remains.
* **Measured (console keys `t` and `r`, 28.11.2026, both `RAM Debug` and `RAM Release`):** Release (shipping) — `User/System 112/1024`, `IRQ 28/512`, `FIQ 0/512`, `SVC 0/512`, `Abort 0/512`, `Undefined 0/512`; Debug — `User/System 160/1024`, same mode-stack picture. The 28-byte IRQ figure is exactly the trampoline and confirms `INITIALIZE_STACKS` is active in **both** configurations (`tiny-one.emProject:32` → `crt0.s:170-190` fills the mode stacks with `0xCC`) and that the FPU save path is compiled out. Listener tasks (Release): `WebServer` 296/768, `WebServerTls` 328/768. Because ISR frames are pushed onto the interrupted task's stack, the per-task `Used` values already include ISR depth.
* **Fix:** (1) implement the switch-time stack check from S-052 — it catches ISR-induced overflow too; (2) insert a guard gap below the task stacks (and between the `ClientStack[]` elements) in the linker script; (3) enlarging `__STACKSIZE_FIQ__/SVC__/ABT__/UND__` is pointless — those modes are never entered and the sizes could even be removed together with their crt0 setup; (4) if a bounded ISR stack is ever wanted, the entry code must load a dedicated SP after the mode switch instead of reusing the task's.
* **Status:** open, **downgraded medium → low** on the measurement. The mode-stack sizing concern is not substantiated; what remains is the unbounded, unattributed ISR depth on every task stack, which is bounded only by S-052's missing check.

### S-055 (low, latent) – `tal_MISCRingAdd()`/`tal_MISCRingGet()` truncate the element byte offset to `uint16_t`

* **Code:** `talmisc.c:166` and `talmisc.c:206` (`uint16_t wIndex = (uint16_t)(pRing->wInIndex * pRing->wElementSize);`), setup `talmisc.c:68-79`, caller `talcom.c:386-423` (`wBufferSize / sizeof(TAL_COM_OBJECT_TIME)` at `:423`).
* **Description:** the byte offset is computed in `int` and truncated to 16 bits. For a ring with `count * elementSize > 65535` the offset wraps modulo 65536 and the `memcpy` lands up to 64 KB below the intended slot — outside the ring buffer. The truncation is symmetric in Add and Get, so it stays silent. `tal_MISCRingSetup()` validates nothing (accepts a NULL buffer, element size 0, any count), and the COM layer does not validate the product either.
* **Reachability today:** latent — the COM rings in this project are small. Reported because `tal_b3` is the shared platform layer and the constraint is nowhere documented or asserted.
* **Fix:** use `size_t`/`uint32_t` for the offset in both functions; validate buffer/size/count in `tal_MISCRingSetup()`.
* **Status:** **Fix implemented (28.11.2026), on-target verified (28.11.2026):** the byte offset in tal_MISCRingAdd() and tal_MISCRingGet() is calculated and stored in 32 bit (`uint32_t dIndex`), so rings larger than 64 KB address correctly; tal_MISCRingSetup() now returns TAL_RESULT (TAL_OK / TAL_ERR_NULL_POINTER / TAL_ERR_PARAMETER, header updated) and validates the ring pointer, the buffer, the element size and the element count. The existing caller (talcom.c) compiles unchanged, checking the new return value remains optional for it. Verification on the new build: standard regression clean (mDNS/LLMNR probe 8/8, counted authenticated soak 200/200 HTTP 200, all five pools at their exact baseline, zero leak); the COM rings operate unchanged on the serial path.

### S-056 (medium) – `TAL_FATAL()` hangs the device forever and leaks build paths; asserts and debug output are compiled into the release build

* **Code:** `taldebug.h:75-83` (`TAL_ASSERT`/`TAL_FAILED`), `taldebug.h:108-113` (`TAL_DEBUG`), `taldebug.c:112-130` (`TAL_FATAL`), `taldebug.c:142-175` (`tal_Debug`).
* **Description:** (1) Neither `TAL_NO_ASSERT` nor `TAL_NO_DEBUG` is defined anywhere in `source/**` (verified by grep over `*.c`, `*.h`, `*.emProject`, CMake files), so all assertions and all debug output ship in the release image, and `taldebug.c:76` initialises `dDebugMask = 0xFFFFFFFF` (every mask enabled from reset). (2) `TAL_FATAL()` prints and then executes `while (1) { __asm__("nop"); }` — it never returns and never resets, so any assertion that fires in an attacker-influenced path converts a recoverable error into a dead device. This pairs badly with S-052: a corrupted stack is a classic route to an assertion, and the response is a hang instead of a clean reset. (3) The message prints `__FILE__`, `__LINE__` and `__func__` to the terminal, which per S-021 is reachable without authentication. (4) In `tal_Debug()`: the lazy `bDebugInitDone`/`DebugInit()` sequence (`:148-153`) is not atomic (two tasks can both run `OS_RES_CREATE(&DebugSema)`), and the first `snprintf()` return value is used in `sizeof(DebugBuffer) - n` without checking `n >= 0` (same pattern as S-003).
* **Fix:** define `TAL_NO_DEBUG` for release (or zero `dDebugMask` at startup); make `TAL_FATAL()` use the polled/asynchronous COM path, print a short code instead of `__FILE__`, and trigger a watchdog reset instead of spinning; guard the `DebugInit()` race and check `n < 0`.
* **Status:** **Fix implemented (28.11.2026), on-target verified (28.11.2026).** Debugger item D-6 (breakpoint on `TAL_FATAL`) requested. **Owner action (28.11.2026):** the permanent-hang part is fixed - TAL_FATAL now halts for the debugger in debug builds (`__DEBUG__`) and calls `tal_BoardReset()` in release builds, and the preprocessor defines were adjusted by the owner. The remaining sub-items (build-path disclosure on the release console, the tal_Debug lazy-init race, the snprintf return check) are closed by the fix of 28.11.2026: TAL_FATAL prints nothing in either build (debug: silent halt for the debugger, func/file/line/expected remain visible in the call frame; release: immediate reset - no build path on the console, no UART hang before the reset, consistent with the S-052 owner decision); the tal_Debug lazy init now runs OS_SemaCreate() (idempotent structure initialization) before setting the done flag, so no caller can lock a semaphore which does not exist yet; the snprintf timestamp result is validated against n < 0 and n >= sizeof(DebugBuffer) before it is used as a buffer index. **Verification on the new build:** device boots with all startup assertions passing, mDNS/LLMNR probe 8/8 (no regression from the tal_b3 changes), counted authenticated soak 200/200 HTTP 200, all five memory pools back at their exact baseline (zero leak). Debugger item D-6 stays valid: a breakpoint on TAL_FATAL still catches every assertion in the debug build.

### S-057 (low, latent) – Media-type entry dereferenced before the NULL check in `HttpdClientHandler()`

* **Code:** `uhttpd.c:564` (`GetMediaTypeEntry()`), dereferences at `uhttpd.c:572`, `:602`, `:634`; the NULL check is only at `uhttpd.c:653`.
* **Description:** `GetMediaTypeEntry()` can return NULL, but `mt` is dereferenced three times before the check that exists 80 lines later. Not reachable today: the fallback to the `txt` entry (`mediatypes.c:92-95`) works because `txt` is in the built-in table `mt_defaults[]` (`ipweb.c:89-105`, appended to `mediaTypeList` by `InitDefaults()` at `ipweb.c:172-182`; the table is deliberately reverse-alphabetically sorted because `MediaTypesFindByExt()` depends on that order). **Live verified (28.11.2026):** `/style.css` -> 404, `/favicon.ico` -> 200, `/foo` (no extension, txt fallback) -> 303, then `/login.htm` -> 303 — no crash, fallback intact.
* **Related latent hazard in the same code:** `HttpRegisterMediaType(ext, type, subtype, NULL)` removes an entry (`mtreg.c:80-88`), so deregistering `txt` would turn every unknown-extension request into a NULL dereference in the web worker task. In addition, the three registrations at `ipweb.c:467-469` re-register the *static* default entries `html`/`htm`/`cgi`, and `mtreg.c:78` clears `media_flags` (dropping `MTFLAG_INITIAL`) on those static array elements — a later deregistration would take the `media_flags == 0` path at `mtreg.c:83-87` and `xfree()` memory belonging to the static `mt_defaults[]` array.
* **Fix:** move the NULL check directly after the lookup; keep `MTFLAG_INITIAL` on static entries so the removal path can never free them.
* **Status:** open (latent).

### S-058 (medium) – No watchdog is active and every CPU exception handler except IRQ is an endless loop

* **Code:** `Sitara_Startup.s:188-198, 256-257` — `undef_handler`, `pabort_handler`, `dabort_handler` and `fiq_handler` are all `b .` (endless loop); only `irq_handler` does anything. `tcts.c:2128` `OS_SWDogStart()` and `tcts.c:2155` `OS_SWDogTrigger()` have **no callers anywhere in `source/**`**, so `bSWDogEnabled` (`tcts.c:262`) stays 0. `talboard.c:298-328` `tal_BoardReset()` is the only code that arms the AM335x hardware watchdog (`SOC_WDT_1_REGS`); its single caller is `talcpu.c:1196` inside `tal_CPUReset()`, which has no caller either.
* **Description:** the device has **no watchdog of any kind** — neither the RTOS software watchdog nor the SoC hardware WDT is started — and at the same time a data abort, prefetch abort, undefined instruction or FIQ lands in a `b .` loop with no output, no register/fault-address dump and no reset. The combination is what makes it a finding rather than a hygiene note: it is the common end state of several memory-safety findings in this review. A stack overflow (S-052) that corrupts a saved return address, a corrupted free-list pointer (S-044/S-046) that lands in a `LDR`/`STR`, or a `TAL_FATAL()` assert (S-056) all end in the same silent, permanent stop — the device stops serving and only a power cycle brings it back.
* **Reachability today:** any fault condition. Confirmed live by the console task table, which has no `[swwd]` row (`bSWDogEnabled == 0`).
* **Fix:** (1) start the hardware WDT early in `main()` with a timeout matched to the slowest legitimate loop and feed it from the idle or stat task (the RTOS already runs a stat task at priority 254); (2) make the abort/undef handlers print the fault registers and the fault address to the terminal and then trigger a WDT reset instead of spinning; (3) route `TAL_FATAL()` (S-056) through the same path.
* **Status:** open (documented, not fixed). **Confirmed by the maintainer (28.11.2026): no watchdog is active.** **Owner decisions (28.11.2026):** the exception-handler fix (b . -> tal_BoardReset()) is postponed to a later round and will be implemented RELEASE-ONLY (no reset in debug builds, debugger vector catch keeps working). The register-dump idea was rejected (no value for an unattended device); parked alternative: a 32-bit reset-cause code in the always-on RTC scratchpad, printed at boot. Watchdog activation is postponed for production builds - note that OS_SWDogStart() provides the complete machinery in a single call (HW-Dog init + 500 ms feeding + per-task supervision + tal_CPUReboot on timeout).

### Regression verdicts for the round-2 fixes (round 3 re-read)

All fixes marked with a `WBT-nn`/`S-nnn` comment were re-read in full. **Fixed and confirmed:** S-003 (`streamio.c:498-535`), S-004 (`web_sid.c:365-375`), S-011 (`web_sid.c:906-910`), S-036 (`streamio.c:189-293` — up-front `cap < siz` rejection, per-iteration clamp against both `siz` and `cap`, `-1` instead of a partial fill; the hard-coded 1460 is safe because `strm_ibuf` is `1460 + 128`, `streamio.h:59/67`), S-037 (`streamio.c:91-98`, `:121-128`, `web_ssl.c:417-423`, `responses.c:187`; the TLS accept failure path frees `ctp`/`ctp_stream` and closes the socket, `web_ssl.c:452-459`), S-038 (`uhttpd.c:360-373`, `utils.c:99`), S-039 (`uhttpd.c:508-532` — token-exact with `':'` sentinels, empty extension rejected, no OOB at `pHit[Len]`, case-sensitivity irrelevant because the caller passes the canonical lower-case `mt->media_ext`), S-042 (`web_sid.c:837-856`), S-043 (`talmem.c:780-789` + `MEMGetUsedSize()` at `:401-415`), S-045 (`talmem.c:710-717`). **Not fixed: S-027** — see the S-027 status line.

