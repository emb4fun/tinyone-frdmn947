# TinyONE – White-Box Security Review: Test Plan

**Project:**        TinyONE (DHCP/SNTP test server with web GUI)
**Repository:**     tinyone-wbt
**Main objective:** Security review with white-box access – targeted examination of the attack
                   surfaces (login/session, HTTP/JSON parsers, DHCP/SNTP, update, TLS application layer)
**Date:**           24.11.2026

> **Provenance note:** This is the original test plan of the first review round (24.11.2026).
> It started the review documented in `security-review-findings.md` – the registry follows this
> plan's numbering (S-001…S-023) and was later extended by external review rounds (S-024…S-058).
> Two directories which this plan still lists under the test focus, `tcts` and `tal_b3`, were
> deliberately deferred in round 1 and opened later (round 3 and later, see the registry's
> provenance section). The plan used for the later rounds lives in `wb-test-plan.md`
> (repository root).

---

## 1. Environment

| Area             | Description |
|------------------|-------------|
| Hardware         | BeagleBone Black (TI AM335x), bare-metal (no Linux) |
| RTOS             | TinyCTS – cooperative task scheduler |
| Network stack    | lwIP (with the ipapi layer: DHCP server, SNTP server, mDNS, TNP/TNE, syslog, DNS) |
| Web server       | uhttp (MicroHTTP) + ipweb layer (web_api, web_cgi, web_json, web_login, web_sid, web_ssi, web_ssl, web_user) |
| Crypto           | Mbed TLS / PSA Crypto (own certificates; testssl.sh: 96 points, grade A+) |
| File system      | FatFs (SD card) + RomFS (web GUI) |
| Test host        | Windows; available: curl 8.22, OpenSSH client, Git, PowerShell 7.7 (no compiler/Python/Node installed) |
| Target device    | TinyONE, IP **192.168.1.200**, HTTP 80 / HTTPS 443 |
| Build & debug    | SEGGER Embedded Studio (project owner), debug build possible under J-Link/debugger |

Own code (test focus): `source\src`, `common\library\ipweb`, `ipapi`, `uhttp`, `fsapi`, `tcts`, `tal_b3`.
Third party: lwIP, Mbed TLS, FatFs, minini, zlib, jsmn, base32.

**Particularities which ease testing:**
- `uhttp` has an `os/win` port (the web server can basically also run on the Windows host)
- `web_login_dummy.c` / `web_sid_dummy.c` exist as stub variants (test hooks)
- `api_test.c` shows the REST API structure (v1/get, v1/post, bearer check)

---

## 2. Attack Surfaces / Test Candidates (Priority)

| Prio | Module | File(s) | Risk |
|------|--------|---------|------|
| 1 | HTTP parser | `uhttp\src\uhttpd.c`, `utils.c`, `responses.c`, `modules\mod_cgi_func.c`, `mod_ssi.c`, `mod_auth_basic.c` | Buffer boundaries, header length, header injection |
| 2 | Auth / session | `ipweb\src\web_login.c`, `web_sid.c`, `web_user.c`, `web_cgi.c` | Password hash, session token entropy, password policy, reset, TOTP |
| 3 | Network parsers | `ipweb\src\web_json.c` + jsmn, `ipapi\src\ip_dhcpserver.c`, `ip_sntpserver.c`, `ip_tnp.c` | Malformed/evil input, oversized packets |
| 4 | Update / certificate path | `upfw.htm`/`upweb.htm` CGIs, xbin header/CRC, `web_ssl.c`, `elca_client.c`, `cert.c` | Firmware update, CSR/cert install |
| 5 | Web GUI | `login.htm` (35 KB JS), `js\system.js`, further htm files | XSS, CSRF, auth flow |
| 6 | Third-party versions | lwIP, Mbed TLS, zlib, FatFs | CVE comparison (testssl.sh already covers the TLS configuration) |

---

## 3. Phases

### Phase 1 – Recon on the live device (non-destructive)
- Unauthenticated HTTP/HTTPS behaviour: headers, 403 page, redirect chain, cookie/session handling (curl)
- API endpoints `/api/v1/get`, `/api/v1/post`: active? behaviour without / with a wrong bearer token?
- Identify the TNE UDP port (from `ip_tnp.c`), probe read-only
- Compare the firmware version on the device with the source state (terminal `v` or the login page)
- Include the testssl.sh output as the TLS baseline

### Phase 2 – Static white-box analysis
Order according to the priority table (section 2).
- Search patterns: `strcpy`/`sprintf`/`sscanf` without length limits, int/size_t mixing, missing input
  limits, predictable tokens, TOCTOU
- Optional: cppcheck (installation via winget, only with consent)
- Statically check the web GUI JS/HTML (XSS/CSRF patterns)

### Phase 3 – Boundary and fuzz tests on the device (grey-box)
- Overlong URIs/headers/parameters, `%00`, special characters on all CGI forms (`net.htm`, `dhcp.htm`,
  `time.htm`, `secusers.htm`, `sectotp.htm`, `seccert.htm`, `upfw.htm`)
- JSON payloads (malformed, too deep, too large) against `/api/v1/post`
- Login: policy bypass, session behaviour after logout, cookie attributes (HttpOnly/Secure), timing
- In parallel: hold the debug build in the SES debugger; immediate root-cause analysis in the code
  on crash/watchdog/reset
- Enable `LWIP_DEBUG` and the terminal statistics (`l`, `m`, `t`, `r`)

### Phase 4 – Finding verification in the debugger
- Breakpoints on suspicious functions (e.g. `HttpArgParseFirst`, `IP_JSON_ParseHS`, the DHCP option loop)
- Reproduce reproducers in a targeted way, inspect buffer contents/registers

### Phase 5 – Report
- Findings with severity, reproducer (curl commands), code location, fix recommendation
- Differentiation: production-relevant vs. demo/project character

---

## 4. Preliminary Findings from the Initial Survey

| # | Observation | Source |
|---|-------------|--------|
| 1 | Bearer token hardcoded as `"password"` in `source\src\api_test.c` (line 254) | Code |
| 2 | Password reset algorithm trivial according to the project page (request code reversed) – only critical for production | Docs + `web_user.c` |
| 3 | `device.key` unencrypted on the SD card (self-documented) | Docs |
| 4 | No `ATInit()` call visible in `main.c` – to clarify whether the API test is active in the live build | Code |
| 5 | TLS configuration already well rated (testssl.sh 96 / A+) – focus therefore on the application layer | testssl.sh |

---

## 5. Open Points / Information Needed

1. testssl.sh output – done: `source\doc\testssl-log.txt` (96 points / A+, TLS 1.2+1.3, ECDSA P-256, HSTS 365d, security headers present)
2. Confirmation: firmware on the device = source state of this workspace?
3. Is `ATInit()` (api_test.c) active in the live build?
4. OK for tool installation on the test host (cppcheck, possibly Node for JS linting)?
5. Optional: test credentials for authenticated tests (or deliberately test without login)

---

## 6. Rules for Destructive Tests

Only with prior agreement **and** an SD card backup:
- Firmware/web update (`upfw.htm`, `upweb.htm`)
- Password reset on the device
- Certificate update / CSR process
- TNE settings change (device restart possible)

All remaining tests are kept non-destructive (no DoS against the device without agreement).

---

## 7. Finding Documentation (Template)

| ID | Title | Severity | Module/File:Line | Description | Reproducer | Fix recommendation | Status |
|----|-------|----------|------------------|-------------|------------|---------------------|--------|
| S-001 | tbd | critical/high/medium/low/info | tbd | tbd | curl command | tbd | open |

**Severities:** critical = remote code execution/auth bypass; high = memory corruption/crash/DoS;
medium = weakening of a security function; low = hygiene weakness; info = note.

---

*Created as part of the white-box security review. Storage location: `source\doc\reviews\security-review-plan.md`.*

